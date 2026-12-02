/**
 * @file bindings.cpp
 * JavaScript API for the physics core, compiled to WebAssembly with Emscripten (embind).
 *
 * The web front end creates one `Sim`, loads a scenario, advances it every
 * animation frame and reads the display buffers directly from WebAssembly
 * memory (the *Ptr() functions return byte offsets into HEAPF32 / HEAPU32).
 */
#include "core/DisplayMesh.h"
#include "core/MeshIO.h"
#include "core/Scenarios.h"

#include <emscripten/bind.h>
#include <emscripten/val.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

using namespace fabric;
using emscripten::val;

namespace {

val vec3(const Vec3& v) {
	val a = val::array();
	a.call<void>("push", v.x, v.y, v.z);
	return a;
}

template <typename T>
std::uintptr_t ptr(const std::vector<T>& v) {
	return reinterpret_cast<std::uintptr_t>(v.data());
}

} // namespace

class Sim {
public:
	/// Builds a scenario. resolution 0 = scenario default; others are clamped to the scenario's range.
	/// Returns false (see error()) for unknown names.
	bool load(const std::string& scenario, int variant, int resolution, unsigned seed, const std::string& integrator) {
		const ScenarioInfo* info = findScenario(scenario);
		if (!info) {
			error_ = "unknown scenario '" + scenario + "'";
			return false;
		}
		auto stepper = makeIntegrator(integrator);
		if (!stepper) {
			error_ = "unknown integrator '" + integrator + "'";
			return false;
		}
		ScenarioOptions options;
		options.variant = variant;
		options.resolution = info->resolutionFor(resolution);
		options.seed = seed;
		sim_ = info->build(options);
		sim_.setIntegrator(std::move(stepper));
		display_ = DisplayMesh{}; // the previous scene's buffers are meaningless now
		key_ = info->key;
		resolution_ = options.resolution;
		error_.clear();
		return true;
	}

	std::string error() const { return error_; }
	std::string scenario() const { return key_; }
	int resolution() const { return resolution_; }
	std::string variantName() const { return sim_.hints().variantName; }

	// ---- Time stepping ----
	int advance(double seconds, int maxSteps) {
		const auto start = std::chrono::steady_clock::now();
		const int steps = sim_.advance(seconds, maxSteps);
		lastAdvanceMs_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
		return steps;
	}
	void step() { sim_.step(); }
	double lastAdvanceMs() const { return lastAdvanceMs_; }

	// ---- Settings ----
	bool setIntegrator(const std::string& name) {
		auto stepper = makeIntegrator(name);
		if (!stepper) return false;
		sim_.setIntegrator(std::move(stepper));
		return true;
	}
	std::string integrator() const { return sim_.integrator().name(); }
	double timeStep() const { return sim_.settings().timeStep; }
	void setTimeStep(double dt) {
		if (dt > 0) sim_.settings().timeStep = dt;
	}
	bool wind() const { return sim_.system().forces().wind.enabled; }
	void setWind(bool on) { sim_.system().forces().wind.enabled = on; }
	double windStrength() const { return sim_.system().forces().wind.strength; }
	void setWindStrength(double v) { sim_.system().forces().wind.strength = v; }
	/// Spring stiffness relative to the scene's own (1 = as built); raising it also shrinks the time step.
	double stiffnessScale() const { return sim_.stiffnessScale(); }
	void setStiffnessScale(double v) { sim_.setStiffnessScale(v); }
	bool tearing() const { return sim_.settings().tearing; }
	void setTearing(bool on) { sim_.settings().tearing = on; }
	double tearStrain() const { return sim_.settings().tearStrain; }
	void setTearStrain(double v) { sim_.settings().tearStrain = v; }
	bool selfCollision() const { return sim_.settings().selfCollision; }
	void setSelfCollision(bool on) { sim_.settings().selfCollision = on; }
	bool driver() const { return sim_.settings().driver.enabled; }
	void setDriver(bool on) {
		if (sim_.settings().driver.enabled != on) sim_.toggleDriver();
	}

	// ---- Statistics ----
	double time() const { return sim_.time(); }
	double stepCount() const { return double(sim_.stepCount()); }
	bool exploded() const { return sim_.exploded(); }
	int particleCount() const { return int(sim_.system().particleCount()); }
	int springCount() const { return int(sim_.system().springs().size()); }
	int triangleCount() const { return int(sim_.system().triangles().size()); }
	int brokenSprings() const { return sim_.system().brokenSpringCount(); }
	double maxStrain() const { return sim_.system().maxStrain(); }
	double kineticEnergy() const { return sim_.system().kineticEnergy(); }

	/// Display radius for particles: a third of the shortest structural spring, clamped to [1.5 cm, 12 cm].
	double particleRadius() const {
		double shortest = 1e9;
		for (const Spring& s : sim_.system().springs())
			if (s.kind == SpringKind::Structural) shortest = std::min(shortest, s.restLength);
		if (shortest > 1e8) shortest = 0.1;
		return std::clamp(shortest * 0.35, 0.015, 0.12);
	}

	// ---- Camera hints ----
	val cameraCenter() const { return vec3(sim_.hints().cameraCenter); }
	double cameraDistance() const { return sim_.hints().cameraDistance; }

	// ---- Colliders: [{type: 'sphere'|'plane'|'box', ...}] (spheres may move every step) ----
	val colliders() const {
		val list = val::array();
		for (const Collider& c : sim_.colliders()) {
			val o = val::object();
			if (auto* s = std::get_if<SphereCollider>(&c)) {
				o.set("type", std::string("sphere"));
				o.set("center", vec3(s->center));
				o.set("radius", s->radius);
			} else if (auto* p = std::get_if<PlaneCollider>(&c)) {
				o.set("type", std::string("plane"));
				o.set("normal", vec3(p->normal));
				o.set("offset", p->offset);
			} else {
				const BoxCollider& b = std::get<BoxCollider>(c);
				o.set("type", std::string("box"));
				o.set("min", vec3(b.min));
				o.set("max", vec3(b.max));
			}
			list.call<void>("push", o);
		}
		return list;
	}

	// ---- Display buffers ----
	/// lines: 0 none, 1 all springs, 2 structural springs only. surface: false skips the smooth surface (hidden).
	void updateDisplay(int smoothing, bool strainColors, int lines, bool surface) {
		DisplayOptions o;
		o.surface = surface;
		o.smoothing = smoothing;
		o.strainColors = strainColors;
		o.lines = lines == 1 ? LineMode::All : (lines == 2 ? LineMode::Structural : LineMode::None);
		display_.update(sim_, o);
	}
	std::uintptr_t surfacePositionsPtr() const { return ptr(display_.surfacePositions()); }
	std::uintptr_t surfaceNormalsPtr() const { return ptr(display_.surfaceNormals()); }
	std::uintptr_t surfaceColorsPtr() const { return ptr(display_.surfaceColors()); }
	std::uintptr_t surfaceIndicesPtr() const { return ptr(display_.surfaceIndices()); }
	int surfaceVertexCount() const { return int(display_.surfacePositions().size() / 3); }
	int surfaceIndexCount() const { return int(display_.surfaceIndices().size()); }
	bool hasSurfaceColors() const { return !display_.surfaceColors().empty(); }
	int surfaceVersion() const { return int(display_.surfaceVersion()); }
	int smoothingLevels() const { return display_.smoothingLevels(); }

	std::uintptr_t particlePositionsPtr() const { return ptr(display_.particlePositions()); }
	std::uintptr_t linePositionsPtr() const { return ptr(display_.linePositions()); }
	std::uintptr_t lineColorsPtr() const { return ptr(display_.lineColors()); }
	int lineVertexCount() const { return int(display_.linePositions().size() / 3); }
	std::uintptr_t pinPositionsPtr() const { return ptr(display_.pinPositions()); }
	int pinCount() const { return int(display_.pinPositions().size() / 3); }

	// ---- Mouse interaction ----
	int pick(double ox, double oy, double oz, double dx, double dy, double dz, double maxAngle) const {
		return sim_.pickParticle(Vec3{ox, oy, oz}, Vec3{dx, dy, dz}, maxAngle);
	}
	val particlePosition(int i) const {
		if (i < 0 || i >= particleCount()) return val::null();
		return vec3(sim_.system().state().x[i]);
	}
	void grab(int particle, double x, double y, double z) { sim_.grab(particle, Vec3{x, y, z}); }
	void moveGrab(double x, double y, double z) { sim_.moveGrab(Vec3{x, y, z}); }
	void release() { sim_.releaseGrab(); }
	int grabbed() const { return sim_.grabbedParticle(); }

	std::string exportObj() const { return toObj(sim_.system(), key_.empty() ? "fabric" : key_); }

private:
	Simulation sim_;
	DisplayMesh display_;
	std::string key_;
	std::string error_;
	int resolution_ = 0;
	double lastAdvanceMs_ = 0;
};

/// [{key, title, description, variants: [...], defaultResolution, minResolution, maxResolution}]
val scenarioList() {
	val list = val::array();
	for (const ScenarioInfo& s : scenarios()) {
		val o = val::object();
		o.set("key", s.key);
		o.set("title", s.title);
		o.set("description", s.description);
		val variants = val::array();
		for (const std::string& v : s.variants) variants.call<void>("push", v);
		o.set("variants", variants);
		o.set("defaultResolution", s.defaultResolution);
		o.set("minResolution", s.minResolution);
		o.set("maxResolution", s.maxResolution);
		list.call<void>("push", o);
	}
	return list;
}

/// [{name, description}]
val integratorList() {
	val list = val::array();
	for (const std::string& name : integratorNames()) {
		auto integrator = makeIntegrator(name);
		val o = val::object();
		o.set("name", name);
		o.set("description", std::string(integrator->description()));
		list.call<void>("push", o);
	}
	return list;
}

EMSCRIPTEN_BINDINGS(fabric) {
	using emscripten::class_;
	using emscripten::function;

	class_<Sim>("Sim")
	    .constructor<>()
	    .function("load", &Sim::load)
	    .function("error", &Sim::error)
	    .function("scenario", &Sim::scenario)
	    .function("resolution", &Sim::resolution)
	    .function("variantName", &Sim::variantName)
	    .function("advance", &Sim::advance)
	    .function("step", &Sim::step)
	    .function("lastAdvanceMs", &Sim::lastAdvanceMs)
	    .function("setIntegrator", &Sim::setIntegrator)
	    .function("integrator", &Sim::integrator)
	    .function("timeStep", &Sim::timeStep)
	    .function("setTimeStep", &Sim::setTimeStep)
	    .function("wind", &Sim::wind)
	    .function("setWind", &Sim::setWind)
	    .function("windStrength", &Sim::windStrength)
	    .function("setWindStrength", &Sim::setWindStrength)
	    .function("stiffnessScale", &Sim::stiffnessScale)
	    .function("setStiffnessScale", &Sim::setStiffnessScale)
	    .function("tearing", &Sim::tearing)
	    .function("setTearing", &Sim::setTearing)
	    .function("tearStrain", &Sim::tearStrain)
	    .function("setTearStrain", &Sim::setTearStrain)
	    .function("selfCollision", &Sim::selfCollision)
	    .function("setSelfCollision", &Sim::setSelfCollision)
	    .function("driver", &Sim::driver)
	    .function("setDriver", &Sim::setDriver)
	    .function("time", &Sim::time)
	    .function("stepCount", &Sim::stepCount)
	    .function("exploded", &Sim::exploded)
	    .function("particleCount", &Sim::particleCount)
	    .function("springCount", &Sim::springCount)
	    .function("triangleCount", &Sim::triangleCount)
	    .function("brokenSprings", &Sim::brokenSprings)
	    .function("maxStrain", &Sim::maxStrain)
	    .function("kineticEnergy", &Sim::kineticEnergy)
	    .function("particleRadius", &Sim::particleRadius)
	    .function("cameraCenter", &Sim::cameraCenter)
	    .function("cameraDistance", &Sim::cameraDistance)
	    .function("colliders", &Sim::colliders)
	    .function("updateDisplay", &Sim::updateDisplay)
	    .function("surfacePositionsPtr", &Sim::surfacePositionsPtr)
	    .function("surfaceNormalsPtr", &Sim::surfaceNormalsPtr)
	    .function("surfaceColorsPtr", &Sim::surfaceColorsPtr)
	    .function("surfaceIndicesPtr", &Sim::surfaceIndicesPtr)
	    .function("surfaceVertexCount", &Sim::surfaceVertexCount)
	    .function("surfaceIndexCount", &Sim::surfaceIndexCount)
	    .function("hasSurfaceColors", &Sim::hasSurfaceColors)
	    .function("surfaceVersion", &Sim::surfaceVersion)
	    .function("smoothingLevels", &Sim::smoothingLevels)
	    .function("particlePositionsPtr", &Sim::particlePositionsPtr)
	    .function("linePositionsPtr", &Sim::linePositionsPtr)
	    .function("lineColorsPtr", &Sim::lineColorsPtr)
	    .function("lineVertexCount", &Sim::lineVertexCount)
	    .function("pinPositionsPtr", &Sim::pinPositionsPtr)
	    .function("pinCount", &Sim::pinCount)
	    .function("pick", &Sim::pick)
	    .function("particlePosition", &Sim::particlePosition)
	    .function("grab", &Sim::grab)
	    .function("moveGrab", &Sim::moveGrab)
	    .function("release", &Sim::release)
	    .function("grabbed", &Sim::grabbed)
	    .function("exportObj", &Sim::exportObj);

	function("scenarios", &scenarioList);
	function("integrators", &integratorList);
}
