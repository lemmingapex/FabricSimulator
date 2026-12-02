#include "Scenarios.h"

#include "Builders.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <random>
#include <stdexcept>

namespace fabric {

namespace {

constexpr Real kPi = Real(3.14159265358979323846);

int pick(const ScenarioOptions& o, int fallback) { return o.resolution > 0 ? o.resolution : fallback; }
int variantOf(const ScenarioOptions& o, int count) { return ((o.variant % count) + count) % count; }

Real seededPhase(std::uint32_t seed) {
	std::mt19937 rng(seed);
	return std::uniform_real_distribution<Real>(0, 2 * kPi)(rng);
}

/**
 * Physically-scaled fabric (SI units, real gravity). Total mass is spread over
 * the particles so the material behaves similarly at any resolution.
 */
struct Fabric {
	Real totalMass = 1.0;
	Real structural = 60;
	Real shear = 20;
	Real bend = 4;
	Real damping = 0.04;
	Real dragRate = 0.4;     ///< Air drag as a rate (1/s): airDrag = dragRate * particleMass.
	Real aerodynamic = 1.0;
};

ClothSpec fabricSpec(const Fabric& f, int rows, int cols, Vec3 origin, Vec3 rowSpan, Vec3 colSpan) {
	ClothSpec spec;
	spec.rows = rows;
	spec.cols = cols;
	spec.origin = origin;
	spec.rowStep = rowSpan / Real(rows - 1);
	spec.colStep = colSpan / Real(cols - 1);
	spec.particleMass = f.totalMass / (Real(rows) * cols);
	spec.structuralStiffness = f.structural;
	spec.shearStiffness = f.shear;
	spec.bendStiffness = f.bend;
	spec.springDamping = f.damping;
	return spec;
}

/**
 * Real-world units plus a default time step. Finer meshes have lighter particles
 * and therefore stiffer dynamics, so the explicit-stable step shrinks with
 * resolution (refScale = reference resolution / actual resolution).
 */
void useRealWorldForces(Simulation& sim, const Fabric& f, Real particleMass, std::uint32_t seed, Real refScale = 1) {
	ForceSettings& forces = sim.system().forces();
	forces.gravity = Vec3{0, -9.81, 0};
	forces.airDrag = f.dragRate * particleMass;
	forces.aerodynamic = f.aerodynamic;
	forces.wind.direction = Vec3{0.2, 0, -1};
	forces.wind.strength = 4;
	forces.wind.phase = seededPhase(seed);
	sim.settings().timeStep = (1.0 / 500) * std::min(Real(1), refScale);
	sim.settings().collision.margin = 0.025;
	sim.settings().collision.friction = 0.4;
	sim.settings().driver.amplitude = 0.4;
	sim.settings().driver.angularSpeed = 3.0;
}

void addFloor(Simulation& sim, Real height = 0) { sim.colliders().push_back(PlaneCollider{Vec3{0, 1, 0}, height}); }

Simulation classic(const ScenarioOptions& o) {
	static const char* styles[] = {"two corners", "all edges", "two edges", "four corners", "one corner"};
	const int n = std::max(2, pick(o, 25));
	const int style = variantOf(o, 5);

	// A 2 m sheet held 2.4 m up by its far edge, falling onto an off-centre ball resting on the floor.
	Fabric fabric;
	Simulation sim;
	ClothSpec spec = fabricSpec(fabric, n, n, Vec3{-1, 2.4, -1}, Vec3{0, 0, 2}, Vec3{2, 0, 0});
	const int last = n - 1;
	spec.pinned = [style, last](int i, int j) {
		switch (style) {
		case 0: return i == 0 && (j == 0 || j == last);
		case 1: return i == 0 || j == 0 || i == last || j == last;
		case 2: return i == last || j == last;
		case 3: return (i == 0 || i == last) && (j == 0 || j == last);
		default: return i == last && j == last;
		}
	};
	buildCloth(sim.system(), spec);
	useRealWorldForces(sim, fabric, spec.particleMass, o.seed, 25.0 / n);

	sim.colliders().push_back(SphereCollider{Vec3{0.45, 0.6, -0.45}, 0.6, {}, {}});
	addFloor(sim);
	sim.hints().cameraCenter = Vec3{0, 1.1, -0.3};
	sim.hints().cameraDistance = 5.2;
	sim.hints().variantName = styles[style];
	return sim;
}

Simulation pendulum(const ScenarioOptions& o) {
	const bool twin = variantOf(o, 2) == 1;
	Simulation sim;
	ParticleSystem& sys = sim.system();
	// 1 kg bobs on 1 m elastic springs, released from horizontal and slightly out of plane so they swing in 3D.
	const Real stiffness = twin ? 150 : 80;
	sys.addParticle(Vec3{0, 2.6, 0}, 1, true);
	sys.addParticle(Vec3{1, 2.6, 0.25}, 1);
	sys.addSpring(0, 1, stiffness, SpringKind::Structural, 0.2, 1);
	if (twin) {
		sys.addParticle(Vec3{2, 2.6, 0.5}, 1);
		sys.addSpring(1, 2, stiffness, SpringKind::Structural, 0.2, 1);
	}
	Fabric material;
	material.dragRate = 0.05;
	material.aerodynamic = 0;
	useRealWorldForces(sim, material, 1.0, o.seed);
	addFloor(sim);
	sim.hints().cameraCenter = Vec3{0.3, 1.6, 0};
	sim.hints().cameraDistance = 5;
	sim.hints().variantName = twin ? "double" : "single";
	return sim;
}

Simulation chain(const ScenarioOptions& o) {
	Simulation sim;
	ParticleSystem& sys = sim.system();
	// Links scattered at random above the floor (seeded), joined by springs that snap them into a chain.
	std::mt19937 rng(o.seed);
	std::uniform_real_distribution<Real> across(-1.5, 1.5), height(0.6, 3.0), unit(0, 1);
	const Real linkMass = 0.1;
	sys.addParticle(Vec3{0, 2.8, 0}, linkMass, true);
	const int n = std::max(1, pick(o, 15));
	for (int i = 0; i < n; ++i) {
		const Vec3 p{across(rng), height(rng), across(rng)};
		sys.addParticle(p, linkMass, unit(rng) > 0.7);
		sys.addSpring(i, i + 1, 20, SpringKind::Structural, 0.05, 0.25);
	}
	Fabric material;
	material.dragRate = 0.3;
	material.aerodynamic = 0;
	useRealWorldForces(sim, material, linkMass, o.seed);
	addFloor(sim);
	sim.hints().cameraCenter = Vec3{0, 1.5, 0};
	sim.hints().cameraDistance = 6;
	sim.hints().variantName = "random";
	return sim;
}

Simulation curtain(const ScenarioOptions& o) {
	const int n = std::max(4, pick(o, 25));
	const bool rings = variantOf(o, 2) == 1;
	Fabric fabric;
	Simulation sim;
	ClothSpec spec = fabricSpec(fabric, n, n, Vec3{-1.2, 2.3, 0}, Vec3{0, -2.0, 0}, Vec3{2.4, 0, 0});
	spec.pinned = [rings](int i, int j) { return i == 0 && (!rings || j % 4 == 0); };
	if (rings) spec.displacement = [](int i, int j) { return Vec3{0, 0, i == 0 ? 0.0 : 0.02 * std::sin(j * 1.3)}; };
	buildCloth(sim.system(), spec);
	useRealWorldForces(sim, fabric, spec.particleMass, o.seed, 25.0 / n);
	sim.settings().driver.axis = Vec3{1, 0, 0};

	// A wrecking ball on a pendulum swinging through the curtain.
	const Vec3 pivot{0, 2.9, 0};
	auto path = [pivot](double t) {
		const Real theta = 0.8 * std::cos(1.9 * t);
		return pivot + Vec3{0, -std::cos(theta), std::sin(theta)} * 2.3;
	};
	sim.colliders().push_back(SphereCollider{path(0), 0.3, path, {}});
	addFloor(sim);
	sim.hints().cameraCenter = Vec3{0, 1.3, 0};
	sim.hints().cameraDistance = 5.2;
	sim.hints().variantName = rings ? "curtain rings" : "curtain rod";
	return sim;
}

Simulation flag(const ScenarioOptions& o) {
	const int cols = std::max(4, pick(o, 25));
	const int rows = std::max(3, int(std::lround(cols * 0.66)));
	const bool gale = variantOf(o, 2) == 1;
	Fabric fabric;
	fabric.totalMass = 0.6;
	Simulation sim;
	ClothSpec spec = fabricSpec(fabric, rows, cols, Vec3{0, 3.0, 0}, Vec3{0, -1.6, 0}, Vec3{2.4, 0, 0});
	spec.pinned = [](int, int j) { return j == 0; };
	buildCloth(sim.system(), spec);
	useRealWorldForces(sim, fabric, spec.particleMass, o.seed, 25.0 / cols);

	WindSettings& w = sim.system().forces().wind;
	w.enabled = true;
	w.direction = Vec3{1, 0, 0.3};
	w.strength = gale ? 10 : 5;
	w.gustiness = gale ? 0.7 : 0.5;

	sim.colliders().push_back(BoxCollider{Vec3{-0.07, 0, -0.03}, Vec3{-0.01, 3.2, 0.03}}); // flag pole
	addFloor(sim);
	sim.hints().cameraCenter = Vec3{1.2, 2.0, 0};
	sim.hints().cameraDistance = 5.5;
	sim.hints().variantName = gale ? "gale" : "breeze";
	return sim;
}

Simulation tablecloth(const ScenarioOptions& o) {
	const int n = std::max(4, pick(o, 25));
	const bool high = variantOf(o, 2) == 1;
	Fabric fabric;
	Simulation sim;
	const Real y = high ? 2.6 : 1.35;
	ClothSpec spec = fabricSpec(fabric, n, n, Vec3{-1.1, y, -1.1}, Vec3{0, 0, 2.2}, Vec3{2.2, 0, 0});
	buildCloth(sim.system(), spec);
	useRealWorldForces(sim, fabric, spec.particleMass, o.seed, 25.0 / n);
	sim.settings().collision.friction = 0.6;
	sim.colliders().push_back(BoxCollider{Vec3{-0.6, 0, -0.6}, Vec3{0.6, 1.2, 0.6}});
	addFloor(sim);
	sim.hints().cameraCenter = Vec3{0, 0.9, 0};
	sim.hints().cameraDistance = 4.6;
	sim.hints().variantName = high ? "dropped from height" : "laid on table";
	return sim;
}

Simulation drape(const ScenarioOptions& o) {
	const int n = std::max(4, pick(o, 25));
	const bool offset = variantOf(o, 2) == 1;
	Fabric fabric;
	Simulation sim;
	ClothSpec spec = fabricSpec(fabric, n, n, Vec3{-1, 2.2, -1}, Vec3{0, 0, 2}, Vec3{2, 0, 0});
	buildCloth(sim.system(), spec);
	useRealWorldForces(sim, fabric, spec.particleMass, o.seed, 25.0 / n);
	sim.settings().selfCollision = true;
	const Vec3 center = offset ? Vec3{0.45, 1.0, 0.3} : Vec3{0, 1.0, 0};
	sim.colliders().push_back(SphereCollider{center, 0.55, {}, {}});
	addFloor(sim);
	sim.hints().cameraCenter = Vec3{0, 1.0, 0};
	sim.hints().cameraDistance = 4.6;
	sim.hints().variantName = offset ? "off-centre sphere" : "sphere";
	return sim;
}

Simulation tear(const ScenarioOptions& o) {
	const int n = std::max(4, pick(o, 30));
	const bool framed = variantOf(o, 2) == 0;
	Fabric fabric;
	fabric.bend = 1;
	Simulation sim;
	ClothSpec spec = fabricSpec(fabric, n, n, Vec3{-1, 2.2, 0}, Vec3{0, -2, 0}, Vec3{2, 0, 0});
	const int last = n - 1;
	spec.pinned = [framed, last](int i, int j) {
		return framed ? (i == 0 || j == 0 || i == last || j == last) : i == 0;
	};
	buildCloth(sim.system(), spec);
	useRealWorldForces(sim, fabric, spec.particleMass, o.seed, 30.0 / n);
	sim.settings().tearing = true;
	sim.settings().tearStrain = 0.4;
	if (framed) {
		// A ball slowly pushed through the stretched sheet.
		auto path = [](double t) { return Vec3{0.1, 1.15, std::min(-1.2 + 0.35 * t, 2.0)}; };
		sim.colliders().push_back(SphereCollider{path(0), 0.35, path, {}});
	}
	addFloor(sim);
	sim.hints().cameraCenter = Vec3{0, 1.2, 0};
	sim.hints().cameraDistance = 4.6;
	sim.hints().variantName = framed ? "framed sheet + ball" : "curtain (drag to rip)";
	return sim;
}

Simulation trampoline(const ScenarioOptions& o) {
	const int n = std::max(4, pick(o, 25));
	Fabric fabric;
	fabric.structural = 120;
	Simulation sim;
	ClothSpec spec = fabricSpec(fabric, n, n, Vec3{-1.2, 1.0, -1.2}, Vec3{0, 0, 2.4}, Vec3{2.4, 0, 0});
	const int last = n - 1;
	spec.pinned = [last](int i, int j) { return i == 0 || j == 0 || i == last || j == last; };
	buildCloth(sim.system(), spec);
	useRealWorldForces(sim, fabric, spec.particleMass, o.seed, 25.0 / n);
	sim.settings().collision.friction = 0.1;
	auto path = [](double t) { return Vec3{0, 0.8 + 1.2 * std::abs(std::sin(1.7 * t + 0.6)), 0}; };
	sim.colliders().push_back(SphereCollider{path(0), 0.4, path, {}});
	addFloor(sim);
	sim.hints().cameraCenter = Vec3{0, 0.9, 0};
	sim.hints().cameraDistance = 4.6;
	sim.hints().variantName = "bouncing ball";
	return sim;
}

Simulation jelly(const ScenarioOptions& o) {
	const int n = std::clamp(pick(o, 6), 2, 16);
	const bool onSphere = variantOf(o, 2) == 1;
	Simulation sim;
	LatticeSpec spec;
	spec.n = n;
	spec.origin = Vec3{0, 1.25, 0};
	spec.spacing = 1.0 / (n - 1);
	spec.particleMass = 1.0 / (n * n * n);
	// Scale stiffness with resolution so the cube keeps its overall (wobbly) firmness.
	spec.stiffness = 6.0 * (n - 1);
	// Internal damping makes it wobble and settle rather than bounce away.
	spec.springDamping = 0.012 * (n - 1);
	spec.rotation = Vec3{0.3, 0.2, 0.15};
	buildLattice(sim.system(), spec);
	Fabric material;
	material.dragRate = 0.2;
	material.aerodynamic = 0;
	useRealWorldForces(sim, material, spec.particleMass, o.seed, 6.0 / n);
	sim.settings().collision.friction = 0.7;
	sim.settings().collision.margin = 0.01;
	if (onSphere) sim.colliders().push_back(SphereCollider{Vec3{0.35, 0.4, 0.1}, 0.4, {}, {}});
	addFloor(sim);
	sim.hints().cameraCenter = Vec3{0, 0.6, -0.6};
	sim.hints().cameraDistance = 4.2;
	sim.hints().variantName = onSphere ? "onto a sphere" : "drop";
	return sim;
}

Simulation rope(const ScenarioOptions& o) {
	const int count = std::max(3, pick(o, 40));
	const bool bridge = variantOf(o, 2) == 1;
	Simulation sim;
	RopeSpec spec;
	spec.count = count;
	spec.start = Vec3{-1.2, 2.2, 0};
	spec.end = bridge ? Vec3{0.8, 2.2, 0} : Vec3{1.2, 2.2, 0};
	spec.particleMass = 0.3 / count;
	spec.stiffness = 4.0 * count;
	spec.bendStiffness = 0.02 * count;
	spec.springDamping = 0.002 * count;
	spec.pinEnd = bridge;
	buildRope(sim.system(), spec);
	if (bridge) {
		// Give the bridge 20% slack so it sags.
		for (Spring& s : sim.system().springs()) s.restLength *= 1.2;
	}
	Fabric material;
	material.aerodynamic = 0;
	useRealWorldForces(sim, material, spec.particleMass, o.seed, 40.0 / count);
	if (!bridge) sim.colliders().push_back(SphereCollider{Vec3{0.1, 1.2, 0.05}, 0.3, {}, {}});
	addFloor(sim);
	sim.hints().cameraCenter = Vec3{0, 1.2, 0};
	sim.hints().cameraDistance = 4.6;
	sim.hints().variantName = bridge ? "rope bridge" : "swinging rope";
	return sim;
}

std::string lower(std::string_view s) {
	std::string out;
	for (char c : s) out += char(std::tolower(static_cast<unsigned char>(c)));
	return out;
}

} // namespace

const std::vector<ScenarioInfo>& scenarios() {
	static const std::vector<ScenarioInfo> list = {
		{"classic", "Classic cloth", "Cloth falling onto a ball, with five pin styles.",
		 {"two corners", "all edges", "two edges", "four corners", "one corner"}, 25, classic, 2},
		{"curtain", "Curtain & wrecking ball", "A curtain hanging from a rod with a wrecking ball swinging through it.",
		 {"curtain rod", "curtain rings"}, 25, curtain},
		{"flag", "Flag in the wind", "A flag on a pole in gusty wind with aerodynamic forces.", {"breeze", "gale"}, 25, flag},
		{"tablecloth", "Tablecloth", "A tablecloth settling over a table with friction.",
		 {"laid on table", "dropped from height"}, 25, tablecloth},
		{"drape", "Drape over sphere", "Cloth draping over a sphere onto the floor, with self-collision.",
		 {"sphere", "off-centre sphere"}, 25, drape},
		{"tear", "Tearing", "Over-stretched springs break; push a ball through a sheet or rip it with the mouse.",
		 {"framed sheet + ball", "curtain (drag to rip)"}, 30, tear},
		{"trampoline", "Trampoline", "A sheet pinned at every edge with a ball bouncing on it.", {"bouncing ball"}, 25, trampoline},
		{"jelly", "Jelly cube", "A 3D lattice of springs: wobbly gelatin dropped on the floor.", {"drop", "onto a sphere"}, 6, jelly, 2, 16},
		{"rope", "Rope", "A rope with bending stiffness swinging over an obstacle, or a sagging rope bridge.",
		 {"swinging rope", "rope bridge"}, 40, rope, 3},
		{"pendulum", "Pendulum", "A two-particle spring pendulum, or a double pendulum.", {"single", "double"}, 1,
		 pendulum, 1, 1},
		{"chain", "Random chain", "A seeded, reproducible chain of randomly placed particles.", {"random"}, 15,
		 chain, 2},
	};
	return list;
}

const ScenarioInfo* findScenario(std::string_view keyOrNumber) {
	const auto& list = scenarios();
	const std::string key = lower(keyOrNumber);
	if (key == "fabric" || key == "cloth") return &list[0];
	if (!key.empty() && std::all_of(key.begin(), key.end(), [](char c) { return std::isdigit(static_cast<unsigned char>(c)); })) {
		if (key.size() > 3) return nullptr; // also keeps std::stoi in range
		const int index = std::stoi(key);
		if (index >= 1 && index <= int(list.size())) return &list[index - 1];
		return nullptr;
	}
	for (const ScenarioInfo& s : list)
		if (s.key == key) return &s;
	return nullptr;
}

Simulation buildScenario(std::string_view key, const ScenarioOptions& options) {
	const ScenarioInfo* info = findScenario(key);
	if (!info) throw std::invalid_argument("unknown scenario: " + std::string(key));
	ScenarioOptions clamped = options;
	clamped.resolution = info->resolutionFor(options.resolution);
	return info->build(clamped);
}

} // namespace fabric
