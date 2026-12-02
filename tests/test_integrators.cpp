// Accuracy, convergence order, energy behaviour and stability of every integrator.
#include "TestFramework.h"

#include "core/Builders.h"
#include "core/Integrators.h"

#include <cmath>
#include <memory>

using namespace fabric;

namespace {

constexpr Real kOmega = 2;   // sqrt(k/m) of the test oscillator
constexpr Real kAmp = 0.1;   // initial displacement

/// One free particle on a spring attached to a pinned anchor, no gravity or drag.
ParticleSystem oscillator() {
	ParticleSystem sys;
	sys.forces().gravity = Vec3{};
	sys.forces().airDrag = 0;
	sys.addParticle(Vec3{0, 0, 0}, 1, true);
	sys.addParticle(Vec3{1 + kAmp, 0, 0}, 1);
	sys.addSpring(0, 1, kOmega * kOmega, SpringKind::Structural, 0, 1);
	return sys;
}

/// |x(T) - exact| for the oscillator integrated with step h.
Real oscillatorError(const std::string& name, Real h, Real T = 2) {
	ParticleSystem sys = oscillator();
	auto integrator = makeIntegrator(name);
	const int steps = int(std::lround(T / h));
	for (int i = 0; i < steps; ++i) integrator->step(sys, i * h, h);
	const Real exact = 1 + kAmp * std::cos(kOmega * T);
	return std::abs(sys.state().x[1].x - exact);
}

Real observedOrder(const std::string& name, Real h) {
	return std::log2(oscillatorError(name, h) / oscillatorError(name, h / 2));
}

Real energyRatioAfter(const std::string& name, int steps, Real h) {
	ParticleSystem sys = oscillator();
	auto integrator = makeIntegrator(name);
	const Real e0 = sys.totalEnergy();
	for (int i = 0; i < steps; ++i) integrator->step(sys, i * h, h);
	return sys.totalEnergy() / e0;
}

} // namespace

TEST(Integrators, ConvergenceOrders) {
	CHECK_NEAR(observedOrder("ForwardEuler", 0.004), 1, 0.25);
	CHECK_NEAR(observedOrder("SymplecticEuler", 0.004), 1, 0.25);
	CHECK_NEAR(observedOrder("Implicit", 0.004), 1, 0.25);
	CHECK_NEAR(observedOrder("Trapezoidal", 0.01), 2, 0.25);
	CHECK_NEAR(observedOrder("Verlet", 0.01), 2, 0.25);
	CHECK_NEAR(observedOrder("RungeKutta4", 0.04), 4, 0.3);
}

TEST(Integrators, RK45TableauIsFifthOrder) {
	// With a huge tolerance every outer step is a single Dormand-Prince step, so the
	// observed order exposes any mistake in the tableau (adaptivity would hide it).
	auto error = [](Real h) {
		ParticleSystem sys = oscillator();
		AdaptiveRK45 rk;
		rk.absoluteTolerance = rk.relativeTolerance = 1e10;
		const int steps = int(std::lround(2 / h));
		for (int i = 0; i < steps; ++i) {
			rk.step(sys, i * h, h);
			CHECK_EQ(rk.lastIterations(), 1);
		}
		return std::abs(sys.state().x[1].x - (1 + kAmp * std::cos(kOmega * 2)));
	};
	CHECK_NEAR(std::log2(error(0.1) / error(0.05)), 5, 0.4);
}

TEST(Integrators, RK45AlwaysCoversTheWholeStep) {
	// Regression (review): running out of substep budget used to leave part of the step unintegrated.
	ParticleSystem sys;
	sys.forces().airDrag = 0;
	sys.addParticle(Vec3{0, 0, 0});
	AdaptiveRK45 rk;
	rk.absoluteTolerance = rk.relativeTolerance = 1e-14;
	rk.maxSubsteps = 2;
	rk.step(sys, 0, 1.0);
	// Free fall is quadratic, so even the forced final step is exact.
	CHECK_VEC_NEAR(sys.state().x[0], sys.forces().gravity * 0.5, 1e-12);
}

TEST(Integrators, AdaptiveRK45MeetsTolerance) {
	// Large outer steps: RK45 subdivides internally to stay accurate.
	CHECK(oscillatorError("RK45", 0.25) < 1e-3);
	ParticleSystem sys = oscillator();
	AdaptiveRK45 rk;
	rk.step(sys, 0, 0.5);
	CHECK(rk.lastIterations() > 1);
	CHECK(rk.lastEvaluations() >= 7);
}

TEST(Integrators, FreeFallIsExactForSecondOrderMethods) {
	for (const char* name : {"RungeKutta4", "Trapezoidal", "Verlet", "RK45"}) {
		ParticleSystem sys;
		sys.forces().airDrag = 0;
		sys.addParticle(Vec3{0, 10, 0});
		sys.state().v[0] = Vec3{1, 2, 0};
		auto integrator = makeIntegrator(name);
		const Real h = 0.1;
		for (int i = 0; i < 20; ++i) integrator->step(sys, i * h, h);
		const Real t = 2;
		const Vec3 exact = Vec3{0, 10, 0} + Vec3{1, 2, 0} * t + sys.forces().gravity * (0.5 * t * t);
		CHECK_VEC_NEAR(sys.state().x[0], exact, 1e-9);
	}
}

TEST(Integrators, EnergyBehaviour) {
	// 2000 steps with omega*h = 0.1 (about 32 periods).
	CHECK(energyRatioAfter("ForwardEuler", 2000, 0.05) > 2);         // explicit Euler gains energy
	CHECK_NEAR(energyRatioAfter("SymplecticEuler", 2000, 0.05), 1, 0.1); // bounded oscillation
	CHECK_NEAR(energyRatioAfter("Verlet", 2000, 0.05), 1, 0.01);
	CHECK_NEAR(energyRatioAfter("RungeKutta4", 2000, 0.05), 1, 0.01);
	CHECK(energyRatioAfter("Implicit", 2000, 0.05) < 0.5);             // implicit Euler damps
}

TEST(Integrators, ImplicitIsStableWhereExplicitExplodes) {
	auto stiffCloth = [] {
		ParticleSystem sys;
		ClothSpec spec;
		spec.rows = spec.cols = 12;
		spec.structuralStiffness = spec.shearStiffness = spec.bendStiffness = 2000;
		spec.particleMass = 0.05; // 7.2 kg sheet: light particles + stiff springs = numerically stiff
		spec.pinned = [](int i, int j) { return i == 0 && (j == 0 || j == 11); };
		buildCloth(sys, spec);
		return sys;
	};
	const Real h = 0.1; // ~10x beyond the explicit stability limit for this stiffness

	ParticleSystem explicitSys = stiffCloth();
	RungeKutta4 rk4;
	bool exploded = false;
	for (int i = 0; i < 200 && !exploded; ++i) {
		rk4.step(explicitSys, i * h, h);
		for (const Vec3& x : explicitSys.state().x)
			if (!x.isFinite() || x.length() > 1e6) exploded = true;
	}
	CHECK(exploded);

	ParticleSystem implicitSys = stiffCloth();
	ImplicitEuler implicit;
	for (int i = 0; i < 200; ++i) implicit.step(implicitSys, i * h, h);
	for (const Vec3& x : implicitSys.state().x) CHECK(x.isFinite());
	CHECK(implicitSys.maxStrain() < 0.5);
	CHECK(implicit.lastIterations() > 0);
	CHECK(implicit.lastIterations() < implicit.maxIterations);
}

TEST(Integrators, ImplicitConvergesToReferenceForSmallSteps) {
	auto pendulum = [] {
		ParticleSystem sys;
		sys.addParticle(Vec3{0, 0, 0}, 1, true);
		sys.addParticle(Vec3{1, 0, 0});
		sys.addSpring(0, 1, 50, SpringKind::Structural, 0.2, 1);
		return sys;
	};
	ParticleSystem ref = pendulum(), test = pendulum();
	RungeKutta4 rk4;
	ImplicitEuler implicit;
	implicit.tolerance = 1e-10;
	const Real h = 1e-3;
	for (int i = 0; i < 1000; ++i) {
		rk4.step(ref, i * h, h);
		implicit.step(test, i * h, h);
	}
	CHECK((ref.state().x[1] - test.state().x[1]).length() < 0.02);
}

TEST(Integrators, MovingKinematicParticlesTravelInStraightLines) {
	// Every integrator must move a kinematic particle by exactly v*h (Simulation relies on it).
	for (const std::string& name : integratorNames()) {
		ParticleSystem sys;
		sys.addParticle(Vec3{0, 0, 0}, 1, true);
		sys.addParticle(Vec3{0, -1, 0});
		sys.addSpring(0, 1, 30, SpringKind::Structural, 0.1, 0.8);
		sys.state().v[0] = Vec3{1, 2, 3};
		auto integrator = makeIntegrator(name);
		integrator->step(sys, 0, 0.1);
		CHECK_VEC_NEAR(sys.state().x[0], (Vec3{0.1, 0.2, 0.3}), 1e-12);
		CHECK_VEC_NEAR(sys.state().v[0], (Vec3{1, 2, 3}), 1e-12);
	}
}

TEST(Integrators, KinematicParticlesStayPut) {
	for (const std::string& name : integratorNames()) {
		ParticleSystem sys;
		sys.addParticle(Vec3{0, 0, 0}, 1, true);
		sys.addParticle(Vec3{0, -2, 0});
		sys.addSpring(0, 1, 30, SpringKind::Structural, 0, 1);
		auto integrator = makeIntegrator(name);
		for (int i = 0; i < 10; ++i) integrator->step(sys, i * 0.01, 0.01);
		CHECK_EQ(sys.state().x[0], Vec3{});
		CHECK_EQ(sys.state().v[0], Vec3{});
	}
}

TEST(Integrators, FactoryNamesAndAliases) {
	for (const std::string& name : integratorNames()) {
		auto integrator = makeIntegrator(name);
		REQUIRE(integrator != nullptr);
		CHECK_EQ(std::string(integrator->name()), name);
		CHECK(std::string(integrator->description()).size() > 0);
	}
	// Single-letter prefixes.
	CHECK_EQ(std::string(makeIntegrator("F")->name()), std::string("ForwardEuler"));
	CHECK_EQ(std::string(makeIntegrator("T")->name()), std::string("Trapezoidal"));
	CHECK_EQ(std::string(makeIntegrator("R")->name()), std::string("RungeKutta4"));
	CHECK_EQ(std::string(makeIntegrator("rungekutta4")->name()), std::string("RungeKutta4"));
	CHECK_EQ(std::string(makeIntegrator("rk4")->name()), std::string("RungeKutta4"));
	CHECK_EQ(std::string(makeIntegrator("RK45")->name()), std::string("RK45"));
	CHECK_EQ(std::string(makeIntegrator("IMPLICIT")->name()), std::string("Implicit"));
	CHECK_EQ(std::string(makeIntegrator("s")->name()), std::string("SymplecticEuler"));
	CHECK_EQ(std::string(makeIntegrator("velocityverlet")->name()), std::string("Verlet"));
	CHECK(makeIntegrator("bogus") == nullptr);
	CHECK(makeIntegrator("") == nullptr);
}

TEST(Integrators, EvaluationCounts) {
	ParticleSystem sys = oscillator();
	struct Expect { const char* name; int evals; };
	for (Expect e : {Expect{"ForwardEuler", 1}, Expect{"SymplecticEuler", 1}, Expect{"Trapezoidal", 2},
	                 Expect{"Verlet", 2}, Expect{"RungeKutta4", 4}, Expect{"Implicit", 1}}) {
		auto integrator = makeIntegrator(e.name);
		integrator->step(sys, 0, 0.01);
		CHECK_EQ(integrator->lastEvaluations(), e.evals);
	}
}
