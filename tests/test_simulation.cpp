// Simulation loop features: kinematics, grabbing, tearing, self-collision, timing.
#include "TestFramework.h"

#include "core/Builders.h"
#include "core/Scenarios.h"
#include "core/Simulation.h"

#include <algorithm>
#include <cmath>

using namespace fabric;

namespace {

constexpr Real kHalfTurnPerSecond = Real(3.14159265358979323846);

/// A small hanging cloth pinned at its top corners.
Simulation hangingCloth(int n = 8) {
	Simulation sim;
	ClothSpec spec;
	spec.rows = spec.cols = n;
	spec.rowStep = Vec3{0, -0.1, 0};
	spec.pinned = [n](int i, int j) { return i == 0 && (j == 0 || j == n - 1); };
	buildCloth(sim.system(), spec);
	sim.settings().timeStep = 0.02;
	return sim;
}

} // namespace

TEST(Simulation, PinnedParticlesStayAtAnchors) {
	Simulation sim = hangingCloth();
	const Vec3 anchor = sim.system().anchor(0);
	for (int i = 0; i < 100; ++i) sim.step();
	CHECK_EQ(sim.system().state().x[0], anchor);
	CHECK(sim.system().state().x[10].y < -0.1); // the rest of the cloth fell
	CHECK_NEAR(sim.time(), 2.0, 1e-9);
	CHECK_EQ(sim.stepCount(), std::uint64_t(100));
}

TEST(Simulation, DriverMovesPinnedParticlesSinusoidally) {
	Simulation sim = hangingCloth();
	sim.settings().driver.amplitude = 0.5;
	sim.settings().driver.angularSpeed = 2;
	sim.toggleDriver();
	CHECK(sim.settings().driver.enabled);
	for (int i = 0; i < 30; ++i) sim.step();
	const Real expected = 0.5 * std::sin(2 * sim.time());
	CHECK_NEAR(sim.system().state().x[0].z - sim.system().anchor(0).z, expected, 1e-9);

	// Turning the driver off freezes the pins where they are.
	sim.toggleDriver();
	const Vec3 frozen = sim.system().state().x[0];
	for (int i = 0; i < 10; ++i) sim.step();
	CHECK_VEC_NEAR(sim.system().state().x[0], frozen, 1e-9);
}

TEST(Simulation, DriverStaysCentredWhenToggledRepeatedly) {
	// Regression (review): re-enabling used to oscillate around the frozen offset, so
	// switching off at a peak walked the pins away by one amplitude per cycle.
	Simulation sim = hangingCloth();
	sim.settings().driver.amplitude = 1;
	sim.settings().driver.angularSpeed = kHalfTurnPerSecond;
	Real worst = 0;
	for (int cycle = 0; cycle < 6; ++cycle) {
		sim.toggleDriver();                      // on
		for (int i = 0; i < 25; ++i) sim.step(); // 0.5 s: from 0 to the peak
		sim.toggleDriver();                      // off at the peak
		for (int i = 0; i < 5; ++i) sim.step();
		worst = std::max(worst, std::abs(sim.system().state().x[0].z - sim.system().anchor(0).z));
	}
	CHECK(worst <= 1 + 1e-9);
}

TEST(Simulation, DriverSpeedDoesNotDependOnIntegrator) {
	// The driver is a function of simulated time, so it must not depend on how many
	// force evaluations an integrator makes per step.
	Real positions[2];
	const char* names[2] = {"SymplecticEuler", "RungeKutta4"};
	for (int k = 0; k < 2; ++k) {
		Simulation sim = hangingCloth();
		sim.setIntegrator(makeIntegrator(names[k]));
		sim.toggleDriver();
		for (int i = 0; i < 25; ++i) sim.step();
		positions[k] = sim.system().state().x[0].z;
	}
	CHECK_NEAR(positions[0], positions[1], 1e-12);
}

TEST(Simulation, GrabMovesParticleToTarget) {
	Simulation sim = hangingCloth();
	const int p = 30;
	const Vec3 target = sim.system().state().x[p] + Vec3{0, 0, 0.5};
	sim.grab(p, target);
	CHECK_EQ(sim.grabbedParticle(), p);
	CHECK(sim.system().isKinematic(p));
	for (int i = 0; i < 5; ++i) sim.step();
	CHECK_VEC_NEAR(sim.system().state().x[p], target, 1e-12);
	sim.releaseGrab();
	CHECK_EQ(sim.grabbedParticle(), -1);
	CHECK(!sim.system().isKinematic(p));
	sim.step();
	CHECK(sim.system().state().x[p] != target); // dynamic again
}

TEST(Simulation, PickParticleAlongRay) {
	Simulation sim = hangingCloth();
	const Vec3 p = sim.system().state().x[27];
	const int picked = sim.pickParticle(p + Vec3{0, 0, 5}, Vec3{0, 0, -1});
	CHECK_EQ(picked, 27);
	CHECK_EQ(sim.pickParticle(Vec3{50, 50, 50}, Vec3{0, 1, 0}), -1); // pointing away
}

TEST(Simulation, TearingBreaksOverstretchedSprings) {
	Simulation sim = hangingCloth(10);
	sim.settings().tearing = true;
	sim.settings().tearStrain = 0.3;
	// Yank a bottom corner far away.
	const int corner = 99;
	sim.grab(corner, sim.system().state().x[corner] + Vec3{0, -3, 2});
	const std::uint64_t version = sim.system().topologyVersion();
	for (int i = 0; i < 20; ++i) sim.step();
	CHECK(sim.system().brokenSpringCount() > 0);
	CHECK(sim.system().topologyVersion() > version);
	int torn = 0;
	for (const Triangle& t : sim.system().triangles()) torn += t.torn;
	CHECK(torn > 0);
}

TEST(Simulation, BrokenSpringsExertNoForce) {
	ParticleSystem sys;
	sys.forces().gravity = Vec3{};
	sys.addParticle(Vec3{0, 0, 0});
	sys.addParticle(Vec3{5, 0, 0});
	sys.addSpring(0, 1, 100, SpringKind::Structural, 0, 1);
	sys.breakSpring(0);
	CHECK_EQ(sys.breakSpring(0), 0); // idempotent
	CHECK_EQ(sys.brokenSpringCount(), 1);
	std::vector<Vec3> a;
	sys.computeAccelerations(sys.state(), 0, a);
	CHECK_EQ(a[0], Vec3{});
}

TEST(Simulation, SelfCollisionSeparatesParticles) {
	Simulation sim;
	ParticleSystem& sys = sim.system();
	sys.forces().gravity = Vec3{};
	sys.addParticle(Vec3{0, 0, 0});
	sys.addParticle(Vec3{0.01, 0, 0});
	sys.state().v[0] = Vec3{1, 0, 0}; // moving towards each other
	sys.state().v[1] = Vec3{-1, 0, 0};
	sim.settings().selfCollision = true;
	sim.settings().selfCollisionRadius = 0.1;
	sim.settings().timeStep = 1e-4;
	sim.step();
	CHECK(sim.lastStepStats().selfContacts > 0);
	CHECK(distance(sys.state().x[0], sys.state().x[1]) >= 0.1 - 1e-9);
	CHECK(dot(sys.state().v[1] - sys.state().v[0], Vec3{1, 0, 0}) >= -1e-9); // no longer approaching
}

TEST(Simulation, AdvanceUsesFixedStepsWithCarryOver) {
	Simulation sim = hangingCloth(3);
	sim.settings().timeStep = 0.04;
	CHECK_EQ(sim.advance(0.1), 2);   // 0.08 used, 0.02 carried over
	CHECK_EQ(sim.advance(0.02), 1);  // carry-over completes a step
	CHECK_EQ(sim.advance(10.0, 5), 5); // capped; backlog is dropped
	CHECK_EQ(sim.advance(0.0), 1);   // at most one step of backlog remains
	CHECK_EQ(sim.advance(0.0), 0);
}

TEST(Simulation, DetectsExplosion) {
	Simulation sim = buildScenario("classic");
	sim.setIntegrator(makeIntegrator("ForwardEuler"));
	for (int i = 0; i < 400 && !sim.exploded(); ++i) sim.step();
	CHECK(sim.exploded());

	Simulation stable = buildScenario("classic");
	for (int i = 0; i < 400; ++i) stable.step();
	CHECK(!stable.exploded());
}

TEST(Simulation, ExplosionWithSelfCollisionIsHandled) {
	// Regression (review): self-collision hashed non-finite positions into integers (UB)
	// on the step the simulation blew up. Run with the `sanitize` preset to check.
	Simulation sim;
	ParticleSystem& sys = sim.system();
	sys.addParticle(Vec3{0, 0, 0});
	sys.addParticle(Vec3{0.5, 0, 0});
	sys.addSpring(0, 1, 1e6, SpringKind::Structural, 0, 0.1);
	sim.setIntegrator(makeIntegrator("ForwardEuler"));
	sim.settings().selfCollision = true;
	sim.settings().tearing = true;
	sim.settings().tearStrain = 1e9; // keep the tearing pass running without snapping the spring
	sim.settings().timeStep = 0.1;
	for (int i = 0; i < 200 && !sim.exploded(); ++i) sim.step();
	CHECK(sim.exploded());
	sim.step(); // stepping an exploded simulation must stay well-defined
}

TEST(Simulation, AnimatedColliderFollowsPath) {
	Simulation sim = hangingCloth(3);
	auto path = [](double t) { return Vec3{Real(t), 5, 0}; };
	sim.colliders().push_back(SphereCollider{path(0), 0.1, path, {}});
	for (int i = 0; i < 10; ++i) sim.step();
	const auto& ball = std::get<SphereCollider>(sim.colliders().back());
	CHECK_NEAR(ball.center.x, 0.2, 1e-9);
	CHECK_NEAR(ball.velocity.x, 1, 1e-9);
}

TEST(Simulation, IsDeterministic) {
	auto run = [](std::uint32_t seed) {
		ScenarioOptions o;
		o.seed = seed;
		Simulation sim = buildScenario("flag", o);
		for (int i = 0; i < 200; ++i) sim.step();
		return sim.system().state().x;
	};
	CHECK(run(7) == run(7));
	CHECK(run(7) != run(8)); // the seed changes the gusts
}

TEST(Simulation, MoveKeepsEverything) {
	// Two identical runs; one is moved half-way. They must stay bit-identical, which
	// covers particles, springs, colliders (incl. animated paths), driver, grab and time.
	auto make = [] {
		ScenarioOptions o;
		o.resolution = 10;
		Simulation sim = buildScenario("curtain", o);
		sim.setIntegrator(makeIntegrator("Verlet"));
		sim.toggleDriver();
		sim.grab(55, sim.system().state().x[55] + Vec3{0, 0, 0.3});
		return sim;
	};
	Simulation reference = make();
	Simulation a = make();
	for (int i = 0; i < 50; ++i) {
		reference.step();
		a.step();
	}
	Simulation moved = std::move(a);
	CHECK_EQ(std::string(moved.integrator().name()), std::string("Verlet"));
	CHECK_EQ(moved.grabbedParticle(), 55);
	CHECK(moved.settings().driver.enabled);
	for (int i = 0; i < 50; ++i) {
		reference.step();
		moved.step();
	}
	CHECK_EQ(moved.stepCount(), reference.stepCount());
	CHECK_NEAR(moved.time(), reference.time(), 0);
	CHECK(moved.system().state().x == reference.system().state().x);
	CHECK(moved.system().state().v == reference.system().state().v);
	CHECK_EQ(std::get<SphereCollider>(moved.colliders().front()).center,
	         std::get<SphereCollider>(reference.colliders().front()).center);
}

TEST(Simulation, StiffnessScaleIsRelativeToTheBuiltSprings) {
	Simulation sim = hangingCloth();
	const Real k0 = sim.system().springs().front().stiffness;
	const Real dt0 = sim.settings().timeStep;

	sim.setStiffnessScale(4);
	CHECK_NEAR(sim.system().springs().front().stiffness, 4 * k0, 1e-12);
	CHECK_NEAR(sim.settings().timeStep, dt0 / 2, 1e-12); // stiffer: smaller step

	sim.setStiffnessScale(0.25);
	CHECK_NEAR(sim.system().springs().front().stiffness, 0.25 * k0, 1e-12);
	CHECK_NEAR(sim.settings().timeStep, dt0, 1e-12); // softer: never larger than as built

	sim.setStiffnessScale(1);
	CHECK_NEAR(sim.system().springs().front().stiffness, k0, 1e-12);
	CHECK_NEAR(sim.settings().timeStep, dt0, 1e-12);

	sim.setStiffnessScale(0);
	sim.setStiffnessScale(std::nan(""));
	CHECK_NEAR(sim.stiffnessScale(), 1, 0);
}

TEST(Simulation, StifferClothStretchesLessAndStaysStable) {
	Real strain[2] = {0, 0};
	const Real scales[2] = {0.25, 4};
	for (int i = 0; i < 2; ++i) {
		Simulation sim = buildScenario("classic");
		sim.setStiffnessScale(scales[i]);
		sim.advance(1.5, 100000);
		CHECK(!sim.exploded());
		strain[i] = sim.system().maxStrain();
	}
	CHECK(strain[1] < strain[0]);
}
