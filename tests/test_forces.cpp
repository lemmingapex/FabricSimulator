// Vector math and the force model of ParticleSystem.
#include "TestFramework.h"

#include "core/ParticleSystem.h"

using namespace fabric;

namespace {

/// A system with no gravity or drag so only the force under test acts.
ParticleSystem quietSystem() {
	ParticleSystem sys;
	sys.forces().gravity = Vec3{};
	sys.forces().airDrag = 0;
	return sys;
}

} // namespace

TEST(Vec3, ArithmeticDotCross) {
	const Vec3 a{1, 2, 3}, b{4, -5, 6};
	CHECK_EQ(a + b, (Vec3{5, -3, 9}));
	CHECK_EQ(a - b, (Vec3{-3, 7, -3}));
	CHECK_EQ(a * 2, (Vec3{2, 4, 6}));
	CHECK_EQ(2 * a, (Vec3{2, 4, 6}));
	CHECK_NEAR(dot(a, b), 12, 1e-12);
	CHECK_EQ(cross(Vec3{1, 0, 0}, Vec3{0, 1, 0}), (Vec3{0, 0, 1}));
	CHECK_NEAR(dot(cross(a, b), a), 0, 1e-12); // cross product is orthogonal to its inputs
	CHECK_NEAR((Vec3{3, 4, 0}).length(), 5, 1e-12);
}

TEST(Vec3, NormalizedHandlesZero) {
	CHECK_NEAR((Vec3{0, 0, 7}).normalized().z, 1, 1e-12);
	CHECK_EQ(Vec3{}.normalized(), Vec3{}); // no NaN for the zero vector
	CHECK(!(Vec3{0, std::nan(""), 0}).isFinite());
}

TEST(Vec3, SymMat3Products) {
	const Vec3 n{0, 0, 1};
	const SymMat3 outer = SymMat3::outer(n, 2);
	CHECK_EQ(outer * Vec3(1, 1, 1), (Vec3{0, 0, 2}));
	const SymMat3 m = SymMat3::identity(3) + outer;
	CHECK_EQ(m * Vec3(1, 1, 1), (Vec3{3, 3, 5}));
}

TEST(Forces, DerivativeHasOneEntryPerParticle) {
	// The derivative must have exactly one position and one velocity entry per particle.
	ParticleSystem sys;
	for (int i = 0; i < 7; ++i) sys.addParticle(Vec3{Real(i), 0, 0});
	State out;
	sys.evalDerivative(sys.state(), 0, out);
	CHECK_EQ(out.x.size(), std::size_t(7));
	CHECK_EQ(out.v.size(), std::size_t(7));
}

TEST(Forces, GravityIsMassIndependent) {
	ParticleSystem sys;
	sys.forces().airDrag = 0;
	sys.addParticle(Vec3{}, 1);
	sys.addParticle(Vec3{1, 0, 0}, 5);
	std::vector<Vec3> a;
	sys.computeAccelerations(sys.state(), 0, a);
	CHECK_VEC_NEAR(a[0], sys.forces().gravity, 1e-12);
	CHECK_VEC_NEAR(a[1], sys.forces().gravity, 1e-12);
}

TEST(Forces, LinearDragOpposesVelocity) {
	ParticleSystem sys = quietSystem();
	sys.forces().airDrag = 0.5;
	sys.addParticle(Vec3{}, 2);
	sys.state().v[0] = Vec3{4, 0, 0};
	std::vector<Vec3> a;
	sys.computeAccelerations(sys.state(), 0, a);
	CHECK_VEC_NEAR(a[0], (Vec3{-1, 0, 0}), 1e-12); // F = -0.5 * 4 = -2, a = F / m = -1
}

TEST(Forces, HookeSpringIsEqualAndOpposite) {
	ParticleSystem sys = quietSystem();
	sys.addParticle(Vec3{0, 0, 0});
	sys.addParticle(Vec3{3, 0, 0});
	sys.addSpring(0, 1, 10, SpringKind::Structural, 0, 1); // stretched by 2
	std::vector<Vec3> a;
	sys.computeAccelerations(sys.state(), 0, a);
	CHECK_VEC_NEAR(a[0], (Vec3{20, 0, 0}), 1e-12);  // pulled towards particle 1
	CHECK_VEC_NEAR(a[1], (Vec3{-20, 0, 0}), 1e-12);
	CHECK_VEC_NEAR(a[0] + a[1], Vec3{}, 1e-12);     // momentum conserving
}

TEST(Forces, CompressedSpringPushesApart) {
	ParticleSystem sys = quietSystem();
	sys.addParticle(Vec3{0, 0, 0});
	sys.addParticle(Vec3{0, 0.5, 0});
	sys.addSpring(0, 1, 4, SpringKind::Structural, 0, 1);
	std::vector<Vec3> a;
	sys.computeAccelerations(sys.state(), 0, a);
	CHECK(a[0].y < 0);
	CHECK(a[1].y > 0);
}

TEST(Forces, SpringDampingActsAlongAxisOnly) {
	ParticleSystem sys = quietSystem();
	sys.addParticle(Vec3{0, 0, 0});
	sys.addParticle(Vec3{1, 0, 0});
	sys.addSpring(0, 1, 0, SpringKind::Structural, 2, 1);
	sys.state().v[1] = Vec3{1, 5, 0}; // separating along x, sliding along y
	std::vector<Vec3> a;
	sys.computeAccelerations(sys.state(), 0, a);
	CHECK_VEC_NEAR(a[1], (Vec3{-2, 0, 0}), 1e-12);
	CHECK_VEC_NEAR(a[0], (Vec3{2, 0, 0}), 1e-12);
}

TEST(Forces, CoincidentParticlesDoNotProduceNaN) {
	ParticleSystem sys = quietSystem();
	sys.addParticle(Vec3{1, 1, 1});
	sys.addParticle(Vec3{1, 1, 1});
	sys.addSpring(0, 1, 100, SpringKind::Structural, 1, 0.5);
	std::vector<Vec3> a;
	sys.computeAccelerations(sys.state(), 0, a);
	CHECK(a[0].isFinite());
	CHECK(a[1].isFinite());
}

TEST(Forces, PinnedParticlesHaveZeroAcceleration) {
	ParticleSystem sys;
	sys.addParticle(Vec3{0, 0, 0}, 1, true);
	sys.addParticle(Vec3{2, 0, 0});
	sys.addSpring(0, 1, 50, SpringKind::Structural, 0, 1);
	std::vector<Vec3> a;
	sys.computeAccelerations(sys.state(), 0, a);
	CHECK_EQ(a[0], Vec3{});
	CHECK(a[1].x < 0);
	CHECK(sys.isKinematic(0));
	sys.setPinned(0, false);
	CHECK(!sys.isKinematic(0));
}

TEST(Forces, GrabMakesParticleKinematic) {
	ParticleSystem sys;
	sys.addParticle(Vec3{}, 2);
	CHECK_NEAR(sys.inverseMass(0), 0.5, 1e-12);
	sys.setGrabbed(0, true);
	CHECK_NEAR(sys.inverseMass(0), 0, 0);
	sys.setGrabbed(0, false);
	CHECK_NEAR(sys.inverseMass(0), 0.5, 1e-12);
}

TEST(Wind, DisabledMeansStillAir) {
	ParticleSystem sys;
	CHECK_EQ(sys.windVelocity(Vec3{1, 2, 3}, 4.5), Vec3{});
}

TEST(Wind, IsSmoothAndBlowsDownwind) {
	ParticleSystem sys;
	WindSettings& w = sys.forces().wind;
	w.enabled = true;
	w.direction = Vec3{1, 0, 0};
	w.strength = 3;
	Vec3 mean;
	const int samples = 2000;
	for (int i = 0; i < samples; ++i) mean += sys.windVelocity(Vec3{0, 1, 0}, i * 0.05);
	mean /= samples;
	CHECK(mean.x > 2.0); // on average it blows along the configured direction
	CHECK(std::abs(mean.y) < 1e-9);
	// Continuity: a tiny change in time gives a tiny change in velocity.
	const Vec3 a = sys.windVelocity(Vec3{0.3, 1, 0.2}, 2.0);
	const Vec3 b = sys.windVelocity(Vec3{0.3, 1, 0.2}, 2.0 + 1e-6);
	CHECK((a - b).length() < 1e-4);
}

TEST(Wind, PushesParticlesThroughDrag) {
	ParticleSystem sys;
	sys.forces().gravity = Vec3{};
	sys.forces().airDrag = 1;
	sys.forces().wind.enabled = true;
	sys.forces().wind.direction = Vec3{0, 0, -1};
	sys.forces().wind.gustiness = 0;
	sys.forces().wind.strength = 2;
	sys.addParticle(Vec3{});
	std::vector<Vec3> a;
	sys.computeAccelerations(sys.state(), 0, a);
	CHECK_VEC_NEAR(a[0], (Vec3{0, 0, -2}), 1e-9); // drag relative to moving air
}

TEST(Aerodynamics, ResistsMotionAlongNormalOnly) {
	ParticleSystem sys = quietSystem();
	sys.forces().aerodynamic = 1;
	sys.addParticle(Vec3{0, 0, 0});
	sys.addParticle(Vec3{1, 0, 0});
	sys.addParticle(Vec3{0, 0, 1});
	sys.addTriangle(0, 2, 1); // normal +y
	for (Vec3& v : sys.state().v) v = Vec3{0, -1, 0}; // falling flat
	std::vector<Vec3> a;
	sys.computeAccelerations(sys.state(), 0, a);
	for (const Vec3& acc : a) CHECK(acc.y > 0); // air resists the fall
	CHECK_NEAR(a[0].y + a[1].y + a[2].y, 0.5, 1e-12); // coefficient * area(0.5) * speed(1)

	for (Vec3& v : sys.state().v) v = Vec3{1, 0, 0}; // sliding edge-on
	sys.computeAccelerations(sys.state(), 0, a);
	for (const Vec3& acc : a) CHECK_VEC_NEAR(acc, Vec3{}, 1e-12);
}

TEST(Energy, SpringPotentialIsHalfKxSquared) {
	ParticleSystem sys = quietSystem();
	sys.addParticle(Vec3{0, 0, 0});
	sys.addParticle(Vec3{1.5, 0, 0});
	sys.addSpring(0, 1, 8, SpringKind::Structural, 0, 1);
	CHECK_NEAR(sys.potentialEnergy(), 0.5 * 8 * 0.25, 1e-12);
	sys.state().v[1] = Vec3{0, 2, 0};
	CHECK_NEAR(sys.kineticEnergy(), 2, 1e-12);
	CHECK_NEAR(sys.strain(sys.springs()[0]), 0.5, 1e-12);
	CHECK_NEAR(sys.maxStrain(), 0.5, 1e-12);
}

TEST(Energy, GravityPotentialRisesWithHeight) {
	ParticleSystem sys;
	sys.addParticle(Vec3{0, 2, 0}, 3);
	CHECK_NEAR(sys.potentialEnergy(), 3 * 9.81 * 2, 1e-12);
}
