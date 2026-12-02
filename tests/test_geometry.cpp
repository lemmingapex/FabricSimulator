// Builders (cloth, lattice, rope) and collision primitives.
#include "TestFramework.h"

#include "core/Builders.h"
#include "core/Colliders.h"

#include <cmath>

using namespace fabric;

TEST(Cloth, TopologyCounts) {
	for (int n : {2, 3, 8, 15}) {
		ParticleSystem sys;
		ClothSpec spec;
		spec.rows = n;
		spec.cols = n + 1;
		const GridHandle g = buildCloth(sys, spec);
		CHECK_EQ(sys.particleCount(), std::size_t(n * (n + 1)));
		CHECK_EQ(int(sys.springs().size()), clothSpringCount(n, n + 1));
		CHECK_EQ(sys.triangles().size(), std::size_t(2 * (n - 1) * n));
		CHECK_EQ(g.index(n - 1, n), int(sys.particleCount()) - 1);
	}
	CHECK_EQ(clothSpringCount(15, 15), 1202); // the default 15x15 cloth
}

TEST(Cloth, RestLengthsFollowSpringKind) {
	ParticleSystem sys;
	ClothSpec spec;
	spec.rowStep = Vec3{0, 0, 0.2};
	spec.colStep = Vec3{0.1, 0, 0};
	spec.rows = spec.cols = 5;
	spec.displacement = [](int i, int) { return Vec3{0, 0.05 * i, 0}; }; // must not affect rest lengths
	buildCloth(sys, spec);
	int structural = 0, shear = 0, bend = 0;
	for (const Spring& s : sys.springs()) {
		switch (s.kind) {
		case SpringKind::Structural:
			CHECK(std::abs(s.restLength - 0.1) < 1e-12 || std::abs(s.restLength - 0.2) < 1e-12);
			++structural;
			break;
		case SpringKind::Shear:
			CHECK_NEAR(s.restLength, std::sqrt(0.01 + 0.04), 1e-12);
			++shear;
			break;
		case SpringKind::Bend:
			CHECK(std::abs(s.restLength - 0.2) < 1e-12 || std::abs(s.restLength - 0.4) < 1e-12);
			++bend;
			break;
		}
	}
	CHECK_EQ(structural, 40);
	CHECK_EQ(shear, 32);
	CHECK_EQ(bend, 30);
}

TEST(Cloth, TriangleNormalsFollowGridOrientation) {
	ParticleSystem sys;
	ClothSpec spec; // rowStep +z, colStep +x  =>  normals +y
	spec.rows = spec.cols = 6;
	buildCloth(sys, spec);
	std::vector<Vec3> normals;
	sys.computeVertexNormals(normals);
	for (const Vec3& n : normals) CHECK_VEC_NEAR(n, (Vec3{0, 1, 0}), 1e-12);
}

TEST(Cloth, PinPredicate) {
	ParticleSystem sys;
	ClothSpec spec;
	spec.rows = spec.cols = 4;
	spec.pinned = [](int i, int j) { return i == 0 && j == 3; };
	const GridHandle g = buildCloth(sys, spec);
	int pinned = 0;
	for (std::size_t i = 0; i < sys.particleCount(); ++i) pinned += sys.isPinned(int(i));
	CHECK_EQ(pinned, 1);
	CHECK(sys.isPinned(g.index(0, 3)));
}

TEST(Lattice, CountsAndOutwardSurface) {
	ParticleSystem sys;
	LatticeSpec spec;
	spec.n = 4;
	spec.origin = Vec3{1, 2, 3};
	spec.rotation = Vec3{0.3, 0.2, 0.1};
	buildLattice(sys, spec);
	CHECK_EQ(sys.particleCount(), std::size_t(64));
	// 26-neighbourhood pairs + bend springs: structural 144, face diagonals 216, body diagonals 108, bend 96
	CHECK_EQ(sys.springs().size(), std::size_t(144 + 216 + 108 + 96));
	CHECK_EQ(sys.triangles().size(), std::size_t(6 * 9 * 2));
	const State& s = sys.state();
	for (const Triangle& t : sys.triangles()) {
		const Vec3 n = cross(s.x[t.b] - s.x[t.a], s.x[t.c] - s.x[t.a]);
		const Vec3 centroid = (s.x[t.a] + s.x[t.b] + s.x[t.c]) / Real(3);
		CHECK(dot(n, centroid - spec.origin) > 0);
	}
	// Springs start at rest (rest length taken from the initial lattice).
	CHECK_NEAR(sys.maxStrain(), 0, 1e-9);
}

TEST(Rope, CountsAndPins) {
	ParticleSystem sys;
	RopeSpec spec;
	spec.count = 10;
	spec.pinEnd = true;
	buildRope(sys, spec);
	CHECK_EQ(sys.particleCount(), std::size_t(10));
	CHECK_EQ(sys.springs().size(), std::size_t(9 + 8));
	CHECK(sys.isPinned(0));
	CHECK(sys.isPinned(9));
	CHECK(!sys.isPinned(5));
	CHECK(sys.triangles().empty());
}

// ---- Collisions -------------------------------------------------------------------

namespace {

ParticleSystem single(const Vec3& x, const Vec3& v) {
	ParticleSystem sys;
	sys.addParticle(x);
	sys.state().v[0] = v;
	return sys;
}

} // namespace

TEST(Collisions, SphereProjectsToSurfaceAndStopsInwardMotion) {
	ParticleSystem sys = single(Vec3{0, 0.5, 0}, Vec3{1, -2, 0});
	std::vector<Collider> colliders = {SphereCollider{Vec3{}, 1, {}, {}}};
	CollisionSettings settings;
	settings.margin = 0.1;
	settings.friction = 0;
	CHECK_EQ(resolveCollisions(sys, colliders, settings), 1);
	CHECK_VEC_NEAR(sys.state().x[0], (Vec3{0, 1.1, 0}), 1e-12);
	CHECK_VEC_NEAR(sys.state().v[0], (Vec3{1, 0, 0}), 1e-12); // tangential kept, normal removed
	// Already outside: untouched.
	CHECK_EQ(resolveCollisions(sys, colliders, settings), 0);
}

TEST(Collisions, FrictionSlowsSliding) {
	ParticleSystem sys = single(Vec3{0, -0.01, 0}, Vec3{1, -0.5, 0});
	std::vector<Collider> colliders = {PlaneCollider{Vec3{0, 1, 0}, 0}};
	CollisionSettings settings;
	settings.margin = 0;
	settings.friction = 0.5;
	resolveCollisions(sys, colliders, settings);
	CHECK_NEAR(sys.state().x[0].y, 0, 1e-12);
	CHECK_NEAR(sys.state().v[0].x, 0.75, 1e-12); // 1 - mu * |vn| = 1 - 0.25
	CHECK_NEAR(sys.state().v[0].y, 0, 1e-12);

	// Friction never reverses the sliding direction.
	ParticleSystem slow = single(Vec3{0, -0.01, 0}, Vec3{0.1, -5, 0});
	resolveCollisions(slow, colliders, settings);
	CHECK_NEAR(slow.state().v[0].x, 0, 1e-12);
}

TEST(Collisions, SeparatingParticlesKeepTheirVelocity) {
	ParticleSystem sys = single(Vec3{0, -0.01, 0}, Vec3{0, 3, 0});
	std::vector<Collider> colliders = {PlaneCollider{Vec3{0, 1, 0}, 0}};
	resolveCollisions(sys, colliders, CollisionSettings{});
	CHECK_VEC_NEAR(sys.state().v[0], (Vec3{0, 3, 0}), 1e-12);
}

TEST(Collisions, BoxExitsThroughNearestFace) {
	ParticleSystem sys = single(Vec3{0.9, 0.5, 0.0}, Vec3{-1, 0, 0});
	std::vector<Collider> colliders = {BoxCollider{Vec3{-1, -1, -1}, Vec3{1, 1, 1}}};
	CollisionSettings settings;
	settings.margin = 0;
	resolveCollisions(sys, colliders, settings);
	CHECK_VEC_NEAR(sys.state().x[0], (Vec3{1, 0.5, 0}), 1e-12);
	CHECK_NEAR(sys.state().v[0].x, 0, 1e-12);
}

TEST(Collisions, MovingSphereCarriesParticles) {
	ParticleSystem sys = single(Vec3{0, 0.95, 0}, Vec3{});
	SphereCollider ball{Vec3{}, 1, {}, {}};
	ball.velocity = Vec3{0, 2, 0};
	std::vector<Collider> colliders = {ball};
	CollisionSettings settings;
	settings.margin = 0;
	resolveCollisions(sys, colliders, settings);
	CHECK_NEAR(sys.state().v[0].y, 2, 1e-12);
}

TEST(Collisions, KinematicParticlesAreIgnored) {
	ParticleSystem sys;
	sys.addParticle(Vec3{0, 0, 0}, 1, true);
	std::vector<Collider> colliders = {SphereCollider{Vec3{}, 1, {}, {}}};
	CHECK_EQ(resolveCollisions(sys, colliders, CollisionSettings{}), 0);
	CHECK_EQ(sys.state().x[0], Vec3{});
}

TEST(Collisions, SignedDistance) {
	CHECK_NEAR(signedDistance(SphereCollider{Vec3{}, 1, {}, {}}, Vec3{0, 3, 0}), 2, 1e-12);
	CHECK_NEAR(signedDistance(SphereCollider{Vec3{}, 1, {}, {}}, Vec3{0, 0.25, 0}), -0.75, 1e-12);
	CHECK_NEAR(signedDistance(PlaneCollider{Vec3{0, 2, 0}, 1}, Vec3{5, 3, 5}), 2, 1e-12);
	const BoxCollider box{Vec3{-1, -1, -1}, Vec3{1, 1, 1}};
	CHECK_NEAR(signedDistance(box, Vec3{3, 0, 0}), 2, 1e-12);
	CHECK_NEAR(signedDistance(box, Vec3{0.5, 0, 0}), -0.5, 1e-12);
	CHECK_NEAR(signedDistance(box, Vec3{2, 2, 1}), std::sqrt(2.0), 1e-12);
}
