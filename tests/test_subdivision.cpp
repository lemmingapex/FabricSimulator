// Loop subdivision used for smooth rendering.
#include "TestFramework.h"

#include "core/Builders.h"
#include "core/Subdivision.h"

#include <cmath>

using namespace fabric;

namespace {

std::vector<Tri> trianglesOf(const ParticleSystem& sys) {
	std::vector<Tri> tris;
	for (const Triangle& t : sys.triangles())
		if (!t.torn) tris.push_back({t.a, t.b, t.c});
	return tris;
}

ParticleSystem flatCloth(int n) {
	ParticleSystem sys;
	ClothSpec spec;
	spec.rows = spec.cols = n;
	buildCloth(sys, spec);
	return sys;
}

/// Regular octahedron: a closed mesh with every vertex of valence 4.
void octahedron(std::vector<Vec3>& v, std::vector<Tri>& t) {
	v = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
	t = {{0, 2, 4}, {2, 1, 4}, {1, 3, 4}, {3, 0, 4}, {2, 0, 5}, {1, 2, 5}, {3, 1, 5}, {0, 3, 5}};
}

} // namespace

TEST(Subdivision, CountsPerLevel) {
	ParticleSystem sys = flatCloth(5); // 25 vertices, 32 triangles, 56 edges (20 + 20 + 16 diagonals)
	LoopSubdivision loop;
	loop.build(sys.particleCount(), trianglesOf(sys), 1);
	CHECK_EQ(loop.vertexCount(), std::size_t(25 + 56));
	CHECK_EQ(loop.triangles().size(), std::size_t(128));
	loop.build(sys.particleCount(), trianglesOf(sys), 2);
	CHECK_EQ(loop.triangles().size(), std::size_t(512));
	CHECK_EQ(loop.levels(), 2);

	std::vector<Vec3> refined;
	loop.apply(sys.state().x, refined);
	CHECK_EQ(refined.size(), loop.vertexCount());
}

TEST(Subdivision, ZeroLevelsIsIdentity) {
	ParticleSystem sys = flatCloth(4);
	LoopSubdivision loop;
	loop.build(sys.particleCount(), trianglesOf(sys), 0);
	std::vector<Vec3> out;
	loop.apply(sys.state().x, out);
	CHECK(out == sys.state().x);
	CHECK_EQ(loop.triangles().size(), sys.triangles().size());
}

TEST(Subdivision, FlatStaysFlatAndInsideTheBounds) {
	ParticleSystem sys = flatCloth(6);
	LoopSubdivision loop;
	loop.build(sys.particleCount(), trianglesOf(sys), 2);
	std::vector<Vec3> out;
	loop.apply(sys.state().x, out);
	for (const Vec3& p : out) {
		CHECK_NEAR(p.y, 0, 1e-12);
		CHECK(p.x >= -1e-12 && p.x <= 0.5 + 1e-12);
		CHECK(p.z >= -1e-12 && p.z <= 0.5 + 1e-12);
	}
}

TEST(Subdivision, WeightsSumToOne) {
	// A constant attribute must stay constant (affine invariance), on closed and open meshes.
	std::vector<Vec3> v;
	std::vector<Tri> t;
	octahedron(v, t);
	LoopSubdivision loop;
	loop.build(v.size(), t, 3);
	std::vector<Vec3> constant(v.size(), Vec3{0.25, -2, 7}), out;
	loop.apply(constant, out);
	for (const Vec3& p : out) CHECK_VEC_NEAR(p, (Vec3{0.25, -2, 7}), 1e-12);

	ParticleSystem sys = flatCloth(5);
	loop.build(sys.particleCount(), trianglesOf(sys), 2);
	constant.assign(sys.particleCount(), Vec3{1, 1, 1});
	loop.apply(constant, out);
	for (const Vec3& p : out) CHECK_VEC_NEAR(p, (Vec3{1, 1, 1}), 1e-12);
}

TEST(Subdivision, BoundaryRules) {
	// A single triangle: every edge is a boundary, every vertex a corner-free boundary vertex.
	const std::vector<Vec3> v = {{0, 0, 0}, {4, 0, 0}, {0, 4, 0}};
	LoopSubdivision loop;
	loop.build(3, {Tri{0, 1, 2}}, 1);
	std::vector<Vec3> out;
	loop.apply(v, out);
	REQUIRE(out.size() == 6);
	CHECK_VEC_NEAR(out[0], (Vec3{0.5, 0.5, 0}), 1e-12); // 3/4 v0 + 1/8 (v1 + v2)
	// Edge points are plain midpoints on a boundary.
	bool foundMidpoint = false;
	for (std::size_t i = 3; i < 6; ++i) foundMidpoint |= (out[i] - Vec3{2, 0, 0}).length() < 1e-12;
	CHECK(foundMidpoint);
}

TEST(Subdivision, PreservesOrientation) {
	ParticleSystem sys = flatCloth(4); // all normals +y
	LoopSubdivision loop;
	loop.build(sys.particleCount(), trianglesOf(sys), 2);
	std::vector<Vec3> out, normals;
	loop.apply(sys.state().x, out);
	computeNormals(out, loop.triangles(), normals);
	for (const Tri& t : loop.triangles()) CHECK(normals[t[0]].y > 0.999);
}

TEST(Subdivision, SmoothsTowardsARoundShape) {
	// Subdividing a normalised octahedron makes the vertices much more evenly distant from the centre.
	std::vector<Vec3> v;
	std::vector<Tri> t;
	octahedron(v, t);
	auto spread = [](const std::vector<Vec3>& pts) {
		Real lo = 1e9, hi = 0;
		for (const Vec3& p : pts) {
			lo = std::min(lo, p.length());
			hi = std::max(hi, p.length());
		}
		return hi / lo;
	};
	// Flat facets: face centres sit at 1/sqrt(3) of the vertex radius.
	LoopSubdivision linear;
	linear.build(v.size(), t, 0);
	LoopSubdivision loop;
	loop.build(v.size(), t, 3);
	std::vector<Vec3> out;
	loop.apply(v, out);
	CHECK(spread(out) < 1.25);
	CHECK(spread(out) < std::sqrt(3.0));
}

TEST(Subdivision, TornTrianglesLeaveBoundaries) {
	ParticleSystem sys = flatCloth(5);
	sys.breakSpring(0);
	const std::vector<Tri> tris = trianglesOf(sys);
	CHECK(tris.size() < sys.triangles().size());
	LoopSubdivision loop;
	loop.build(sys.particleCount(), tris, 1);
	CHECK_EQ(loop.triangles().size(), tris.size() * 4);
	std::vector<Vec3> out;
	loop.apply(sys.state().x, out);
	for (const Vec3& p : out) CHECK(p.isFinite());
}

TEST(Subdivision, NormalsAreUnitOrZero) {
	std::vector<Vec3> v;
	std::vector<Tri> t;
	octahedron(v, t);
	v.push_back(Vec3{9, 9, 9}); // unused vertex
	std::vector<Vec3> normals;
	computeNormals(v, t, normals);
	for (std::size_t i = 0; i < 6; ++i) CHECK_NEAR(normals[i].length(), 1, 1e-12);
	CHECK_EQ(normals[6], Vec3{});
	CHECK(dot(normals[0], Vec3{1, 0, 0}) > 0.99); // outward
}
