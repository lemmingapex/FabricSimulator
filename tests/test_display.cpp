// DisplayMesh: the GPU-ready buffers the web renderer uploads.
#include "TestFramework.h"

#include "core/DisplayMesh.h"
#include "core/Scenarios.h"

#include <cmath>

using namespace fabric;

namespace {

Simulation smallCloth(const char* key = "drape", int n = 5) {
	ScenarioOptions o;
	o.resolution = n;
	return buildScenario(key, o);
}

} // namespace

TEST(DisplayMesh, SurfaceBuffersAreConsistent) {
	Simulation sim = smallCloth(); // 5x5 particles, 32 triangles
	DisplayMesh mesh;
	DisplayOptions o;
	o.smoothing = 2;
	mesh.update(sim, o);
	CHECK_EQ(mesh.smoothingLevels(), 2);
	CHECK_EQ(mesh.surfaceIndices().size(), std::size_t(32 * 16 * 3));
	CHECK_EQ(mesh.surfacePositions().size(), mesh.surfaceNormals().size());
	CHECK(mesh.surfaceColors().empty()); // only with strainColors
	const std::size_t vertices = mesh.surfacePositions().size() / 3;
	for (std::uint32_t i : mesh.surfaceIndices()) CHECK(i < vertices);
	for (std::size_t v = 0; v < vertices; ++v) {
		const Vec3 n{mesh.surfaceNormals()[3 * v], mesh.surfaceNormals()[3 * v + 1], mesh.surfaceNormals()[3 * v + 2]};
		CHECK_NEAR(n.length(), 1, 1e-5);
	}
	CHECK_EQ(mesh.particlePositions().size(), std::size_t(3 * 25));
}

TEST(DisplayMesh, SmoothingIsCappedForLargeMeshes) {
	Simulation sim = smallCloth("drape", 20); // 722 triangles
	DisplayMesh mesh;
	DisplayOptions o;
	o.smoothing = 3;
	o.maxTriangles = 722 * 16; // allows two levels, not three
	mesh.update(sim, o);
	CHECK_EQ(mesh.smoothingLevels(), 2);
	o.smoothing = 0;
	mesh.update(sim, o);
	CHECK_EQ(mesh.surfaceIndices().size(), std::size_t(722 * 3));
}

TEST(DisplayMesh, VersionChangesOnlyWithTopology) {
	Simulation sim = smallCloth();
	DisplayMesh mesh;
	mesh.update(sim, DisplayOptions{});
	const std::uint32_t v0 = mesh.surfaceVersion();
	sim.step();
	mesh.update(sim, DisplayOptions{});
	CHECK_EQ(mesh.surfaceVersion(), v0); // positions moved, indices did not
	sim.system().breakSpring(0);         // tears triangles
	mesh.update(sim, DisplayOptions{});
	CHECK(mesh.surfaceVersion() != v0);
	const std::uint32_t v1 = mesh.surfaceVersion();
	DisplayOptions fewer;
	fewer.smoothing = 1;
	mesh.update(sim, fewer);
	CHECK(mesh.surfaceVersion() != v1);
}

TEST(DisplayMesh, StrainColours) {
	Simulation sim = smallCloth();
	DisplayMesh mesh;
	DisplayOptions o;
	o.strainColors = true;
	o.lines = LineMode::All;
	mesh.update(sim, o);
	CHECK_EQ(mesh.surfaceColors().size(), mesh.surfacePositions().size());
	for (float c : mesh.surfaceColors()) CHECK(c >= 0 && c <= 1);
	CHECK_EQ(mesh.lineColors().size(), mesh.linePositions().size());

	float relaxed[3], stretched[3];
	heatColor(0, relaxed);
	heatColor(1, stretched);
	CHECK(relaxed[2] > relaxed[0]);     // blue when relaxed
	CHECK(stretched[0] > stretched[2]); // red when near the limit
}

TEST(DisplayMesh, LineModes) {
	Simulation sim = smallCloth();
	const ParticleSystem& sys = sim.system();
	int structural = 0;
	for (const Spring& s : sys.springs()) structural += s.kind == SpringKind::Structural;

	DisplayMesh mesh;
	DisplayOptions o;
	mesh.update(sim, o);
	CHECK(mesh.linePositions().empty());
	o.lines = LineMode::All;
	mesh.update(sim, o);
	CHECK_EQ(mesh.linePositions().size(), sys.springs().size() * 6);
	o.lines = LineMode::Structural;
	mesh.update(sim, o);
	CHECK_EQ(mesh.linePositions().size(), std::size_t(structural) * 6);
	sim.system().breakSpring(0);
	mesh.update(sim, o);
	CHECK_EQ(mesh.linePositions().size(), std::size_t(structural - 1) * 6); // broken springs disappear
}

TEST(DisplayMesh, RopesHaveNoSurfaceButHavePins) {
	ScenarioOptions o;
	o.resolution = 8;
	Simulation sim = buildScenario("rope", o);
	DisplayMesh mesh;
	DisplayOptions d;
	d.lines = LineMode::Structural;
	mesh.update(sim, d);
	CHECK(mesh.surfaceIndices().empty());
	CHECK(mesh.surfacePositions().empty());
	CHECK_EQ(mesh.linePositions().size(), std::size_t(7 * 6));
	CHECK_EQ(mesh.pinPositions().size(), std::size_t(3)); // the rope is pinned at one end
}

TEST(DisplayMesh, HiddenSurfaceIsNotRebuilt) {
	Simulation sim = smallCloth();
	DisplayMesh mesh;
	DisplayOptions hidden;
	hidden.surface = false;
	hidden.lines = LineMode::All;
	mesh.update(sim, hidden);
	CHECK(mesh.surfacePositions().empty());
	CHECK_EQ(mesh.surfaceVersion(), 0u);
	CHECK(!mesh.linePositions().empty());
	CHECK_EQ(mesh.particlePositions().size(), 3 * sim.system().particleCount());

	DisplayOptions shown;
	mesh.update(sim, shown);
	const std::uint32_t version = mesh.surfaceVersion();
	CHECK(!mesh.surfacePositions().empty());
	sim.system().breakSpring(0); // topology changes while the surface is hidden...
	mesh.update(sim, hidden);
	CHECK_EQ(mesh.surfaceVersion(), version);
	mesh.update(sim, shown); // ...and is picked up when it is shown again
	CHECK(mesh.surfaceVersion() > version);
}
