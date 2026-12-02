/**
 * @file DisplayMesh.h
 * Turns a Simulation into flat float buffers ready for a GPU: a smooth
 * (Loop-subdivided) surface with normals and optional strain colours, spring
 * line segments, particle positions and pin markers.
 *
 * Renderers (the WebGL front end) only upload these buffers; all geometry
 * processing lives here so it is shared and unit tested.
 */
#ifndef FABRIC_DISPLAY_MESH_H
#define FABRIC_DISPLAY_MESH_H

#include "Simulation.h"
#include "Subdivision.h"

#include <cstdint>
#include <vector>

namespace fabric {

enum class LineMode : std::uint8_t {
	None,       ///< no spring lines
	All,        ///< every intact spring (wireframe view)
	Structural  ///< structural springs only (ropes and chains)
};

struct DisplayOptions {
	int smoothing = 2;             ///< Loop subdivision levels for the surface (0-3).
	bool strainColors = false;     ///< Colour surface and lines by spring stretch.
	LineMode lines = LineMode::None;
	bool surface = true;           ///< Build the smooth surface. Off when it is hidden: its buffers keep their last contents.
	std::size_t maxTriangles = 400000; ///< Smoothing is reduced to stay under this many triangles.
};

/// Blue -> cyan -> green -> yellow -> red for t in [0, 1] (values outside are clamped).
void heatColor(float t, float rgb[3]);

class DisplayMesh {
public:
	void update(const Simulation& sim, const DisplayOptions& options);

	// ---- Smooth surface (empty when the system has no triangles) ----
	const std::vector<float>& surfacePositions() const { return surfacePositions_; }
	const std::vector<float>& surfaceNormals() const { return surfaceNormals_; }
	/// RGB per surface vertex; filled only when strainColors is on.
	const std::vector<float>& surfaceColors() const { return surfaceColors_; }
	const std::vector<std::uint32_t>& surfaceIndices() const { return surfaceIndices_; }
	/// Increments whenever surfaceIndices() changes (tearing, scene or smoothing changes).
	std::uint32_t surfaceVersion() const { return surfaceVersion_; }
	int smoothingLevels() const { return levels_; }

	// ---- Particles, springs, markers ----
	const std::vector<float>& particlePositions() const { return particlePositions_; }
	/// Two xyz vertices per spring segment, matching lineColors().
	const std::vector<float>& linePositions() const { return linePositions_; }
	const std::vector<float>& lineColors() const { return lineColors_; }
	/// xyz of each pinned particle (capped at 1000).
	const std::vector<float>& pinPositions() const { return pinPositions_; }

private:
	void updateSurface(const Simulation& sim, const DisplayOptions& options, const std::vector<float>& particleStrain);

	LoopSubdivision subdivision_;
	std::uint64_t meshHash_ = 0;
	int levels_ = -1;
	std::uint32_t surfaceVersion_ = 0;
	std::vector<Tri> coarseTriangles_;
	std::vector<Vec3> refined_, refinedNormals_, coarseColors_, refinedColors_;

	std::vector<float> surfacePositions_, surfaceNormals_, surfaceColors_;
	std::vector<std::uint32_t> surfaceIndices_;
	std::vector<float> particlePositions_, linePositions_, lineColors_, pinPositions_;
};

} // namespace fabric

#endif
