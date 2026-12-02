/**
 * @file Renderer.h
 * OpenGL drawing of a Simulation: smooth cloth surfaces (Loop-subdivided and lit
 * per pixel by a small GLSL shader, with a fixed-function fallback), springs,
 * particles, colliders, floor and planar shadows.
 */
#ifndef FABRIC_RENDERER_H
#define FABRIC_RENDERER_H

#include "core/Simulation.h"
#include "core/Subdivision.h"

#include <cstdint>

#include <vector>

enum class RenderMode { Shaded, Wireframe, Particles, Count };

const char* toString(RenderMode mode);

struct RenderOptions {
	RenderMode mode = RenderMode::Shaded;
	bool strainColors = false; ///< Colour by spring stretch (blue = relaxed, red = near tearing).
	bool shadows = true;
	int smoothing = 2;         ///< Loop subdivision levels applied to the surface for display (0-3).
};

class Renderer {
public:
	/// One-time OpenGL state setup (call after the window exists).
	void init();

	/// Draws the scene. Assumes the projection and view matrices are already loaded.
	void draw(const fabric::Simulation& sim, const RenderOptions& options);

	/// Light position in world space (also used for shadows).
	static constexpr float kLight[4] = {4.f, 9.f, 6.f, 1.f};

	/// Subdivision levels actually used for the last frame (capped for very large meshes).
	int effectiveSmoothing() const { return meshLevels_; }
	/// True when per-pixel lighting is active (false = fixed-function fallback).
	bool perPixelLighting() const { return program_ != 0; }

private:
	void initShader();
	void updateBuffers(const fabric::Simulation& sim, const RenderOptions& options);
	void updateSurface(const fabric::Simulation& sim, const RenderOptions& options);
	void drawSurface(const RenderOptions& options);
	void drawSprings(const fabric::Simulation& sim, const RenderOptions& options);
	void drawParticles(const fabric::Simulation& sim, bool spheres);
	void drawColliders(const fabric::Simulation& sim);
	void drawFloor(float height, const fabric::Vec3& center);
	void drawShadows(const fabric::Simulation& sim, float floorHeight);

	// Particle positions (springs, particles and marker views).
	std::vector<float> positions_;
	std::vector<float> strainScratch_;

	// Display surface: the triangle mesh after subdivision.
	fabric::LoopSubdivision subdivision_;
	std::uint64_t meshHash_ = 0;
	int meshLevels_ = -1;
	std::vector<fabric::Tri> coarseTriangles_;
	std::vector<fabric::Vec3> refined_, refinedNormals_, coarseColors_, refinedColors_;
	std::vector<float> surfacePositions_, surfaceNormals_, surfaceColors_;
	std::vector<unsigned> surfaceIndices_;

	unsigned program_ = 0; // GLSL program, 0 if unavailable
	int uFront_ = -1, uBack_ = -1, uVertexColor_ = -1;
};

#endif
