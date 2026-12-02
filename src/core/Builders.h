/**
 * @file Builders.h
 * Helpers that add common mass-spring structures to a ParticleSystem.
 */
#ifndef FABRIC_BUILDERS_H
#define FABRIC_BUILDERS_H

#include "ParticleSystem.h"

#include <functional>

namespace fabric {

/**
 * A rectangular cloth grid. Particle (i, j) sits at origin + i*rowStep + j*colStep
 * (plus an optional displacement). Rest lengths come from the undisplaced grid.
 * Triangles are wound so their normals point along cross(rowStep, colStep).
 */
struct ClothSpec {
	int rows = 15;
	int cols = 15;
	Vec3 origin{0, 0, 0};
	Vec3 rowStep{0, 0, 0.1};
	Vec3 colStep{0.1, 0, 0};
	Real particleMass = 1;
	Real structuralStiffness = 200;
	Real shearStiffness = 200;
	Real bendStiffness = 200;
	Real springDamping = 0;
	std::function<bool(int i, int j)> pinned;         ///< Optional: which particles are pinned.
	std::function<Vec3(int i, int j)> displacement;   ///< Optional: initial offset from the flat grid.
};

struct GridHandle {
	int first = 0; ///< Index of particle (0, 0).
	int rows = 0;
	int cols = 0;
	int index(int i, int j) const { return first + i * cols + j; }
};

GridHandle buildCloth(ParticleSystem& sys, const ClothSpec& spec);

/// Number of springs buildCloth creates for an r x c grid (useful for tests and stats).
int clothSpringCount(int rows, int cols);

/**
 * A solid n x n x n lattice ("wobbly gelatin"). Adds structural, face-shear,
 * body-diagonal and bend springs, and outward-facing surface triangles.
 */
struct LatticeSpec {
	int n = 5;
	Vec3 origin{0, 0, 0};
	Real spacing = 0.2;
	Real particleMass = 0.05;
	Real stiffness = 60;
	Real springDamping = 0.05;
	/// Optional rigid rotation of the initial lattice about its center (axis * angle).
	Vec3 rotation{0, 0, 0};
};

GridHandle buildLattice(ParticleSystem& sys, const LatticeSpec& spec);

/// A rope of `count` particles from start to end with stretch and bend springs.
struct RopeSpec {
	int count = 30;
	Vec3 start{0, 0, 0};
	Vec3 end{1, 0, 0};
	Real particleMass = 0.01;
	Real stiffness = 200;
	Real bendStiffness = 2;
	Real springDamping = 0.01;
	bool pinStart = true;
	bool pinEnd = false;
};

GridHandle buildRope(ParticleSystem& sys, const RopeSpec& spec);

} // namespace fabric

#endif
