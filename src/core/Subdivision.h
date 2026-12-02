/**
 * @file Subdivision.h
 * Loop subdivision of a triangle mesh, used to render a smooth surface from a
 * coarse simulation mesh.
 *
 * The connectivity work (edge tables, stencil weights) is done once in build();
 * apply() then maps any per-vertex attribute (positions, colours) through the
 * precomputed sparse stencils, which is cheap enough to do every frame.
 *
 * Rules (Loop 1987, with boundary creases):
 *   new edge vertex, interior edge:  3/8 (a + b) + 1/8 (c + d)    c, d = opposite vertices
 *   new edge vertex, boundary edge:  1/2 (a + b)
 *   old vertex, interior, valence n: (1 - n*beta) v + beta * sum(neighbours),
 *                                    beta = 3/16 if n == 3 else 3/(8n)
 *   old vertex on a boundary:        3/4 v + 1/8 (b0 + b1)         b0, b1 = boundary neighbours
 *   corners / non-manifold vertices are kept in place.
 */
#ifndef FABRIC_SUBDIVISION_H
#define FABRIC_SUBDIVISION_H

#include "Vec3.h"

#include <array>
#include <cstddef>
#include <vector>

namespace fabric {

using Tri = std::array<int, 3>;

class LoopSubdivision {
public:
	/// Precomputes `levels` rounds of subdivision for this connectivity (levels may be 0).
	void build(std::size_t vertexCount, const std::vector<Tri>& triangles, int levels);

	/// Maps per-vertex values of the coarse mesh to the refined mesh.
	void apply(const std::vector<Vec3>& coarse, std::vector<Vec3>& refined) const;

	const std::vector<Tri>& triangles() const { return triangles_; }
	std::size_t vertexCount() const { return vertexCount_; }
	int levels() const { return int(levels_.size()); }

private:
	/// Sparse stencil (CSR): output vertex i = sum over k of weight[k] * input[column[k]].
	struct Level {
		std::vector<int> rowStart;
		std::vector<int> column;
		std::vector<Real> weight;
	};

	std::vector<Level> levels_;
	std::vector<Tri> triangles_;
	std::size_t vertexCount_ = 0;
	mutable std::vector<Vec3> scratch_;
};

/// Area-weighted vertex normals of a triangle mesh (unit length, zero for unused vertices).
void computeNormals(const std::vector<Vec3>& positions, const std::vector<Tri>& triangles, std::vector<Vec3>& normals);

} // namespace fabric

#endif
