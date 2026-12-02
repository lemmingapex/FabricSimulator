#include "Subdivision.h"

#include <algorithm>
#include <cstdint>
#include <utility>

namespace fabric {

namespace {

std::uint64_t edgeKey(int a, int b) {
	if (a > b) std::swap(a, b);
	return (std::uint64_t(std::uint32_t(a)) << 32) | std::uint32_t(b);
}

struct Edge {
	int a = 0, b = 0;
	int faces = 0;
	int opposite[2] = {-1, -1};
};

/// Builds one level of the stencil and returns the refined connectivity.
void buildLevel(std::size_t vertexCount, const std::vector<Tri>& tris, std::vector<int>& rowStart,
                std::vector<int>& column, std::vector<Real>& weight, std::vector<Tri>& refined, std::size_t& refinedCount) {
	// ---- Unique edges and the triangle-local edge -> edge index map.
	std::vector<std::pair<std::uint64_t, int>> keyed; // (edge key, triangle*3 + local edge)
	keyed.reserve(tris.size() * 3);
	for (int t = 0; t < int(tris.size()); ++t)
		for (int e = 0; e < 3; ++e) keyed.emplace_back(edgeKey(tris[t][e], tris[t][(e + 1) % 3]), t * 3 + e);
	std::sort(keyed.begin(), keyed.end());

	std::vector<Edge> edges;
	std::vector<int> triEdge(tris.size() * 3);
	for (std::size_t i = 0; i < keyed.size(); ++i) {
		if (i == 0 || keyed[i].first != keyed[i - 1].first) {
			Edge e;
			e.a = int(keyed[i].first >> 32);
			e.b = int(keyed[i].first & 0xFFFFFFFFu);
			edges.push_back(e);
		}
		Edge& e = edges.back();
		const int t = keyed[i].second / 3, local = keyed[i].second % 3;
		if (e.faces < 2) e.opposite[e.faces] = tris[t][(local + 2) % 3];
		++e.faces;
		triEdge[keyed[i].second] = int(edges.size()) - 1;
	}

	// ---- Per-vertex neighbourhoods.
	std::vector<std::vector<int>> neighbours(vertexCount), boundaryNeighbours(vertexCount);
	for (const Edge& e : edges) {
		neighbours[e.a].push_back(e.b);
		neighbours[e.b].push_back(e.a);
		if (e.faces != 2) { // boundary or non-manifold: treat as a crease
			boundaryNeighbours[e.a].push_back(e.b);
			boundaryNeighbours[e.b].push_back(e.a);
		}
	}

	rowStart.clear();
	column.clear();
	weight.clear();
	auto add = [&](int c, Real w) {
		column.push_back(c);
		weight.push_back(w);
	};

	// ---- Rows 0..V-1: repositioned old vertices.
	for (std::size_t v = 0; v < vertexCount; ++v) {
		rowStart.push_back(int(column.size()));
		const auto& nb = neighbours[v];
		const auto& bnb = boundaryNeighbours[v];
		if (nb.empty()) {
			add(int(v), 1); // not part of any triangle
		} else if (!bnb.empty()) {
			if (bnb.size() == 2) {
				add(int(v), Real(0.75));
				add(bnb[0], Real(0.125));
				add(bnb[1], Real(0.125));
			} else {
				add(int(v), 1); // corner or non-manifold junction
			}
		} else {
			const std::size_t n = nb.size();
			const Real beta = n == 3 ? Real(3.0 / 16) : Real(3.0) / (8 * Real(n));
			add(int(v), 1 - Real(n) * beta);
			for (int u : nb) add(u, beta);
		}
	}
	// ---- Rows V..V+E-1: new edge vertices.
	for (const Edge& e : edges) {
		rowStart.push_back(int(column.size()));
		if (e.faces == 2) {
			add(e.a, Real(0.375));
			add(e.b, Real(0.375));
			add(e.opposite[0], Real(0.125));
			add(e.opposite[1], Real(0.125));
		} else {
			add(e.a, Real(0.5));
			add(e.b, Real(0.5));
		}
	}
	rowStart.push_back(int(column.size()));

	// ---- Each triangle becomes four, preserving orientation.
	refined.clear();
	refined.reserve(tris.size() * 4);
	const int base = int(vertexCount);
	for (std::size_t t = 0; t < tris.size(); ++t) {
		const int a = tris[t][0], b = tris[t][1], c = tris[t][2];
		const int ab = base + triEdge[t * 3], bc = base + triEdge[t * 3 + 1], ca = base + triEdge[t * 3 + 2];
		refined.push_back({a, ab, ca});
		refined.push_back({ab, b, bc});
		refined.push_back({ca, bc, c});
		refined.push_back({ab, bc, ca});
	}
	refinedCount = vertexCount + edges.size();
}

} // namespace

void LoopSubdivision::build(std::size_t vertexCount, const std::vector<Tri>& triangles, int levels) {
	levels_.clear();
	triangles_ = triangles;
	vertexCount_ = vertexCount;
	for (int l = 0; l < levels; ++l) {
		Level level;
		std::vector<Tri> refined;
		std::size_t refinedCount = 0;
		buildLevel(vertexCount_, triangles_, level.rowStart, level.column, level.weight, refined, refinedCount);
		levels_.push_back(std::move(level));
		triangles_ = std::move(refined);
		vertexCount_ = refinedCount;
	}
}

void LoopSubdivision::apply(const std::vector<Vec3>& coarse, std::vector<Vec3>& refined) const {
	if (levels_.empty()) {
		refined = coarse;
		return;
	}
	const std::vector<Vec3>* in = &coarse;
	for (std::size_t l = 0; l < levels_.size(); ++l) {
		const Level& level = levels_[l];
		// Ping-pong so the final level always lands in `refined`.
		std::vector<Vec3>& out = ((levels_.size() - l) % 2 == 1) ? refined : scratch_;
		const std::size_t rows = level.rowStart.size() - 1;
		out.resize(rows);
		for (std::size_t r = 0; r < rows; ++r) {
			Vec3 sum;
			for (int k = level.rowStart[r]; k < level.rowStart[r + 1]; ++k) sum += (*in)[level.column[k]] * level.weight[k];
			out[r] = sum;
		}
		in = &out;
	}
}

void computeNormals(const std::vector<Vec3>& positions, const std::vector<Tri>& triangles, std::vector<Vec3>& normals) {
	normals.assign(positions.size(), Vec3{});
	for (const Tri& t : triangles) {
		const Vec3& a = positions[t[0]];
		const Vec3 n = cross(positions[t[1]] - a, positions[t[2]] - a); // length = 2 * area
		normals[t[0]] += n;
		normals[t[1]] += n;
		normals[t[2]] += n;
	}
	for (Vec3& n : normals) n = n.normalized();
}

} // namespace fabric
