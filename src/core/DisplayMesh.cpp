#include "DisplayMesh.h"

#include <algorithm>
#include <cmath>

namespace fabric {

void heatColor(float t, float rgb[3]) {
	t = std::clamp(t, 0.f, 1.f);
	const float r = std::clamp(1.5f - std::abs(4.f * t - 3.f), 0.f, 1.f);
	const float g = std::clamp(1.5f - std::abs(4.f * t - 2.f), 0.f, 1.f);
	const float b = std::clamp(1.5f - std::abs(4.f * t - 1.f), 0.f, 1.f);
	rgb[0] = 0.15f + 0.85f * r;
	rgb[1] = 0.15f + 0.85f * g;
	rgb[2] = 0.15f + 0.85f * b;
}

namespace {

/// FNV-1a over the intact triangles: detects topology changes (tearing, scene switches).
std::uint64_t hashTriangles(const std::vector<Tri>& tris, std::size_t vertexCount) {
	std::uint64_t h = 1469598103934665603ull ^ vertexCount;
	for (const Tri& t : tris)
		for (int i : t) h = (h ^ std::uint64_t(std::uint32_t(i))) * 1099511628211ull;
	return h;
}

void pushVec(std::vector<float>& out, const Vec3& v) {
	out.push_back(float(v.x));
	out.push_back(float(v.y));
	out.push_back(float(v.z));
}

float strainReference(const Simulation& sim) {
	return sim.settings().tearing ? float(sim.settings().tearStrain) : 0.25f;
}

} // namespace

void DisplayMesh::update(const Simulation& sim, const DisplayOptions& options) {
	const ParticleSystem& sys = sim.system();
	const State& s = sys.state();
	const std::size_t n = s.size();

	particlePositions_.clear();
	particlePositions_.reserve(3 * n);
	for (const Vec3& p : s.x) pushVec(particlePositions_, p);

	pinPositions_.clear();
	for (std::size_t i = 0; i < n && pinPositions_.size() < 3000; ++i)
		if (sys.isPinned(int(i))) pushVec(pinPositions_, s.x[i]);

	// Per-particle strain: the most-stretched in-plane spring touching it.
	std::vector<float> particleStrain;
	if (options.strainColors && options.surface) {
		particleStrain.assign(n, 0.f);
		for (const Spring& sp : sys.springs()) {
			if (sp.broken || sp.kind == SpringKind::Bend) continue;
			const float e = float(sys.strain(sp));
			particleStrain[sp.a] = std::max(particleStrain[sp.a], e);
			particleStrain[sp.b] = std::max(particleStrain[sp.b], e);
		}
	}

	linePositions_.clear();
	lineColors_.clear();
	if (options.lines != LineMode::None) {
		const float ref = strainReference(sim);
		for (const Spring& sp : sys.springs()) {
			if (sp.broken) continue;
			if (options.lines == LineMode::Structural && sp.kind != SpringKind::Structural) continue;
			pushVec(linePositions_, s.x[sp.a]);
			pushVec(linePositions_, s.x[sp.b]);
			float rgb[3];
			if (options.strainColors) {
				heatColor(float(sys.strain(sp)) / ref, rgb);
			} else if (sp.kind == SpringKind::Structural) {
				rgb[0] = rgb[1] = rgb[2] = 0.95f;
			} else if (sp.kind == SpringKind::Shear) {
				rgb[0] = 0.4f; rgb[1] = 0.6f; rgb[2] = 1.0f;
			} else {
				rgb[0] = 1.0f; rgb[1] = 0.75f; rgb[2] = 0.3f;
			}
			for (int k = 0; k < 2; ++k) lineColors_.insert(lineColors_.end(), rgb, rgb + 3);
		}
	}

	if (!options.surface) return;
	if (sys.triangles().empty()) {
		surfacePositions_.clear();
		surfaceNormals_.clear();
		surfaceColors_.clear();
		if (!surfaceIndices_.empty()) {
			surfaceIndices_.clear();
			++surfaceVersion_;
		}
		levels_ = 0;
		meshHash_ = 0;
		return;
	}
	updateSurface(sim, options, particleStrain);
}

void DisplayMesh::updateSurface(const Simulation& sim, const DisplayOptions& options,
                                const std::vector<float>& particleStrain) {
	const ParticleSystem& sys = sim.system();
	const std::size_t n = sys.particleCount();

	coarseTriangles_.clear();
	for (const Triangle& t : sys.triangles())
		if (!t.torn) coarseTriangles_.push_back({t.a, t.b, t.c});

	// Each level multiplies the triangle count by 4.
	int levels = std::clamp(options.smoothing, 0, 3);
	while (levels > 0 && coarseTriangles_.size() * (std::size_t(1) << (2 * levels)) > options.maxTriangles) --levels;

	const std::uint64_t hash = hashTriangles(coarseTriangles_, n);
	if (hash != meshHash_ || levels != levels_) {
		subdivision_.build(n, coarseTriangles_, levels);
		meshHash_ = hash;
		levels_ = levels;
		surfaceIndices_.clear();
		surfaceIndices_.reserve(subdivision_.triangles().size() * 3);
		for (const Tri& t : subdivision_.triangles())
			for (int i : t) surfaceIndices_.push_back(std::uint32_t(i));
		++surfaceVersion_;
	}

	subdivision_.apply(sys.state().x, refined_);
	computeNormals(refined_, subdivision_.triangles(), refinedNormals_);
	const std::size_t m = refined_.size();
	surfacePositions_.resize(3 * m);
	surfaceNormals_.resize(3 * m);
	for (std::size_t i = 0; i < m; ++i) {
		for (int c = 0; c < 3; ++c) {
			surfacePositions_[3 * i + c] = float(refined_[i][c]);
			surfaceNormals_[3 * i + c] = float(refinedNormals_[i][c]);
		}
	}

	surfaceColors_.clear();
	if (options.strainColors) {
		const float ref = strainReference(sim);
		coarseColors_.resize(n);
		for (std::size_t i = 0; i < n; ++i) {
			float rgb[3];
			heatColor(particleStrain[i] / ref, rgb);
			coarseColors_[i] = Vec3{rgb[0], rgb[1], rgb[2]};
		}
		subdivision_.apply(coarseColors_, refinedColors_);
		surfaceColors_.resize(3 * m);
		for (std::size_t i = 0; i < m; ++i)
			for (int c = 0; c < 3; ++c) surfaceColors_[3 * i + c] = float(refinedColors_[i][c]);
	}
}

} // namespace fabric
