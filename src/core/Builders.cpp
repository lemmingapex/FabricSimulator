#include "Builders.h"

#include <algorithm>
#include <cmath>

namespace fabric {

int clothSpringCount(int r, int c) {
	auto pos = [](int v) { return std::max(v, 0); };
	const int structural = r * pos(c - 1) + pos(r - 1) * c;
	const int shear = 2 * pos(r - 1) * pos(c - 1);
	const int bend = r * pos(c - 2) + pos(r - 2) * c;
	return structural + shear + bend;
}

GridHandle buildCloth(ParticleSystem& sys, const ClothSpec& spec) {
	GridHandle g;
	g.rows = spec.rows;
	g.cols = spec.cols;
	g.first = int(sys.particleCount());
	sys.reserve(sys.particleCount() + std::size_t(spec.rows) * spec.cols,
	            sys.springs().size() + clothSpringCount(spec.rows, spec.cols),
	            sys.triangles().size() + 2 * std::size_t(std::max(0, spec.rows - 1)) * std::max(0, spec.cols - 1));

	for (int i = 0; i < spec.rows; ++i) {
		for (int j = 0; j < spec.cols; ++j) {
			Vec3 p = spec.origin + spec.rowStep * Real(i) + spec.colStep * Real(j);
			if (spec.displacement) p += spec.displacement(i, j);
			const bool pinned = spec.pinned ? spec.pinned(i, j) : false;
			sys.addParticle(p, spec.particleMass, pinned);
		}
	}

	const Real rowLen = spec.rowStep.length();
	const Real colLen = spec.colStep.length();
	const Real diagA = (spec.rowStep + spec.colStep).length();
	const Real diagB = (spec.rowStep - spec.colStep).length();
	const Real kd = spec.springDamping;

	for (int i = 0; i < spec.rows; ++i) {
		for (int j = 0; j < spec.cols; ++j) {
			const int p = g.index(i, j);
			// Structural
			if (j + 1 < spec.cols) sys.addSpring(p, g.index(i, j + 1), spec.structuralStiffness, SpringKind::Structural, kd, colLen);
			if (i + 1 < spec.rows) sys.addSpring(p, g.index(i + 1, j), spec.structuralStiffness, SpringKind::Structural, kd, rowLen);
			// Shear
			if (i + 1 < spec.rows && j + 1 < spec.cols)
				sys.addSpring(p, g.index(i + 1, j + 1), spec.shearStiffness, SpringKind::Shear, kd, diagA);
			if (i + 1 < spec.rows && j > 0)
				sys.addSpring(p, g.index(i + 1, j - 1), spec.shearStiffness, SpringKind::Shear, kd, diagB);
			// Bend (flexion)
			if (j + 2 < spec.cols) sys.addSpring(p, g.index(i, j + 2), spec.bendStiffness, SpringKind::Bend, kd, 2 * colLen);
			if (i + 2 < spec.rows) sys.addSpring(p, g.index(i + 2, j), spec.bendStiffness, SpringKind::Bend, kd, 2 * rowLen);
		}
	}

	// Two triangles per quad, wound so normals follow cross(rowStep, colStep).
	for (int i = 0; i + 1 < spec.rows; ++i) {
		for (int j = 0; j + 1 < spec.cols; ++j) {
			sys.addTriangle(g.index(i + 1, j + 1), g.index(i, j + 1), g.index(i + 1, j));
			sys.addTriangle(g.index(i, j + 1), g.index(i, j), g.index(i + 1, j));
		}
	}
	return g;
}

namespace {

Vec3 rotate(const Vec3& v, const Vec3& axisAngle) {
	const Real angle = axisAngle.length();
	if (angle < Real(1e-12)) return v;
	const Vec3 k = axisAngle / angle;
	const Real c = std::cos(angle), s = std::sin(angle);
	// Rodrigues' rotation formula.
	return v * c + cross(k, v) * s + k * (dot(k, v) * (1 - c));
}

} // namespace

GridHandle buildLattice(ParticleSystem& sys, const LatticeSpec& spec) {
	const int n = std::max(2, spec.n);
	GridHandle g;
	g.first = int(sys.particleCount());
	g.rows = n;
	g.cols = n * n;
	auto idx = [&](int x, int y, int z) { return g.first + (x * n + y) * n + z; };

	const Real half = spec.spacing * (n - 1) / 2;
	const Vec3 center{half, half, half};
	for (int x = 0; x < n; ++x)
		for (int y = 0; y < n; ++y)
			for (int z = 0; z < n; ++z) {
				const Vec3 local = Vec3{Real(x), Real(y), Real(z)} * spec.spacing - center;
				sys.addParticle(spec.origin + rotate(local, spec.rotation), spec.particleMass);
			}

	const Real k = spec.stiffness, kd = spec.springDamping;
	// Every neighbour offset in the positive half-space: axis (structural), face and body diagonals (shear).
	for (int x = 0; x < n; ++x)
		for (int y = 0; y < n; ++y)
			for (int z = 0; z < n; ++z)
				for (int dx = -1; dx <= 1; ++dx)
					for (int dy = -1; dy <= 1; ++dy)
						for (int dz = -1; dz <= 1; ++dz) {
							// Keep each unordered pair once: lexicographically positive offsets only.
							if (dx < 0 || (dx == 0 && dy < 0) || (dx == 0 && dy == 0 && dz <= 0)) continue;
							const int nx = x + dx, ny = y + dy, nz = z + dz;
							if (nx < 0 || ny < 0 || nz < 0 || nx >= n || ny >= n || nz >= n) continue;
							const int manhattan = std::abs(dx) + std::abs(dy) + std::abs(dz);
							const SpringKind kind = manhattan == 1 ? SpringKind::Structural : SpringKind::Shear;
							sys.addSpring(idx(x, y, z), idx(nx, ny, nz), k, kind, kd);
						}
	// Bend springs along each axis.
	for (int x = 0; x < n; ++x)
		for (int y = 0; y < n; ++y)
			for (int z = 0; z < n; ++z) {
				if (x + 2 < n) sys.addSpring(idx(x, y, z), idx(x + 2, y, z), k, SpringKind::Bend, kd);
				if (y + 2 < n) sys.addSpring(idx(x, y, z), idx(x, y + 2, z), k, SpringKind::Bend, kd);
				if (z + 2 < n) sys.addSpring(idx(x, y, z), idx(x, y, z + 2), k, SpringKind::Bend, kd);
			}

	// Surface triangles on the six faces, oriented outward from the lattice centre.
	const Vec3 worldCenter = spec.origin;
	auto addQuadFace = [&](int a, int b, int c, int d) {
		// a-b-d-c forms a quad; orient each triangle outward.
		auto tri = [&](int p, int q, int r) {
			const State& s = sys.state();
			const Vec3 nrm = cross(s.x[q] - s.x[p], s.x[r] - s.x[p]);
			const Vec3 out = (s.x[p] + s.x[q] + s.x[r]) / Real(3) - worldCenter;
			if (dot(nrm, out) >= 0) sys.addTriangle(p, q, r);
			else sys.addTriangle(p, r, q);
		};
		tri(a, b, d);
		tri(a, d, c);
	};
	for (int u = 0; u + 1 < n; ++u)
		for (int v = 0; v + 1 < n; ++v)
			for (int side : {0, n - 1}) {
				addQuadFace(idx(side, u, v), idx(side, u + 1, v), idx(side, u, v + 1), idx(side, u + 1, v + 1));
				addQuadFace(idx(u, side, v), idx(u + 1, side, v), idx(u, side, v + 1), idx(u + 1, side, v + 1));
				addQuadFace(idx(u, v, side), idx(u + 1, v, side), idx(u, v + 1, side), idx(u + 1, v + 1, side));
			}
	return g;
}

GridHandle buildRope(ParticleSystem& sys, const RopeSpec& spec) {
	GridHandle g;
	g.first = int(sys.particleCount());
	g.rows = 1;
	g.cols = std::max(2, spec.count);
	for (int i = 0; i < g.cols; ++i) {
		const Real t = Real(i) / (g.cols - 1);
		const bool pinned = (i == 0 && spec.pinStart) || (i == g.cols - 1 && spec.pinEnd);
		sys.addParticle(spec.start + (spec.end - spec.start) * t, spec.particleMass, pinned);
	}
	for (int i = 0; i + 1 < g.cols; ++i)
		sys.addSpring(g.first + i, g.first + i + 1, spec.stiffness, SpringKind::Structural, spec.springDamping);
	if (spec.bendStiffness > 0)
		for (int i = 0; i + 2 < g.cols; ++i)
			sys.addSpring(g.first + i, g.first + i + 2, spec.bendStiffness, SpringKind::Bend, spec.springDamping);
	return g;
}

} // namespace fabric
