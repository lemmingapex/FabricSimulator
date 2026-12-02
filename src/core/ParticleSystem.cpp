#include "ParticleSystem.h"

#include <algorithm>
#include <cassert>
#include <cmath>

namespace fabric {

const char* toString(SpringKind kind) {
	switch (kind) {
	case SpringKind::Structural: return "structural";
	case SpringKind::Shear: return "shear";
	case SpringKind::Bend: return "bend";
	}
	return "unknown";
}

namespace {

std::uint64_t edgeKey(int a, int b) {
	if (a > b) std::swap(a, b);
	return (std::uint64_t(std::uint32_t(a)) << 32) | std::uint32_t(b);
}

} // namespace

int ParticleSystem::addParticle(const Vec3& position, Real mass, bool pinned) {
	assert(mass > 0);
	state_.x.push_back(position);
	state_.v.push_back(Vec3{});
	mass_.push_back(mass);
	invMass_.push_back(pinned ? 0 : 1 / mass);
	pinned_.push_back(pinned ? 1 : 0);
	grabbed_.push_back(0);
	anchor_.push_back(position);
	return int(state_.size()) - 1;
}

int ParticleSystem::addSpring(int a, int b, Real stiffness, SpringKind kind, Real damping, Real restLength) {
	assert(a >= 0 && b >= 0 && a != b);
	assert(std::size_t(a) < particleCount() && std::size_t(b) < particleCount());
	Spring s;
	s.a = a;
	s.b = b;
	s.stiffness = stiffness;
	s.damping = damping;
	s.kind = kind;
	s.restLength = restLength >= 0 ? restLength : distance(state_.x[a], state_.x[b]);
	springs_.push_back(s);
	return int(springs_.size()) - 1;
}

int ParticleSystem::addTriangle(int a, int b, int c) {
	assert(std::size_t(std::max({a, b, c})) < particleCount());
	triangles_.push_back(Triangle{a, b, c, false});
	edgeMapValid_ = false;
	return int(triangles_.size()) - 1;
}

void ParticleSystem::reserve(std::size_t particles, std::size_t springs, std::size_t triangles) {
	state_.x.reserve(particles);
	state_.v.reserve(particles);
	mass_.reserve(particles);
	invMass_.reserve(particles);
	pinned_.reserve(particles);
	grabbed_.reserve(particles);
	anchor_.reserve(particles);
	springs_.reserve(springs);
	triangles_.reserve(triangles);
}

void ParticleSystem::setPinned(int i, bool pinned) {
	pinned_[i] = pinned ? 1 : 0;
	if (pinned) anchor_[i] = state_.x[i];
	invMass_[i] = (pinned_[i] || grabbed_[i]) ? 0 : 1 / mass_[i];
}

void ParticleSystem::setGrabbed(int i, bool grabbed) {
	grabbed_[i] = grabbed ? 1 : 0;
	invMass_[i] = (pinned_[i] || grabbed_[i]) ? 0 : 1 / mass_[i];
}

Vec3 ParticleSystem::windVelocity(const Vec3& p, double t) const {
	const WindSettings& w = forces_.wind;
	if (!w.enabled) return Vec3{};
	const Vec3 dir = w.direction.normalized();
	// Travelling gust fronts: phase depends on position along the wind so gusts sweep across the cloth.
	const Real along = dot(p, dir);
	const Real gust = 0.6 * std::sin(1.3 * t - 0.9 * along + w.phase)
	                + 0.4 * std::sin(3.7 * t - 2.3 * along + 1.7 * w.phase + 0.5 * p.y);
	// A slow cross-wind swirl so the flow is not perfectly uniform.
	const Vec3 side = cross(dir, Vec3{0, 1, 0}).normalized();
	const Real swirl = 0.25 * w.gustiness * std::sin(0.7 * t + 1.1 * p.y + w.phase);
	return (dir * (1 + w.gustiness * gust) + side * swirl) * w.strength;
}

void ParticleSystem::computeAccelerations(const State& s, double t, std::vector<Vec3>& accel) const {
	const std::size_t n = s.size();
	accel.resize(n);

	const ForceSettings& f = forces_;
	const bool wind = f.wind.enabled;

	// Gravity and linear air drag (relative to the moving air when windy). Accumulated as forces.
	for (std::size_t i = 0; i < n; ++i) {
		const Vec3 air = wind ? windVelocity(s.x[i], t) : Vec3{};
		accel[i] = f.gravity * mass_[i] - (s.v[i] - air) * f.airDrag;
	}

	// Springs: Hooke's law plus a dashpot along the spring axis.
	for (const Spring& sp : springs_) {
		if (sp.broken) continue;
		const Vec3 d = s.x[sp.a] - s.x[sp.b];
		const Real len = d.length();
		if (len < Real(1e-12)) continue; // coincident particles: direction undefined, skip
		const Vec3 dir = d / len;
		Real magnitude = -sp.stiffness * (len - sp.restLength);
		if (sp.damping != 0) magnitude -= sp.damping * dot(s.v[sp.a] - s.v[sp.b], dir);
		const Vec3 fa = dir * magnitude;
		accel[sp.a] += fa;
		accel[sp.b] -= fa;
	}

	// Aerodynamic surface force: resists motion of each face along its normal relative to the air.
	if (f.aerodynamic > 0) {
		for (const Triangle& tri : triangles_) {
			if (tri.torn) continue;
			const Vec3& xa = s.x[tri.a];
			const Vec3& xb = s.x[tri.b];
			const Vec3& xc = s.x[tri.c];
			const Vec3 areaNormal = cross(xb - xa, xc - xa); // |areaNormal| = 2 * area
			const Real twiceArea = areaNormal.length();
			if (twiceArea < Real(1e-12)) continue;
			const Vec3 normal = areaNormal / twiceArea;
			Vec3 vel = (s.v[tri.a] + s.v[tri.b] + s.v[tri.c]) / Real(3);
			if (wind) vel -= windVelocity((xa + xb + xc) / Real(3), t);
			const Vec3 force = normal * (-f.aerodynamic * Real(0.5) * twiceArea * dot(vel, normal));
			const Vec3 share = force / Real(3);
			accel[tri.a] += share;
			accel[tri.b] += share;
			accel[tri.c] += share;
		}
	}

	// Convert forces to accelerations. Kinematic particles have zero inverse mass.
	for (std::size_t i = 0; i < n; ++i) accel[i] *= invMass_[i];
}

void ParticleSystem::evalDerivative(const State& s, double t, State& out) const {
	out.resize(s.size());
	std::copy(s.v.begin(), s.v.end(), out.x.begin());
	computeAccelerations(s, t, out.v);
}

Real ParticleSystem::kineticEnergy() const {
	Real e = 0;
	for (std::size_t i = 0; i < particleCount(); ++i) e += Real(0.5) * mass_[i] * state_.v[i].lengthSquared();
	return e;
}

Real ParticleSystem::potentialEnergy() const {
	Real e = 0;
	for (std::size_t i = 0; i < particleCount(); ++i) e -= mass_[i] * dot(forces_.gravity, state_.x[i]);
	for (const Spring& s : springs_) {
		if (s.broken) continue;
		const Real stretch = distance(state_.x[s.a], state_.x[s.b]) - s.restLength;
		e += Real(0.5) * s.stiffness * stretch * stretch;
	}
	return e;
}

Real ParticleSystem::strain(const Spring& s) const {
	if (s.restLength <= 0) return 0;
	return distance(state_.x[s.a], state_.x[s.b]) / s.restLength - 1;
}

Real ParticleSystem::maxStrain() const {
	Real m = 0;
	for (const Spring& s : springs_)
		if (!s.broken) m = std::max(m, strain(s));
	return m;
}

void ParticleSystem::computeVertexNormals(std::vector<Vec3>& normals) const {
	normals.assign(particleCount(), Vec3{});
	for (const Triangle& t : triangles_) {
		if (t.torn) continue;
		const Vec3& a = state_.x[t.a];
		// Unnormalised cross product weights each face by its area.
		const Vec3 n = cross(state_.x[t.b] - a, state_.x[t.c] - a);
		normals[t.a] += n;
		normals[t.b] += n;
		normals[t.c] += n;
	}
	for (Vec3& n : normals) n = n.normalized();
}

void ParticleSystem::ensureEdgeMap() {
	if (edgeMapValid_) return;
	edgeMap_.clear();
	edgeMap_.reserve(triangles_.size() * 3);
	for (int i = 0; i < int(triangles_.size()); ++i) {
		const Triangle& t = triangles_[i];
		edgeMap_.emplace_back(edgeKey(t.a, t.b), i);
		edgeMap_.emplace_back(edgeKey(t.b, t.c), i);
		edgeMap_.emplace_back(edgeKey(t.c, t.a), i);
	}
	std::sort(edgeMap_.begin(), edgeMap_.end());
	edgeMapValid_ = true;
}

int ParticleSystem::breakSpring(int springIndex) {
	Spring& s = springs_[springIndex];
	if (s.broken) return 0;
	s.broken = true;
	++brokenSprings_;

	ensureEdgeMap();
	const std::uint64_t key = edgeKey(s.a, s.b);
	auto range = std::equal_range(edgeMap_.begin(), edgeMap_.end(), std::make_pair(key, -1),
	                              [](const auto& l, const auto& r) { return l.first < r.first; });
	int torn = 0;
	for (auto it = range.first; it != range.second; ++it) {
		Triangle& t = triangles_[it->second];
		if (!t.torn) {
			t.torn = true;
			++torn;
		}
	}
	if (torn) ++topologyVersion_;
	return torn;
}

} // namespace fabric
