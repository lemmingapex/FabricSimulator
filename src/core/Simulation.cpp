#include "Simulation.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cmath>
#include <limits>

namespace fabric {

Simulation::Simulation() : integrator_(std::make_unique<RungeKutta4>()) {}
Simulation::Simulation(Simulation&&) noexcept = default;
Simulation& Simulation::operator=(Simulation&&) noexcept = default;
Simulation::~Simulation() = default;

void Simulation::setIntegrator(std::unique_ptr<Integrator> integrator) {
	if (integrator) integrator_ = std::move(integrator);
}

Vec3 Simulation::driverOffset(double t) const {
	const Driver& d = settings_.driver;
	const double phase = driverPhase_ + (d.enabled ? d.angularSpeed * (t - driverStart_) : 0.0);
	return d.axis * (d.amplitude * std::sin(phase));
}

void Simulation::toggleDriver() {
	Driver& d = settings_.driver;
	if (d.enabled) {
		driverPhase_ += d.angularSpeed * (time_ - driverStart_);
		d.enabled = false;
	} else {
		driverStart_ = time_;
		d.enabled = true;
	}
}

void Simulation::setStiffnessScale(Real scale) {
	if (!(scale > 0) || !std::isfinite(scale)) return;
	std::vector<Spring>& springs = system_.springs();
	if (baseStiffness_.size() != springs.size()) {
		baseStiffness_.resize(springs.size());
		for (std::size_t i = 0; i < springs.size(); ++i) baseStiffness_[i] = springs[i].stiffness / stiffnessScale_;
	}
	for (std::size_t i = 0; i < springs.size(); ++i) springs[i].stiffness = baseStiffness_[i] * scale;

	// The stable explicit step scales with 1/sqrt(k); only ever shrink it relative to the as-built step.
	settings_.timeStep *= std::sqrt(std::max(stiffnessScale_, Real(1)) / std::max(scale, Real(1)));
	stiffnessScale_ = scale;
}

void Simulation::applyKinematics(Real h) {
	// Kinematic particles move in a straight line to their target over the step:
	// integrators advance them by x += v*h because their acceleration is zero.
	State& s = system_.state();
	const Vec3 offset = driverOffset(time_ + h);
	for (std::size_t i = 0; i < s.size(); ++i) {
		if (int(i) == grabbed_) {
			s.v[i] = (grabTarget_ - s.x[i]) / h;
		} else if (system_.isPinned(int(i))) {
			s.v[i] = (system_.anchor(int(i)) + offset - s.x[i]) / h;
		}
	}
}

void Simulation::step() {
	const auto start = std::chrono::steady_clock::now();
	const Real h = settings_.timeStep;
	stats_ = StepStats{};

	applyKinematics(h);
	integrator_->step(system_, time_, h);
	stats_.evaluations = integrator_->lastEvaluations();
	stats_.iterations = integrator_->lastIterations();

	// Snap kinematic particles exactly onto their targets (removes round-off drift).
	State& s = system_.state();
	const Vec3 offset = driverOffset(time_ + h);
	for (std::size_t i = 0; i < s.size(); ++i) {
		if (int(i) == grabbed_) s.x[i] = grabTarget_;
		else if (system_.isPinned(int(i))) s.x[i] = system_.anchor(int(i)) + offset;
	}

	// Animated colliders move to their t+h pose before contacts are resolved.
	for (Collider& c : colliders_) {
		if (auto* sphere = std::get_if<SphereCollider>(&c); sphere && sphere->path) {
			const Vec3 next = sphere->path(time_ + h);
			sphere->velocity = (next - sphere->center) / h;
			sphere->center = next;
		}
	}

	if (!exploded_) {
		for (std::size_t i = 0; i < s.size(); ++i) {
			if (!s.x[i].isFinite() || !s.v[i].isFinite() || s.x[i].lengthSquared() > 1e12) {
				exploded_ = true;
				break;
			}
		}
	}

	stats_.contacts = resolveCollisions(system_, colliders_, settings_.collision);
	// Self-collision hashes positions into integer cells: skip it on garbage state.
	if (settings_.selfCollision && !exploded_) stats_.selfContacts = resolveSelfCollisions();
	if (settings_.tearing && !exploded_) stats_.springsBroken = applyTearing();

	time_ += h;
	++steps_;

	stats_.milliseconds = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

int Simulation::advance(double seconds, int maxSteps) {
	accumulator_ += seconds;
	const double h = settings_.timeStep;
	const double epsilon = h * 1e-9; // tolerate round-off so whole steps are not lost
	int taken = 0;
	while (accumulator_ >= h - epsilon && taken < maxSteps) {
		step();
		accumulator_ -= h;
		++taken;
	}
	if (taken == maxSteps) accumulator_ = std::min(accumulator_, h); // drop backlog
	return taken;
}

int Simulation::applyTearing() {
	int broken = 0;
	auto& springs = system_.springs();
	for (std::size_t i = 0; i < springs.size(); ++i) {
		if (springs[i].broken) continue;
		if (system_.strain(springs[i]) > settings_.tearStrain) {
			system_.breakSpring(int(i));
			++broken;
		}
	}
	return broken;
}

int Simulation::resolveSelfCollisions() {
	State& s = system_.state();
	const int n = int(s.size());
	if (n < 2) return 0;

	Real radius = settings_.selfCollisionRadius;
	if (radius <= 0) {
		Real shortest = std::numeric_limits<Real>::max();
		for (const Spring& sp : system_.springs())
			if (sp.kind == SpringKind::Structural) shortest = std::min(shortest, sp.restLength);
		radius = shortest < std::numeric_limits<Real>::max() ? shortest * Real(0.5) : Real(0.05);
	}
	const Real inv = 1 / radius;

	// Counting-sort particles into a hashed uniform grid.
	std::size_t tableSize = 1;
	while (tableSize < std::size_t(2 * n)) tableSize <<= 1;
	const std::size_t mask = tableSize - 1;
	// Unsigned arithmetic: wrap-around is well defined (signed overflow is not).
	auto cellHash = [mask](std::int64_t ix, std::int64_t iy, std::int64_t iz) {
		const std::uint64_t h = (std::uint64_t(ix) * 73856093u) ^ (std::uint64_t(iy) * 19349663u) ^ (std::uint64_t(iz) * 83492791u);
		return std::size_t(h & mask);
	};
	auto coord = [inv](Real v) { return std::int64_t(std::floor(v * inv)); };

	cellStart_.assign(tableSize + 1, 0);
	cellEntries_.resize(n);
	cellOf_.resize(n);
	for (int i = 0; i < n; ++i) {
		cellOf_[i] = int(cellHash(coord(s.x[i].x), coord(s.x[i].y), coord(s.x[i].z)));
		++cellStart_[cellOf_[i] + 1];
	}
	for (std::size_t c = 0; c < tableSize; ++c) cellStart_[c + 1] += cellStart_[c];
	{
		std::vector<int> fill(cellStart_.begin(), cellStart_.end() - 1);
		for (int i = 0; i < n; ++i) cellEntries_[fill[cellOf_[i]]++] = i;
	}

	int contacts = 0;
	const Real r2 = radius * radius;
	for (int i = 0; i < n; ++i) {
		const std::int64_t cx = coord(s.x[i].x), cy = coord(s.x[i].y), cz = coord(s.x[i].z);
		// Collect the distinct buckets of the 27 neighbouring cells (hash collisions can repeat them).
		std::size_t buckets[27];
		int bucketCount = 0;
		for (int dx = -1; dx <= 1; ++dx)
			for (int dy = -1; dy <= 1; ++dy)
				for (int dz = -1; dz <= 1; ++dz) {
					const std::size_t b = cellHash(cx + dx, cy + dy, cz + dz);
					if (std::find(buckets, buckets + bucketCount, b) == buckets + bucketCount) buckets[bucketCount++] = b;
				}

		for (int bi = 0; bi < bucketCount; ++bi) {
			for (int e = cellStart_[buckets[bi]]; e < cellStart_[buckets[bi] + 1]; ++e) {
				const int j = cellEntries_[e];
				if (j <= i) continue;
				const Real wi = system_.inverseMass(i), wj = system_.inverseMass(j);
				if (wi + wj == 0) continue;
				Vec3 d = s.x[i] - s.x[j];
				const Real dist2 = d.lengthSquared();
				if (dist2 >= r2 || dist2 < Real(1e-20)) continue;
				const Real dist = std::sqrt(dist2);
				const Vec3 nrm = d / dist;
				const Vec3 corr = nrm * ((radius - dist) / (wi + wj));
				s.x[i] += corr * wi;
				s.x[j] -= corr * wj;
				const Real vn = dot(s.v[i] - s.v[j], nrm);
				if (vn < 0) {
					const Vec3 impulse = nrm * (vn / (wi + wj));
					s.v[i] -= impulse * wi;
					s.v[j] += impulse * wj;
				}
				++contacts;
			}
		}
	}
	return contacts;
}

void Simulation::grab(int particle, const Vec3& target) {
	releaseGrab();
	if (particle < 0 || std::size_t(particle) >= system_.particleCount()) return;
	grabbed_ = particle;
	grabTarget_ = target;
	system_.setGrabbed(particle, true);
}

void Simulation::moveGrab(const Vec3& target) {
	if (grabbed_ >= 0) grabTarget_ = target;
}

void Simulation::releaseGrab() {
	if (grabbed_ >= 0) system_.setGrabbed(grabbed_, false);
	grabbed_ = -1;
}

int Simulation::pickParticle(const Vec3& origin, const Vec3& direction, Real maxAngle) const {
	const Vec3 dir = direction.normalized();
	const State& s = system_.state();
	int best = -1;
	Real bestScore = maxAngle;
	for (std::size_t i = 0; i < s.size(); ++i) {
		const Vec3 w = s.x[i] - origin;
		const Real along = dot(w, dir);
		if (along <= 0) continue;
		const Real angle = (w - dir * along).length() / along;
		if (angle < bestScore) {
			bestScore = angle;
			best = int(i);
		}
	}
	return best;
}

} // namespace fabric
