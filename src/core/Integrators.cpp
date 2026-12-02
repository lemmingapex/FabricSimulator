#include "Integrators.h"

#include <algorithm>
#include <cctype>
#include <cmath>

namespace fabric {

namespace {

/// out = base + h * k  (component-wise over positions and velocities)
void axpy(State& out, const State& base, const State& k, Real h) {
	const std::size_t n = base.size();
	out.resize(n);
	for (std::size_t i = 0; i < n; ++i) {
		out.x[i] = base.x[i] + k.x[i] * h;
		out.v[i] = base.v[i] + k.v[i] * h;
	}
}

Real dotAll(const std::vector<Vec3>& a, const std::vector<Vec3>& b) {
	Real s = 0;
	for (std::size_t i = 0; i < a.size(); ++i) s += dot(a[i], b[i]);
	return s;
}

} // namespace

// ---- Forward Euler ------------------------------------------------------------

void ForwardEuler::step(ParticleSystem& sys, double t, Real h) {
	State& s = sys.state();
	sys.evalDerivative(s, t, k_);
	for (std::size_t i = 0; i < s.size(); ++i) {
		s.x[i] += k_.x[i] * h;
		s.v[i] += k_.v[i] * h;
	}
	evaluations_ = 1;
	iterations_ = 1;
}

// ---- Symplectic (semi-implicit) Euler ----------------------------------------

void SymplecticEuler::step(ParticleSystem& sys, double t, Real h) {
	State& s = sys.state();
	sys.computeAccelerations(s, t, a_);
	for (std::size_t i = 0; i < s.size(); ++i) {
		s.v[i] += a_[i] * h;
		s.x[i] += s.v[i] * h; // uses the *new* velocity
	}
	evaluations_ = 1;
	iterations_ = 1;
}

// ---- Trapezoidal (Heun) --------------------------------------------------------

void Trapezoidal::step(ParticleSystem& sys, double t, Real h) {
	State& s = sys.state();
	sys.evalDerivative(s, t, f0_);
	axpy(tmp_, s, f0_, h);
	sys.evalDerivative(tmp_, t + h, f1_);
	const Real half = h / 2;
	for (std::size_t i = 0; i < s.size(); ++i) {
		s.x[i] += (f0_.x[i] + f1_.x[i]) * half;
		s.v[i] += (f0_.v[i] + f1_.v[i]) * half;
	}
	evaluations_ = 2;
	iterations_ = 1;
}

// ---- Velocity Verlet ---------------------------------------------------------------

void VelocityVerlet::step(ParticleSystem& sys, double t, Real h) {
	State& s = sys.state();
	const std::size_t n = s.size();
	sys.computeAccelerations(s, t, a0_);

	// Drift positions with the current acceleration; predict velocity for velocity-dependent forces.
	tmp_.resize(n);
	for (std::size_t i = 0; i < n; ++i) {
		tmp_.x[i] = s.x[i] + s.v[i] * h + a0_[i] * (h * h / 2);
		tmp_.v[i] = s.v[i] + a0_[i] * h;
	}
	sys.computeAccelerations(tmp_, t + h, a1_);

	for (std::size_t i = 0; i < n; ++i) {
		s.x[i] = tmp_.x[i];
		s.v[i] += (a0_[i] + a1_[i]) * (h / 2);
	}
	evaluations_ = 2;
	iterations_ = 1;
}

// ---- Runge-Kutta 4 -------------------------------------------------------------------

void RungeKutta4::step(ParticleSystem& sys, double t, Real h) {
	State& s = sys.state();
	sys.evalDerivative(s, t, k1_);
	axpy(tmp_, s, k1_, h / 2);
	sys.evalDerivative(tmp_, t + h / 2, k2_);
	axpy(tmp_, s, k2_, h / 2);
	sys.evalDerivative(tmp_, t + h / 2, k3_);
	axpy(tmp_, s, k3_, h);
	sys.evalDerivative(tmp_, t + h, k4_);

	const Real w = h / 6;
	for (std::size_t i = 0; i < s.size(); ++i) {
		s.x[i] += (k1_.x[i] + (k2_.x[i] + k3_.x[i]) * 2 + k4_.x[i]) * w;
		s.v[i] += (k1_.v[i] + (k2_.v[i] + k3_.v[i]) * 2 + k4_.v[i]) * w;
	}
	evaluations_ = 4;
	iterations_ = 1;
}

// ---- Adaptive Dormand-Prince 5(4) -----------------------------------------------------

namespace {

// Butcher tableau (Dormand & Prince 1980).
constexpr Real C[7] = {0, 1.0 / 5, 3.0 / 10, 4.0 / 5, 8.0 / 9, 1, 1};
constexpr Real A[7][6] = {
	{0, 0, 0, 0, 0, 0},
	{1.0 / 5, 0, 0, 0, 0, 0},
	{3.0 / 40, 9.0 / 40, 0, 0, 0, 0},
	{44.0 / 45, -56.0 / 15, 32.0 / 9, 0, 0, 0},
	{19372.0 / 6561, -25360.0 / 2187, 64448.0 / 6561, -212.0 / 729, 0, 0},
	{9017.0 / 3168, -355.0 / 33, 46732.0 / 5247, 49.0 / 176, -5103.0 / 18656, 0},
	{35.0 / 384, 0, 500.0 / 1113, 125.0 / 192, -2187.0 / 6784, 11.0 / 84},
};
// 5th-order weights are A[6]; E = b5 - b4 gives the embedded error estimate.
constexpr Real E[7] = {71.0 / 57600, 0, -71.0 / 16695, 71.0 / 1920, -17253.0 / 339200, 22.0 / 525, -1.0 / 40};

} // namespace

void AdaptiveRK45::step(ParticleSystem& sys, double t, Real h) {
	State& s = sys.state();
	const std::size_t n = s.size();
	for (State& k : k_) k.resize(n);
	y_.resize(n);
	y5_.resize(n);

	evaluations_ = 0;
	iterations_ = 0;
	if (substep_ <= 0 || substep_ > h) substep_ = h;

	Real done = 0;
	double time = t;
	bool haveK1 = false; // FSAL: k7 of an accepted step is k1 of the next
	int attempts = 0;

	while (done < h) {
		// Out of budget: finish the interval in one (unchecked) step rather than silently stopping short.
		const bool force = ++attempts > maxSubsteps;
		Real dt = force ? h - done : std::min(substep_, h - done);
		// Avoid a tiny sliver at the end of the interval.
		if (h - done - dt < dt * 1e-3) dt = h - done;

		if (!haveK1) {
			sys.evalDerivative(s, time, k_[0]);
			++evaluations_;
		}
		for (int stage = 1; stage < 7; ++stage) {
			State& y = (stage == 6) ? y5_ : y_;
			for (std::size_t i = 0; i < n; ++i) {
				Vec3 dx = k_[0].x[i] * A[stage][0];
				Vec3 dv = k_[0].v[i] * A[stage][0];
				for (int j = 1; j < stage; ++j) {
					dx += k_[j].x[i] * A[stage][j];
					dv += k_[j].v[i] * A[stage][j];
				}
				y.x[i] = s.x[i] + dx * dt;
				y.v[i] = s.v[i] + dv * dt;
			}
			sys.evalDerivative(y, time + C[stage] * dt, k_[stage]);
			++evaluations_;
		}

		// Error estimate (max norm scaled by mixed absolute/relative tolerance).
		Real err = 0;
		for (std::size_t i = 0; i < n; ++i) {
			Vec3 ex = k_[0].x[i] * E[0], ev = k_[0].v[i] * E[0];
			for (int j = 2; j < 7; ++j) {
				ex += k_[j].x[i] * E[j];
				ev += k_[j].v[i] * E[j];
			}
			for (int c = 0; c < 3; ++c) {
				const Real sx = absoluteTolerance + relativeTolerance * std::max(std::abs(s.x[i][c]), std::abs(y5_.x[i][c]));
				const Real sv = absoluteTolerance + relativeTolerance * std::max(std::abs(s.v[i][c]), std::abs(y5_.v[i][c]));
				err = std::max(err, std::abs(ex[c] * dt) / sx);
				err = std::max(err, std::abs(ev[c] * dt) / sv);
			}
		}
		if (!std::isfinite(err)) err = 1e10;

		const Real factor = err > 0 ? std::clamp(Real(0.9) * std::pow(err, Real(-0.2)), Real(0.2), Real(5)) : Real(5);
		if (err <= 1 || force) {
			std::swap(s.x, y5_.x);
			std::swap(s.v, y5_.v);
			std::swap(k_[0], k_[6]); // FSAL
			haveK1 = true;
			done = (dt >= h - done) ? h : done + dt; // land exactly on h
			time += dt;
			++iterations_;
			substep_ = std::min(dt * factor, h);
		} else {
			substep_ = dt * factor;
			haveK1 = true; // k1 still valid: the state did not change
		}
	}
}

// ---- Implicit Euler (Baraff-Witkin) ---------------------------------------------------

void ImplicitEuler::multiply(const ParticleSystem& sys, Real h, const std::vector<Vec3>& p,
                             std::vector<Vec3>& out) const {
	const std::size_t n = p.size();
	const Real dragTerm = h * sys.forces().airDrag;
	for (std::size_t i = 0; i < n; ++i) out[i] = p[i] * (sys.mass(int(i)) + dragTerm);

	const auto& springs = sys.springs();
	for (std::size_t s = 0; s < springs.size(); ++s) {
		const Spring& sp = springs[s];
		if (sp.broken) continue;
		const Vec3 q = blocks_[s] * (p[sp.a] - p[sp.b]);
		out[sp.a] += q;
		out[sp.b] -= q;
	}
	// Filter: kinematic particles are constrained to dv = 0.
	for (std::size_t i = 0; i < n; ++i)
		if (sys.isKinematic(int(i))) out[i] = Vec3{};
}

void ImplicitEuler::step(ParticleSystem& sys, double t, Real h) {
	State& s = sys.state();
	const std::size_t n = s.size();
	const auto& springs = sys.springs();

	accel_.resize(n);
	rhs_.resize(n);
	r_.resize(n);
	z_.resize(n);
	p_.resize(n);
	Ap_.resize(n);
	diag_.resize(n);
	blocks_.resize(springs.size());
	if (dv_.size() != n) dv_.assign(n, Vec3{}); // warm start from the previous solution otherwise

	sys.computeAccelerations(s, t, accel_);
	evaluations_ = 1;

	// rhs = h * (f0 + h * K v0);  A = M - h D - h^2 K, stored as per-spring blocks S = h*kd*nn^T + h^2*K'.
	const Real dragTerm = h * sys.forces().airDrag;
	for (std::size_t i = 0; i < n; ++i) {
		rhs_[i] = accel_[i] * (sys.mass(int(i)) * h);
		const Real d = sys.mass(int(i)) + dragTerm;
		diag_[i] = Vec3{d, d, d};
	}
	for (std::size_t si = 0; si < springs.size(); ++si) {
		const Spring& sp = springs[si];
		if (sp.broken) continue;
		const Vec3 d = s.x[sp.a] - s.x[sp.b];
		const Real len = d.length();
		if (len < Real(1e-12)) {
			blocks_[si] = SymMat3{};
			continue;
		}
		const Vec3 nrm = d / len;
		const SymMat3 nn = SymMat3::outer(nrm);
		// Clamp the geometric term to keep the system positive definite under compression.
		const Real alpha = std::max(Real(0), 1 - sp.restLength / len);
		const SymMat3 K = (nn + (SymMat3::identity() + nn * Real(-1)) * alpha) * sp.stiffness; // = -dF/dx (PSD)
		const SymMat3 S = nn * (h * sp.damping) + K * (h * h);
		blocks_[si] = S;

		const Vec3 kv = K * (s.v[sp.a] - s.v[sp.b]);
		rhs_[sp.a] -= kv * (h * h);
		rhs_[sp.b] += kv * (h * h);

		const Vec3 sd{S.xx, S.yy, S.zz};
		diag_[sp.a] += sd;
		diag_[sp.b] += sd;
	}
	for (std::size_t i = 0; i < n; ++i) {
		if (sys.isKinematic(int(i))) {
			rhs_[i] = Vec3{};
			dv_[i] = Vec3{};
		}
		diag_[i] = Vec3{1 / diag_[i].x, 1 / diag_[i].y, 1 / diag_[i].z};
	}

	// Preconditioned conjugate gradient, warm-started from the previous step's dv.
	multiply(sys, h, dv_, Ap_);
	for (std::size_t i = 0; i < n; ++i) r_[i] = rhs_[i] - Ap_[i];
	const Real bNorm2 = std::max(dotAll(rhs_, rhs_), Real(1e-30));
	auto precondition = [&]() {
		for (std::size_t i = 0; i < n; ++i)
			z_[i] = Vec3{r_[i].x * diag_[i].x, r_[i].y * diag_[i].y, r_[i].z * diag_[i].z};
	};
	precondition();
	p_ = z_;
	Real rz = dotAll(r_, z_);
	int it = 0;
	for (; it < maxIterations; ++it) {
		if (dotAll(r_, r_) <= tolerance * tolerance * bNorm2) break;
		multiply(sys, h, p_, Ap_);
		const Real pAp = dotAll(p_, Ap_);
		if (!(pAp > 0)) break; // numerical breakdown; keep what we have
		const Real alpha = rz / pAp;
		for (std::size_t i = 0; i < n; ++i) {
			dv_[i] += p_[i] * alpha;
			r_[i] -= Ap_[i] * alpha;
		}
		precondition();
		const Real rzNew = dotAll(r_, z_);
		const Real beta = rzNew / rz;
		rz = rzNew;
		for (std::size_t i = 0; i < n; ++i) p_[i] = z_[i] + p_[i] * beta;
	}
	iterations_ = it;

	for (std::size_t i = 0; i < n; ++i) {
		if (!sys.isKinematic(int(i))) s.v[i] += dv_[i];
		s.x[i] += s.v[i] * h;
	}
}

// ---- Factory --------------------------------------------------------------------------

const std::vector<std::string>& integratorNames() {
	static const std::vector<std::string> names = {"RungeKutta4", "SymplecticEuler", "Verlet", "Trapezoidal",
	                                               "ForwardEuler", "RK45", "Implicit"};
	return names;
}

std::unique_ptr<Integrator> makeIntegrator(std::string_view requested) {
	std::string key;
	for (char c : requested) key += char(std::tolower(static_cast<unsigned char>(c)));
	if (key.empty()) return nullptr;

	auto create = [](const std::string& name) -> std::unique_ptr<Integrator> {
		if (name == "RungeKutta4") return std::make_unique<RungeKutta4>();
		if (name == "SymplecticEuler") return std::make_unique<SymplecticEuler>();
		if (name == "Verlet") return std::make_unique<VelocityVerlet>();
		if (name == "Trapezoidal") return std::make_unique<Trapezoidal>();
		if (name == "ForwardEuler") return std::make_unique<ForwardEuler>();
		if (name == "RK45") return std::make_unique<AdaptiveRK45>();
		if (name == "Implicit") return std::make_unique<ImplicitEuler>();
		return nullptr;
	};

	// Aliases for convenience.
	if (key == "rk4" || key == "rungekutta") return create("RungeKutta4");
	if (key == "euler") return create("ForwardEuler");
	if (key == "impliciteuler" || key == "backwardeuler") return create("Implicit");
	if (key == "velocityverlet") return create("Verlet");
	if (key == "dopri" || key == "dormandprince") return create("RK45");

	// Exact (case-insensitive) match, then first prefix match in display order
	// (so single letters work: F, T, R -> RungeKutta4, I, ...).
	for (const std::string& name : integratorNames()) {
		std::string lower;
		for (char c : name) lower += char(std::tolower(static_cast<unsigned char>(c)));
		if (lower == key) return create(name);
	}
	for (const std::string& name : integratorNames()) {
		std::string lower;
		for (char c : name) lower += char(std::tolower(static_cast<unsigned char>(c)));
		if (lower.compare(0, key.size(), key) == 0) return create(name);
	}
	return nullptr;
}

} // namespace fabric
