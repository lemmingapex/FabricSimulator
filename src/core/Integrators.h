/**
 * @file Integrators.h
 * Time integrators ("time steppers") for a ParticleSystem.
 *
 * Every integrator advances the system state from t to t+h. They own their
 * scratch buffers so stepping does not allocate after the first step.
 *
 * | Name            | Order | Evals/step | Notes                                         |
 * |-----------------|-------|------------|-----------------------------------------------|
 * | ForwardEuler    | 1     | 1          | Explicit; gains energy, unstable for cloth.   |
 * | SymplecticEuler | 1     | 1          | Semi-implicit; cheap and robust for cloth.    |
 * | Trapezoidal     | 2     | 2          | Explicit trapezoid (Heun's method).           |
 * | Verlet          | 2     | 2          | Velocity Verlet; good energy behaviour.       |
 * | RungeKutta4     | 4     | 4          | Classic RK4; the default.                     |
 * | RK45            | 5(4)  | adaptive   | Dormand-Prince with error-controlled substeps.|
 * | Implicit        | 1     | 1 + CG     | Backward Euler (Baraff & Witkin 1998).        |
 */
#ifndef FABRIC_INTEGRATORS_H
#define FABRIC_INTEGRATORS_H

#include "ParticleSystem.h"

#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace fabric {

class Integrator {
public:
	virtual ~Integrator() = default;

	virtual const char* name() const = 0;
	virtual const char* description() const = 0;

	/// Advances sys.state() from time t to t + h.
	virtual void step(ParticleSystem& sys, double t, Real h) = 0;

	/// Force evaluations used by the most recent step (a cost metric).
	int lastEvaluations() const { return evaluations_; }
	/// Inner iterations of the most recent step (CG iterations, or accepted RK45 substeps).
	int lastIterations() const { return iterations_; }

protected:
	int evaluations_ = 0;
	int iterations_ = 0;
};

class ForwardEuler final : public Integrator {
public:
	const char* name() const override { return "ForwardEuler"; }
	const char* description() const override { return "explicit Euler, 1st order (unstable for stiff cloth)"; }
	void step(ParticleSystem& sys, double t, Real h) override;

private:
	State k_;
};

class SymplecticEuler final : public Integrator {
public:
	const char* name() const override { return "SymplecticEuler"; }
	const char* description() const override { return "semi-implicit Euler, 1st order, symplectic"; }
	void step(ParticleSystem& sys, double t, Real h) override;

private:
	std::vector<Vec3> a_;
};

class Trapezoidal final : public Integrator {
public:
	const char* name() const override { return "Trapezoidal"; }
	const char* description() const override { return "explicit trapezoid (Heun), 2nd order"; }
	void step(ParticleSystem& sys, double t, Real h) override;

private:
	State f0_, f1_, tmp_;
};

class VelocityVerlet final : public Integrator {
public:
	const char* name() const override { return "Verlet"; }
	const char* description() const override { return "velocity Verlet, 2nd order"; }
	void step(ParticleSystem& sys, double t, Real h) override;

private:
	std::vector<Vec3> a0_, a1_;
	State tmp_;
};

class RungeKutta4 final : public Integrator {
public:
	const char* name() const override { return "RungeKutta4"; }
	const char* description() const override { return "classic Runge-Kutta, 4th order"; }
	void step(ParticleSystem& sys, double t, Real h) override;

private:
	State k1_, k2_, k3_, k4_, tmp_;
};

/**
 * Dormand-Prince 5(4) with adaptive substepping. The requested step h is split
 * into as many substeps as the error estimate demands; the substep size is
 * remembered between calls.
 */
class AdaptiveRK45 final : public Integrator {
public:
	const char* name() const override { return "RK45"; }
	const char* description() const override { return "adaptive Dormand-Prince 5(4)"; }
	void step(ParticleSystem& sys, double t, Real h) override;

	Real absoluteTolerance = 1e-4;
	Real relativeTolerance = 1e-4;
	int maxSubsteps = 2000;

private:
	State k_[7];
	State y_, y5_;
	Real substep_ = 0;
};

/**
 * Linearised backward Euler (one Newton step), solved with a matrix-free
 * Jacobi-preconditioned conjugate gradient. Unconditionally stable for the
 * spring and drag terms, so it tolerates time steps far larger than explicit
 * methods. Aerodynamic and wind forces are treated explicitly.
 */
class ImplicitEuler final : public Integrator {
public:
	const char* name() const override { return "Implicit"; }
	const char* description() const override { return "implicit Euler + conjugate gradient (Baraff-Witkin)"; }
	void step(ParticleSystem& sys, double t, Real h) override;

	Real tolerance = 1e-6;
	int maxIterations = 200;

private:
	void multiply(const ParticleSystem& sys, Real h, const std::vector<Vec3>& p, std::vector<Vec3>& out) const;

	std::vector<Vec3> accel_, rhs_, dv_, r_, z_, p_, Ap_, diag_;
	std::vector<SymMat3> blocks_; // per-spring h*D + h^2*K blocks
};

/// Names accepted by makeIntegrator(), in display order.
const std::vector<std::string>& integratorNames();

/**
 * Creates an integrator by case-insensitive name or unique-ish prefix
 * ("F" -> ForwardEuler, "R" -> RungeKutta4, "rk45", "implicit", ...).
 * Returns nullptr for unknown names.
 */
std::unique_ptr<Integrator> makeIntegrator(std::string_view name);

} // namespace fabric

#endif
