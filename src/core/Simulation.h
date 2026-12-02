/**
 * @file Simulation.h
 * Ties a ParticleSystem, an Integrator and the scene (colliders, drivers) together
 * and advances them with a fixed time step.
 *
 * One call to step() performs, in order:
 *   1. kinematic targets (pins, sinusoidal driver, mouse grab) and animated colliders
 *   2. integration of the ODE
 *   3. collision projection
 *   4. optional particle self-collision
 *   5. optional tearing of over-stretched springs
 */
#ifndef FABRIC_SIMULATION_H
#define FABRIC_SIMULATION_H

#include "Colliders.h"
#include "Integrators.h"
#include "ParticleSystem.h"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace fabric {

/// Moves every pinned particle sinusoidally (the 's' key).
struct Driver {
	bool enabled = false;
	Vec3 axis{0, 0, 1};
	Real amplitude = 1.3;    ///< Peak displacement.
	Real angularSpeed = 0.87; ///< Radians per second.
};

struct SimulationSettings {
	Real timeStep = 0.04;
	CollisionSettings collision;
	bool tearing = false;
	Real tearStrain = 0.8;             ///< Springs break when stretched beyond (1 + tearStrain) x rest length.
	bool selfCollision = false;
	Real selfCollisionRadius = 0;      ///< 0 = automatic (half the shortest structural rest length).
	Driver driver;
};

/// Rendering hints provided by scenarios; the simulation itself ignores them.
struct SceneHints {
	Vec3 cameraCenter{0, 0, 0};
	Real cameraDistance = 11;
	std::string variantName;      ///< Human-readable variant (e.g. pin style) for the HUD.
};

struct StepStats {
	double milliseconds = 0;
	int evaluations = 0;
	int iterations = 0;
	int contacts = 0;
	int selfContacts = 0;
	int springsBroken = 0;
};

class Simulation {
public:
	Simulation();
	Simulation(Simulation&&) noexcept;
	Simulation& operator=(Simulation&&) noexcept;
	~Simulation();

	ParticleSystem& system() { return system_; }
	const ParticleSystem& system() const { return system_; }
	std::vector<Collider>& colliders() { return colliders_; }
	const std::vector<Collider>& colliders() const { return colliders_; }
	SimulationSettings& settings() { return settings_; }
	const SimulationSettings& settings() const { return settings_; }
	SceneHints& hints() { return hints_; }
	const SceneHints& hints() const { return hints_; }

	void setIntegrator(std::unique_ptr<Integrator> integrator);
	Integrator& integrator() { return *integrator_; }
	const Integrator& integrator() const { return *integrator_; }

	double time() const { return time_; }
	std::uint64_t stepCount() const { return steps_; }

	/// Advances exactly one fixed step of settings().timeStep.
	void step();

	/**
	 * Advances by an amount of simulated time using fixed steps and an accumulator.
	 * Leftover time carries over to the next call. At most maxSteps are taken
	 * (excess time is dropped) so a slow frame cannot spiral.
	 * @return steps taken.
	 */
	int advance(double seconds, int maxSteps = 8);

	/// True once the state has become non-finite (the integrator went unstable).
	bool exploded() const { return exploded_; }

	const StepStats& lastStepStats() const { return stats_; }

	void toggleDriver();

	/**
	 * Scales every spring's stiffness relative to the value the scene built it with (1 = as built).
	 * Stiffer springs oscillate faster, so raising the scale above 1 also shrinks the time step by
	 * the square root of the increase, keeping explicit integrators as stable as the scene was tuned.
	 * Lowering it below 1 leaves the step alone. Non-positive or non-finite scales are ignored.
	 */
	void setStiffnessScale(Real scale);
	Real stiffnessScale() const { return stiffnessScale_; }

	// ---- Mouse interaction: grabbed particles become kinematic and follow a target point.
	void grab(int particle, const Vec3& target);
	void moveGrab(const Vec3& target);
	void releaseGrab();
	int grabbedParticle() const { return grabbed_; }

	/// Index of the particle closest to a ray within maxAngle radians of it, or -1.
	int pickParticle(const Vec3& origin, const Vec3& direction, Real maxAngle = 0.03) const;

private:
	void applyKinematics(Real h);
	int resolveSelfCollisions();
	int applyTearing();
	Vec3 driverOffset(double t) const;

	ParticleSystem system_;
	std::unique_ptr<Integrator> integrator_;
	std::vector<Collider> colliders_;
	SimulationSettings settings_;
	SceneHints hints_;
	StepStats stats_;

	double time_ = 0;
	double accumulator_ = 0;
	std::uint64_t steps_ = 0;
	bool exploded_ = false;

	// Driver phase bookkeeping: toggling freezes the *phase*, so the motion stays
	// centred on the anchors no matter how often it is switched on and off.
	double driverStart_ = 0;
	double driverPhase_ = 0;

	int grabbed_ = -1;
	Vec3 grabTarget_;

	Real stiffnessScale_ = 1;
	std::vector<Real> baseStiffness_; ///< As-built stiffness per spring, captured on first scaling.

	// Self-collision spatial hash buffers.
	std::vector<int> cellStart_, cellEntries_, cellOf_;
};

} // namespace fabric

#endif
