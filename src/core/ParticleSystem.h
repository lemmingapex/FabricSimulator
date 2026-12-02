/**
 * @file ParticleSystem.h
 * Mass-spring particle system: particles, springs, triangles and force evaluation.
 *
 * This is the physical model. It knows nothing about time stepping (see
 * Integrators.h), collisions or scene setup (see Simulation.h / Scenarios.h),
 * or rendering. It never allocates during force evaluation once buffers are warm.
 */
#ifndef FABRIC_PARTICLE_SYSTEM_H
#define FABRIC_PARTICLE_SYSTEM_H

#include "Vec3.h"

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace fabric {

/// Classic cloth spring roles (Provot 1995).
enum class SpringKind : std::uint8_t {
	Structural, ///< Direct grid neighbours: resists stretching.
	Shear,      ///< Diagonal neighbours: resists in-plane shearing.
	Bend        ///< Two-apart neighbours ("flexion"): resists folding.
};

const char* toString(SpringKind kind);

struct Spring {
	int a = 0;
	int b = 0;
	Real restLength = 1;
	Real stiffness = 1;  ///< Hooke constant k.
	Real damping = 0;    ///< Dashpot constant along the spring axis.
	SpringKind kind = SpringKind::Structural;
	bool broken = false; ///< Broken springs exert no force (tearing).
};

struct Triangle {
	int a = 0, b = 0, c = 0;
	bool torn = false; ///< Torn triangles are not rendered and feel no aerodynamic force.
};

/// Positions and velocities of every particle. Also used to hold derivatives (dx/dt, dv/dt).
struct State {
	std::vector<Vec3> x;
	std::vector<Vec3> v;

	std::size_t size() const { return x.size(); }
	void resize(std::size_t n) { x.resize(n); v.resize(n); }
};

/**
 * Smooth, deterministic wind field. Gusts are a sum of travelling sine waves so
 * the field is continuous in space and time; this keeps higher-order
 * integrators accurate (random per-evaluation noise does not).
 */
struct WindSettings {
	bool enabled = false;
	Vec3 direction{-1.0, 0.25, -2.0};
	Real strength = 2.0;   ///< Mean air speed.
	Real gustiness = 0.6;  ///< Relative amplitude of gusts in [0, 1+].
	Real phase = 0;        ///< Seed-derived phase so different seeds give different gusts.
};

struct ForceSettings {
	Vec3 gravity{0, -9.81, 0}; ///< Acceleration due to gravity (m/s^2).
	Real airDrag = 0;          ///< Linear drag: F = -c (v - v_air).
	Real aerodynamic = 0;     ///< Surface drag/lift on triangles along their normal.
	WindSettings wind;
};

class ParticleSystem {
public:
	// ---- Construction -----------------------------------------------------

	/// Adds a particle and returns its index. Pinned particles are kinematic: forces never move them.
	int addParticle(const Vec3& position, Real mass = 1, bool pinned = false);

	/// Adds a spring. A negative rest length means "use the current distance".
	int addSpring(int a, int b, Real stiffness, SpringKind kind = SpringKind::Structural,
	              Real damping = 0, Real restLength = -1);

	int addTriangle(int a, int b, int c);

	void reserve(std::size_t particles, std::size_t springs, std::size_t triangles);

	// ---- Accessors ----------------------------------------------------------

	std::size_t particleCount() const { return state_.size(); }
	const State& state() const { return state_; }
	State& state() { return state_; }

	Real mass(int i) const { return mass_[i]; }
	/// Effective inverse mass: 0 for kinematic (pinned or grabbed) particles.
	Real inverseMass(int i) const { return invMass_[i]; }

	bool isPinned(int i) const { return pinned_[i] != 0; }
	void setPinned(int i, bool pinned);
	/// Grabbed particles are temporarily kinematic (driven by the mouse).
	bool isGrabbed(int i) const { return grabbed_[i] != 0; }
	void setGrabbed(int i, bool grabbed);
	bool isKinematic(int i) const { return invMass_[i] == 0; }

	/// Position a pinned particle was created at (before any driver motion).
	const Vec3& anchor(int i) const { return anchor_[i]; }

	const std::vector<Spring>& springs() const { return springs_; }
	std::vector<Spring>& springs() { return springs_; }
	const std::vector<Triangle>& triangles() const { return triangles_; }

	ForceSettings& forces() { return forces_; }
	const ForceSettings& forces() const { return forces_; }

	// ---- Dynamics -----------------------------------------------------------

	/// Air velocity at a point in space and time (zero when wind is disabled).
	Vec3 windVelocity(const Vec3& p, double t) const;

	/**
	 * Evaluates the acceleration of every particle for the given state.
	 * Kinematic particles always get zero acceleration.
	 * @param accel resized to particleCount(); no allocation once sized.
	 */
	void computeAccelerations(const State& s, double t, std::vector<Vec3>& accel) const;

	/// First-order form: out.x = dx/dt = v, out.v = dv/dt = a.
	void evalDerivative(const State& s, double t, State& out) const;

	// ---- Diagnostics ----------------------------------------------------------

	Real kineticEnergy() const;
	/// Gravitational (relative to the origin) plus elastic potential energy.
	Real potentialEnergy() const;
	Real totalEnergy() const { return kineticEnergy() + potentialEnergy(); }

	/// Relative elongation (|d|/L - 1) of a spring in the current state.
	Real strain(const Spring& s) const;
	Real maxStrain() const;

	/// Area-weighted vertex normals of the current state (only intact triangles contribute).
	void computeVertexNormals(std::vector<Vec3>& normals) const;

	// ---- Topology changes -------------------------------------------------------

	/// Breaks a spring and tears every triangle sharing that edge. Returns triangles torn.
	int breakSpring(int springIndex);
	int brokenSpringCount() const { return brokenSprings_; }
	/// Increments whenever triangles are torn, so renderers know to rebuild index buffers.
	std::uint64_t topologyVersion() const { return topologyVersion_; }

private:
	void ensureEdgeMap();

	State state_;
	std::vector<Real> mass_;
	std::vector<Real> invMass_;
	std::vector<std::uint8_t> pinned_;
	std::vector<std::uint8_t> grabbed_;
	std::vector<Vec3> anchor_;
	std::vector<Spring> springs_;
	std::vector<Triangle> triangles_;
	ForceSettings forces_;

	// Sorted (edgeKey, triangle) pairs, built lazily the first time a spring breaks.
	std::vector<std::pair<std::uint64_t, int>> edgeMap_;
	bool edgeMapValid_ = false;
	int brokenSprings_ = 0;
	std::uint64_t topologyVersion_ = 0;
};

} // namespace fabric

#endif
