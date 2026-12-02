/**
 * @file Colliders.h
 * Static and animated collision primitives.
 *
 * Collisions are resolved after each integration step by projecting particles
 * out of the primitive (plus a thickness margin) and removing the inward
 * relative velocity, with Coulomb-style friction on the tangential part.
 */
#ifndef FABRIC_COLLIDERS_H
#define FABRIC_COLLIDERS_H

#include "ParticleSystem.h"

#include <functional>
#include <variant>
#include <vector>

namespace fabric {

struct SphereCollider {
	Vec3 center;
	Real radius = 1;
	/// Optional animation: center as a function of time. Velocity is derived by finite differences.
	std::function<Vec3(double)> path;
	Vec3 velocity; ///< Updated by Simulation for animated spheres.
};

/// Infinite plane { p : dot(normal, p) = offset }; the solid side is dot(normal, p) < offset.
struct PlaneCollider {
	Vec3 normal{0, 1, 0};
	Real offset = 0;
};

/// Axis-aligned solid box.
struct BoxCollider {
	Vec3 min;
	Vec3 max;
};

using Collider = std::variant<SphereCollider, PlaneCollider, BoxCollider>;

struct CollisionSettings {
	Real margin = 0.02;   ///< Extra thickness so the rendered surface does not cut into primitives.
	Real friction = 0.3;  ///< Coulomb friction coefficient for tangential velocity.
};

/**
 * Pushes every dynamic particle out of every collider and fixes up its velocity.
 * @return number of particle contacts resolved.
 */
int resolveCollisions(ParticleSystem& sys, std::vector<Collider>& colliders, const CollisionSettings& settings);

/// Signed distance from p to the collider surface (negative inside). Useful for tests and tools.
Real signedDistance(const Collider& c, const Vec3& p);

} // namespace fabric

#endif
