#include "Colliders.h"

#include <algorithm>
#include <cmath>

namespace fabric {

namespace {

struct Contact {
	Vec3 point;     ///< Projected position on the surface (+ margin).
	Vec3 normal;    ///< Outward surface normal.
	Vec3 velocity;  ///< Surface velocity at the contact.
};

bool contactSphere(const SphereCollider& c, const Vec3& p, Real margin, Contact& out) {
	const Vec3 d = p - c.center;
	const Real r = c.radius + margin;
	const Real len2 = d.lengthSquared();
	if (len2 >= r * r) return false;
	const Real len = std::sqrt(len2);
	out.normal = len > Real(1e-12) ? d / len : Vec3{0, 1, 0};
	out.point = c.center + out.normal * r;
	out.velocity = c.velocity;
	return true;
}

bool contactPlane(const PlaneCollider& c, const Vec3& p, Real margin, Contact& out) {
	const Vec3 n = c.normal.normalized();
	const Real dist = dot(n, p) - c.offset;
	if (dist >= margin) return false;
	out.normal = n;
	out.point = p + n * (margin - dist);
	out.velocity = Vec3{};
	return true;
}

bool contactBox(const BoxCollider& c, const Vec3& p, Real margin, Contact& out) {
	const Vec3 lo = c.min - Vec3{margin, margin, margin};
	const Vec3 hi = c.max + Vec3{margin, margin, margin};
	if (p.x <= lo.x || p.x >= hi.x || p.y <= lo.y || p.y >= hi.y || p.z <= lo.z || p.z >= hi.z) return false;
	// Exit through the nearest face.
	Real best = p.x - lo.x;
	out.normal = Vec3{-1, 0, 0};
	out.point = Vec3{lo.x, p.y, p.z};
	auto consider = [&](Real depth, Vec3 n, Vec3 q) {
		if (depth < best) {
			best = depth;
			out.normal = n;
			out.point = q;
		}
	};
	consider(hi.x - p.x, {1, 0, 0}, {hi.x, p.y, p.z});
	consider(p.y - lo.y, {0, -1, 0}, {p.x, lo.y, p.z});
	consider(hi.y - p.y, {0, 1, 0}, {p.x, hi.y, p.z});
	consider(p.z - lo.z, {0, 0, -1}, {p.x, p.y, lo.z});
	consider(hi.z - p.z, {0, 0, 1}, {p.x, p.y, hi.z});
	out.velocity = Vec3{};
	return true;
}

bool findContact(const Collider& c, const Vec3& p, Real margin, Contact& out) {
	if (auto s = std::get_if<SphereCollider>(&c)) return contactSphere(*s, p, margin, out);
	if (auto pl = std::get_if<PlaneCollider>(&c)) return contactPlane(*pl, p, margin, out);
	return contactBox(std::get<BoxCollider>(c), p, margin, out);
}

} // namespace

int resolveCollisions(ParticleSystem& sys, std::vector<Collider>& colliders, const CollisionSettings& settings) {
	if (colliders.empty()) return 0;
	State& s = sys.state();
	int contacts = 0;
	for (std::size_t i = 0; i < s.size(); ++i) {
		if (sys.isKinematic(int(i))) continue;
		for (const Collider& c : colliders) {
			Contact contact;
			if (!findContact(c, s.x[i], settings.margin, contact)) continue;
			++contacts;
			s.x[i] = contact.point;

			// Velocity response relative to the (possibly moving) surface.
			const Vec3 rel = s.v[i] - contact.velocity;
			const Real vn = dot(rel, contact.normal);
			if (vn < 0) {
				const Vec3 normalPart = contact.normal * vn;
				Vec3 tangent = rel - normalPart;
				// Coulomb friction: tangential speed reduced by mu * |normal impulse|, never reversed.
				const Real tLen = tangent.length();
				if (tLen > Real(1e-12)) tangent *= std::max(Real(0), 1 - settings.friction * (-vn) / tLen);
				s.v[i] = contact.velocity + tangent;
			}
		}
	}
	return contacts;
}

Real signedDistance(const Collider& c, const Vec3& p) {
	if (auto s = std::get_if<SphereCollider>(&c)) return distance(p, s->center) - s->radius;
	if (auto pl = std::get_if<PlaneCollider>(&c)) return dot(pl->normal.normalized(), p) - pl->offset;
	const BoxCollider& b = std::get<BoxCollider>(c);
	const Vec3 center = (b.min + b.max) * Real(0.5);
	const Vec3 half = (b.max - b.min) * Real(0.5);
	const Vec3 q{std::abs(p.x - center.x) - half.x, std::abs(p.y - center.y) - half.y, std::abs(p.z - center.z) - half.z};
	const Vec3 outside{std::max(q.x, Real(0)), std::max(q.y, Real(0)), std::max(q.z, Real(0))};
	return outside.length() + std::min(std::max({q.x, q.y, q.z}), Real(0));
}

} // namespace fabric
