/**
 * @file Vec3.h
 * Header-only 3D vector used by the physics core.
 *
 * The physics core deliberately does not depend on OpenGL or third-party math so that it
 * can be built headless, unit tested, and fully inlined by the compiler.
 */
#ifndef FABRIC_VEC3_H
#define FABRIC_VEC3_H

#include <cmath>
#include <ostream>

namespace fabric {

/// Scalar type used throughout the simulation. Switch to float to trade accuracy for bandwidth.
using Real = double;

struct Vec3 {
	Real x = 0, y = 0, z = 0;

	constexpr Vec3() = default;
	constexpr Vec3(Real X, Real Y, Real Z) : x(X), y(Y), z(Z) {}

	constexpr Real operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
	Real& operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }

	constexpr Vec3 operator-() const { return {-x, -y, -z}; }
	constexpr Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
	constexpr Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
	constexpr Vec3 operator*(Real s) const { return {x * s, y * s, z * s}; }
	constexpr Vec3 operator/(Real s) const { return {x / s, y / s, z / s}; }

	Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
	Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
	Vec3& operator*=(Real s) { x *= s; y *= s; z *= s; return *this; }
	Vec3& operator/=(Real s) { x /= s; y /= s; z /= s; return *this; }

	constexpr bool operator==(const Vec3& o) const { return x == o.x && y == o.y && z == o.z; }
	constexpr bool operator!=(const Vec3& o) const { return !(*this == o); }

	constexpr Real lengthSquared() const { return x * x + y * y + z * z; }
	Real length() const { return std::sqrt(lengthSquared()); }

	/// Returns a unit vector, or zero if the vector is (nearly) zero length.
	Vec3 normalized() const {
		Real l = length();
		return l > Real(1e-12) ? *this / l : Vec3{};
	}

	bool isFinite() const { return std::isfinite(x) && std::isfinite(y) && std::isfinite(z); }
};

constexpr Vec3 operator*(Real s, const Vec3& v) { return v * s; }
constexpr Real dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
constexpr Vec3 cross(const Vec3& a, const Vec3& b) {
	return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline Real length(const Vec3& v) { return v.length(); }
inline Real distance(const Vec3& a, const Vec3& b) { return (a - b).length(); }

inline std::ostream& operator<<(std::ostream& out, const Vec3& v) {
	return out << '(' << v.x << ", " << v.y << ", " << v.z << ')';
}

/**
 * Symmetric 3x3 matrix stored as 6 coefficients. Used for per-spring Jacobian
 * blocks in the implicit solver.
 */
struct SymMat3 {
	Real xx = 0, yy = 0, zz = 0, xy = 0, xz = 0, yz = 0;

	static SymMat3 identity(Real s = 1) { SymMat3 m; m.xx = m.yy = m.zz = s; return m; }

	/// a * n n^T
	static SymMat3 outer(const Vec3& n, Real a = 1) {
		SymMat3 m;
		m.xx = a * n.x * n.x; m.yy = a * n.y * n.y; m.zz = a * n.z * n.z;
		m.xy = a * n.x * n.y; m.xz = a * n.x * n.z; m.yz = a * n.y * n.z;
		return m;
	}

	Vec3 operator*(const Vec3& v) const {
		return {xx * v.x + xy * v.y + xz * v.z,
		        xy * v.x + yy * v.y + yz * v.z,
		        xz * v.x + yz * v.y + zz * v.z};
	}
	SymMat3 operator+(const SymMat3& o) const {
		SymMat3 m;
		m.xx = xx + o.xx; m.yy = yy + o.yy; m.zz = zz + o.zz;
		m.xy = xy + o.xy; m.xz = xz + o.xz; m.yz = yz + o.yz;
		return m;
	}
	SymMat3 operator*(Real s) const {
		SymMat3 m;
		m.xx = xx * s; m.yy = yy * s; m.zz = zz * s;
		m.xy = xy * s; m.xz = xz * s; m.yz = yz * s;
		return m;
	}
};

} // namespace fabric

#endif
