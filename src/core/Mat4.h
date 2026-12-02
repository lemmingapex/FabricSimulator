/**
 * @file Mat4.h
 * Header-only 4x4 matrix for cameras and rendering transforms.
 *
 * Conventions match OpenGL: column vectors (p' = M p), right-handed coordinates,
 * column-major storage (toFloats() can be passed straight to glLoadMatrixf), and
 * a projection that maps the view frustum to normalised device coordinates [-1, 1]^3.
 */
#ifndef FABRIC_MAT4_H
#define FABRIC_MAT4_H

#include "Vec3.h"

#include <array>
#include <cmath>

namespace fabric {

struct Mat4 {
	/// Column-major: element (row r, column c) is m[c * 4 + r].
	std::array<Real, 16> m{};

	Real& operator()(int row, int col) { return m[col * 4 + row]; }
	Real operator()(int row, int col) const { return m[col * 4 + row]; }

	// ---- Construction ----------------------------------------------------------------

	static Mat4 identity() {
		Mat4 r;
		r(0, 0) = r(1, 1) = r(2, 2) = r(3, 3) = 1;
		return r;
	}

	static Mat4 translation(const Vec3& t) {
		Mat4 r = identity();
		r(0, 3) = t.x;
		r(1, 3) = t.y;
		r(2, 3) = t.z;
		return r;
	}

	static Mat4 scale(const Vec3& s) {
		Mat4 r = identity();
		r(0, 0) = s.x;
		r(1, 1) = s.y;
		r(2, 2) = s.z;
		return r;
	}

	/// Right-handed rotation by `radians` about `axis` (normalised internally).
	static Mat4 rotation(const Vec3& axis, Real radians) {
		const Vec3 a = axis.normalized();
		const Real c = std::cos(radians), s = std::sin(radians), t = 1 - c;
		Mat4 r = identity();
		r(0, 0) = t * a.x * a.x + c;
		r(0, 1) = t * a.x * a.y - s * a.z;
		r(0, 2) = t * a.x * a.z + s * a.y;
		r(1, 0) = t * a.x * a.y + s * a.z;
		r(1, 1) = t * a.y * a.y + c;
		r(1, 2) = t * a.y * a.z - s * a.x;
		r(2, 0) = t * a.x * a.z - s * a.y;
		r(2, 1) = t * a.y * a.z + s * a.x;
		r(2, 2) = t * a.z * a.z + c;
		return r;
	}
	static Mat4 rotationX(Real radians) { return rotation(Vec3{1, 0, 0}, radians); }
	static Mat4 rotationY(Real radians) { return rotation(Vec3{0, 1, 0}, radians); }
	static Mat4 rotationZ(Real radians) { return rotation(Vec3{0, 0, 1}, radians); }

	/// View matrix placing the eye at `eye` looking at `center` (as gluLookAt).
	static Mat4 lookAt(const Vec3& eye, const Vec3& center, const Vec3& up) {
		const Vec3 f = (center - eye).normalized();
		const Vec3 s = cross(f, up).normalized();
		const Vec3 u = cross(s, f);
		Mat4 r = identity();
		r(0, 0) = s.x;  r(0, 1) = s.y;  r(0, 2) = s.z;  r(0, 3) = -dot(s, eye);
		r(1, 0) = u.x;  r(1, 1) = u.y;  r(1, 2) = u.z;  r(1, 3) = -dot(u, eye);
		r(2, 0) = -f.x; r(2, 1) = -f.y; r(2, 2) = -f.z; r(2, 3) = dot(f, eye);
		return r;
	}

	/// Perspective projection (as gluPerspective); fovY in radians.
	static Mat4 perspective(Real fovY, Real aspect, Real zNear, Real zFar) {
		const Real f = 1 / std::tan(fovY / 2);
		Mat4 r;
		r(0, 0) = f / aspect;
		r(1, 1) = f;
		r(2, 2) = (zFar + zNear) / (zNear - zFar);
		r(2, 3) = 2 * zFar * zNear / (zNear - zFar);
		r(3, 2) = -1;
		return r;
	}

	// ---- Operations --------------------------------------------------------------------

	Mat4 operator*(const Mat4& o) const {
		Mat4 r;
		for (int row = 0; row < 4; ++row)
			for (int col = 0; col < 4; ++col) {
				Real sum = 0;
				for (int k = 0; k < 4; ++k) sum += (*this)(row, k) * o(k, col);
				r(row, col) = sum;
			}
		return r;
	}

	/// Transforms a point (w = 1) and divides by the resulting w.
	Vec3 transformPoint(const Vec3& p) const {
		const Real x = (*this)(0, 0) * p.x + (*this)(0, 1) * p.y + (*this)(0, 2) * p.z + (*this)(0, 3);
		const Real y = (*this)(1, 0) * p.x + (*this)(1, 1) * p.y + (*this)(1, 2) * p.z + (*this)(1, 3);
		const Real z = (*this)(2, 0) * p.x + (*this)(2, 1) * p.y + (*this)(2, 2) * p.z + (*this)(2, 3);
		const Real w = (*this)(3, 0) * p.x + (*this)(3, 1) * p.y + (*this)(3, 2) * p.z + (*this)(3, 3);
		return Vec3{x, y, z} / w;
	}

	/// Transforms a direction (w = 0): no translation, no perspective divide.
	Vec3 transformDirection(const Vec3& d) const {
		return {(*this)(0, 0) * d.x + (*this)(0, 1) * d.y + (*this)(0, 2) * d.z,
		        (*this)(1, 0) * d.x + (*this)(1, 1) * d.y + (*this)(1, 2) * d.z,
		        (*this)(2, 0) * d.x + (*this)(2, 1) * d.y + (*this)(2, 2) * d.z};
	}

	/// Row `i` of the upper-left 3x3 block (e.g. a camera's right/up/back axes for a rotation).
	Vec3 row3(int i) const { return {(*this)(i, 0), (*this)(i, 1), (*this)(i, 2)}; }

	Mat4 transposed() const {
		Mat4 r;
		for (int row = 0; row < 4; ++row)
			for (int col = 0; col < 4; ++col) r(row, col) = (*this)(col, row);
		return r;
	}

	/// General inverse by cofactor expansion. Returns identity if the matrix is singular.
	Mat4 inverse() const {
		const std::array<Real, 16>& a = m;
		std::array<Real, 16> inv{};
		inv[0] = a[5] * a[10] * a[15] - a[5] * a[11] * a[14] - a[9] * a[6] * a[15] + a[9] * a[7] * a[14] +
		         a[13] * a[6] * a[11] - a[13] * a[7] * a[10];
		inv[4] = -a[4] * a[10] * a[15] + a[4] * a[11] * a[14] + a[8] * a[6] * a[15] - a[8] * a[7] * a[14] -
		         a[12] * a[6] * a[11] + a[12] * a[7] * a[10];
		inv[8] = a[4] * a[9] * a[15] - a[4] * a[11] * a[13] - a[8] * a[5] * a[15] + a[8] * a[7] * a[13] +
		         a[12] * a[5] * a[11] - a[12] * a[7] * a[9];
		inv[12] = -a[4] * a[9] * a[14] + a[4] * a[10] * a[13] + a[8] * a[5] * a[14] - a[8] * a[6] * a[13] -
		          a[12] * a[5] * a[10] + a[12] * a[6] * a[9];
		inv[1] = -a[1] * a[10] * a[15] + a[1] * a[11] * a[14] + a[9] * a[2] * a[15] - a[9] * a[3] * a[14] -
		         a[13] * a[2] * a[11] + a[13] * a[3] * a[10];
		inv[5] = a[0] * a[10] * a[15] - a[0] * a[11] * a[14] - a[8] * a[2] * a[15] + a[8] * a[3] * a[14] +
		         a[12] * a[2] * a[11] - a[12] * a[3] * a[10];
		inv[9] = -a[0] * a[9] * a[15] + a[0] * a[11] * a[13] + a[8] * a[1] * a[15] - a[8] * a[3] * a[13] -
		         a[12] * a[1] * a[11] + a[12] * a[3] * a[9];
		inv[13] = a[0] * a[9] * a[14] - a[0] * a[10] * a[13] - a[8] * a[1] * a[14] + a[8] * a[2] * a[13] +
		          a[12] * a[1] * a[10] - a[12] * a[2] * a[9];
		inv[2] = a[1] * a[6] * a[15] - a[1] * a[7] * a[14] - a[5] * a[2] * a[15] + a[5] * a[3] * a[14] +
		         a[13] * a[2] * a[7] - a[13] * a[3] * a[6];
		inv[6] = -a[0] * a[6] * a[15] + a[0] * a[7] * a[14] + a[4] * a[2] * a[15] - a[4] * a[3] * a[14] -
		         a[12] * a[2] * a[7] + a[12] * a[3] * a[6];
		inv[10] = a[0] * a[5] * a[15] - a[0] * a[7] * a[13] - a[4] * a[1] * a[15] + a[4] * a[3] * a[13] +
		          a[12] * a[1] * a[7] - a[12] * a[3] * a[5];
		inv[14] = -a[0] * a[5] * a[14] + a[0] * a[6] * a[13] + a[4] * a[1] * a[14] - a[4] * a[2] * a[13] -
		          a[12] * a[1] * a[6] + a[12] * a[2] * a[5];
		inv[3] = -a[1] * a[6] * a[11] + a[1] * a[7] * a[10] + a[5] * a[2] * a[11] - a[5] * a[3] * a[10] -
		         a[9] * a[2] * a[7] + a[9] * a[3] * a[6];
		inv[7] = a[0] * a[6] * a[11] - a[0] * a[7] * a[10] - a[4] * a[2] * a[11] + a[4] * a[3] * a[10] +
		         a[8] * a[2] * a[7] - a[8] * a[3] * a[6];
		inv[11] = -a[0] * a[5] * a[11] + a[0] * a[7] * a[9] + a[4] * a[1] * a[11] - a[4] * a[3] * a[9] -
		          a[8] * a[1] * a[7] + a[8] * a[3] * a[5];
		inv[15] = a[0] * a[5] * a[10] - a[0] * a[6] * a[9] - a[4] * a[1] * a[10] + a[4] * a[2] * a[9] +
		          a[8] * a[1] * a[6] - a[8] * a[2] * a[5];
		const Real det = a[0] * inv[0] + a[1] * inv[4] + a[2] * inv[8] + a[3] * inv[12];
		if (std::abs(det) < Real(1e-300)) return identity();
		Mat4 r;
		for (int i = 0; i < 16; ++i) r.m[i] = inv[i] / det;
		return r;
	}

	/// Column-major floats for glLoadMatrixf / glMultMatrixf / shader uniforms.
	std::array<float, 16> toFloats() const {
		std::array<float, 16> f{};
		for (int i = 0; i < 16; ++i) f[i] = float(m[i]);
		return f;
	}
};

} // namespace fabric

#endif
