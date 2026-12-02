// 4x4 matrix math used by the camera (projection, view, picking rays).
#include "TestFramework.h"

#include "core/Mat4.h"

#include <cmath>

using namespace fabric;

namespace {

constexpr Real kPi = Real(3.14159265358979323846);

bool near(const Mat4& a, const Mat4& b, Real tol) {
	for (int i = 0; i < 16; ++i)
		if (std::abs(a.m[i] - b.m[i]) > tol) return false;
	return true;
}

/// A typical camera: perspective * lookAt * rotation * translation.
Mat4 sampleViewProjection() {
	const Mat4 rotation = Mat4::rotationX(kPi / 12) * Mat4::rotationY(-kPi / 4);
	const Mat4 view = Mat4::lookAt(Vec3{0, 0, 5}, Vec3{}, Vec3{0, 1, 0}) * rotation * Mat4::translation(Vec3{-1, -2, 0.5});
	return Mat4::perspective(50 * kPi / 180, 1024.0 / 720, 0.1, 1000) * view;
}

} // namespace

TEST(Mat4, IdentityAndProducts) {
	const Mat4 a = Mat4::rotation(Vec3{1, 2, 3}, 0.7) * Mat4::translation(Vec3{4, 5, 6});
	CHECK(near(Mat4::identity() * a, a, 1e-15));
	CHECK(near(a * Mat4::identity(), a, 1e-15));
	const Mat4 b = Mat4::scale(Vec3{2, 3, 4}), c = Mat4::rotationZ(0.3);
	CHECK(near((a * b) * c, a * (b * c), 1e-12)); // associativity
	CHECK(near(a.transposed().transposed(), a, 0));
}

TEST(Mat4, RotationsAreRightHanded) {
	CHECK_VEC_NEAR(Mat4::rotationZ(kPi / 2).transformDirection(Vec3{1, 0, 0}), (Vec3{0, 1, 0}), 1e-12);
	CHECK_VEC_NEAR(Mat4::rotationX(kPi / 2).transformDirection(Vec3{0, 1, 0}), (Vec3{0, 0, 1}), 1e-12);
	CHECK_VEC_NEAR(Mat4::rotationY(kPi / 2).transformDirection(Vec3{0, 0, 1}), (Vec3{1, 0, 0}), 1e-12);
	// Orthonormal: R^T R = I, and the axis is left unchanged.
	const Vec3 axis{0.3, -0.5, 0.8};
	const Mat4 r = Mat4::rotation(axis, 1.1);
	CHECK(near(r.transposed() * r, Mat4::identity(), 1e-12));
	CHECK_VEC_NEAR(r.transformDirection(axis), axis, 1e-12);
	CHECK_VEC_NEAR(r.row3(0), (Vec3{r(0, 0), r(0, 1), r(0, 2)}), 0);
}

TEST(Mat4, PointsTranslateDirectionsDoNot) {
	const Mat4 t = Mat4::translation(Vec3{1, 2, 3});
	CHECK_VEC_NEAR(t.transformPoint(Vec3{1, 1, 1}), (Vec3{2, 3, 4}), 1e-15);
	CHECK_VEC_NEAR(t.transformDirection(Vec3{1, 1, 1}), (Vec3{1, 1, 1}), 1e-15);
}

TEST(Mat4, LookAtPutsTheEyeAtTheOriginLookingDownMinusZ) {
	const Vec3 eye{3, 4, 5}, center{1, -1, 2};
	const Mat4 v = Mat4::lookAt(eye, center, Vec3{0, 1, 0});
	CHECK_VEC_NEAR(v.transformPoint(eye), Vec3{}, 1e-12);
	const Vec3 c = v.transformPoint(center);
	CHECK_NEAR(c.x, 0, 1e-12);
	CHECK_NEAR(c.y, 0, 1e-12);
	CHECK_NEAR(c.z, -distance(eye, center), 1e-12);
	// The rotation part is orthonormal: right, up and back axes are unit length and perpendicular.
	CHECK_NEAR(v.row3(0).length(), 1, 1e-12);
	CHECK_NEAR(v.row3(1).length(), 1, 1e-12);
	CHECK_NEAR(dot(v.row3(0), v.row3(1)), 0, 1e-12);
	CHECK_NEAR(dot(v.row3(1), v.row3(2)), 0, 1e-12);
	CHECK(v.transformDirection(Vec3{0, 1, 0}).y > 0); // up stays up
}

TEST(Mat4, PerspectiveMapsTheFrustumToNdc) {
	const Real fov = 60 * kPi / 180, aspect = 2, n = 0.5, f = 100;
	const Mat4 p = Mat4::perspective(fov, aspect, n, f);
	CHECK_NEAR(p.transformPoint(Vec3{0, 0, -n}).z, -1, 1e-12);
	CHECK_NEAR(p.transformPoint(Vec3{0, 0, -f}).z, 1, 1e-9);
	// The top edge of the field of view maps to y = 1, the right edge to x = 1.
	const Real d = 10, halfHeight = d * std::tan(fov / 2);
	CHECK_NEAR(p.transformPoint(Vec3{0, halfHeight, -d}).y, 1, 1e-12);
	CHECK_NEAR(p.transformPoint(Vec3{halfHeight * aspect, 0, -d}).x, 1, 1e-12);
}

TEST(Mat4, InverseUndoesTheTransform) {
	const Mat4 a = sampleViewProjection();
	CHECK(near(a * a.inverse(), Mat4::identity(), 1e-9));
	CHECK(near(a.inverse() * a, Mat4::identity(), 1e-9));
	const Mat4 rigid = Mat4::rotation(Vec3{1, 1, 0}, 0.4) * Mat4::translation(Vec3{3, -2, 1});
	CHECK(near(rigid.inverse() * rigid, Mat4::identity(), 1e-12));
	Mat4 singular; // all zeros
	CHECK(near(singular.inverse(), Mat4::identity(), 0)); // documented fallback
}

TEST(Mat4, PickingRayPassesThroughTheProjectedPoint) {
	// What Camera::ScreenRay does: unproject the near and far plane at a pixel's NDC.
	const Mat4 vp = sampleViewProjection();
	const Mat4 inv = vp.inverse();
	const Vec3 world{0.7, 1.3, -0.4};
	const Vec3 ndc = vp.transformPoint(world);
	const Vec3 nearP = inv.transformPoint(Vec3{ndc.x, ndc.y, -1});
	const Vec3 farP = inv.transformPoint(Vec3{ndc.x, ndc.y, 1});
	const Vec3 dir = (farP - nearP).normalized();
	const Vec3 toPoint = world - nearP;
	const Vec3 closest = nearP + dir * dot(toPoint, dir);
	CHECK((closest - world).length() < 1e-6);
}

TEST(Mat4, ColumnMajorFloatsForOpenGL) {
	const auto f = Mat4::translation(Vec3{7, 8, 9}).toFloats();
	// OpenGL expects the translation in elements 12, 13, 14.
	CHECK_EQ(f[12], 7.f);
	CHECK_EQ(f[13], 8.f);
	CHECK_EQ(f[14], 9.f);
	CHECK_EQ(f[15], 1.f);
	CHECK_EQ(f[3], 0.f);
}
