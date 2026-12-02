#include "Camera.h"

#include "GLIncludes.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr float kPi = 3.14159265358979f;
}

Camera::Camera()
    : mDimensions{800, 600}, mStartClick{0, 0}, mButtonState(NONE), mPerspective{50.f, 800.f / 600.f},
      mViewport{0, 0, 800, 600}, mStartDistance(10.f), mCurrentDistance(10.f) {
	mStartRot = Mat4::identity();
	mCurrentRot = Mat4::identity();
}

void Camera::SetDimensions(int w, int h) {
	mDimensions[0] = std::max(1, w);
	mDimensions[1] = std::max(1, h);
}

void Camera::SetPerspective(float fovy) { mPerspective[0] = fovy; }

void Camera::SetViewport(int x, int y, int w, int h) {
	mViewport[0] = x;
	mViewport[1] = y;
	mViewport[2] = std::max(1, w);
	mViewport[3] = std::max(1, h);
	mPerspective[1] = float(mViewport[2]) / float(mViewport[3]);
}

void Camera::SetCenter(const Vec3& center) { mStartCenter = mCurrentCenter = center; }
void Camera::SetRotation(const Mat4& rotation) { mStartRot = mCurrentRot = rotation; }
void Camera::SetDistance(float distance) { mStartDistance = mCurrentDistance = distance; }

void Camera::MouseClick(Button button, int x, int y) {
	mStartClick[0] = x;
	mStartClick[1] = y;
	mButtonState = button;
	switch (button) {
	case LEFT: mCurrentRot = mStartRot; break;
	case MIDDLE: mCurrentCenter = mStartCenter; break;
	case RIGHT: mCurrentDistance = mStartDistance; break;
	default: break;
	}
}

void Camera::MouseDrag(int x, int y) {
	switch (mButtonState) {
	case LEFT: ArcBallRotation(x, y); break;
	case MIDDLE: PlaneTranslation(x, y); break;
	case RIGHT: DistanceZoom(x, y); break;
	default: break;
	}
}

void Camera::MouseRelease(int, int) {
	mStartRot = mCurrentRot;
	mStartCenter = mCurrentCenter;
	mStartDistance = mCurrentDistance;
	mButtonState = NONE;
}

void Camera::Zoom(float factor) {
	mCurrentDistance = std::clamp(mCurrentDistance * factor, 0.2f, 500.f);
	mStartDistance = mCurrentDistance;
}

void Camera::ArcBallRotation(int x, int y) {
	// Vectors from the window centre, y up, scaled so the shorter side spans [-1, 1].
	float sx = mStartClick[0] - mDimensions[0] / 2.f;
	float sy = -(mStartClick[1] - mDimensions[1] / 2.f);
	float ex = x - mDimensions[0] / 2.f;
	float ey = -(y - mDimensions[1] / 2.f);

	const float scale = 1.f / float(std::min(mDimensions[0], mDimensions[1]));
	sx *= scale;
	sy *= scale;
	ex *= scale;
	ey *= scale;

	// Project to the unit circle, then up onto the unit sphere.
	float sl = std::hypot(sx, sy);
	float el = std::hypot(ex, ey);
	if (sl > 1.f) {
		sx /= sl;
		sy /= sl;
		sl = 1.f;
	}
	if (el > 1.f) {
		ex /= el;
		ey /= el;
		el = 1.f;
	}
	const float sz = std::sqrt(std::max(0.f, 1.f - sl * sl));
	const float ez = std::sqrt(std::max(0.f, 1.f - el * el));

	// Rotate (sx,sy,sz) into (ex,ey,ez): angle from the dot product (doubled), axis from the cross product.
	const float dotprod = std::clamp(sx * ex + sy * ey + sz * ez, -1.f, 1.f);
	const Vec3 axis(sy * ez - ey * sz, sz * ex - ez * sx, sx * ey - ex * sy);
	if (dotprod < 1.f - 1e-7f && axis.lengthSquared() > 1e-12) {
		const float angle = 2.0f * std::acos(dotprod);
		mCurrentRot = Mat4::rotation(axis, angle) * mStartRot;
	} else {
		mCurrentRot = mStartRot;
	}
}

void Camera::PlaneTranslation(int x, int y) {
	const int sx = mStartClick[0] - mViewport[0];
	const int sy = mStartClick[1] - mViewport[1];
	const int cx = x - mViewport[0];
	const int cy = y - mViewport[1];

	// "Distance" of the image plane with respect to the projection.
	const float d = float(mViewport[3]) / 2.0f / std::tan(mPerspective[0] * kPi / 180.0f / 2.0f);

	const float su = -sy + mViewport[3] / 2.0f;
	const float cu = -cy + mViewport[3] / 2.0f;
	const float sr = sx - mViewport[2] / 2.0f;
	const float cr = cx - mViewport[2] / 2.0f;

	// Move the centre in the camera's own right/up plane (rows 0 and 1 of the rotation).
	const float scale = -mCurrentDistance / d;
	mCurrentCenter = mStartCenter + mCurrentRot.row3(0) * ((cr - sr) * scale) + mCurrentRot.row3(1) * ((cu - su) * scale);
}

void Camera::DistanceZoom(int, int y) {
	const int sy = mStartClick[1] - mViewport[1];
	const int cy = y - mViewport[1];
	const float delta = float(cy - sy) / float(mViewport[3]);
	mCurrentDistance = std::clamp(mStartDistance * std::exp(delta), 0.2f, 500.f);
}

void Camera::ApplyViewport() const { glViewport(mViewport[0], mViewport[1], mViewport[2], mViewport[3]); }

Camera::Mat4 Camera::projectionMatrix() const {
	return Mat4::perspective(mPerspective[0] * kPi / 180.f, mPerspective[1], 0.1, 1000.0);
}

Camera::Mat4 Camera::viewMatrix() const {
	const Mat4 lookAt = Mat4::lookAt(Vec3{0, 0, mCurrentDistance}, Vec3{}, Vec3{0, 1, 0});
	return lookAt * mCurrentRot * Mat4::translation(-mCurrentCenter);
}

void Camera::ScreenRay(int x, int y, Vec3& origin, Vec3& direction) const {
	const Mat4 inv = (projectionMatrix() * viewMatrix()).inverse();
	const double ndcX = 2.0 * (x - mViewport[0]) / mViewport[2] - 1.0;
	const double ndcY = 1.0 - 2.0 * (y - mViewport[1]) / mViewport[3];
	const Vec3 nearP = inv.transformPoint(Vec3{ndcX, ndcY, -1});
	const Vec3 farP = inv.transformPoint(Vec3{ndcX, ndcY, 1});
	origin = nearP;
	direction = (farP - nearP).normalized();
}

Camera::Vec3 Camera::Forward() const { return viewMatrix().inverse().transformDirection(Vec3{0, 0, -1}).normalized(); }
