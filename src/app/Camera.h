/**
 * @file Camera.h
 * Arcball camera: rotate (left), pan (middle), zoom (right / wheel).
 *
 * Author: Scott Wiedemann. Includes NaN-free arcball math and screen-ray picking.
 */
#ifndef CAMERA_H
#define CAMERA_H

#include "core/Mat4.h"
#include "core/Vec3.h"

class Camera {
public:
	using Vec3 = fabric::Vec3;
	using Mat4 = fabric::Mat4;

	Camera();

	enum Button { NONE, LEFT, MIDDLE, RIGHT };

	void SetDimensions(int w, int h);
	void SetViewport(int x, int y, int w, int h);
	void SetPerspective(float fovyDegrees);

	// Call from whatever UI toolkit
	void MouseClick(Button button, int x, int y);
	void MouseDrag(int x, int y);
	void MouseRelease(int x, int y);
	/// Multiplies the viewing distance (e.g. 0.9 to zoom in).
	void Zoom(float factor);

	void ApplyViewport() const;

	Mat4 projectionMatrix() const;
	Mat4 viewMatrix() const;

	/// World-space ray through window pixel (x, y) (origin on the near plane, direction normalised).
	void ScreenRay(int x, int y, Vec3& origin, Vec3& direction) const;
	/// World-space viewing direction (into the screen).
	Vec3 Forward() const;

	void SetCenter(const Vec3& center);
	void SetRotation(const Mat4& rotation);
	void SetDistance(float distance);

	Vec3 GetCenter() const { return mCurrentCenter; }
	Mat4 GetRotation() const { return mCurrentRot; }
	float GetDistance() const { return mCurrentDistance; }

private:
	int mDimensions[2];
	int mStartClick[2];
	Button mButtonState;

	// For rotation
	Mat4 mStartRot;
	Mat4 mCurrentRot;

	// For translation
	float mPerspective[2]; // fovy (degrees), aspect
	int mViewport[4];
	Vec3 mStartCenter;
	Vec3 mCurrentCenter;

	// For zoom
	float mStartDistance;
	float mCurrentDistance;

	void ArcBallRotation(int x, int y);
	void PlaneTranslation(int x, int y);
	void DistanceZoom(int x, int y);
};

#endif /* CAMERA_H */
