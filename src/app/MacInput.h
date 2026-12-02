/**
 * @file MacInput.h
 * macOS-only input that Apple's GLUT does not deliver: the scroll wheel,
 * trackpad two-finger scrolling and pinch-to-zoom.
 */
#ifndef FABRIC_MAC_INPUT_H
#define FABRIC_MAC_INPUT_H

#include <functional>

/**
 * Calls `zoom(factor)` for scroll and pinch gestures, where factor < 1 means zoom in.
 * Call once, after the GLUT window exists.
 */
void installMacZoomHandler(std::function<void(float factor)> zoom);

#endif
