#include "MacInput.h"

#import <AppKit/AppKit.h>

#include <cmath>
#include <utility>

void installMacZoomHandler(std::function<void(float factor)> zoom) {
	static std::function<void(float)> callback;
	callback = std::move(zoom);

	const NSEventMask mask = NSEventMaskScrollWheel | NSEventMaskMagnify;
	[NSEvent addLocalMonitorForEventsMatchingMask:mask
	                                      handler:^NSEvent*(NSEvent* event) {
		                                      if (event.type == NSEventTypeScrollWheel) {
			                                      // Trackpads report pixel deltas; mouse wheels report lines.
			                                      double dy = event.scrollingDeltaY;
			                                      if (!event.hasPreciseScrollingDeltas) dy *= 8;
			                                      if (dy != 0) callback(float(std::exp(-dy * 0.012)));
		                                      } else if (event.type == NSEventTypeMagnify) {
			                                      const double m = event.magnification;
			                                      if (m > -0.9) callback(float(1.0 / (1.0 + m)));
		                                      }
		                                      return event;
	                                      }];
}
