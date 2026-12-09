#include "Commander.hpp"

#include <cmath>

namespace brain {

DriveRequest Commander::update(sbus::Receiver* rc) {
    DriveRequest req;

    if (!rc || !rc->connected()) {
        armed_.store(false);
        buttonWas_ = false;
        req.note = "no RC link: stopped";
        return req;
    }
    req.linkOk = true;

    const float throttle = rc->decoder.axis(kThrottleCh);   // -1..+1, deadband applied
    const float steer    = rc->decoder.axis(kSteerCh);
    const bool  button   = rc->decoder.on(kArmCh);

    req.note = armed_.load() ? "armed" : "disarmed";
    if (button && !buttonWas_) {                            // a press, not a hold
        if (armed_.load()) {
            armed_.store(false);
            req.note = "disarmed";
        } else if (std::fabs(throttle) <= kArmMaxThrottle) {
            armed_.store(true);
            req.note = "armed";
        } else {
            req.note = "arming blocked: centre the throttle first";
        }
    }
    buttonWas_ = button;

    req.armed = armed_.load();
    if (req.armed) {
        req.v = throttle;
        req.w = -steer;                                     // stick right = turn right = negative (left is +)
    }
    return req;
}

} // namespace brain
