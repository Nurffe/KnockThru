#pragma once

#include "knock_detector.hpp"

#include <chrono>
#include <cmath>

namespace knockthru {

// Picks the wait before the next pose read from what the last read returned.
// Every controller knock needs a controller spike, so with no controller tracked,
// such as in standby or with the controllers off, a slow read is enough. A
// controller knock also needs the controller to move first, so while both controllers
// stay still, a medium read is enough. The first read that sees a controller
// move switches to the fast rate, and the fast rate holds for `hold_s` after
// the last movement, which covers the rest of a knock sequence. A finger tap needs
// no controller, so with finger taps on, `finger_fast` replaces the slow and medium reads.
// A surface knock can land anywhere, but a headset knock lands near the headset and a together knock with
// the controllers near each other. So with surface knocks off (`anywhere` false), a moving controller reads
// fast only in such a knock zone, and the medium read checks for one.
// The host tests replay the recordings through it, as the pose thread reads.
class PoseRate {
public:
    std::chrono::milliseconds fast{1};
    std::chrono::milliseconds still{10};
    std::chrono::milliseconds idle{50};
    double moving_speed = 0.1; // m/s, a controller faster than this is moving
    double hold_s = 0.5;
    // A finger tap needs no controller, so with finger taps on, even a still or absent controller reads
    // at `finger_fast`.
    bool finger = false;
    std::chrono::milliseconds finger_fast{3};
    // Headset knocks landed 0.13 to 0.18 m from the headset and together knocks 0.07 to 0.15 m apart in the
    // recordings. The margin is for the 10 ms until the medium read sees a controller arrive: 7 cm at the
    // headset, 5 cm for two controllers closing in together. The replays hear every headset and together
    // knock the same as reading fast everywhere, also at calibrated thresholds.
    bool anywhere = true; // surface knocks are on
    double near_headset = 0.25; // m, a controller this close to the headset could knock it
    double near_together = 0.20; // m, controllers this close could knock together

    // Whether a controller is in a knock zone. A null position is a device without a valid pose.
    bool near(const Vec3* hmd, const Vec3* left, const Vec3* right) const {
        const auto distance = [](const Vec3& a, const Vec3& b) {
            return std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
        };
        if (left && right && distance(*left, *right) < near_together) return true;
        if (!hmd) return false;
        for (const auto* controller : {left, right})
            if (controller && distance(*controller, *hmd) < near_headset) return true;
        return false;
    }

    // `controllers` is how many controllers returned a valid pose, `fastest` is the speed of the fastest
    // one, in m/s, and `in_zone` is near() for the same read.
    std::chrono::milliseconds next(double t, int controllers, double fastest, bool in_zone = true) {
        if (!controllers) return finger ? finger_fast : idle;
        if (fastest > moving_speed) moved_t_ = t;
        if (t - moved_t_ < hold_s && (anywhere || in_zone)) return fast;
        return finger ? finger_fast : still;
    }

    // For a loop that polls every 1 ms but must judge only the reads the pose thread would make, as
    // --calibrate, --detect, and the host tests do: whether a poll at `t` is such a read. Polls land a
    // little early or late, so half a fast step of slack keeps the fast rate reading every poll.
    bool due(double t) const { return t >= next_read_ - 0.0005; }
    // Counts the read at `t`, which sets when the next one is due. From `t`, not a fixed schedule like the
    // pose thread's: on 1 ms polls a fixed 3 ms schedule leaves 2 ms gaps, and the finger recordings then
    // give false doubles.
    void read(double t, int controllers, double fastest, bool in_zone = true) {
        next_read_ = t + std::chrono::duration<double>(next(t, controllers, fastest, in_zone)).count();
    }

private:
    double moved_t_ = -1e9;
    double next_read_ = -1e9;
};

} // namespace knockthru
