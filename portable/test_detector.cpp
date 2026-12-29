#include "slip_detector.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void testTiming(bool refresh) {
    selene::SlipDetector det;
    for (int tick = 1; tick <= 50; ++tick) {
        // A single encoder spike is too brief for the tree. It enters
        // the onset guard's older half at tick 15, never at tick 10.
        const double v = (tick == 7 || (refresh && tick == 17)) ? .75 : .5;
        auto d = det.update({v, v, 0, tick == 1 ? 10. : 0.});
        require(d && d->sampled == (tick % 5 == 0), "sampling cadence");
        require(!d->tree, "unexpected tree trigger");
        require(d->onset == (tick == 15 || (refresh && tick == 25)), "onset timing");
        require(d->alert == (tick >= 15 && tick < (refresh ? 45 : 35)), "hold and refresh");
    }
}

void testSensors() {
    selene::SlipDetector det;
    for (int tick = 1; tick <= 5; ++tick) {
        auto d = det.update({.5, .5, 0, 0});
        require(d && d->alert == (tick == 5), "first sample");
        if (tick == 5)
            require(d->tree && d->features[0] == 1 && d->features[4] == 1, "startup features");
    }
    det.reset();
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    require(!det.update({nan, 0, 0, 0}), "invalid reading");
    require(!det.update({0, 0, 0, 0, 2, .1}), "future fix");
    require(!det.update({0, 0, 0, 0, 0, .1}), "unstamped correction");
    for (int tick = 1; tick <= 35; ++tick) {
        selene::Reading s{0, 0, 0, .1}; // stopped encoders reset integrated velocity
        if (tick == 5) { s.fixTick = 2; s.correction = .02; }
        if (tick == 10) { s.fixTick = 9; s.correction = -.035; }
        if (tick == 11) require(!det.update({0, 0, 0, 0, 9, .1}), "duplicate fix");
        auto d = det.update(s);
        require(d && !d->alert && d->sampled == (tick % 5 == 0), "reset or invalid update changed timing");
        if (tick == 5) require(std::abs(d->features[3] - .2) < 1e-12, "delayed correction rate");
        if (tick == 30) require(std::abs(d->features[3] + .1) < 1e-12, "correction age");
        if (tick == 35) require(d->features[3] == 0 && d->features[4] == 1, "expired fix");
    }
}

void testTree() {
    const double cut = selene::model::nodes[0].cut;
    require(selene::predict({cut, 0, 0, .08, 0}), "equality must take the right branch");
    require(!selene::predict({std::nextafter(cut, 0.), 0, 0, .08, 0}), "left branch");
}
} // namespace

int main() {
    try {
        testTiming(false);
        testTiming(true);
        testSensors();
        testTree();
        std::cout << "Sensor, tree, timing and hold tests passed\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
