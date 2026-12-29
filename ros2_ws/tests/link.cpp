// Only for the in-process harness. Calls the production guard and slip detector.
#include "guard.hpp"
#include "slip_detector.hpp"
using namespace selene5;

namespace {
Guard guard;
selene::SlipDetector detector;
Stamp previous;
}
extern "C" void reset_case() {
    guard = Guard{};
    detector.reset();
    previous = 0;
}

extern "C" const char* update(Stamp now, double* x) {
    const double wall = now*1e-9;
    if (x[0]) guard.command(now - Stamp(x[1])*tick,wall,{x[2],x[3]});
    if (x[4]) {
        if (now-previous != tick) detector.reset();
        previous = now;
        const auto d = detector.update({x[5],x[6],x[7],x[8],0,0});
        guard.motion(now,wall,d.has_value(),d && d->alert);
        x[11] = d && d->alert;
    }
    guard.charge(now,wall,x[9]);
    guard.scan(now,wall,x[10]);
    auto result = guard.step(now,wall);
    x[2] = result.cmd.v; x[3] = result.cmd.yaw;
    return result.reason;
}
