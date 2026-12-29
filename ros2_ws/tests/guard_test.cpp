#include "guard.hpp"
#include "slip_detector.hpp"
#include <cassert>
#include <cstring>
#include <iostream>
#include <limits>
using namespace selene5;

int main() {
    Guard g;
    constexpr auto t = 40*tick;
    constexpr auto nan = std::numeric_limits<double>::quiet_NaN();
    auto stopped = [](Output o, const char* why) {
        assert(o.cmd.v == 0 && o.cmd.yaw == 0 && std::strcmp(o.reason,why)==0);
    };
    stopped(g.step(t,0), "command");
    g.command(t,0,{.5,.1});
    stopped(g.step(t,0), "motion");
    g.motion(t,0,true,false);
    stopped(g.step(t,0), "scan");
    g.scan(t,0,4.);
    stopped(g.step(t,0), "battery");
    g.charge(t,0,1.);
    assert(g.step(t,0).cmd.v==.5);
    stopped(g.step(t,.31),"command");      // paused /clock
    stopped(g.step(t+5*tick,.2),"command"); // late sample
    stopped(g.step(t-1,0),"command");      // time reversal
    g.command(t,0,{.5,0});
    stopped(g.step(t,0),"command");        // duplicate
    g.command(t+1,0,{nan,.5});
    stopped(g.step(t+1,0),"command");
    g.command(t+2,0,{.71,0});
    stopped(g.step(t+2,0),"command");
    g.command(t+3,0,{.5,0});
    g.motion(t+3,0,true,true);
    assert(g.step(t+3,0).cmd.v==.12);
    g.charge(t+3,0,.10);
    stopped(g.step(t+3,0),"reserve");
    g.charge(t+4,0,.7);
    g.scan(t+4,0,.54);
    stopped(g.step(t+4,0),"obstacle");
    g.scan(t+5,0,nan);
    stopped(g.step(t+5,0),"scan");
    g.scan(t+6,0,4.);
    g.motion(t+6,0,false,false);
    stopped(g.step(t+6,0),"motion");
    g.motion(t+7,0,true,false);
    g.latch(true,t+6);
    g.command(t+7,0,{.5,0});
    stopped(g.step(t+7,0),"estop");
    g.latch(false,t+7);
    stopped(g.step(t+7,0),"command");
    g.command(t+8,0,{.4,0});
    assert(g.step(t+8,0).cmd.v==.4);
    std::cout << "Guard checks passed. sizeof Guard = " << sizeof(g)
              << ", SlipDetector = " << sizeof(selene::SlipDetector) << " bytes\n";
}
