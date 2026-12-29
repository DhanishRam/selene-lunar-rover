#include "wheel_spin.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

using selene::WheelSpin;
using selene::Reading;

static bool contracts() {
    WheelSpin d;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double max = std::numeric_limits<double>::max();
    if (d.update({nan,0,0,0}) || d.update({max,max,0,0}) || d.update({0,0,0,0,2,0}) ||
        d.update({0,0,0,0,0,.1}) || !d.update({0,0,0,0,1,0}) || d.update({0,0,0,0,1,0}))
        return false;
    d.reset();
    for (int i=1; i<=20; ++i) {
        auto result = d.update({0,0,0,0});
        if (!result || result->sampled != (i%10 == 0) || result->alert) return false;
    }
    return true;
}

int main(int argc, char** argv) {
    if (argc != 2 || !contracts()) return 1;
    std::ifstream input(argv[1]);
    std::string line;
    if (!std::getline(input,line) || line != "seed,tick,left,right,gyro,accel,fix,correction,p,alert")
        return 2;
    WheelSpin d;
    int seed = -1, tick = 0, samples = 0, drives = 0, alerts = 0;
    double worst = 0.;
    while (std::getline(input,line)) {
        std::replace(line.begin(),line.end(),',',' ');
        std::istringstream row(line);
        Reading reading;
        int id, index, alert;
        double p;
        if (!(row >> id >> index >> reading.left >> reading.right >> reading.gyro >>
              reading.accel >> reading.fixTick >> reading.correction >> p >> alert)) return 3;
        if (id != seed) {
            if (drives && tick != 300) return 4;
            seed = id;
            tick = 0;
            ++drives;
            d.reset();
        }
        auto actual = d.update(reading);
        if (index != ++tick || !actual || actual->sampled != (tick%10 == 0)) return 5;
        if (!actual->sampled) {
            if (p != -1 || alert != -1) return 6;
            continue;
        }
        ++samples;
        alerts += actual->alert;
        worst = std::max(worst, std::abs(actual->probability-p));
        if (!(p >= 0 && p <= 1) || worst > 1e-10 || int(actual->alert) != alert) {
            std::cerr << "Mismatch on drive " << id << " tick " << index << '\n';
            return 7;
        }
    }
    if (!drives || tick != 300 || samples != 30*drives || input.bad()) return 8;
    std::cout << std::setprecision(17) << "{\"drives\":" << drives << ",\"decisions\":" << samples
              << ",\"alerts\":" << alerts << ",\"max_abs_error\":" << worst
              << ",\"object_bytes\":" << sizeof(d) << "}\n";
}
