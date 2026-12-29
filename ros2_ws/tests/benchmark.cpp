// Desk benchmark only. No ROS, simulator, file I/O or EKF inside timed loop.
#include "slip_detector.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using Row = std::array<double,9>;
using Inputs = std::vector<selene::Reading>;

std::vector<Row> rows(std::string path, int columns) {
    std::ifstream f(path);
    std::string line;
    if (!std::getline(f,line)) throw std::runtime_error(path);
    std::vector<Row> data;
    while (std::getline(f,line)) {
        std::replace(line.begin(),line.end(),',',' ');
        std::istringstream in(line);
        Row row{};
        for (int k=0;k<columns;++k)
            if (!(in>>row[k]) || !std::isfinite(row[k])) throw std::runtime_error(path);
        data.push_back(row);
    }
    if (data.size()!=220) throw std::runtime_error("Expected compact SELENE fixture");
    return data;
}
void replay(const Inputs& x, std::vector<Row>& out) {
    selene::SlipDetector d;
    std::size_t i=0;
    for (auto& input : x) {
        auto y=d.update(input);
        if (!y) throw std::runtime_error("Invalid sensor");
        const auto& f=y->features;
        out[i++]={double(y->sampled),double(y->tree),double(y->onset),double(y->alert),
                  f[0],f[1],f[2],f[3],f[4]};
    }
}
int main() {
    std::cout << "recording,ticks,samples,alertTicks,maxError,medianNsPerTick,stateBytes\n";
    for (std::string name : {"combined","delayed","pulse"}) {
        auto base="portable/fixtures/"+name;
        auto truth=rows(base+".expected.csv",9);
        Inputs x;
        for (auto& in : rows(base+".csv",6))
            x.push_back({in[0],in[1],in[2],in[3],static_cast<std::uint64_t>(in[4]),in[5]});
        std::vector<Row> y(x.size());
        replay(x,y);
        int positives=0,samples=0;
        double err=0.;
        for (std::size_t k=0;k<y.size();++k) {
            samples+=int(y[k][0]); positives+=int(y[k][3]);
            for (int j=0;j<9;++j) {
                double e=std::abs(y[k][j]-truth[k][j]);
                if (!(e<1e-12) || ((j<4||j==8)&&e>0)) throw std::runtime_error("Mismatch");
                err=std::max(err,e);
            }
        }
        using Clock=std::chrono::steady_clock;
        std::array<double,11> ns{};
        volatile double sink=0;
        for (auto& item:ns) {
            auto t=Clock::now();
            constexpr int repetitions=2000;
            for (int i=0;i<repetitions;++i) {
                replay(x,y);
                sink+=y[i%y.size()][3];
            }
            item=std::chrono::duration<double,std::nano>(Clock::now()-t).count()/(repetitions*x.size());
        }
        std::sort(ns.begin(),ns.end());
        std::cout << name << ',' << x.size() << ',' << samples << ',' << positives << ','
                  << err << ',' << ns[5] << ',' << sizeof(selene::SlipDetector) << '\n';
    }
}
