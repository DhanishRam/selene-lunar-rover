#include "slip_detector.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {
constexpr auto inputHeader = "left_mps,right_mps,gyro_radps,accel_mps2,fix_tick,correction_m";
constexpr auto outputHeader = "sampled,tree,onset,alert,relativeDeficit,yawDisagreement,"
                              "absAcceleration,correctionRate,missingFix";

void header(std::istream& in, const std::string& expected) {
    std::string line;
    std::getline(in, line);
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line != expected) throw std::runtime_error("Bad CSV header. Expected " + expected);
}

template<std::size_t N>
std::array<double, N> fields(const std::string& line) {
    std::istringstream stream(line);
    std::array<double, N> values{};
    for (std::size_t i = 0; i < N; ++i) {
        if ((i && stream.get() != ',') || !(stream >> values[i]) || !std::isfinite(values[i]))
            throw std::runtime_error("Expected finite comma-separated numbers");
    }
    if (!(stream >> std::ws).eof()) throw std::runtime_error("Unexpected trailing fields");
    return values;
}

void replay(std::istream& in, std::istream* oracle) {
    header(in, inputHeader);
    if (oracle) header(*oracle, outputHeader);
    else std::cout << outputHeader << '\n' << std::setprecision(17);

    selene::SlipDetector detector;
    std::size_t tick = 0, samples = 0, alerts = 0;
    double maxError = 0;
    std::string line;
    while (std::getline(in, line)) {
        ++tick;
        const auto x = fields<6>(line);
        if (x[4] < 0 || x[4] > tick || std::floor(x[4]) != x[4])
            throw std::runtime_error("Invalid acquisition tick at tick " + std::to_string(tick));
        auto d = detector.update({x[0], x[1], x[2], x[3], static_cast<std::uint64_t>(x[4]), x[5]});
        if (!d) throw std::runtime_error("Invalid measurement at tick " + std::to_string(tick));
        samples += d->sampled;
        alerts += d->alert;
        const auto& f = d->features;
        const std::array<double, 9> row{
            double(d->sampled), double(d->tree), double(d->onset), double(d->alert),
            f[0], f[1], f[2], f[3], f[4]
        };
        if (oracle) {
            // Compare only after processing the sensor row. Expected decisions
            // never enter the detector or its rolling state.
            if (!std::getline(*oracle, line)) throw std::runtime_error("Missing expected row");
            const auto expected = fields<9>(line);
            for (std::size_t i = 0; i < row.size(); ++i) {
                const double error = std::abs(row[i] - expected[i]);
                const double tolerance = (i < 4 || i == 8) ? 0. : 1e-12;
                if (!std::isfinite(error) || error > tolerance)
                    throw std::runtime_error("Mismatch at tick " + std::to_string(tick)
                                             + ", column " + std::to_string(i + 1));
                maxError = std::max(maxError, error);
            }
        } else {
            for (std::size_t i = 0; i < row.size(); ++i)
                std::cout << (i ? "," : "") << row[i];
            std::cout << '\n';
        }
    }
    if (tick == 0 || !in.eof()) throw std::runtime_error("Empty or incomplete sensor input");
    if (oracle) {
        if (std::getline(*oracle, line) || !oracle->eof()) throw std::runtime_error("Unequal row counts");
        std::cout << tick << " ticks, " << samples << " decisions, " << alerts
                  << " alert ticks, max feature difference " << maxError << '\n';
    }
}
} // namespace

int main(int argc, char** argv) {
    try {
        if (argc == 1) replay(std::cin, nullptr);
        else if (argc == 4 && std::string(argv[1]) == "--check") {
            std::ifstream input(argv[2]), expected(argv[3]);
            if (!input || !expected) throw std::runtime_error("Cannot open replay files");
            replay(input, &expected);
        } else {
            std::cerr << "Usage: replay < sensors.csv  OR  replay --check sensors.csv expected.csv\n";
            return 2;
        }
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
