// Foot contact from a recorded foot IMU (estimation/foot_contact.hpp). Offline: reads a CSV of leg_imu_log, opens no
// device and moves nothing.
//
// Prints the contact phases (start, end, length), the impacts and the slips of one IMU, and with --out writes one row
// per sample (host_time,state,impact,slip,gyro_norm,accel_deviation) to compare with the gait clock and the motor
// currents of the controller log. It gives no verdict: whether the phases are right is judged against those.
//
// Usage (from build/):
//   ./tools/leg_contact_check log.csv --index N --limits ../config/arti_h1/foot_contact.yaml [--out contact.csv]
// Exit code: 0 done, 2 error.

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "estimation/foot_contact.hpp"

namespace {

estimation::FootContactLimits load_limits(const std::string& path) {
    const YAML::Node n = YAML::LoadFile(path)["foot_contact"];
    if (!n) throw std::runtime_error("no foot_contact section in " + path);
    auto get = [&](const char* key) {
        if (!n[key]) throw std::runtime_error(std::string("foot_contact.") + key + " missing in " + path);
        return n[key].as<double>();
    };
    estimation::FootContactLimits l{};
    l.still_gyro = get("still_gyro");
    l.still_accel = get("still_accel");
    l.still_time = get("still_time");
    l.moving_gyro = get("moving_gyro");
    l.moving_accel = get("moving_accel");
    l.release_time = get("release_time");
    l.impact_accel = get("impact_accel");
    l.slip_gyro = get("slip_gyro");
    l.max_gap = get("max_gap");
    return l;
}

std::vector<std::string> split(const std::string& line) {
    std::vector<std::string> cells;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ',')) cells.push_back(cell);
    if (!line.empty() && line.back() == ',') cells.emplace_back();
    return cells;
}

} // namespace

int main(int argc, char** argv) {
    std::string log_path;
    std::string limits_path;
    std::string out_path;
    int index = -1;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto value = [&]() -> const char* { return i + 1 < argc ? argv[++i] : nullptr; };
        const char* v = nullptr;
        if (arg == "--index" && (v = value())) {
            index = std::atoi(v);
        } else if (arg == "--limits" && (v = value())) {
            limits_path = v;
        } else if (arg == "--out" && (v = value())) {
            out_path = v;
        } else if (arg.rfind("--", 0) != 0 && log_path.empty()) {
            log_path = arg;
        } else {
            std::cerr << "unknown or incomplete argument: " << arg << std::endl;
            return 2;
        }
    }

    if (log_path.empty() || limits_path.empty() || index < 0) {
        std::cerr << "usage: leg_contact_check <log.csv> --index N --limits <yaml> [--out contact.csv]" << std::endl;
        return 2;
    }

    try {
        estimation::FootContact contact(load_limits(limits_path));

        std::ifstream in(log_path);
        if (!in) throw std::runtime_error("cannot read " + log_path);

        std::FILE* out = nullptr;
        if (!out_path.empty()) {
            out = std::fopen(out_path.c_str(), "w");
            if (out == nullptr) throw std::runtime_error("cannot write " + out_path);
            std::fprintf(out, "host_time,state,impact,slip,gyro_norm,accel_deviation\n");
        }

        std::string line;
        std::getline(in, line);   // header

        std::size_t samples = 0, impacts = 0, slips = 0, phases = 0;
        double first = 0.0, last = 0.0, contact_time = 0.0, phase_start = 0.0;
        bool in_contact = false;

        auto close_phase = [&](double end) {
            std::printf("contact %3zu: %.3f .. %.3f s (%.3f s)\n", phases, phase_start - first, end - first,
                        end - phase_start);
            contact_time += end - phase_start;
        };

        while (std::getline(in, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            const std::vector<std::string> c = split(line);
            if (c.size() < 9 || std::atoi(c[1].c_str()) != index) continue;

            const double t = std::atof(c[0].c_str());
            const double accel[3] = {std::atof(c[3].c_str()), std::atof(c[4].c_str()), std::atof(c[5].c_str())};
            const double gyro[3] = {std::atof(c[6].c_str()), std::atof(c[7].c_str()), std::atof(c[8].c_str())};

            if (samples == 0) first = t;
            ++samples;

            const estimation::FootContactOutput o = contact.update(t, gyro, accel);
            const bool now_contact = o.state == estimation::FootState::kContact;

            if (o.impact) {
                ++impacts;
                std::printf("impact at %.3f s (%.1f m/s^2 off gravity)\n", t - first, o.accel_deviation);
            }
            if (o.slip) ++slips;

            if (now_contact && !in_contact) {
                ++phases;
                phase_start = o.touchdown ? o.touchdown_time : t;
            } else if (!now_contact && in_contact) {
                close_phase(last);
            }
            in_contact = now_contact;
            last = t;

            if (out != nullptr) {
                std::fprintf(out, "%.6f,%s,%d,%d,%.5f,%.5f\n", t, estimation::to_string(o.state), o.impact ? 1 : 0,
                             o.slip ? 1 : 0, o.gyro_norm, o.accel_deviation);
            }
        }

        if (in_contact) close_phase(last);
        if (out != nullptr) std::fclose(out);

        if (samples == 0) throw std::runtime_error("no rows of index " + std::to_string(index) + " in " + log_path);

        const double duration = last - first;
        std::printf("index %d: %zu samples over %.2f s, %zu contact phases (%.1f %% of the time), %zu impacts, "
                    "%zu slip samples\n",
                    index, samples, duration, phases, duration > 0.0 ? 100.0 * contact_time / duration : 0.0, impacts,
                    slips);
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "[leg_contact_check] " << e.what() << std::endl;
        return 2;
    }
}
