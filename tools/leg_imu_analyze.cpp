// Offline analysis of a leg IMU record (CSV of leg_imu_log), alone or against a controller log. Opens no device and
// moves nothing. It prints numbers and gives no verdict: the limits are set from these numbers, not the other way.
//
//   noise     per IMU: mean, standard deviation and drift of every gyro / acceleration axis (a still record)
//   lag       time lag between the turning rates of two IMUs fixed to one body (shake it while recording)
//   spectrum  largest vibration peaks of one IMU's acceleration
//   contact   foot contact from one foot IMU against the controller log: its own contact estimate, the gait phase,
//             the joint torques of that leg
//   tilt      tilt of one link IMU against one joint's encoder angle: slope, residual, hysteresis (backlash)
//
// Usage (from build/):
//   ./tools/leg_imu_analyze noise    legs.csv
//   ./tools/leg_imu_analyze lag      legs.csv --a I --b J [--max-lag S]
//   ./tools/leg_imu_analyze spectrum legs.csv --index I [--min-hz F] [--max-hz F]
//   ./tools/leg_imu_analyze contact  legs.csv --index I --limits foot_contact.yaml --log run.csv --side left|right
//                                    [--offset S | --max-lag S]
//   ./tools/leg_imu_analyze tilt     legs.csv --index I --log run.csv --joint NAME [--offset S | --max-lag S]
// The controller log counts time from its own start, the IMU record uses the computer's clock. --offset is the IMU
// record's start in controller-log time; without it the offset is found by lining up how much the leg moves in both
// (IMU turning rate against joint speeds), which needs a record with clear starts and stops of movement.
// Exit code: 0 done, 2 error.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "estimation/foot_contact.hpp"
#include "tools/signal_tools.hpp"

namespace {

using signal_tools::kPi;

constexpr double kGrid = 0.01;   // s, common time grid for comparisons

struct ImuSeries {
    std::vector<double> t;                 // s since the record's first row
    std::vector<double> a[3], g[3], q[4];
    std::vector<double> gyro_norm, accel_norm;
};

std::vector<std::string> split(const std::string& line) {
    std::vector<std::string> cells;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ',')) cells.push_back(cell);
    return cells;
}

std::map<int, ImuSeries> load_imu(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot read " + path);
    std::string line;
    std::getline(in, line);
    std::map<int, ImuSeries> all;
    bool has_start = false;
    double start = 0.0;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        const std::vector<std::string> c = split(line);
        if (c.size() < 13) continue;
        const double host = std::atof(c[0].c_str());
        if (!has_start) {
            start = host;
            has_start = true;
        }
        ImuSeries& s = all[std::atoi(c[1].c_str())];
        s.t.push_back(host - start);
        double a[3], g[3];
        for (int k = 0; k < 3; ++k) {
            a[k] = std::atof(c[3 + k].c_str());
            g[k] = std::atof(c[6 + k].c_str());
            s.a[k].push_back(a[k]);
            s.g[k].push_back(g[k]);
        }
        for (int k = 0; k < 4; ++k) s.q[k].push_back(std::atof(c[9 + k].c_str()));
        s.gyro_norm.push_back(std::sqrt(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]));
        s.accel_norm.push_back(std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]));
    }
    if (all.empty()) throw std::runtime_error("no IMU rows in " + path);
    return all;
}

const ImuSeries& pick(const std::map<int, ImuSeries>& all, int index) {
    const auto it = all.find(index);
    if (it == all.end() || it->second.t.size() < 2) throw std::runtime_error("no rows of index " + std::to_string(index));
    return it->second;
}

struct ControllerLog {
    std::vector<std::string> names;
    std::map<std::string, std::vector<double>> columns;

    const std::vector<double>& column(const std::string& name) const {
        const auto it = columns.find(name);
        if (it == columns.end()) throw std::runtime_error("the controller log has no column " + name);
        return it->second;
    }

    bool has(const std::string& name) const { return columns.find(name) != columns.end(); }
};

ControllerLog load_log(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot read " + path);
    std::string line;
    std::getline(in, line);
    if (!line.empty() && line.back() == '\r') line.pop_back();
    ControllerLog log;
    log.names = split(line);
    std::vector<std::vector<double>*> targets;
    for (const std::string& name : log.names) targets.push_back(&log.columns[name]);
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        const std::vector<std::string> c = split(line);
        if (c.size() != log.names.size()) continue;
        for (std::size_t i = 0; i < c.size(); ++i) targets[i]->push_back(std::atof(c[i].c_str()));
    }
    if (!log.has("t") || log.column("t").size() < 2) throw std::runtime_error("no rows in " + path);
    return log;
}

// Speed of a leg in the controller log: norm of its joint velocities (columns vel_<side>_*), or one joint's speed.
std::vector<double> leg_speed(const ControllerLog& log, const std::string& prefix) {
    std::vector<double> speed(log.column("t").size(), 0.0);
    int used = 0;
    for (const std::string& name : log.names) {
        if (name.compare(0, prefix.size(), prefix) != 0) continue;
        const std::vector<double>& v = log.column(name);
        for (std::size_t i = 0; i < speed.size(); ++i) speed[i] += v[i] * v[i];
        ++used;
    }
    if (used == 0) throw std::runtime_error("the controller log has no column " + prefix + "*");
    for (double& s : speed) s = std::sqrt(s);
    return speed;
}

struct Options {
    std::map<std::string, std::string> values;

    bool has(const std::string& key) const { return values.find(key) != values.end(); }

    std::string text(const std::string& key) const {
        const auto it = values.find(key);
        if (it == values.end()) throw std::runtime_error("--" + key + " is needed");
        return it->second;
    }

    double number(const std::string& key, double fallback) const {
        const auto it = values.find(key);
        return it == values.end() ? fallback : std::atof(it->second.c_str());
    }
};

// IMU record start in controller-log time: given, or found by lining up movement in both.
double find_offset(const Options& options, const ImuSeries& imu, const ControllerLog& log,
                   const std::vector<double>& log_speed) {
    if (options.has("offset")) return options.number("offset", 0.0);
    const std::vector<double>& lt = log.column("t");
    const double span = std::max(imu.t.back(), lt.back() - lt.front());
    const std::size_t n = static_cast<std::size_t>(span / kGrid) + 1;
    const std::vector<double> a = signal_tools::resample(imu.t, imu.gyro_norm, 0.0, kGrid, n);
    const std::vector<double> b = signal_tools::resample(lt, log_speed, lt.front(), kGrid, n);
    const signal_tools::Lag lag = signal_tools::best_lag(a, b, kGrid, options.number("max-lag", 30.0));
    if (!lag.valid) throw std::runtime_error("cannot line up the two records (no movement in one of them?): give --offset");
    // b(t) ~ a(t - lag): controller time = log start + lag + IMU time
    const double offset = lt.front() + lag.lag;
    std::printf("time offset found: IMU record starts at %.3f s of the controller log (match %.2f)\n", offset, lag.score);
    if (lag.score < 0.5) std::printf("  weak match: check it, or measure the offset and give --offset\n");
    return offset;
}

int run_noise(const std::map<int, ImuSeries>& all) {
    std::printf("%-5s %-4s %12s %12s %14s\n", "index", "axis", "mean", "std", "drift per min");
    for (const auto& [index, s] : all) {
        const char* names[6] = {"gx", "gy", "gz", "ax", "ay", "az"};
        for (int k = 0; k < 6; ++k) {
            const signal_tools::Stats st = signal_tools::stats(s.t, k < 3 ? s.g[k] : s.a[k - 3]);
            std::printf("%-5d %-4s %12.6f %12.6f %14.6f\n", index, names[k], st.mean, st.std, st.drift * 60.0);
        }
        const signal_tools::Stats gn = signal_tools::stats(s.t, s.gyro_norm);
        const signal_tools::Stats an = signal_tools::stats(s.t, s.accel_norm);
        double gyro_max = 0.0, accel_off_max = 0.0;
        for (const double v : s.gyro_norm) gyro_max = std::max(gyro_max, v);
        for (const double v : s.accel_norm) {
            accel_off_max = std::max(accel_off_max, std::abs(v - estimation::FootContact::kGravity));
        }
        std::printf("%-5d |g|  mean %.5f rad/s, max %.5f;  |a| mean %.4f m/s^2, max off gravity %.4f  (%zu samples, %.0f s)\n",
                    index, gn.mean, gyro_max, an.mean, accel_off_max, s.t.size(), s.t.back() - s.t.front());
    }
    std::printf("units: gyro rad/s, acceleration m/s^2. still_gyro and still_accel of foot_contact.yaml go above the "
                "max values of a still record.\n");
    return 0;
}

int run_lag(const std::map<int, ImuSeries>& all, const Options& options) {
    const ImuSeries& a = pick(all, static_cast<int>(options.number("a", -1)));
    const ImuSeries& b = pick(all, static_cast<int>(options.number("b", -1)));
    const double start = std::max(a.t.front(), b.t.front());
    const double end = std::min(a.t.back(), b.t.back());
    if (end - start < 1.0) throw std::runtime_error("the two IMUs share less than 1 s");
    const double step = 0.001;
    const std::size_t n = static_cast<std::size_t>((end - start) / step);
    const signal_tools::Lag lag = signal_tools::best_lag(signal_tools::resample(a.t, a.gyro_norm, start, step, n),
                                                         signal_tools::resample(b.t, b.gyro_norm, start, step, n),
                                                         step, options.number("max-lag", 0.5));
    if (!lag.valid) throw std::runtime_error("no movement in one of the two records");
    std::printf("index %d is %.1f ms later than index %d (match %.2f, over %.1f s)\n",
                static_cast<int>(options.number("b", -1)), lag.lag * 1e3, static_cast<int>(options.number("a", -1)),
                lag.score, end - start);
    std::printf("by the time each sample was read by the computer; 1 ms steps\n");
    return 0;
}

int run_spectrum(const std::map<int, ImuSeries>& all, const Options& options) {
    const int index = static_cast<int>(options.number("index", -1));
    const ImuSeries& s = pick(all, index);
    const double duration = s.t.back() - s.t.front();
    const double rate = static_cast<double>(s.t.size() - 1) / duration;
    const double grid_rate = std::round(rate);
    const std::size_t n = static_cast<std::size_t>(duration * grid_rate);
    const std::vector<double> v = signal_tools::resample(s.t, s.accel_norm, s.t.front(), 1.0 / grid_rate, n);
    const double max_hz = options.number("max-hz", grid_rate / 2.0);
    const std::vector<signal_tools::Peak> peaks =
        signal_tools::spectrum_peaks(v, grid_rate, options.number("min-hz", 1.0), max_hz, 8);
    std::printf("index %d: %.0f samples a second, acceleration size, peaks up to %.0f Hz\n", index, grid_rate, max_hz);
    for (const signal_tools::Peak& p : peaks) {
        if (p.amplitude < 0.02 * peaks.front().amplitude) break;   // far below the largest: not a peak worth a line
        std::printf("  %7.2f Hz  %.4f m/s^2\n", p.hz, p.amplitude);
    }
    if (peaks.empty()) std::printf("  none\n");
    return 0;
}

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

int run_contact(const std::map<int, ImuSeries>& all, const Options& options) {
    const int index = static_cast<int>(options.number("index", -1));
    const ImuSeries& imu = pick(all, index);
    const std::string side = options.text("side");
    if (side != "left" && side != "right") throw std::runtime_error("--side left|right");
    const ControllerLog log = load_log(options.text("log"));
    const std::vector<double>& lt = log.column("t");
    const std::vector<double> speed = leg_speed(log, "vel_" + side + "_");
    const double offset = find_offset(options, imu, log, speed);

    // contact from the IMU, on its own samples
    estimation::FootContact rule(load_limits(options.text("limits")));
    std::vector<double> imu_contact(imu.t.size(), 0.0);
    std::size_t slips = 0, impacts = 0;
    for (std::size_t i = 0; i < imu.t.size(); ++i) {
        const double g[3] = {imu.g[0][i], imu.g[1][i], imu.g[2][i]};
        const double a[3] = {imu.a[0][i], imu.a[1][i], imu.a[2][i]};
        const estimation::FootContactOutput o = rule.update(imu.t[i], g, a);
        imu_contact[i] = o.state == estimation::FootState::kContact ? 1.0 : 0.0;
        if (o.touchdown) {
            // the rule confirms contact still_time late: count the contact from the touchdown it names
            for (std::size_t k = i; k-- > 0 && imu.t[k] >= o.touchdown_time;) imu_contact[k] = 1.0;
        }
        if (o.slip) ++slips;
        if (o.impact) ++impacts;
    }

    // both on the controller rows that fall inside the IMU record
    const std::string contact_name = side == "left" ? "contact_l" : "contact_r";
    const bool has_estimate = log.has(contact_name);
    std::vector<double> t;
    std::vector<bool> from_imu, from_log;
    double torque_contact = 0.0, torque_swing = 0.0;
    std::size_t n_contact = 0, n_swing = 0;
    std::vector<const std::vector<double>*> torques;
    for (const std::string& name : log.names) {
        if (name.compare(0, 4 + side.size() + 1, "tau_" + side + "_") == 0) torques.push_back(&log.column(name));
    }
    std::size_t j = 0;
    for (std::size_t i = 0; i < lt.size(); ++i) {
        const double ti = lt[i] - offset;   // IMU record time
        if (ti < imu.t.front() || ti > imu.t.back()) continue;
        while (j + 1 < imu.t.size() && imu.t[j + 1] <= ti) ++j;
        const bool c = imu_contact[j] > 0.5;
        t.push_back(lt[i]);
        from_imu.push_back(c);
        if (has_estimate) from_log.push_back(log.column(contact_name)[i] > 0.5);
        double torque = 0.0;
        for (const auto* column : torques) torque += std::abs((*column)[i]);
        if (c) {
            torque_contact += torque;
            ++n_contact;
        } else {
            torque_swing += torque;
            ++n_swing;
        }
    }
    if (t.size() < 2) throw std::runtime_error("the two records do not overlap with this offset");

    std::printf("index %d against the %s leg, %zu controller rows over %.1f s\n", index, side.c_str(), t.size(),
                t.back() - t.front());
    std::printf("foot IMU: in contact %.1f %% of the time, %zu impacts, %zu slip samples\n",
                100.0 * static_cast<double>(n_contact) / static_cast<double>(t.size()), impacts, slips);
    if (has_estimate) {
        const signal_tools::Agreement g = signal_tools::agreement(from_imu, from_log);
        const signal_tools::EdgeTiming e = signal_tools::edge_timing(t, from_log, from_imu, 0.2);
        std::printf("controller estimate (%s): in contact %.1f %%; the two agree %.1f %% of the time\n",
                    contact_name.c_str(), 100.0 * g.b_on, 100.0 * g.same);
        std::printf("touchdowns: %zu matched within 0.2 s, %zu of the controller's without one from the IMU; "
                    "IMU later by %.1f ms on average (spread %.1f ms)\n",
                    e.matched, e.unmatched, e.mean * 1e3, e.std * 1e3);
    } else {
        std::printf("the controller log has no %s column: no comparison with its contact estimate\n",
                    contact_name.c_str());
    }
    if (!torques.empty() && n_contact > 0 && n_swing > 0) {
        std::printf("sum of |joint torque| of the leg: %.2f in IMU contact, %.2f in IMU swing\n",
                    torque_contact / static_cast<double>(n_contact), torque_swing / static_cast<double>(n_swing));
    }
    return 0;
}

int run_tilt(const std::map<int, ImuSeries>& all, const Options& options) {
    const int index = static_cast<int>(options.number("index", -1));
    const ImuSeries& imu = pick(all, index);
    const std::string joint = options.text("joint");
    const ControllerLog log = load_log(options.text("log"));
    const std::vector<double>& lt = log.column("t");
    const std::vector<double>& pos = log.column("pos_" + joint);
    const std::vector<double>& vel = log.column("vel_" + joint);
    std::vector<double> speed(vel.size());
    for (std::size_t i = 0; i < vel.size(); ++i) speed[i] = std::abs(vel[i]);
    const double offset = find_offset(options, imu, log, speed);

    const std::vector<double> tilt = signal_tools::tilt_change(imu.q[0], imu.q[1], imu.q[2], imu.q[3]);

    std::vector<double> x, y, rate;
    bool has_first = false;
    double first = 0.0;
    std::size_t j = 0;
    for (std::size_t i = 0; i < lt.size(); ++i) {
        const double ti = lt[i] - offset;
        if (ti < imu.t.front() || ti > imu.t.back()) continue;
        while (j + 1 < imu.t.size() && imu.t[j + 1] <= ti) ++j;
        if (!has_first) {
            first = pos[i];
            has_first = true;
        }
        x.push_back(pos[i] - first);
        y.push_back(tilt[j]);
        rate.push_back(vel[i]);
    }
    if (x.size() < 10) throw std::runtime_error("the two records do not overlap with this offset");

    const signal_tools::Fit f = signal_tools::line_fit(x, y, rate, options.number("min-rate", 0.02));
    const double deg = 180.0 / kPi;
    double x_min = x[0], x_max = x[0];
    for (const double v : x) {
        x_min = std::min(x_min, v);
        x_max = std::max(x_max, v);
    }
    std::printf("index %d against joint %s, %zu rows, encoder moved %.1f deg\n", index, joint.c_str(), x.size(),
                (x_max - x_min) * deg);
    std::printf("link tilt per encoder angle: %.4f (1 or -1 when only this joint moves the link)\n", f.slope);
    std::printf("residual: %.3f deg rms\n", f.rms * deg);
    if (f.rising > 0 && f.falling > 0) {
        std::printf("hysteresis: %.3f deg between the two directions (%zu rows up, %zu down)\n", f.hysteresis * deg,
                    f.rising, f.falling);
    } else {
        std::printf("hysteresis: needs movement in both directions\n");
    }
    std::printf("the tilt uses only the IMU's gravity direction, so its heading drift does not enter; a joint that\n"
                "turns the link about the vertical (yaw) cannot be checked this way.\n");
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 3) {
        std::cerr << "usage: leg_imu_analyze noise|lag|spectrum|contact|tilt <legs.csv> [options]" << std::endl;
        return 2;
    }
    const std::string action = argv[1];
    const std::string path = argv[2];
    Options options;
    for (int i = 3; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg.rfind("--", 0) != 0 || i + 1 >= argc) {
            std::cerr << "unknown or incomplete argument: " << arg << std::endl;
            return 2;
        }
        options.values[arg.substr(2)] = argv[++i];
    }

    try {
        const std::map<int, ImuSeries> all = load_imu(path);
        if (action == "noise") return run_noise(all);
        if (action == "lag") return run_lag(all, options);
        if (action == "spectrum") return run_spectrum(all, options);
        if (action == "contact") return run_contact(all, options);
        if (action == "tilt") return run_tilt(all, options);
        throw std::runtime_error("unknown action " + action);
    } catch (const std::exception& e) {
        std::cerr << "[leg_imu_analyze] " << e.what() << std::endl;
        return 2;
    }
}
