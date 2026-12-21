// Control-loop timing on this computer. Moves nothing: no motor, IMU, pad or safety board is opened.
//
// Runs the controller's two periodic loops the way the controller schedules them (steady clock, sleep_until, no
// real-time priority), without hardware:
//   control loop  policy.control_dt (50 Hz): one walking-policy update per tick, on a random observation
//   servo loop    olaf.actuator_rate (600 Hz): the per-joint hold / low-pass arithmetic of one servo tick
// and reports how late each tick started and how long the loops stalled.
// Pass (control loop): no missed period (a tick that starts a whole period late) and no stall longer than the safety
// link's loop_timeout_ms (longer = the ESP32 heartbeat counter stops and the motor contactor opens).
// The servo loop numbers are printed for the record; they do not decide pass / fail.
//
// Usage (from build/):
//   ./tools/loop_jitter ../config/arti_h1/robot_olaf.yaml ../config/arti_h1/safety_link.yaml
//                       [--seconds S] [--out file.csv] [--no-policy]
// Run it once on an idle computer and once with the other on-board programs busy (speech synthesis, bridge).
// Exit code: 0 pass, 1 fail, 2 error.

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <onnxruntime_cxx_api.h>
#include <yaml-cpp/yaml.h>

#include "policy/onnx_policy.hpp"
#include "tools/timing_stats.hpp"

namespace {

using Clock = std::chrono::steady_clock;

std::atomic<bool> stop_requested{false};
void on_sigint(int) { stop_requested.store(true); }

constexpr int JOINTS = 12;

struct Options {
    std::string robot_yaml;
    std::string safety_yaml;
    double seconds{60.0};
    std::string out;
    bool policy{true};
};

Options parse(int argc, char** argv) {
    if (argc < 3) {
        throw std::runtime_error("usage: loop_jitter <robot yaml> <safety_link yaml> [--seconds S] [--out file.csv] "
                                 "[--no-policy]");
    }
    Options o;
    o.robot_yaml = argv[1];
    o.safety_yaml = argv[2];
    for (int i = 3; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) throw std::runtime_error(a + " needs a value");
            return argv[++i];
        };
        if (a == "--seconds") o.seconds = std::stod(next());
        else if (a == "--out") o.out = next();
        else if (a == "--no-policy") o.policy = false;
        else throw std::runtime_error("unknown option " + a);
    }
    if (o.seconds <= 0.0) throw std::runtime_error("--seconds must be > 0");
    return o;
}

std::size_t observation_size(const std::string& model_file) {
    Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "loop_jitter"};
    Ort::SessionOptions options;
    Ort::Session session(env, model_file.c_str(), options);
    std::size_t n = 1;
    for (const int64_t d : session.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape()) {
        n *= static_cast<std::size_t>(d < 0 ? 1 : d);
    }
    return n;
}

double seconds_since(Clock::time_point origin, Clock::time_point t) {
    return std::chrono::duration<double>(t - origin).count();
}

void print_loop(const char* name, double period, const timing::LoopReport& r) {
    std::printf("%-8s %7zu %9.3f %9.3f %9.3f %9.3f %9.3f %7zu %7zu\n", name, r.lateness.count, period * 1e3,
                r.lateness.mean * 1e3, r.lateness.p99 * 1e3, r.lateness.max * 1e3, r.interval.max * 1e3, r.missed,
                r.stalls);
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Options o = parse(argc, argv);
        const YAML::Node robot = YAML::LoadFile(o.robot_yaml);
        const YAML::Node safety = YAML::LoadFile(o.safety_yaml);
        const double control_dt = robot["policy"]["control_dt"].as<double>();
        const double servo_rate = robot["olaf"]["actuator_rate"].as<double>();
        const double servo_dt = 1.0 / servo_rate;
        const double stall_limit = safety["loop_timeout_ms"].as<double>() / 1000.0;

        std::unique_ptr<controller::OnnxPolicy> policy;
        std::vector<double> observation;
        if (o.policy) {
            const std::string model = robot["model_file"].as<std::string>();
            observation.assign(observation_size(model), 0.0);
            policy = std::make_unique<controller::OnnxPolicy>(model);
            policy->initialize();
        }

        std::printf("loop_jitter: %.0f s, control %.1f ms (%s), servo %.3f ms, stall limit %.0f ms\n", o.seconds,
                    control_dt * 1e3, o.policy ? "with the walking policy" : "no policy", servo_dt * 1e3,
                    stall_limit * 1e3);
        std::signal(SIGINT, on_sigint);

        const auto origin = Clock::now() + std::chrono::milliseconds(100);
        const auto end = origin + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(o.seconds));

        // servo loop: first-order hold towards the newest target and a low-pass, per joint (arti_h1/servo.cpp shape)
        std::vector<double> servo_ticks;
        servo_ticks.reserve(static_cast<std::size_t>(o.seconds * servo_rate) + 16);
        std::atomic<double> target[JOINTS];
        for (auto& t : target) t.store(0.0);
        std::thread servo([&]() {
            const auto period = std::chrono::nanoseconds(static_cast<long long>(std::llround(1e9 * servo_dt)));
            double held[JOINTS]{};
            double filtered[JOINTS]{};
            volatile double sink = 0.0;
            auto next = origin;
            while (!stop_requested.load() && next < end) {
                std::this_thread::sleep_until(next);
                servo_ticks.push_back(seconds_since(origin, Clock::now()));
                for (int j = 0; j < JOINTS; ++j) {
                    held[j] += 0.1 * (target[j].load() - held[j]);
                    filtered[j] += 0.3 * (held[j] - filtered[j]);
                    sink = sink + filtered[j];
                }
                next += period;
            }
        });

        // control loop, in the main thread
        std::vector<double> control_ticks;
        std::vector<double> update_ms;
        control_ticks.reserve(static_cast<std::size_t>(o.seconds / control_dt) + 16);
        update_ms.reserve(control_ticks.capacity());
        {
            const auto period = std::chrono::microseconds(std::llround(control_dt * 1e6));
            std::mt19937 rng(1);
            std::uniform_real_distribution<double> uniform(-1.0, 1.0);
            std::vector<double> action(JOINTS, 0.0);
            auto next = origin;
            while (!stop_requested.load() && next < end) {
                std::this_thread::sleep_until(next);
                const auto t0 = Clock::now();
                control_ticks.push_back(seconds_since(origin, t0));
                if (policy) {
                    for (double& v : observation) v = uniform(rng);
                    policy->update(observation, action);
                    update_ms.push_back(std::chrono::duration<double, std::milli>(Clock::now() - t0).count());
                }
                for (int j = 0; j < JOINTS && j < static_cast<int>(action.size()); ++j) target[j].store(action[j]);
                next += period;
            }
        }
        servo.join();

        const timing::LoopReport control = timing::analyze_loop(control_ticks, 0.0, control_dt, stall_limit);
        const timing::LoopReport servo_report = timing::analyze_loop(servo_ticks, 0.0, servo_dt, stall_limit);

        std::printf("\n%-8s %7s %9s %9s %9s %9s %9s %7s %7s\n", "loop", "ticks", "period_ms", "late_mean", "late_p99",
                    "late_max", "gap_max", "missed", "stalls");
        print_loop("control", control_dt, control);
        print_loop("servo", servo_dt, servo_report);
        if (policy) {
            const timing::Summary u = timing::summarize(update_ms);
            std::printf("policy update: mean %.3f ms, p99 %.3f ms, max %.3f ms\n", u.mean, u.p99, u.max);
        }

        if (!o.out.empty()) {
            std::ofstream f(o.out);
            if (!f) throw std::runtime_error("cannot open " + o.out);
            f << "loop,tick,start_s,update_ms\n";
            for (std::size_t i = 0; i < control_ticks.size(); ++i) {
                f << "control," << i << ',' << control_ticks[i] << ',';
                if (i < update_ms.size()) f << update_ms[i];
                f << '\n';
            }
            for (std::size_t i = 0; i < servo_ticks.size(); ++i) f << "servo," << i << ',' << servo_ticks[i] << ",\n";
            std::printf("ticks: %s\n", o.out.c_str());
        }

        const bool complete = !stop_requested.load();
        const bool pass = complete && control.missed == 0 && control.stalls == 0;
        if (!complete) std::printf("stopped by Ctrl-C before %.0f s: no result\n", o.seconds);
        std::printf("%s: control loop missed %zu periods, %zu stalls over %.0f ms\n", pass ? "PASS" : "FAIL",
                    control.missed, control.stalls, stall_limit * 1e3);
        return pass ? 0 : 1;
    } catch (const std::exception& e) {
        std::cerr << "[loop_jitter] " << e.what() << std::endl;
        return 2;
    }
}
