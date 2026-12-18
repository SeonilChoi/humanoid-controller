// Motor command-timeout test (procedure: tools/comm_timeout.md on a generation branch).
//
// Question: when the host stops sending commands, what does one motor do? Keep running the last command, or stop
// (and after how long)? The program drives ONE motor at a slow constant velocity (kp = 0, kd > 0), then sends nothing
// for a gap, then sends a zero-torque command and reads where the motor is. The travel during the gap tells:
//   ratio = travel / (velocity * gap)  ~ 1  -> the motor kept running the last command for the whole gap
//                                      ~ 0  -> it stopped (or went limp) right away
//                                   between -> it stopped after about ratio * gap (timeout estimate)
// Each trial drives the motor back to its start position before the next one, so it never strays further than
// velocity * (run + gap) from where it started. Nothing in the motor is configured: only ordinary MIT / FOC commands.
//
// Usage: comm_timeout <motor.yaml> <motor_id> <out.csv> [--velocity V] [--kd KD] [--run-ms R]
//                             [--gaps 50,100,200,500,1000,2000] [--max-travel RAD] [--dry-run]
//   V, RAD are joint-side rad/s and rad. KD is in driver units (default: the motor's kd in motor.yaml).

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <fstream>
#include <future>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "hardware/motor/motor_interface.hpp"
#include "hardware/motor/motor_master.hpp"
#include "hardware/motor/cubemars_master.hpp"
#include "hardware/motor/unitree_master.hpp"

namespace {

using clock_type = std::chrono::steady_clock;
using motor_interface::motor_command_t;
using motor_interface::motor_state_t;

std::atomic<bool> stop_requested{false};
void on_sigint(int) { stop_requested.store(true); }

struct Options {
    std::string config;
    int motor_id{};
    std::string out;
    double velocity{0.3};
    double kd{-1.0};
    int run_ms{1000};
    std::vector<int> gaps{50, 100, 200, 500, 1000, 2000};
    double max_travel{1.0};
    bool dry_run{false};
};

struct MotorSpec {
    std::string type;
    std::string device;
    uint32_t period{};
    double gear_ratio{};
    int8_t axis{};
    uint32_t ppr{};
    double min{};
    double max{};
    double kd{};
};

std::vector<int> parse_gaps(const std::string& s) {
    std::vector<int> out;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, ',')) out.push_back(std::stoi(item));
    if (out.empty()) throw std::runtime_error("--gaps is empty");
    return out;
}

Options parse(int argc, char** argv) {
    if (argc < 4) {
        throw std::runtime_error("usage: comm_timeout <motor.yaml> <motor_id> <out.csv> [--velocity V] [--kd KD] "
                                 "[--run-ms R] [--gaps 50,100,...] [--max-travel RAD] [--dry-run]");
    }
    Options o;
    o.config = argv[1];
    o.motor_id = std::stoi(argv[2]);
    o.out = argv[3];
    for (int i = 4; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) throw std::runtime_error(a + " needs a value");
            return argv[++i];
        };
        if (a == "--velocity") o.velocity = std::stod(next());
        else if (a == "--kd") o.kd = std::stod(next());
        else if (a == "--run-ms") o.run_ms = std::stoi(next());
        else if (a == "--gaps") o.gaps = parse_gaps(next());
        else if (a == "--max-travel") o.max_travel = std::stod(next());
        else if (a == "--dry-run") o.dry_run = true;
        else throw std::runtime_error("unknown option " + a);
    }
    if (o.velocity <= 0.0) throw std::runtime_error("--velocity must be > 0");
    return o;
}

MotorSpec find_motor(const std::string& config, int motor_id) {
    const YAML::Node root = YAML::LoadFile(config);
    for (const auto& m : root["masters"]) {
        for (const auto& motor : m["motors"]) {
            if (motor["id"].as<int>() != motor_id) continue;
            MotorSpec s;
            s.type = m["type"].as<std::string>();
            s.device = m["device"].as<std::string>();
            s.period = m["period"].as<uint32_t>();
            s.gear_ratio = motor["gear_ratio"].as<double>();
            s.axis = static_cast<int8_t>(motor["axis"] ? motor["axis"].as<int>() : 1);
            s.ppr = motor["pulse_per_revolution"].as<uint32_t>();
            s.min = motor["min"].as<double>();
            s.max = motor["max"].as<double>();
            s.kd = motor["kd"] ? motor["kd"].as<double>() : 0.0;
            return s;
        }
    }
    throw std::runtime_error("motor id " + std::to_string(motor_id) + " not found in " + config);
}

// One motor, either real or simulated. update() returns false once the link counts as lost.
class Rig {
public:
    virtual ~Rig() = default;
    virtual bool update(const motor_command_t& cmd, motor_state_t& st) = 0;
    virtual void shutdown() = 0;
};

class RealRig : public Rig {
public:
    RealRig(const MotorSpec& s, int motor_id) {
        if (s.type == "unitree") master_ = std::make_unique<unitree::UnitreeMaster>(s.period, s.device);
        else if (s.type == "cubemars") master_ = std::make_unique<cubemars::CubemarsMaster>(s.period, s.device);
        else throw std::runtime_error("unsupported master type " + s.type);
        master_->add_motor(static_cast<uint8_t>(motor_id), s.gear_ratio, s.axis, s.ppr, s.min, s.max);
        master_->initialize();
    }

    // The CubeMars master blocks until the reply comes, so a motor that stopped answering would hang the program.
    // Run the update on a worker and give up after 1 s: the program then exits without sending anything more.
    bool update(const motor_command_t& cmd, motor_state_t& st) override {
        motor_state_t local = st;
        auto job = std::async(std::launch::async, [this, cmd, &local]() { master_->update(&cmd, &local); });
        if (job.wait_for(std::chrono::seconds(1)) != std::future_status::ready) {
            std::cerr << "[comm_timeout] motor does not answer (> 1 s). Exiting without sending more." << std::endl;
            std::quick_exit(2);
        }
        job.get();
        const bool replied = !master_->comm_lost();
        st = local;
        return replied;
    }

    void shutdown() override { master_->shutdown(); }

private:
    std::unique_ptr<motor_interface::MotorMaster> master_;
};

// Dry run: a motor that tracks the commanded velocity and keeps the last command for `timeout_s`, then stops.
class SimRig : public Rig {
public:
    explicit SimRig(double timeout_s) : timeout_s_(timeout_s) {}

    bool update(const motor_command_t& cmd, motor_state_t& st) override {
        const auto now = clock_type::now();
        advance(now);
        last_cmd_ = cmd;
        st.position = position_;
        st.velocity = velocity_;
        return true;
    }

    void shutdown() override {}

private:
    // the motor keeps the last command for timeout_s_ after it arrived, then stops
    void advance(clock_type::time_point now) {
        if (started_) {
            const double dt = std::chrono::duration<double>(now - last_step_).count();
            const double active = std::min(dt, timeout_s_);
            velocity_ = (dt < timeout_s_ && last_cmd_.kd > 0.0) ? last_cmd_.velocity : 0.0;
            if (last_cmd_.kd > 0.0) position_ += last_cmd_.velocity * active;
        }
        started_ = true;
        last_step_ = now;
    }

    double timeout_s_;
    bool started_{false};
    double position_{0.0};
    double velocity_{0.0};
    motor_command_t last_cmd_{};
    clock_type::time_point last_step_{};
};

struct Logger {
    std::ofstream f;
    clock_type::time_point t0;

    Logger(const std::string& path, clock_type::time_point start) : f(path), t0(start) {
        if (!f) throw std::runtime_error("cannot open " + path);
        f << "t_s,trial,gap_ms,phase,replied,cmd_velocity,cmd_kd,position,velocity,torque,temperature,error\n";
        f << std::fixed << std::setprecision(6);
    }

    void row(int trial, int gap_ms, const char* phase, bool replied, const motor_command_t& c, const motor_state_t& s) {
        f << std::chrono::duration<double>(clock_type::now() - t0).count() << ',' << trial << ',' << gap_ms << ','
          << phase << ',' << (replied ? 1 : 0) << ',' << c.velocity << ',' << c.kd << ',' << s.position << ','
          << s.velocity << ',' << s.torque << ',' << s.temperature << ',' << static_cast<int>(s.error) << '\n';
    }
};

motor_command_t velocity_command(double v, double kd) {
    motor_command_t c{};
    c.velocity = v;
    c.kd = kd;
    return c;
}

const motor_command_t ZERO_TORQUE{};  // kp = kd = torque = 0: the motor is limp

}  // namespace

int main(int argc, char** argv) {
    try {
        const Options o = parse(argc, argv);
        const MotorSpec spec = find_motor(o.config, o.motor_id);
        const double kd = o.kd >= 0.0 ? o.kd : spec.kd;
        const auto period = std::chrono::microseconds(spec.period);
        const int max_gap = *std::max_element(o.gaps.begin(), o.gaps.end());
        const double worst_travel = o.velocity * (o.run_ms + max_gap) / 1000.0;

        std::cout << "motor " << o.motor_id << " (" << spec.type << " on " << spec.device << "), velocity " << o.velocity
                  << " rad/s, kd " << kd << ", run " << o.run_ms << " ms, gaps";
        for (int g : o.gaps) std::cout << ' ' << g;
        std::cout << " ms\nworst-case travel from the start position: " << worst_travel << " rad (limit "
                  << o.max_travel << " rad)\n";
        if (worst_travel > o.max_travel) {
            std::cerr << "refused: velocity * (run + largest gap) exceeds --max-travel. Lower --velocity or the gaps."
                      << std::endl;
            return 1;
        }
        if (kd <= 0.0) {
            std::cerr << "refused: kd must be > 0 to make the motor follow the velocity (pass --kd)." << std::endl;
            return 1;
        }

        if (!o.dry_run) {
            std::cout << "\nThe motor will turn by up to " << worst_travel << " rad each way from where it is now.\n"
                      << "Check: e-stop in reach, the joint is free to move that far, nobody touches the robot.\n"
                      << "Type 'yes' to start: " << std::flush;
            std::string answer;
            std::getline(std::cin, answer);
            if (answer != "yes") {
                std::cout << "not started." << std::endl;
                return 0;
            }
        }

        std::signal(SIGINT, on_sigint);
        std::unique_ptr<Rig> rig;
        if (o.dry_run) rig = std::make_unique<SimRig>(0.3);
        else rig = std::make_unique<RealRig>(spec, o.motor_id);

        Logger log(o.out, clock_type::now());
        motor_state_t st{};
        auto next = clock_type::now();
        auto tick = [&](int trial, int gap, const char* phase, const motor_command_t& c) {
            next += period;
            std::this_thread::sleep_until(next);
            const bool ok = rig->update(c, st);
            log.row(trial, gap, phase, ok, c, st);
            return ok;
        };

        // settle limp for 0.5 s and take the start position
        for (int i = 0; i < 500000 / static_cast<int>(spec.period); ++i) tick(-1, 0, "settle", ZERO_TORQUE);
        const double home = st.position;

        std::cout << "\n trial  gap_ms  dir  expected_rad  travel_rad  ratio  first_reply" << std::endl;
        int trial = 0;
        for (int gap : o.gaps) {
            for (int dir : {+1, -1}) {
                if (stop_requested.load()) break;
                const motor_command_t run = velocity_command(dir * o.velocity, kd);

                // 1. run at constant velocity
                const auto run_end = clock_type::now() + std::chrono::milliseconds(o.run_ms);
                while (clock_type::now() < run_end && !stop_requested.load()) tick(trial, gap, "run", run);
                const double p0 = st.position;
                const auto t0 = clock_type::now();

                // 2. gap: send nothing
                std::this_thread::sleep_for(std::chrono::milliseconds(gap));

                // 3. first command after the gap is zero torque; its reply shows where the motor got to. A missed reply
                //    leaves the old status in place (the master keeps it), so wait for a status that changed.
                next = clock_type::now();
                const motor_state_t before = st;
                bool replied = false;
                for (int k = 0; k < 10 && !replied; ++k) {
                    tick(trial, gap, "after_gap", ZERO_TORQUE);
                    replied = st.position != before.position || st.velocity != before.velocity ||
                              st.torque != before.torque || st.temperature != before.temperature;
                }
                const double gap_s = std::chrono::duration<double>(clock_type::now() - t0).count();
                const double travel = (st.position - p0) * dir;
                const double expected = o.velocity * gap_s;
                std::cout << std::setw(6) << trial << std::setw(8) << gap << std::setw(5) << dir << std::setw(14)
                          << std::setprecision(4) << std::fixed << expected << std::setw(12) << travel << std::setw(7)
                          << std::setprecision(2) << travel / expected << std::setw(13) << (replied ? "ok" : "MISSED")
                          << std::endl;

                // 4. limp for 0.3 s, then drive back to the start position
                for (int i = 0; i < 300000 / static_cast<int>(spec.period); ++i) {
                    tick(trial, gap, "limp", ZERO_TORQUE);
                }
                const auto back_deadline = clock_type::now() + std::chrono::milliseconds(o.run_ms + gap + 2000);
                while (std::abs(st.position - home) > 0.02 && clock_type::now() < back_deadline &&
                       !stop_requested.load()) {
                    const double v = st.position > home ? -o.velocity : o.velocity;
                    tick(trial, gap, "return", velocity_command(v, kd));
                }
                for (int i = 0; i < 200000 / static_cast<int>(spec.period); ++i) {
                    tick(trial, gap, "limp", ZERO_TORQUE);
                }
                ++trial;
            }
        }

        for (int i = 0; i < 5; ++i) tick(-1, 0, "end", ZERO_TORQUE);
        rig->shutdown();
        std::cout << "\nlog: " << o.out << (stop_requested.load() ? " (stopped by Ctrl-C)" : "") << std::endl;
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "[comm_timeout] " << e.what() << std::endl;
        return 1;
    }
}
