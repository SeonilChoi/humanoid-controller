#include <algorithm>
#include <cmath>
#include <thread>
#include <chrono>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <string>

#include <yaml-cpp/yaml.h>

#include "robot/robots/ARTI_H1.hpp"

namespace {
volatile std::sig_atomic_t running = 1;
void on_sigint(int) { running = 0; }
}

int main(int argc, char* argv[])
{
    const auto usage = [&]() {
        std::cerr << "Usage: " << argv[0] << " <config_file> [--ppo | --model <file.onnx>] [--observe | --no-torque | --blind-imu] [--imu-calib | --no-imu-calib] [--no-homing] [--safety-link <safety_link.yaml>]" << std::endl;
        std::cerr << "  --ppo        run the RL-only (PPO) policy: robot.yaml ppo_model_file instead of model_file (AMP)" << std::endl;
        std::cerr << "  --model F    run the ONNX policy F instead of robot.yaml model_file (same obs / q_des interface)" << std::endl;
        std::cerr << "  --observe    home, stand in the default pose and print the observation at 5 Hz (no policy)" << std::endl;
        std::cerr << "  --no-torque  home, then BOTH legs limp (kp 0, damping only, no policy): put the robot on the jig at the" << std::endl;
        std::cerr << "               joint zero and read each joint and the suggested homing_offset (SUPPORT THE ROBOT)" << std::endl;
        std::cerr << "  --blind-imu  test: the policy gets the standing tilt and zero angular velocity instead of the IMU" << std::endl;
        std::cerr << "               (the IMU is still logged and still stops the robot on a fall)" << std::endl;
        std::cerr << "  --imu-calib  IMU stabilisation after standing up: gyro bias average (policy.imu_still_time, 10 s if 0) and" << std::endl;
        std::cerr << "               wait until the IMU roll / pitch agrees with the accelerometer (keep the robot still)" << std::endl;
        std::cerr << "  --no-imu-calib  skip the IMU stabilisation (no gyro bias removal). Default: policy.imu_still_time in the yaml" << std::endl;
        std::cerr << "  --no-homing  IMU test only: the motor ports and the joystick are NOT opened (no homing, no torque, no policy);" << std::endl;
        std::cerr << "               every IMU in robot.yaml 'sensors' is logged at policy.control_dt and printed at 5 Hz" << std::endl;
        std::cerr << "               (the rotating one is marked). No IMU stabilisation in this mode." << std::endl;
        std::cerr << "  --safety-link F  ESP32 safety board link config (e.g. ../config/robot/ARTI-H1/safety_link.yaml); default:" << std::endl;
        std::cerr << "               robot.yaml safety_link_config_file if set. With a link the motors get power only after the" << std::endl;
        std::cerr << "               operator re-arms (L1 + R1 + triangle held); not used with --no-homing" << std::endl;
    };
    if (argc < 2) {
        usage();
        return 1;
    }

    const std::string config_file = argv[1];
    std::string model_file;
    std::string safety_link_file;
    bool observe = false;
    bool blind_imu = false;
    bool no_torque = false;
    bool no_homing = false;
    int imu_calib = -1;   // -1 = yaml (policy.imu_still_time), 0 = off, 1 = on
    for (int i = 2; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--observe") {
            observe = true;
        } else if (arg == "--no-torque") {
            no_torque = true;
            observe = true;   // same loop as --observe, no policy
        } else if (arg == "--no-homing") {
            no_homing = true;
        } else if (arg == "--imu-calib") {
            imu_calib = 1;
        } else if (arg == "--no-imu-calib") {
            imu_calib = 0;
        } else if (arg == "--blind-imu") {
            blind_imu = true;
        } else if (arg == "--ppo") {
            const YAML::Node ppo = YAML::LoadFile(config_file)["ppo_model_file"];
            if (!ppo || ppo.as<std::string>().empty()) {
                std::cerr << "[main] --ppo: " << config_file << " has no ppo_model_file." << std::endl;
                return 1;
            }
            model_file = ppo.as<std::string>();
        } else if (arg == "--model" && i + 1 < argc) {
            model_file = argv[++i];
        } else if (arg == "--safety-link" && i + 1 < argc) {
            safety_link_file = argv[++i];
        } else {
            std::cerr << "[main] Unknown argument: " << arg << std::endl;
            usage();
            return 1;
        }
    }

    std::signal(SIGINT, on_sigint);

    if (no_homing) {
        // IMU test: only the sensors are opened, so nothing here can command a motor
        robot::ArtiH1 robot(config_file, model_file, true);
        std::cout << "[main] --no-homing: IMU test only. Motors and joystick are not opened"
                  << (no_torque ? " (--no-torque has no effect)" : "")
                  << (imu_calib == 1 ? "; --imu-calib is ignored" : "") << ". Ctrl+C to stop." << std::endl;
        robot.start();
        const auto kPeriod = std::chrono::microseconds(std::llround(robot.control_dt() * 1e6));
        const int print_every = std::max(1, static_cast<int>(std::lround(0.2 / robot.control_dt())));
        auto next_wakeup = std::chrono::steady_clock::now();
        for (int tick = 0; running; ++tick) {
            robot.imu_test_step();
            if (tick % print_every == 0) robot.print_imu_test();
            next_wakeup += kPeriod;
            std::this_thread::sleep_until(next_wakeup);
        }
        robot.stop();
        return 0;
    }

    robot::ArtiH1 robot(config_file, model_file, false, safety_link_file);

    if (imu_calib >= 0) robot.set_imu_calibration(imu_calib == 1);
    std::cout << "[main] IMU stabilisation: " << (robot.imu_still_time() > 0.0 ? "ON (" + std::to_string(robot.imu_still_time()) + " s gyro bias + attitude convergence)" : std::string("OFF"))
              << (imu_calib < 0 ? "  [from yaml]" : "  [from flag]") << std::endl;

    if (blind_imu) {
        robot.set_blind_imu(true);
        std::cout << "[main] --blind-imu: the policy does NOT see the IMU (tilt latched at start, angular velocity 0)." << std::endl;
    }

    robot.start();
    robot.safety_start();

    try {
        // ESP32 safety board: no motor power until the operator re-arms (no-op without a safety link)
        if (!robot.wait_for_motor_power([] { return running != 0; })) {
            robot.shutdown_servo();
            robot.stop();
            robot.safety_stop();
            return 0;
        }

        // the main thread feeds the safety heartbeat: sleep through robot.safety_sleep, not std::this_thread
        robot.safety_sleep(std::chrono::milliseconds(100));

        robot.initialize();

        if (observe) {
            // observation check only: the motors keep holding the default pose from initialize(); the observation is
            // logged at the control rate (policy.control_dt) and printed at ~5 Hz
            const auto kObservePeriod = std::chrono::microseconds(std::llround(robot.control_dt() * 1e6));
            const int print_every = std::max(1, static_cast<int>(std::lround(0.2 / robot.control_dt())));
            if (no_torque) robot.set_no_torque();
            auto next_wakeup = std::chrono::steady_clock::now();
            int tick = 0;
            while (running) {
                if (!robot.motors_running()) throw std::runtime_error("[main] Motor communication stopped (see the [MotorManager::run] message above).");
                robot.observation();
                robot.log_observation();
                robot.update_limp_stats();
                if (no_torque) {
                    if (tick++ % (2 * print_every + print_every / 2) == 0) robot.print_limp_report();   // 2 Hz
                } else if (tick++ % print_every == 0) {
                    robot.print_observation();
                }
                next_wakeup += kObservePeriod;
                std::this_thread::sleep_until(next_wakeup);
            }
            robot.stop();
            robot.safety_stop();
            return 0;
        }

        robot.safety_sleep(std::chrono::milliseconds(10000));

        // policy.control_dt: 1/60 s (velocity / amp policies), 0.02 s (olaf: 50 Hz, paper Sec. VII-C)
        const auto kControlPeriod = std::chrono::microseconds(std::llround(robot.control_dt() * 1e6));
        auto next_wakeup = std::chrono::steady_clock::now();

        while (running) {
            robot.observation();
            robot.control();

            next_wakeup += kControlPeriod;
            const auto now = std::chrono::steady_clock::now();
            if (next_wakeup < now) {
                next_wakeup = now;
            } else {
                std::this_thread::sleep_until(next_wakeup);
            }
        }
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        robot.shutdown_servo();
        robot.stop();
        robot.safety_stop();   // power request off: the ESP32 opens the motor contactor
        return 1;
    }

    robot.shutdown_servo();
    robot.stop();
    robot.safety_stop();
    return 0;
}