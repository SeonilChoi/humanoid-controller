#include <thread>
#include <chrono>
#include <csignal>
#include <iostream>

#include "hardware/motor/motor_manager.hpp"
#include "hardware/motor/motor_interface.hpp"

// Motor bus check: opens every motor in the yaml with zero gains (kp = kd = 0, nothing moves), takes the start
// position as zero and prints each motor's position every 10 ms. Ctrl+C stops.

namespace {
volatile std::sig_atomic_t running = 1;
void on_sigint(int) { running = 0; }
}

int main(int argc, char* argv[])
{
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <motor yaml>   (e.g. ../config/hardware/unitree.yaml)" << std::endl;
        return 1;
    }

    std::signal(SIGINT, on_sigint);

    motor_manager::MotorManager motor_manager(argv[1]);

    motor_manager.start();
    
    int n_motors = motor_manager.number_of_motors();
    motor_interface::motor_command_t command[motor_interface::MAX_MOTORS]{};
    for (int i = 0; i < n_motors; ++i) {
        command[i].position = 0.0;
        command[i].kp = 0.0;
        command[i].kd = 0.0;
    }
    motor_manager.write(command);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    motor_manager.set_zero_offset();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    motor_interface::motor_state_t status[motor_interface::MAX_MOTORS]{};

    while (running) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        motor_manager.read(status);
        for (int i = 0; i < n_motors; ++i) {
            std::cout << "Motor Index: " << i << " Position: " << status[i].position << std::endl;
        }
        std::cout << std::endl;

    }

    motor_manager.stop();

    return 0;
}