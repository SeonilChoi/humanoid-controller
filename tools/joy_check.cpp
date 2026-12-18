#include <thread>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <string>
#include <iostream>
#include <stdexcept>

#include "hardware/joy/joy_handler.hpp"
#include "hardware/joy/joy_interface.hpp"

// Pad key check (any pad the joy yaml names; the labels are the Logitech F710 keys): one status line, refreshed
// every 50 ms, plus a log line on every button edge.
// Names are the PlayStation names used by the controller (A=cross, B=circle, X=square, Y=triangle, ...).

namespace {
volatile std::sig_atomic_t running = 1;
void on_sigint(int) { running = 0; }

struct button_t {
    const char* name;
    bool joy_interface::joy_data_t::* field;
};

const button_t BUTTONS[] = {
    {"A(cross)", &joy_interface::joy_data_t::cross},
    {"B(circle)", &joy_interface::joy_data_t::circle},
    {"X(square)", &joy_interface::joy_data_t::square},
    {"Y(triangle)", &joy_interface::joy_data_t::triangle},
    {"LB(l1)", &joy_interface::joy_data_t::l1},
    {"RB(r1)", &joy_interface::joy_data_t::r1},
    {"LT(l2)", &joy_interface::joy_data_t::l2},
    {"RT(r2)", &joy_interface::joy_data_t::r2},
    {"BACK(select)", &joy_interface::joy_data_t::select},
    {"START(start)", &joy_interface::joy_data_t::start},
    {"LOGITECH(center)", &joy_interface::joy_data_t::center},
};
}

int main(int argc, char* argv[]) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <config_file>   (e.g. ../config/hardware/f710.yaml)" << std::endl;
        return 1;
    }

    std::signal(SIGINT, on_sigint);

    try {
        joy_handler::JoyHandler joy_handler(argv[1]);
        joy_handler.start();
        std::cout << "[joy_check] opened. Press buttons / move sticks (Ctrl+C to quit)." << std::endl;

        joy_interface::joy_data_t data, prev;

        while (running) {
            joy_handler.read(data);

            for (const auto& b : BUTTONS) {
                if (data.*(b.field) != prev.*(b.field)) {
                    std::printf("\r%-120s\r%s %s\n", "", b.name, data.*(b.field) ? "pressed" : "released");
                }
            }
            prev = data;

            std::printf("\r%s | L(x %+5.2f, y %+5.2f) R(x %+5.2f, y %+5.2f) | LT %+5.2f RT %+5.2f | dpad(x %+2.0f, y %+2.0f)   ",
                        joy_handler.connected() ? "connected   " : "DISCONNECTED",
                        data.stick_lx, data.stick_ly, data.stick_rx, data.stick_ry,
                        data.l2_analog, data.r2_analog, data.dpad_x, data.dpad_y);
            std::fflush(stdout);

            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }

        std::printf("\n");
        joy_handler.stop();
    } catch (const std::exception& e) {
        std::cerr << "[joy_check] " << e.what() << std::endl;
        return 1;
    }

    return 0;
}
