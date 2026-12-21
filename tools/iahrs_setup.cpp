// Reads, changes and restores the sync-output settings of one iAHRS IMU. Moves nothing, but 'apply' and 'restore'
// WRITE SETTINGS THAT THE IMU KEEPS (they are saved in the IMU and stay after power-off): run them only when asked to,
// on the IMU named, after 'read' made a record of the values it had.
//
//   read     asks the IMU for its settings, prints them and writes them to --record (refuses to overwrite a file).
//   apply    needs the record of this IMU. Turns the sync output on: output port, period, data mask and, with
//            --new-baud, the baud rate. Then saves and restarts the IMU and reads the settings back.
//   restore  writes the recorded values back, saves, restarts and reads them back.
// apply and restore list what they will send and go on only after "yes" is typed.
//
// Usage (from build/):
//   ./tools/iahrs_setup read    <device> --baud B --record imu0.txt
//   ./tools/iahrs_setup apply   <device> --baud B --record imu0.txt --period-ms P --data 0x8D [--new-baud N]
//   ./tools/iahrs_setup restore <device> --baud B --record imu0.txt
// --baud is the rate the IMU talks at now. Exit code: 0 done and read back as written, 1 read back differs, 2 error.
//
// Commands, from the vendor manual of the V1 hardware (firmware 1.x); NOT yet tried on a real unit, so check the
// 'read' output first: a name alone asks for a value ("sp" -> "sp=100"), "name=value" sets it; so = output port
// (1 = USB), sp = period in ms, sd = data mask, b2 = baud rate of the USB port (used after a restart), fw = save,
// rd = restart, vr = version. A command pauses the sync output of that port for some seconds.

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace {

const char* const kRecorded[] = {"so", "sp", "sd", "b2"};

speed_t to_speed(long baudrate) {
    switch (baudrate) {
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
        case 230400: return B230400;
        case 460800: return B460800;
        case 921600: return B921600;
        default: throw std::runtime_error("unsupported baud rate " + std::to_string(baudrate));
    }
}

class Port {
public:
    Port(const std::string& device, long baudrate) {
        fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) throw std::runtime_error("cannot open " + device + ": " + std::strerror(errno));
        struct termios tio{};
        if (tcgetattr(fd_, &tio) != 0) throw std::runtime_error("not a serial port: " + device);
        cfmakeraw(&tio);
        tio.c_cflag = CS8 | CLOCAL | CREAD;
        tio.c_iflag &= ~(IXON | IXOFF);
        cfsetspeed(&tio, to_speed(baudrate));
        tio.c_cc[VTIME] = 0;
        tio.c_cc[VMIN] = 0;
        if (tcsetattr(fd_, TCSAFLUSH, &tio) != 0) throw std::runtime_error("cannot set up " + device);
    }

    ~Port() {
        if (fd_ >= 0) ::close(fd_);
    }

    Port(const Port&) = delete;
    Port& operator=(const Port&) = delete;

    void send(const std::string& command) {
        const std::string line = command + "\n";
        if (::write(fd_, line.data(), line.size()) != static_cast<ssize_t>(line.size())) {
            throw std::runtime_error("write failed");
        }
    }

    // Sends 'name' and returns the value of the "name=value" line among what comes back (sync lines are skipped);
    // false when no such line came in time.
    bool query(const std::string& name, std::string& value, int timeout_ms = 500) {
        tcflush(fd_, TCIFLUSH);
        send(name);
        const std::string prefix = name + "=";
        std::string pending;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);

        while (true) {
            const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
                deadline - std::chrono::steady_clock::now()).count();
            if (left <= 0) return false;
            struct pollfd pfd{fd_, POLLIN, 0};
            const int ready = ::poll(&pfd, 1, static_cast<int>(left));
            if (ready < 0 && errno != EINTR) throw std::runtime_error("port error");
            if (ready <= 0) continue;
            char buffer[512];
            const ssize_t n = ::read(fd_, buffer, sizeof(buffer));
            if (n < 0 && (errno == EAGAIN || errno == EINTR)) continue;
            if (n <= 0) throw std::runtime_error("port closed");
            pending.append(buffer, static_cast<std::size_t>(n));

            std::size_t end;
            while ((end = pending.find('\n')) != std::string::npos) {
                std::string line = pending.substr(0, end);
                pending.erase(0, end + 1);
                while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
                if (line.compare(0, prefix.size(), prefix) == 0) {
                    value = line.substr(prefix.size());
                    return true;
                }
            }
        }
    }

private:
    int fd_{-1};
};

std::map<std::string, std::string> read_settings(Port& port) {
    std::map<std::string, std::string> values;
    for (const char* name : kRecorded) {
        std::string value;
        bool ok = false;
        for (int attempt = 0; attempt < 3 && !ok; ++attempt) ok = port.query(name, value);
        if (!ok) throw std::runtime_error(std::string("no answer to '") + name + "' (wrong --baud, or not an iAHRS?)");
        values[name] = value;
    }
    return values;
}

void print_settings(const char* title, const std::map<std::string, std::string>& values) {
    std::printf("%s\n", title);
    for (const auto& [name, value] : values) std::printf("  %s=%s\n", name.c_str(), value.c_str());
}

std::map<std::string, std::string> load_record(const std::string& path, const std::string& device) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("no record " + path + ": run 'read' on this IMU first");
    std::map<std::string, std::string> values;
    std::string line;
    while (std::getline(in, line)) {
        const std::size_t eq = line.find('=');
        if (line.empty() || line[0] == '#' || eq == std::string::npos) continue;
        values[line.substr(0, eq)] = line.substr(eq + 1);
    }
    if (values["device"] != device) {
        throw std::runtime_error("record " + path + " is of " + values["device"] + ", not of " + device);
    }
    for (const char* name : kRecorded) {
        if (values.find(name) == values.end()) throw std::runtime_error(std::string("record has no ") + name);
    }
    return values;
}

bool confirm(const std::string& device, const std::vector<std::string>& commands) {
    std::printf("\nThis WRITES settings that the IMU on %s keeps after power-off:\n", device.c_str());
    for (const std::string& c : commands) std::printf("  %s\n", c.c_str());
    std::printf("Type yes to send them: ");
    std::fflush(stdout);
    std::string answer;
    std::getline(std::cin, answer);
    return answer == "yes";
}

// Numbers may come back in another notation (0x8D, 205): compare as numbers when both parse.
bool same_value(const std::string& a, const std::string& b) {
    char* ea = nullptr;
    char* eb = nullptr;
    const long va = std::strtol(a.c_str(), &ea, 0);
    const long vb = std::strtol(b.c_str(), &eb, 0);
    if (ea != a.c_str() && *ea == '\0' && eb != b.c_str() && *eb == '\0') return va == vb;
    return a == b;
}

int write_and_verify(const std::string& device, long baud, const std::map<std::string, std::string>& wanted) {
    std::vector<std::string> commands;
    for (const char* name : kRecorded) commands.push_back(std::string(name) + "=" + wanted.at(name));
    commands.emplace_back("fw");
    commands.emplace_back("rd");

    if (!confirm(device, commands)) {
        std::printf("nothing sent\n");
        return 2;
    }

    {
        Port port(device, baud);
        for (const std::string& c : commands) {
            port.send(c);
            std::this_thread::sleep_for(std::chrono::milliseconds(c == "fw" ? 1000 : 100));
        }
    }

    std::this_thread::sleep_for(std::chrono::seconds(3));   // restart

    const long new_baud = std::strtol(wanted.at("b2").c_str(), nullptr, 0);
    Port port(device, new_baud);
    const std::map<std::string, std::string> now = read_settings(port);
    print_settings("read back after the restart:", now);

    bool ok = true;
    for (const char* name : kRecorded) {
        if (!same_value(now.at(name), wanted.at(name))) {
            std::printf("DIFFERS: %s is %s, wanted %s\n", name, now.at(name).c_str(), wanted.at(name).c_str());
            ok = false;
        }
    }
    std::printf("%s\n", ok ? "DONE" : "FAIL");
    return ok ? 0 : 1;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 3) {
        std::cerr << "usage: iahrs_setup read|apply|restore <device> --baud B --record FILE "
                     "[--period-ms P --data MASK [--new-baud N]]" << std::endl;
        return 2;
    }

    const std::string action = argv[1];
    const std::string device = argv[2];
    std::string record;
    long baud = 0, new_baud = 0, period_ms = 0, data = -1;

    for (int i = 3; i < argc; ++i) {
        const std::string arg = argv[i];
        const char* v = i + 1 < argc ? argv[i + 1] : nullptr;
        if (v == nullptr) {
            std::cerr << "incomplete argument: " << arg << std::endl;
            return 2;
        }
        ++i;
        if (arg == "--baud") {
            baud = std::strtol(v, nullptr, 0);
        } else if (arg == "--record") {
            record = v;
        } else if (arg == "--period-ms") {
            period_ms = std::strtol(v, nullptr, 0);
        } else if (arg == "--data") {
            data = std::strtol(v, nullptr, 0);
        } else if (arg == "--new-baud") {
            new_baud = std::strtol(v, nullptr, 0);
        } else {
            std::cerr << "unknown argument: " << arg << std::endl;
            return 2;
        }
    }

    try {
        if (baud <= 0 || record.empty()) throw std::runtime_error("--baud and --record are needed");
        to_speed(baud);

        if (action == "read") {
            if (std::ifstream(record).good()) throw std::runtime_error(record + " exists: keep it, pick another name");
            std::map<std::string, std::string> values;
            std::string version;
            {
                Port port(device, baud);
                values = read_settings(port);
                port.query("vr", version);
            }
            print_settings("settings now:", values);
            std::printf("  version: %s\n", version.c_str());
            std::ofstream out(record);
            if (!out) throw std::runtime_error("cannot write " + record);
            out << "# iAHRS settings before any change; tools/iahrs_setup restore writes them back\n";
            out << "device=" << device << "\n";
            out << "version=" << version << "\n";
            for (const auto& [name, value] : values) out << name << "=" << value << "\n";
            std::printf("recorded in %s\n", record.c_str());
            return 0;
        }

        if (action == "apply") {
            std::map<std::string, std::string> wanted = load_record(record, device);
            if (period_ms < 1 || period_ms > 60000) throw std::runtime_error("--period-ms 1..60000 is needed");
            if (data < 1 || data > 0x7FF) throw std::runtime_error("--data 0x001..0x7FF is needed");
            if (new_baud != 0) to_speed(new_baud);
            char mask[16];
            std::snprintf(mask, sizeof(mask), "0x%lX", data);
            wanted["so"] = "1";
            wanted["sp"] = std::to_string(period_ms);
            wanted["sd"] = mask;
            wanted["b2"] = std::to_string(new_baud != 0 ? new_baud : baud);
            return write_and_verify(device, baud, wanted);
        }

        if (action == "restore") {
            return write_and_verify(device, baud, load_record(record, device));
        }

        throw std::runtime_error("unknown action " + action);
    } catch (const std::exception& e) {
        std::cerr << "[iahrs_setup] " << e.what() << std::endl;
        return 2;
    }
}
