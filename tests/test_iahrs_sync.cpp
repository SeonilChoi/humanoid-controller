// Host-only test of hardware/imu/iahrs_sync.hpp (sync data line parser and line splitter).

#include <cmath>
#include <string>
#include <vector>

#include "hardware/imu/iahrs_sync.hpp"
#include "tests/check.hpp"

namespace {

using namespace imu::iahrs_sync;

bool near(double a, double b) { return std::abs(a - b) < 1e-9; }

void test_value_count() {
    CHECK_EQ(value_count(0), -1);
    CHECK_EQ(value_count(0x800), -1);
    CHECK_EQ(value_count(kTime), 1);
    CHECK_EQ(value_count(0x8D), 11);     // time, acceleration, angular velocity, quaternion
    CHECK_EQ(value_count(0x7FF), 33);
}

void test_parse() {
    Sample s;
    CHECK(parse_line("12345,0.0,0.0,1.0,90.0,0.0,-180.0,2.0,0.0,0.0,0.0", 0x8D, s));
    CHECK_EQ(s.fields, 0x8Du);
    CHECK(near(s.device_time, 12.345));
    CHECK(near(s.acceleration[2], kStandardGravity));
    CHECK(near(s.angular_velocity[0], 3.14159265358979323846 / 2.0));
    CHECK(near(s.angular_velocity[2], -3.14159265358979323846));
    CHECK(near(s.orientation[0], 1.0));  // normalized
    CHECK(near(s.orientation[1], 0.0));

    // spaces, a name= prefix and a trailing carriage return are accepted
    CHECK(parse_line("sd=7, 36.5 ,0,0,1\r", kTime | kTemperature | kAcceleration, s));
    CHECK(near(s.device_time, 0.007));
    CHECK(near(s.temperature, 36.5));
}

void test_parse_rejects() {
    Sample s;
    s.device_time = 5.0;
    CHECK(!parse_line("", 0x8D, s));
    CHECK(!parse_line("1,2,3", 0x8D, s));                                   // too few
    CHECK(!parse_line("1,0,0,1,0,0,0,1,0,0,0,9", 0x8D, s));                 // too many
    CHECK(!parse_line("1,0,0,1,0,0,0,1,0,0,x", 0x8D, s));                   // not a number
    CHECK(!parse_line("1,0,0,1,0,0,0,1,0,0,0 trailing", 0x8D, s));
    CHECK(!parse_line("1,0,0,1,0,0,0,0,0,0,0", 0x8D, s));                   // zero quaternion
    CHECK(!parse_line("1,0,0,nan,0,0,0,1,0,0,0", 0x8D, s));
    CHECK(!parse_line("q=1,0,0,0", 0x8D, s));                               // a reply to a request, not a sync line
    CHECK(!parse_line("1", 0, s));
    CHECK(near(s.device_time, 5.0));                                        // untouched on failure
}

void test_splitter() {
    LineSplitter splitter(16);
    std::vector<std::string> lines;

    const std::string a = "1,2,3\r\n4,5";
    splitter.feed(a.data(), a.size(), lines);
    CHECK_EQ(lines.size(), 1u);
    CHECK(lines[0] == "1,2,3");

    const std::string b = ",6\n\n\r\n7\n";
    splitter.feed(b.data(), b.size(), lines);
    CHECK_EQ(lines.size(), 3u);
    CHECK(lines[1] == "4,5,6");
    CHECK(lines[2] == "7");

    // a line longer than the limit is dropped whole, the next one is kept
    const std::string c = "0123456789012345678901234567890\nok\n";
    splitter.feed(c.data(), c.size(), lines);
    CHECK_EQ(lines.size(), 4u);
    CHECK(lines[3] == "ok");
    CHECK_EQ(splitter.overflows(), 1u);

    // reset forgets a partial line
    const std::string d = "half";
    splitter.feed(d.data(), d.size(), lines);
    splitter.reset();
    const std::string e = "whole\n";
    splitter.feed(e.data(), e.size(), lines);
    CHECK(lines.back() == "whole");
}

} // namespace

int main() {
    test_value_count();
    test_parse();
    test_parse_rejects();
    test_splitter();
    return test::result("test_iahrs_sync");
}
