// Host-only test of tools/signal_tools.hpp.

#include <cmath>
#include <vector>

#include "tests/check.hpp"
#include "tools/signal_tools.hpp"

namespace {

using namespace signal_tools;

bool near(double a, double b, double eps = 1e-9) { return std::abs(a - b) < eps; }

void test_resample() {
    const std::vector<double> t = {0.0, 1.0, 3.0};
    const std::vector<double> v = {0.0, 10.0, 30.0};
    const std::vector<double> r = resample(t, v, -1.0, 1.0, 6);   // -1 0 1 2 3 4
    CHECK(near(r[0], 0.0));
    CHECK(near(r[1], 0.0));
    CHECK(near(r[2], 10.0));
    CHECK(near(r[3], 20.0));
    CHECK(near(r[4], 30.0));
    CHECK(near(r[5], 30.0));
    CHECK_EQ(resample({}, {}, 0.0, 1.0, 3).size(), 3u);
}

void test_stats() {
    std::vector<double> t, v;
    for (int i = 0; i < 100; ++i) {
        t.push_back(0.1 * i);
        v.push_back(2.0 + 0.5 * (0.1 * i) + (i % 2 == 0 ? 0.01 : -0.01));
    }
    const Stats s = stats(t, v);
    CHECK_EQ(s.count, 100u);
    CHECK(near(s.drift, 0.5, 1e-3));
    CHECK(near(s.mean, 2.0 + 0.5 * 4.95, 1e-6));
    CHECK(s.std > 1.0);
    const Stats flat = stats({0.0, 1.0, 2.0}, {3.0, 3.0, 3.0});
    CHECK(near(flat.std, 0.0));
    CHECK(near(flat.drift, 0.0));
}

void test_best_lag() {
    const double dt = 0.01;
    std::vector<double> a, b;
    auto bump = [](double t) { return std::exp(-(t - 3.0) * (t - 3.0) / 0.02) + 0.6 * std::exp(-(t - 5.5) * (t - 5.5) / 0.05); };
    for (int i = 0; i < 1000; ++i) {
        const double t = dt * i;
        a.push_back(bump(t));
        b.push_back(2.0 * bump(t - 0.37) + 1.0);   // later by 0.37 s, other scale and offset
    }
    const Lag lag = best_lag(a, b, dt, 2.0);
    CHECK(lag.valid);
    CHECK(near(lag.lag, 0.37, 0.011));
    CHECK(lag.score > 0.99);

    const Lag other = best_lag(b, a, dt, 2.0);
    CHECK(near(other.lag, -0.37, 0.011));

    const std::vector<double> flat(1000, 1.0);
    CHECK(!best_lag(a, flat, dt, 2.0).valid);
}

void test_spectrum_peaks() {
    const double rate = 200.0;
    std::vector<double> v;
    for (int i = 0; i < 6000; ++i) {
        const double t = i / rate;
        v.push_back(5.0 + 2.0 * std::sin(2.0 * kPi * 12.0 * t) + 0.5 * std::sin(2.0 * kPi * 31.0 * t));
    }
    const std::vector<Peak> peaks = spectrum_peaks(v, rate, 1.0, 90.0, 2);
    CHECK_EQ(peaks.size(), 2u);
    if (peaks.size() == 2) {
        CHECK(near(peaks[0].hz, 12.0, 0.1));
        CHECK(near(peaks[0].amplitude, 2.0, 0.2));
        CHECK(near(peaks[1].hz, 31.0, 0.1));
        CHECK(near(peaks[1].amplitude, 0.5, 0.1));
    }
    CHECK(spectrum_peaks({1.0, 2.0}, rate, 1.0, 90.0, 2).empty());
}

// quaternion of a rotation by 'angle' about the sensor y axis, after a heading turn about world z
void quat(double heading, double angle, double q[4]) {
    const double hz[4] = {std::cos(heading / 2), 0.0, 0.0, std::sin(heading / 2)};
    const double py[4] = {std::cos(angle / 2), 0.0, std::sin(angle / 2), 0.0};
    q[0] = hz[0] * py[0];   // hz * py, written out
    q[1] = -hz[3] * py[2];
    q[2] = hz[0] * py[2];
    q[3] = hz[3] * py[0];
}

void test_tilt_change() {
    std::vector<double> w, x, y, z, expected;
    for (int i = 0; i <= 100; ++i) {
        const double angle = 0.5 * std::sin(2.0 * kPi * i / 100.0);   // +- 0.5 rad about y
        const double heading = 0.01 * i;                                 // heading drifts meanwhile
        double q[4];
        quat(heading, angle, q);
        w.push_back(q[0]);
        x.push_back(q[1]);
        y.push_back(q[2]);
        z.push_back(q[3]);
        expected.push_back(angle);
    }
    const std::vector<double> tilt = tilt_change(w, x, y, z);
    bool ok = true;
    const double sign = tilt[25] > 0.0 ? 1.0 : -1.0;   // the sign of the axis is free
    for (std::size_t i = 0; i < tilt.size(); ++i) ok = ok && near(sign * tilt[i], expected[i], 1e-6);
    CHECK(ok);
    CHECK(near(std::abs(tilt[25]), 0.5, 1e-6));

    const std::vector<double> still = tilt_change({1, 1, 1}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0});
    CHECK(near(still[2], 0.0));
}

void test_line_fit() {
    std::vector<double> x, y, rate;
    for (int i = 0; i < 200; ++i) {
        const bool up = i < 100;
        const double xi = up ? 0.01 * i : 0.01 * (200 - i);
        x.push_back(xi);
        rate.push_back(up ? 1.0 : -1.0);
        y.push_back(0.9 * xi + 0.2 + (up ? -0.01 : 0.01));   // lags by 0.01 each way: 0.02 of backlash
    }
    const Fit f = line_fit(x, y, rate, 0.1);
    CHECK(near(f.slope, 0.9, 1e-3));
    CHECK(near(f.offset, 0.2, 1e-2));
    CHECK(near(f.hysteresis, -0.02, 1e-3));
    CHECK(near(f.rms, 0.01, 1e-3));
    CHECK_EQ(f.rising, 100u);
    CHECK_EQ(f.falling, 100u);
    CHECK_EQ(line_fit({1.0}, {1.0}, {0.0}, 0.1).count, 1u);
}

void test_agreement_and_edges() {
    std::vector<double> t;
    std::vector<bool> a, b;
    for (int i = 0; i < 400; ++i) {
        t.push_back(0.01 * i);
        a.push_back((i / 50) % 2 == 1);             // on at 0.5, 1.5, 2.5, 3.5
        b.push_back(((i - 3) / 50) % 2 == 1 && i >= 3 && i < 300);   // 0.03 s later, missing the last one
    }
    const Agreement g = agreement(a, b);
    CHECK_EQ(g.count, 400u);
    CHECK(g.same > 0.8 && g.same < 1.0);
    CHECK(near(g.a_on, 0.5));

    const EdgeTiming e = edge_timing(t, a, b, 0.2);
    CHECK_EQ(e.matched, 3u);
    CHECK_EQ(e.unmatched, 1u);
    CHECK(near(e.mean, 0.03, 1e-9));
    CHECK(near(e.std, 0.0, 1e-9));
    CHECK_EQ(agreement({}, {}).count, 0u);
}

} // namespace

int main() {
    test_resample();
    test_stats();
    test_best_lag();
    test_spectrum_peaks();
    test_tilt_change();
    test_line_fit();
    test_agreement_and_edges();
    return test::result("test_signal_tools");
}
