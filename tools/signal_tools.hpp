#ifndef TOOLS_SIGNAL_TOOLS_HPP_
#define TOOLS_SIGNAL_TOOLS_HPP_

// Small signal helpers for the offline leg IMU analysis (tools/leg_imu_analyze.cpp): resampling, noise and drift,
// the time lag between two signals, spectrum peaks, link tilt from the gravity direction, a line fit with
// hysteresis, and how well two on / off signals agree. Pure: tests/test_signal_tools.cpp checks it on any PC.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace signal_tools {

constexpr double kPi = 3.14159265358979323846;

// Values of the series (t ascending) at t0, t0 + dt, ...: linear between samples, the end value outside.
inline std::vector<double> resample(const std::vector<double>& t, const std::vector<double>& v, double t0, double dt,
                                    std::size_t n) {
    std::vector<double> out(n, 0.0);
    if (t.empty() || t.size() != v.size()) return out;
    std::size_t j = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const double x = t0 + dt * static_cast<double>(i);
        while (j + 1 < t.size() && t[j + 1] <= x) ++j;
        if (x <= t.front()) {
            out[i] = v.front();
        } else if (j + 1 >= t.size()) {
            out[i] = v.back();
        } else {
            const double span = t[j + 1] - t[j];
            const double w = span > 0.0 ? (x - t[j]) / span : 0.0;
            out[i] = v[j] + w * (v[j + 1] - v[j]);
        }
    }
    return out;
}

struct Stats {
    std::size_t count{0};
    double mean{0.0};
    double std{0.0};     // around the mean
    double drift{0.0};   // least-squares slope, value per second
};

inline Stats stats(const std::vector<double>& t, const std::vector<double>& v) {
    Stats s;
    s.count = v.size();
    if (v.empty() || t.size() != v.size()) return s;
    double sum = 0.0, sum_t = 0.0;
    for (std::size_t i = 0; i < v.size(); ++i) {
        sum += v[i];
        sum_t += t[i];
    }
    const double n = static_cast<double>(v.size());
    s.mean = sum / n;
    const double mean_t = sum_t / n;
    double var = 0.0, stt = 0.0, stv = 0.0;
    for (std::size_t i = 0; i < v.size(); ++i) {
        var += (v[i] - s.mean) * (v[i] - s.mean);
        stt += (t[i] - mean_t) * (t[i] - mean_t);
        stv += (t[i] - mean_t) * (v[i] - s.mean);
    }
    s.std = std::sqrt(var / n);
    if (stt > 0.0) s.drift = stv / stt;
    return s;
}

struct Lag {
    bool valid{false};
    double lag{0.0};     // s: b(t) is closest to a(t - lag); positive = b comes later than a
    double score{0.0};   // correlation at that lag, -1 .. 1
};

// a and b on the same time grid (step dt). Tries every lag within +- max_lag; valid only when both signals vary.
inline Lag best_lag(const std::vector<double>& a, const std::vector<double>& b, double dt, double max_lag) {
    Lag best;
    const std::size_t n = std::min(a.size(), b.size());
    if (n < 8 || dt <= 0.0) return best;
    const long max_shift = std::min(static_cast<long>(max_lag / dt + 0.5), static_cast<long>(n) - 4);
    for (long shift = -max_shift; shift <= max_shift; ++shift) {
        // pairs a[i], b[i + shift]
        const long begin = std::max(0L, -shift);
        const long end = std::min(static_cast<long>(n), static_cast<long>(n) - shift);
        const long count = end - begin;
        if (count < 4) continue;
        double ma = 0.0, mb = 0.0;
        for (long i = begin; i < end; ++i) {
            ma += a[static_cast<std::size_t>(i)];
            mb += b[static_cast<std::size_t>(i + shift)];
        }
        ma /= static_cast<double>(count);
        mb /= static_cast<double>(count);
        double sab = 0.0, saa = 0.0, sbb = 0.0;
        for (long i = begin; i < end; ++i) {
            const double da = a[static_cast<std::size_t>(i)] - ma;
            const double db = b[static_cast<std::size_t>(i + shift)] - mb;
            sab += da * db;
            saa += da * da;
            sbb += db * db;
        }
        if (saa <= 0.0 || sbb <= 0.0) continue;
        const double score = sab / std::sqrt(saa * sbb);
        if (!best.valid || score > best.score) {
            best.valid = true;
            best.score = score;
            best.lag = static_cast<double>(shift) * dt;
        }
    }
    return best;
}

struct Peak {
    double hz{0.0};
    double amplitude{0.0};   // of a sine at that frequency, in the unit of the signal
};

// The 'count' largest peaks between min_hz and max_hz of a signal sampled at 'rate'. The mean is removed; the
// spectrum is averaged over half-overlapping windows of up to 4096 samples (at most 32 of them).
inline std::vector<Peak> spectrum_peaks(const std::vector<double>& v, double rate, double min_hz, double max_hz,
                                        std::size_t count) {
    std::vector<Peak> peaks;
    if (v.size() < 16 || rate <= 0.0) return peaks;
    const std::size_t window = std::min<std::size_t>(v.size(), 4096);
    const std::size_t hop = std::max<std::size_t>(window / 2, 1);
    std::size_t segments = (v.size() - window) / hop + 1;
    segments = std::min<std::size_t>(segments, 32);

    const std::size_t k_min = std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(min_hz * window / rate)));
    const std::size_t k_max = std::min(window / 2, static_cast<std::size_t>(std::floor(max_hz * window / rate)));
    if (k_max < k_min) return peaks;

    std::vector<double> hann(window);
    double hann_sum = 0.0;
    for (std::size_t i = 0; i < window; ++i) {
        hann[i] = 0.5 - 0.5 * std::cos(2.0 * kPi * static_cast<double>(i) / static_cast<double>(window));
        hann_sum += hann[i];
    }

    std::vector<double> amplitude(k_max + 1, 0.0);
    std::vector<double> x(window);
    for (std::size_t s = 0; s < segments; ++s) {
        const std::size_t start = s * hop;
        double mean = 0.0;
        for (std::size_t i = 0; i < window; ++i) mean += v[start + i];
        mean /= static_cast<double>(window);
        for (std::size_t i = 0; i < window; ++i) x[i] = (v[start + i] - mean) * hann[i];
        for (std::size_t k = k_min; k <= k_max; ++k) {
            const double w = 2.0 * kPi * static_cast<double>(k) / static_cast<double>(window);
            double re = 0.0, im = 0.0;
            for (std::size_t i = 0; i < window; ++i) {
                re += x[i] * std::cos(w * static_cast<double>(i));
                im -= x[i] * std::sin(w * static_cast<double>(i));
            }
            amplitude[k] += 2.0 * std::sqrt(re * re + im * im) / hann_sum;
        }
    }
    for (double& a : amplitude) a /= static_cast<double>(segments);

    for (std::size_t k = k_min; k <= k_max; ++k) {
        const double left = k > k_min ? amplitude[k - 1] : 0.0;
        const double right = k < k_max ? amplitude[k + 1] : 0.0;
        if (amplitude[k] > left && amplitude[k] >= right) {
            peaks.push_back({static_cast<double>(k) * rate / static_cast<double>(window), amplitude[k]});
        }
    }
    std::sort(peaks.begin(), peaks.end(), [](const Peak& a, const Peak& b) { return a.amplitude > b.amplitude; });
    if (peaks.size() > count) peaks.resize(count);
    return peaks;
}

// Direction of "up" in the sensor frame, from the orientation (sensor to world, w x y z). It does not depend on the
// heading, which drifts on an IMU without a magnetometer.
inline void up_in_sensor(const double q[4], double up[3]) {
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    up[0] = 2.0 * (x * z - w * y);
    up[1] = 2.0 * (y * z + w * x);
    up[2] = 1.0 - 2.0 * (x * x + y * y);
}

// Signed tilt of every sample against the first one (rad): the angle between the two "up" directions, signed
// about the axis the link turned around most (the axis at the largest tilt). All zero when the link did not tilt.
inline std::vector<double> tilt_change(const std::vector<double>& qw, const std::vector<double>& qx,
                                       const std::vector<double>& qy, const std::vector<double>& qz) {
    const std::size_t n = qw.size();
    std::vector<double> tilt(n, 0.0);
    if (n < 2) return tilt;
    const double q0[4] = {qw[0], qx[0], qy[0], qz[0]};
    double u0[3];
    up_in_sensor(q0, u0);

    std::vector<double> cross(3 * n, 0.0);
    std::vector<double> dot(n, 1.0);
    double largest = 0.0;
    double axis[3] = {0.0, 0.0, 0.0};
    for (std::size_t i = 0; i < n; ++i) {
        const double q[4] = {qw[i], qx[i], qy[i], qz[i]};
        double u[3];
        up_in_sensor(q, u);
        double* c = &cross[3 * i];
        c[0] = u0[1] * u[2] - u0[2] * u[1];
        c[1] = u0[2] * u[0] - u0[0] * u[2];
        c[2] = u0[0] * u[1] - u0[1] * u[0];
        dot[i] = u0[0] * u[0] + u0[1] * u[1] + u0[2] * u[2];
        const double norm = std::sqrt(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]);
        if (norm > largest) {
            largest = norm;
            for (int k = 0; k < 3; ++k) axis[k] = c[k] / norm;
        }
    }
    if (largest < 1e-9) return tilt;
    for (std::size_t i = 0; i < n; ++i) {
        const double* c = &cross[3 * i];
        tilt[i] = std::atan2(c[0] * axis[0] + c[1] * axis[1] + c[2] * axis[2], dot[i]);
    }
    return tilt;
}

struct Fit {
    std::size_t count{0};
    double slope{0.0};
    double offset{0.0};
    double rms{0.0};          // of y - (slope * x + offset)
    double hysteresis{0.0};   // mean residual while x rises minus mean residual while x falls (backlash shows here)
    std::size_t rising{0};
    std::size_t falling{0};
};

// y against x; x_rate is the rate of x (its sign splits the residuals), min_rate the smallest rate that counts.
inline Fit line_fit(const std::vector<double>& x, const std::vector<double>& y, const std::vector<double>& x_rate,
                    double min_rate) {
    Fit f;
    const std::size_t n = std::min(x.size(), y.size());
    f.count = n;
    if (n < 2) return f;
    double mx = 0.0, my = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        mx += x[i];
        my += y[i];
    }
    mx /= static_cast<double>(n);
    my /= static_cast<double>(n);
    double sxx = 0.0, sxy = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        sxx += (x[i] - mx) * (x[i] - mx);
        sxy += (x[i] - mx) * (y[i] - my);
    }
    if (sxx <= 0.0) return f;
    f.slope = sxy / sxx;
    f.offset = my - f.slope * mx;
    double sum2 = 0.0, up = 0.0, down = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double r = y[i] - (f.slope * x[i] + f.offset);
        sum2 += r * r;
        if (i < x_rate.size() && x_rate[i] > min_rate) {
            up += r;
            ++f.rising;
        } else if (i < x_rate.size() && x_rate[i] < -min_rate) {
            down += r;
            ++f.falling;
        }
    }
    f.rms = std::sqrt(sum2 / static_cast<double>(n));
    if (f.rising > 0 && f.falling > 0) {
        f.hysteresis = up / static_cast<double>(f.rising) - down / static_cast<double>(f.falling);
    }
    return f;
}

struct Agreement {
    std::size_t count{0};
    double same{0.0};     // share of samples where both are on or both off
    double a_on{0.0};     // share of samples where a is on
    double b_on{0.0};
};

inline Agreement agreement(const std::vector<bool>& a, const std::vector<bool>& b) {
    Agreement r;
    r.count = std::min(a.size(), b.size());
    if (r.count == 0) return r;
    std::size_t same = 0, a_on = 0, b_on = 0;
    for (std::size_t i = 0; i < r.count; ++i) {
        if (a[i] == b[i]) ++same;
        if (a[i]) ++a_on;
        if (b[i]) ++b_on;
    }
    const double n = static_cast<double>(r.count);
    r.same = static_cast<double>(same) / n;
    r.a_on = static_cast<double>(a_on) / n;
    r.b_on = static_cast<double>(b_on) / n;
    return r;
}

struct EdgeTiming {
    std::size_t matched{0};
    std::size_t unmatched{0};   // on-edges of 'a' with no on-edge of 'b' within the window
    double mean{0.0};           // s, b edge time minus a edge time (positive = b later)
    double std{0.0};
};

// Times of the off -> on edges of two signals on the same time grid, matched within +- window seconds.
inline EdgeTiming edge_timing(const std::vector<double>& t, const std::vector<bool>& a, const std::vector<bool>& b,
                              double window) {
    std::vector<double> ea, eb;
    const std::size_t n = std::min(t.size(), std::min(a.size(), b.size()));
    for (std::size_t i = 1; i < n; ++i) {
        if (a[i] && !a[i - 1]) ea.push_back(t[i]);
        if (b[i] && !b[i - 1]) eb.push_back(t[i]);
    }
    EdgeTiming r;
    std::vector<double> diffs;
    for (const double ta : ea) {
        bool found = false;
        double best = 0.0;
        for (const double tb : eb) {
            const double d = tb - ta;
            if (std::abs(d) <= window && (!found || std::abs(d) < std::abs(best))) {
                found = true;
                best = d;
            }
        }
        if (found) {
            diffs.push_back(best);
        } else {
            ++r.unmatched;
        }
    }
    r.matched = diffs.size();
    if (diffs.empty()) return r;
    for (const double d : diffs) r.mean += d;
    r.mean /= static_cast<double>(diffs.size());
    for (const double d : diffs) r.std += (d - r.mean) * (d - r.mean);
    r.std = std::sqrt(r.std / static_cast<double>(diffs.size()));
    return r;
}

} // namespace signal_tools

#endif // TOOLS_SIGNAL_TOOLS_HPP_
