// Parity of the Olaf observation / action numerics (arti_h1/olaf_math.hpp, the code ArtiH1 runs) with the training env
// (humanoid-sim ArtiH1OlafEnv). The reference numbers come only from the env: arti_h1/gen_olaf_parity_fixture.py runs it
// on the Isaac machine and records, per control step, the env's inputs and outputs. This test feeds the same inputs
// through the C++ functions and compares.
//
//   test_olaf_parity <fixture.txt>
//
// Fixture: one record per line, "<tag> <numbers...>" (layout in gen_olaf_parity_fixture.py), '#' = comment:
//   blend_setup  knn, walk range (3 x min max), number of keys, keys      -> project_walk
//   blend        g (3), env projection (3)
//   lowpass      hz, actuator rate, env alpha                                -> lowpass_alpha
//   slew         rate limit, actuator rate, env slew per tick               -> slew_per_tick
//   obs          inputs (see read_obs), env actor observation               -> build_observation
//   advance      inputs, env phase / path frame / g after the step          -> advance
//   servo        n, slew, alpha, q_des_prev, q_des, q_filt, env q_filt after each of the n ticks -> servo_tick
// The env runs in float32, so the tolerances are float32 sized.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "arti_h1/olaf_math.hpp"

#include "tests/check.hpp"

namespace {

using robot::olaf::JointArray;

constexpr double kTolObs = 1e-4;
constexpr double kTolStep = 2e-5;
constexpr double kTolBlend = 2e-5;
constexpr double kTolConst = 1e-9;

struct Reader {
    std::vector<double> v;
    std::size_t i{0};
    bool ok{true};

    double next() {
        if (i >= v.size()) {
            ok = false;
            return 0.0;
        }
        return v[i++];
    }
    template <std::size_t N>
    std::array<double, N> arr() {
        std::array<double, N> a{};
        for (auto& x : a) x = next();
        return a;
    }
    Eigen::Vector3d vec3() {
        const double x = next(), y = next(), z = next();
        return Eigen::Vector3d(x, y, z);
    }
};

struct MaxErr {
    double value{0.0};
    long count{0};
    void add(double e) {
        value = std::max(value, e);
        ++count;
    }
};

MaxErr err_obs, err_advance, err_servo, err_blend, err_const;

bool within(double a, double b, double tol, MaxErr& m) {
    if (std::isinf(a) && std::isinf(b)) return true;
    const double e = std::abs(a - b);
    m.add(e);
    return e <= tol;
}

std::vector<std::array<double, 3>> keys;
std::array<std::array<double, 2>, 3> walk_range{};
int knn = 0;

void blend_setup(Reader& r) {
    knn = static_cast<int>(r.next());
    for (auto& range : walk_range) range = r.arr<2>();
    const int n = static_cast<int>(r.next());
    keys.clear();
    for (int k = 0; k < n; ++k) keys.push_back(r.arr<3>());
    CHECK(r.ok && n > 0 && knn > 0);
}

void blend(Reader& r, int line) {
    const auto g = r.arr<3>();
    const auto expected = r.arr<3>();
    CHECK(r.ok && !keys.empty());
    const auto p = robot::olaf::project_walk(g, keys, walk_range, knn);
    for (std::size_t i = 0; i < 3; ++i) {
        if (!within(p[i], expected[i], kTolBlend, err_blend)) {
            std::printf("line %d: blend[%zu] C++ %.9g env %.9g\n", line, i, p[i], expected[i]);
            CHECK(false);
        }
    }
}

void lowpass(Reader& r, int line) {
    const double hz = r.next(), rate = r.next(), expected = r.next();
    CHECK(r.ok);
    const double a = robot::olaf::lowpass_alpha(hz, rate);
    if (!within(a, expected, kTolConst, err_const)) {
        std::printf("line %d: lowpass alpha C++ %.12g env %.12g\n", line, a, expected);
        CHECK(false);
    }
}

void slew(Reader& r, int line) {
    const double limit = r.next(), rate = r.next(), expected = r.next();
    CHECK(r.ok);
    const double s = robot::olaf::slew_per_tick(limit, rate);
    // the env has no slew limit (inf) where the controller uses 1e9 rad per tick: both never clamp
    const bool same = std::isinf(expected) ? s >= 1e9 : within(s, expected, kTolConst, err_const);
    if (!same) {
        std::printf("line %d: slew C++ %.12g env %.12g\n", line, s, expected);
        CHECK(false);
    }
}

void obs(Reader& r, int line) {
    robot::olaf::ObservationInput in;
    in.walking = r.next() != 0.0;
    in.phase = r.next();
    in.path = r.arr<3>();
    in.pos = r.vec3();
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) in.R(i, j) = r.next();
    }
    in.vel = r.vec3();
    in.gyro = r.vec3();
    in.joint_pos = r.arr<12>();
    in.default_pose = r.arr<12>();
    in.joint_vel = r.arr<12>();
    in.action = r.arr<12>();
    in.action_prev = r.arr<12>();
    in.temperature = r.arr<12>();
    in.thermal_clip = r.arr<2>();
    in.g = r.arr<4>();
    const std::size_t n = static_cast<std::size_t>(r.next());
    std::vector<double> expected(n);
    for (auto& x : expected) x = r.next();
    CHECK(r.ok);
    if (!r.ok) return;

    std::vector<double> o;
    robot::olaf::build_observation(in, o);
    const std::size_t want = in.walking ? robot::olaf::kWalkObservationSize : robot::olaf::kStandObservationSize;
    CHECK_EQ(o.size(), want);
    CHECK_EQ(expected.size(), want);
    if (o.size() != expected.size()) return;
    for (std::size_t i = 0; i < o.size(); ++i) {
        if (!within(o[i], expected[i], kTolObs, err_obs)) {
            std::printf("line %d: obs[%zu] C++ %.9g env %.9g\n", line, i, o[i], expected[i]);
            CHECK(false);
        }
    }
}

void advance(Reader& r, int line) {
    robot::olaf::AdvanceInput in;
    in.walking = r.next() != 0.0;
    in.dt = r.next();
    in.walk_period = r.next();
    double phase = r.next();
    auto path = r.arr<3>();
    auto g = r.arr<4>();
    in.g_target = r.arr<4>();
    in.stand_rate = r.arr<4>();
    in.feet_world[0] = r.vec3();
    in.feet_world[1] = r.vec3();
    in.feet_yaw = r.arr<2>();
    in.pos = r.vec3();
    in.root_yaw = r.next();
    in.stand_path_tau = r.next();
    in.path_max_distance = r.next();
    in.path_max_yaw = r.next();
    const double phase_expected = r.next();
    const auto path_expected = r.arr<3>();
    const auto g_expected = r.arr<4>();
    CHECK(r.ok);
    if (!r.ok) return;

    robot::olaf::advance(in, phase, path, g);
    const auto report = [line](const char* what, std::size_t i, double c, double e) {
        std::printf("line %d: advance %s[%zu] C++ %.9g env %.9g\n", line, what, i, c, e);
        CHECK(false);
    };
    if (!within(phase, phase_expected, kTolStep, err_advance)) report("phase", 0, phase, phase_expected);
    for (std::size_t i = 0; i < 2; ++i) {
        if (!within(path[i], path_expected[i], kTolStep, err_advance)) report("path", i, path[i], path_expected[i]);
    }
    // heading: compare modulo 2 pi
    const double dpsi = robot::olaf::wrap_angle(path[2] - path_expected[2]);
    if (!within(dpsi, 0.0, kTolStep, err_advance)) report("path", 2, path[2], path_expected[2]);
    const std::size_t ng = in.walking ? 3 : 4;
    for (std::size_t i = 0; i < ng; ++i) {
        if (!within(g[i], g_expected[i], kTolStep, err_advance)) report("g", i, g[i], g_expected[i]);
    }
}

void servo(Reader& r, int line) {
    const int n = static_cast<int>(r.next());
    const double slew_tick = r.next();
    const double alpha = r.next();
    const JointArray prev = r.arr<12>();
    const JointArray des = r.arr<12>();
    JointArray filt = r.arr<12>();
    std::vector<JointArray> expected(static_cast<std::size_t>(std::max(n, 0)));
    for (auto& e : expected) e = r.arr<12>();
    CHECK(r.ok && n > 0);
    if (!r.ok || n <= 0) return;

    // the controller sends no slew limit as 1e9 rad per tick
    const double slew_used = std::isinf(slew_tick) ? 1e9 : slew_tick;
    int tick = 0;   // right after a new q_des (olaf_servo_set)
    for (int t = 0; t < n; ++t) {
        robot::olaf::servo_tick(tick, n, slew_used, alpha, prev, des, filt);
        for (std::size_t i = 0; i < robot::olaf::kNumJoints; ++i) {
            if (!within(filt[i], expected[t][i], kTolStep, err_servo)) {
                std::printf("line %d: servo tick %d joint %zu C++ %.9g env %.9g\n", line, t + 1, i, filt[i],
                            expected[t][i]);
                CHECK(false);
            }
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: %s <olaf_parity fixture>\n", argv[0]);
        return 2;
    }
    std::ifstream file(argv[1]);
    if (!file) {
        std::printf("cannot open %s\n", argv[1]);
        return 2;
    }
    int records = 0;
    int obs_records = 0, advance_records = 0, servo_records = 0, blend_records = 0;
    std::string text;
    int line = 0;
    while (std::getline(file, text)) {
        ++line;
        if (!text.empty() && text.back() == '\r') text.pop_back();
        if (text.empty() || text[0] == '#') continue;
        std::istringstream ss(text);
        std::string tag;
        ss >> tag;
        Reader r;
        std::string token;
        while (ss >> token) r.v.push_back(std::strtod(token.c_str(), nullptr));
        ++records;
        if (tag == "blend_setup") {
            blend_setup(r);
        } else if (tag == "blend") {
            blend(r, line);
            ++blend_records;
        } else if (tag == "lowpass") {
            lowpass(r, line);
        } else if (tag == "slew") {
            slew(r, line);
        } else if (tag == "obs") {
            obs(r, line);
            ++obs_records;
        } else if (tag == "advance") {
            advance(r, line);
            ++advance_records;
        } else if (tag == "servo") {
            servo(r, line);
            ++servo_records;
        } else {
            std::printf("line %d: unknown record '%s'\n", line, tag.c_str());
            CHECK(false);
        }
        if (r.i != r.v.size()) {
            std::printf("line %d: record '%s' has %zu numbers, %zu read\n", line, tag.c_str(), r.v.size(), r.i);
            CHECK(false);
        }
    }
    // a fixture without the main records tests nothing
    CHECK(obs_records > 0);
    CHECK(advance_records > 0);
    CHECK(servo_records > 0);
    CHECK(blend_records > 0);
    std::printf("%s: %d records (obs %d, advance %d, servo %d, blend %d); max |C++ - env|: obs %.3g, advance %.3g, "
                "servo %.3g, blend %.3g, constants %.3g\n", argv[1], records, obs_records, advance_records,
                servo_records, blend_records, err_obs.value, err_advance.value, err_servo.value, err_blend.value,
                err_const.value);
    return test::result("olaf_parity");
}
