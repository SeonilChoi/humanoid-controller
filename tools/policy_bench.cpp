// Policy inference time on this computer. Moves nothing: no motor, IMU or pad is opened.
//
// Loads the walking and the standing ONNX model the robot yaml names (model_file, olaf.stand_model_file) through
// controller::OnnxPolicy, the class the controller runs, feeds random observations and times every update().
// Pass: the slowest update of each model is shorter than the control period (policy.control_dt).
//
// Usage (from build/, like the controller: the yaml's relative paths resolve from there):
//   ./tools/policy_bench ../config/arti_h1/robot_olaf.yaml [--runs N] [--warmup N] [--out file.csv]
// Exit code: 0 pass, 1 fail, 2 error.

#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <onnxruntime_cxx_api.h>
#include <yaml-cpp/yaml.h>

#include "policy/onnx_policy.hpp"
#include "tools/timing_stats.hpp"

namespace {

using Clock = std::chrono::steady_clock;

struct Options {
    std::string robot_yaml;
    int runs{5000};
    int warmup{200};
    std::string out;
};

Options parse(int argc, char** argv) {
    if (argc < 2) {
        throw std::runtime_error("usage: policy_bench <robot yaml> [--runs N] [--warmup N] [--out file.csv]");
    }
    Options o;
    o.robot_yaml = argv[1];
    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) throw std::runtime_error(a + " needs a value");
            return argv[++i];
        };
        if (a == "--runs") o.runs = std::stoi(next());
        else if (a == "--warmup") o.warmup = std::stoi(next());
        else if (a == "--out") o.out = next();
        else throw std::runtime_error("unknown option " + a);
    }
    if (o.runs < 1 || o.warmup < 0) throw std::runtime_error("--runs must be >= 1 and --warmup >= 0");
    return o;
}

// Observation length of a model: the element count of its first input (dynamic dimensions count as 1).
std::size_t observation_size(const std::string& model_file) {
    Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "policy_bench"};
    Ort::SessionOptions options;
    Ort::Session session(env, model_file.c_str(), options);
    std::size_t n = 1;
    for (const int64_t d : session.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape()) {
        n *= static_cast<std::size_t>(d < 0 ? 1 : d);
    }
    return n;
}

struct Result {
    std::string name;
    std::size_t observation{0};
    double load_ms{0.0};
    timing::Summary update_ms;
    std::vector<double> samples_ms;
};

Result bench(const std::string& name, const std::string& model_file, const Options& o) {
    Result r;
    r.name = name;
    r.observation = observation_size(model_file);

    const auto t_load = Clock::now();
    controller::OnnxPolicy policy(model_file);
    policy.initialize();
    r.load_ms = std::chrono::duration<double, std::milli>(Clock::now() - t_load).count();

    std::mt19937 rng(1);
    std::uniform_real_distribution<double> uniform(-1.0, 1.0);
    std::vector<double> observation(r.observation);
    std::vector<double> action;

    r.samples_ms.reserve(static_cast<std::size_t>(o.runs));
    for (int i = 0; i < o.warmup + o.runs; ++i) {
        for (double& v : observation) v = uniform(rng);
        const auto t0 = Clock::now();
        policy.update(observation, action);
        const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
        if (i >= o.warmup) r.samples_ms.push_back(ms);
    }
    r.update_ms = timing::summarize(r.samples_ms);
    policy.shutdown();
    return r;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Options o = parse(argc, argv);
        const YAML::Node robot = YAML::LoadFile(o.robot_yaml);
        const double control_ms = robot["policy"]["control_dt"].as<double>() * 1000.0;

        std::vector<std::pair<std::string, std::string>> models;
        models.emplace_back("walk", robot["model_file"].as<std::string>());
        if (robot["olaf"] && robot["olaf"]["stand_model_file"]) {
            models.emplace_back("stand", robot["olaf"]["stand_model_file"].as<std::string>());
        }

        std::printf("policy_bench: %d runs after %d warm-up runs, control period %.1f ms\n", o.runs, o.warmup,
                    control_ms);
        std::printf("%-6s %4s %9s %9s %9s %9s %9s  %s\n", "model", "obs", "load_ms", "mean_ms", "p50_ms", "p99_ms",
                    "max_ms", "result");

        std::vector<Result> results;
        bool pass = true;
        for (const auto& [name, file] : models) {
            results.push_back(bench(name, file, o));
            const Result& r = results.back();
            const bool ok = r.update_ms.max < control_ms;
            pass = pass && ok;
            std::printf("%-6s %4zu %9.1f %9.3f %9.3f %9.3f %9.3f  %s\n", r.name.c_str(), r.observation, r.load_ms,
                        r.update_ms.mean, r.update_ms.p50, r.update_ms.p99, r.update_ms.max, ok ? "PASS" : "FAIL");
        }

        if (!o.out.empty()) {
            std::ofstream f(o.out);
            if (!f) throw std::runtime_error("cannot open " + o.out);
            f << "model,run,update_ms\n";
            for (const Result& r : results) {
                for (std::size_t i = 0; i < r.samples_ms.size(); ++i) {
                    f << r.name << ',' << i << ',' << r.samples_ms[i] << '\n';
                }
            }
            std::printf("samples: %s\n", o.out.c_str());
        }

        std::printf("%s: slowest update %s the control period (%.1f ms)\n", pass ? "PASS" : "FAIL",
                    pass ? "is under" : "reaches", control_ms);
        return pass ? 0 : 1;
    } catch (const std::exception& e) {
        std::cerr << "[policy_bench] " << e.what() << std::endl;
        return 2;
    }
}
