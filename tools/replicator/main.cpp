#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <fmt/format.h>

#include "config.h"
#include "sim/physics.h"
#include "sim/state.h"

namespace {

constexpr double kPi = 3.14159265358979323846;

struct SysIdConfig {
  int minPermille = 150;
  int targetPermille = 1000;
  int plateauDwellMs = 800;
  int stepPairs = 2;
  int chirpDurationMs = 3500;
  int prerollMs = 500;
  int coastdownMs = 1500;
};

int scalePermille(int minVal, int target, int fracPermille) {
  int span = target > minVal ? (target - minVal) : 0;
  int level = minVal + (span * fracPermille + 500) / 1000;
  return level < target ? level : target;
}

float evalSysIdThrottle(int tMs, const SysIdConfig& cfg) {
  static constexpr int kPlateauFracs[6] = {0, 118, 294, 529, 765, 1000};
  constexpr int kStepSettleMs = 500;
  constexpr int kStepHighMs = 400;
  constexpr int kStepLowMs = 500;
  constexpr int kChirpLoFrac = 118;
  constexpr int kChirpHiFrac = 706;
  constexpr double kChirpF0 = 0.5;
  constexpr double kChirpRatio = 12.0;
  const double kChirpLnRatio = std::log(kChirpRatio);

  if (tMs < cfg.prerollMs) return 0.0f;
  int activeMs = tMs - cfg.prerollMs;

  int phase1Ms = 6 * cfg.plateauDwellMs;
  int phase2Ms = kStepSettleMs + cfg.stepPairs * (kStepHighMs + kStepLowMs);
  int phase3Ms = cfg.chirpDurationMs;

  if (activeMs < phase1Ms) {
    int idx = activeMs / cfg.plateauDwellMs;
    if (idx > 5) idx = 5;
    return scalePermille(cfg.minPermille, cfg.targetPermille, kPlateauFracs[idx]) * 0.001f;
  }

  int p2 = activeMs - phase1Ms;
  if (p2 < phase2Ms) {
    if (p2 < kStepSettleMs) return cfg.minPermille * 0.001f;
    int cycleMs = kStepHighMs + kStepLowMs;
    int inCycle = (p2 - kStepSettleMs) % cycleMs;
    return (inCycle < kStepHighMs ? cfg.targetPermille : cfg.minPermille) * 0.001f;
  }

  int p3 = p2 - phase2Ms;
  if (p3 < phase3Ms) {
    double u = static_cast<double>(p3) / static_cast<double>(phase3Ms);
    double durS = static_cast<double>(phase3Ms) * 0.001;
    double phase = 2.0 * kPi * kChirpF0 * durS / kChirpLnRatio * (std::pow(kChirpRatio, u) - 1.0);
    double wave = 0.5 * (1.0 - std::cos(phase));
    int lo = scalePermille(cfg.minPermille, cfg.targetPermille, kChirpLoFrac);
    int hi = scalePermille(cfg.minPermille, cfg.targetPermille, kChirpHiFrac);
    int permille = lo + static_cast<int>(std::lround((hi - lo) * wave));
    return permille * 0.001f;
  }

  return 0.0f;
}

struct TracePoint {
  double timeS = 0.0;
  float throttle = 0.0f;
  bool hasVbat = false;
  float vbat = 0.0f;
};

std::vector<TracePoint> loadTraceCsv(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("Cannot open trace CSV: " + path);

  std::vector<TracePoint> rows;
  std::string line;
  bool first = true;
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    if (first && (std::isalpha(static_cast<unsigned char>(line[0])))) {
      first = false;
      continue;
    }
    first = false;

    std::stringstream ss(line);
    std::string tok;
    std::vector<double> vals;
    while (std::getline(ss, tok, ',')) {
      vals.push_back(std::strtod(tok.c_str(), nullptr));
    }
    if (vals.size() < 2) continue;

    TracePoint pt;
    pt.timeS = vals[0];
    pt.throttle = static_cast<float>(vals[1]);
    if (vals.size() >= 3 && vals[2] > 0.5) {
      pt.hasVbat = true;
      pt.vbat = static_cast<float>(vals[2]);
    }
    rows.push_back(pt);
  }
  return rows;
}

void printUsage() {
  fmt::print(
      "Usage: simitl-replicator --config <quad.json> --out <out.csv> [options]\n"
      "Options:\n"
      "  --config <path>    Path to Pr0Drone quad config JSON (required)\n"
      "  --out <path>       Output CSV path (required)\n"
      "  --trace <path>     Optional input CSV (time_s,throttle[,vbat]); default runs 12.6s SYS_ID\n"
      "  --single-motor     Drive motor 0 only (default drives all 4 motors like Dyno.cs)\n"
      "  --no-variance      Ignore frame motorVariance (use nominal motorKV)\n"
      "  --closed-loop      Use closed-loop ESC delay/LPF (openLoop=0) instead of openLoop=1\n"
      "  -h, --help         Show this help\n");
}

} // namespace

int main(int argc, char** argv) {
  std::string configPath;
  std::string outPath;
  std::string tracePath;
  bool singleMotor = false;
  bool applyVariance = true;
  bool closedLoop = false;

  for (int i = 1; i < argc; i++) {
    std::string arg = argv[i];
    if (arg == "-h" || arg == "--help") {
      printUsage();
      return 0;
    } else if (arg == "--config" && i + 1 < argc) {
      configPath = argv[++i];
    } else if (arg == "--out" && i + 1 < argc) {
      outPath = argv[++i];
    } else if (arg == "--trace" && i + 1 < argc) {
      tracePath = argv[++i];
    } else if (arg == "--single-motor") {
      singleMotor = true;
    } else if (arg == "--no-variance") {
      applyVariance = false;
    } else if (arg == "--closed-loop") {
      closedLoop = true;
    } else {
      fmt::print(stderr, "Unknown argument: {}\n", arg);
      printUsage();
      return 1;
    }
  }

  if (configPath.empty() || outPath.empty()) {
    printUsage();
    return 1;
  }

  try {
    QuadConfig quadCfg = loadQuadConfig(configPath);

    SimITL::SimState simState{};
    SimITL::Physics physics;
    physics.setSimState(&simState);

    StateInit init{};
    quadCfg.applyTo(init, applyVariance);
    physics.initState(init);

    StateInput input{};
    quadCfg.applyInputDefaultsTo(input);
    input.rotation[0] = {1.0f, 0.0f, 0.0f};
    input.rotation[1] = {0.0f, 1.0f, 0.0f};
    input.rotation[2] = {0.0f, 0.0f, 1.0f};
    input.openLoop = closedLoop ? 0 : 1;
    physics.updateState(input);
    simState.armed = true;

    // Prime battery voltage from curve before first step
    physics.updatePhysics(0.001);

    std::vector<TracePoint> trace;
    if (!tracePath.empty()) {
      trace = loadTraceCsv(tracePath);
    } else {
      SysIdConfig sysCfg;
      int totalMs = sysCfg.prerollMs + 6 * sysCfg.plateauDwellMs +
                    (500 + sysCfg.stepPairs * 900) + sysCfg.chirpDurationMs +
                    sysCfg.coastdownMs;
      trace.reserve(static_cast<size_t>(totalMs));
      for (int ms = 0; ms < totalMs; ms++) {
        TracePoint pt;
        pt.timeS = ms * 0.001;
        pt.throttle = evalSysIdThrottle(ms, sysCfg);
        trace.push_back(pt);
      }
    }

    std::ofstream out(outPath);
    if (!out) throw std::runtime_error("Cannot open output CSV: " + outPath);
    out << "Time,Throttle,RPM,MotorTorque,PropTorque,NetTorque,Thrust,Current,Temp,BatteryV\n";

    for (size_t i = 0; i < trace.size(); i++) {
      double dt = (i == 0) ? 0.001 : (trace[i].timeS - trace[i - 1].timeS);
      if (dt <= 0.0 || dt > 0.05) dt = 0.001;

      float u = trace[i].throttle;
      if (singleMotor) {
        simState.motorsState[0].pwm = u;
        simState.motorsState[1].pwm = 0.0f;
        simState.motorsState[2].pwm = 0.0f;
        simState.motorsState[3].pwm = 0.0f;
      } else {
        for (int m = 0; m < 4; m++) simState.motorsState[m].pwm = u;
      }

      if (trace[i].hasVbat) {
        simState.batteryState.batVoltageSag = trace[i].vbat;
      }

      physics.updatePhysics(dt);

      const auto& o = simState.stateOutput;
      float vOut = trace[i].hasVbat ? trace[i].vbat : simState.batteryState.batVoltageSag;
      out << fmt::format("{:.6f},{:.6f},{:.3f},{:.6f},{:.6f},{:.6f},{:.6f},{:.6f},{:.3f},{:.4f}\n",
                         trace[i].timeS, u, o.motorRpm[0], o.motorTorque[0],
                         o.propellerTorque[0], o.netTorque[0], o.thrust[0],
                         o.motorCurrent[0], o.motorT[0], vOut);
    }

    fmt::print("simitl-replicator: wrote {} rows to {}\n", trace.size(), outPath);
    return 0;
  } catch (const std::exception& e) {
    fmt::print(stderr, "simitl-replicator error: {}\n", e.what());
    return 1;
  }
}
