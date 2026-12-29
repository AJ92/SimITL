#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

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

using CsvFile = std::unique_ptr<std::FILE, decltype(&std::fclose)>;

CsvFile openOutputCsv(const std::string& path, const char* header) {
  CsvFile out(std::fopen(path.c_str(), "w"), &std::fclose);
  if (!out) throw std::runtime_error("Cannot open output CSV: " + path);
  std::fputs(header, out.get());
  return out;
}

void printUsage() {
  std::fputs(
      "Usage: simitl-replicator --config <quad.json> --out <out.csv> [options]\n"
      "Options:\n"
      "  --config <path>       Path to Pr0Drone quad config JSON (required)\n"
      "  --out <path>          Output CSV path (required)\n"
      "  --trace <path>        Optional input CSV (time_s,throttle[,vbat]); default runs 12.6s SYS_ID\n"
      "  --noise-sweep         Run 0..100% stepped throttle sweep at 2 kHz and output SimITL gyro noise\n"
      "  --discharge           Run continuous full-to-empty battery & thermal endurance test\n"
      "  --throttle <0..1>     Constant throttle for --discharge (default: 1.0)\n"
      "  --airspeed <m/s>      Forward airspeed for --discharge cooling/inflow (default: 0.0)\n"
      "  --pitch-deg <deg>     Forward pitch angle for --discharge when airspeed > 0 (default: 55.0)\n"
      "  --max-time <sec>      Max simulation duration for --discharge (default: 600.0)\n"
      "  --cutoff-vcell <V>    Stop --discharge below this sagged cell voltage (default: 2.75)\n"
      "  --single-motor        Drive motor 0 only (default drives all 4 motors like Dyno.cs)\n"
      "  --no-variance         Ignore frame motorVariance (use nominal motorKV)\n"
      "  --closed-loop         Use closed-loop ESC delay/LPF (openLoop=0) instead of openLoop=1\n"
      "  -h, --help            Show this help\n",
      stdout);
}

} // namespace

int main(int argc, char** argv) {
  std::string configPath;
  std::string outPath;
  std::string tracePath;
  bool singleMotor = false;
  bool applyVariance = true;
  bool closedLoop = false;
  bool noiseSweep = false;
  bool dischargeMode = false;
  float dischargeThrottle = 1.0f;
  float dischargeAirspeed = 0.0f;
  float dischargePitchDeg = 55.0f;
  double dischargeMaxTime = 600.0;
  float dischargeCutoffVCell = 2.75f;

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
    } else if (arg == "--noise-sweep") {
      noiseSweep = true;
    } else if (arg == "--discharge") {
      dischargeMode = true;
    } else if (arg == "--throttle" && i + 1 < argc) {
      dischargeThrottle = static_cast<float>(std::atof(argv[++i]));
    } else if (arg == "--airspeed" && i + 1 < argc) {
      dischargeAirspeed = static_cast<float>(std::atof(argv[++i]));
    } else if (arg == "--pitch-deg" && i + 1 < argc) {
      dischargePitchDeg = static_cast<float>(std::atof(argv[++i]));
    } else if (arg == "--max-time" && i + 1 < argc) {
      dischargeMaxTime = std::atof(argv[++i]);
    } else if (arg == "--cutoff-vcell" && i + 1 < argc) {
      dischargeCutoffVCell = static_cast<float>(std::atof(argv[++i]));
    } else if (arg == "--single-motor") {
      singleMotor = true;
    } else if (arg == "--no-variance") {
      applyVariance = false;
    } else if (arg == "--closed-loop") {
      closedLoop = true;
    } else {
      std::fprintf(stderr, "Unknown argument: %s\n", arg.c_str());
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
    input.openLoop = (closedLoop || noiseSweep) ? 0 : 1;
    physics.updateState(input);
    simState.armed = true;

    // Prime battery voltage from curve before first step
    physics.updatePhysics(0.001);

    if (noiseSweep) {
      // 21 throttle plateaus (0%..100% in 5% steps), 2000 Hz sample rate (Nyquist = 1000 Hz).
      // Each plateau settles for 80 ms, then records 256 samples (128 ms -> 7.8125 Hz FFT bin width).
      constexpr double dt = 0.0005;
      constexpr int nBins = 21;
      constexpr int settleSteps = 160; // 80 ms
      constexpr int recordSteps = 256; // 128 ms
      constexpr float kRad2Deg = 180.0f / static_cast<float>(kPi);

      CsvFile out = openOutputCsv(outPath, "Bin,Throttle,RPM,GyroX,GyroY,GyroZ\n");

      for (int b = 0; b < nBins; b++) {
        const float u = static_cast<float>(b) * 0.05f;
        // Keep fresh battery so noise sweep reflects nominal voltage across all throttle bins
        simState.batteryState.batCapacity = simState.stateInit.quadBatCapacityCharged;
        for (int s = 0; s < settleSteps + recordSteps; s++) {
          for (int m = 0; m < 4; m++) {
            simState.motorsState[m].pwm = u;
          }
          // Hold rigid body stationary so simState.gyro contains pure C++ gyro+motor+frame noise
          simState.stateInput.angularVelocity = {0.0f, 0.0f, 0.0f};
          simState.stateInput.linearVelocity = {0.0f, 0.0f, 0.0f};
          simState.stateInput.rotation[0] = {1.0f, 0.0f, 0.0f};
          simState.stateInput.rotation[1] = {0.0f, 1.0f, 0.0f};
          simState.stateInput.rotation[2] = {0.0f, 0.0f, 1.0f};
          simState.stateInput.openLoop = 0;

          physics.updateGyro(dt);
          physics.updatePhysics(dt);

          if (s >= settleSteps) {
            const float avgRpm = 0.25f * (simState.motorsState[0].rpm +
                                          simState.motorsState[1].rpm +
                                          simState.motorsState[2].rpm +
                                          simState.motorsState[3].rpm);
            // Stream directly to FILE* so extreme float values never truncate a fixed stack buffer.
            std::fprintf(out.get(), "%d,%.4f,%.1f,%.4f,%.4f,%.4f\n",
                         b, u, avgRpm,
                         simState.gyro[0] * kRad2Deg,
                         simState.gyro[1] * kRad2Deg,
                         simState.gyro[2] * kRad2Deg);
          }
        }
      }
      std::printf("simitl-replicator: wrote %d noise-sweep samples to %s\n", nBins * recordSteps, outPath.c_str());
      return 0;
    }

    if (dischargeMode) {
      constexpr double dt = 0.002; // 500 Hz integration
      const int maxSteps = static_cast<int>(std::ceil(dischargeMaxTime / dt));
      const int sampleStride = 100; // record every 0.20 s
      const float cells = static_cast<float>(std::max<uint8_t>(simState.stateInit.quadBatCellCount, 1));
      const float capFull = std::max(simState.stateInit.quadBatCapacityCharged, 1.0f);
      const float pitchRad = dischargePitchDeg * static_cast<float>(kPi) / 180.0f;
      const float cP = std::cos(pitchRad);
      const float sP = std::sin(pitchRad);

      CsvFile out = openOutputCsv(
          outPath, "Time,Throttle,SoC,VbatOCV,VbatSag,VcellSag,CurrentA,TempC,RPM,ThrustN,BurnedOut\n");

      bool burnoutSeen = false;
      double burnoutTime = -1.0;
      size_t rowsWritten = 0;

      for (int step = 0; step <= maxSteps; step++) {
        const double t = step * dt;
        const float u = std::max(0.0f, std::min(1.0f, dischargeThrottle));
        if (singleMotor) {
          simState.motorsState[0].pwm = u;
          simState.motorsState[1].pwm = 0.0f;
          simState.motorsState[2].pwm = 0.0f;
          simState.motorsState[3].pwm = 0.0f;
        } else {
          for (int m = 0; m < 4; m++) simState.motorsState[m].pwm = u;
        }

        // Apply airspeed & forward pitch so calculateMotors sees realistic inflow & convective cooling
        simState.stateInput.openLoop = 1;
        simState.stateInput.angularVelocity = {0.0f, 0.0f, 0.0f};
        simState.stateInput.linearVelocity = {0.0f, 0.0f, dischargeAirspeed};
        if (dischargeAirspeed > 0.01f) {
          simState.stateInput.rotation[0] = {1.0f, 0.0f, 0.0f};
          simState.stateInput.rotation[1] = {0.0f, cP, -sP};
          simState.stateInput.rotation[2] = {0.0f, sP, cP};
        } else {
          simState.stateInput.rotation[0] = {1.0f, 0.0f, 0.0f};
          simState.stateInput.rotation[1] = {0.0f, 1.0f, 0.0f};
          simState.stateInput.rotation[2] = {0.0f, 0.0f, 1.0f};
        }

        physics.updatePhysics(dt);

        const float soc = static_cast<float>(std::max(0.0, simState.batteryState.batCapacity / capFull) * 100.0);
        const float vOcv = simState.batteryState.batVoltage;
        const float vSag = simState.batteryState.batVoltageSag;
        const float vCell = vSag / cells;
        const float currA = static_cast<float>(simState.batteryState.amperage);
        const float avgTemp = 0.25f * (simState.motorsState[0].temp + simState.motorsState[1].temp +
                                       simState.motorsState[2].temp + simState.motorsState[3].temp);
        const float avgRpm = 0.25f * (simState.motorsState[0].rpm + simState.motorsState[1].rpm +
                                      simState.motorsState[2].rpm + simState.motorsState[3].rpm);
        const float totThrust = simState.motorsState[0].thrust + simState.motorsState[1].thrust +
                                simState.motorsState[2].thrust + simState.motorsState[3].thrust;
        const bool burned = ((simState.motorsState[0].status | simState.motorsState[1].status |
                              simState.motorsState[2].status | simState.motorsState[3].status) &
                             MotorStatus::MotorBurnedOut) != 0;

        bool justBurned = burned && !burnoutSeen;
        if (justBurned) {
          burnoutSeen = true;
          burnoutTime = t;
        }

        const bool voltageDone = (step > 50 && vCell <= dischargeCutoffVCell);
        const bool burnoutDone = (burnoutSeen && (t - burnoutTime) >= 2.0);
        const bool lastStep = (step == maxSteps) || voltageDone || burnoutDone;

        if ((step % sampleStride == 0) || justBurned || lastStep) {
          std::fprintf(out.get(), "%.3f,%.4f,%.2f,%.4f,%.4f,%.4f,%.2f,%.2f,%.1f,%.3f,%d\n",
                       t, u, soc, vOcv, vSag, vCell, currA, avgTemp, avgRpm, totThrust, burned ? 1 : 0);
          rowsWritten++;
        }

        if (voltageDone || burnoutDone) {
          break;
        }
      }
      std::printf("simitl-replicator: wrote %llu discharge rows to %s\n",
                  static_cast<unsigned long long>(rowsWritten), outPath.c_str());
      return 0;
    }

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

    CsvFile out = openOutputCsv(
        outPath, "Time,Throttle,RPM,MotorTorque,PropTorque,NetTorque,Thrust,Current,Temp,BatteryV\n");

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
      std::fprintf(out.get(), "%.6f,%.6f,%.3f,%.6f,%.6f,%.6f,%.6f,%.6f,%.3f,%.4f\n",
                   trace[i].timeS, u, o.motorRpm[0], o.motorTorque[0],
                   o.propellerTorque[0], o.netTorque[0], o.thrust[0],
                   o.motorCurrent[0], o.motorT[0], vOut);
    }

    std::printf("simitl-replicator: wrote %llu rows to %s\n",
                static_cast<unsigned long long>(trace.size()), outPath.c_str());
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "simitl-replicator error: %s\n", e.what());
    return 1;
  }
}
