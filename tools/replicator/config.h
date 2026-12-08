#pragma once

/**
 * \file config.h
 * \brief Minimal header-only Pr0Drone quadcopter configuration loader.
 */

#include <filesystem>
#include <stdexcept>
#include <string>

#include "json.h"
#include "network/packets.h"

struct MotorConfig {
  float kv = 3300.0f;
  float r = 0.135f;
  float i0 = 0.8f;
  float rth = 12.0f;
  float cth = 9.5f;
  float maxT = 128.0f;
  Vec3F imbalance = {13.0f, 7.0f, 5.0f};
  float mass = 0.019f;
};

struct PropellerConfig {
  int bladeCount = 3;
  float diameter = 5.0f;
  float maxRpm = 36000.0f;
  float aFactor = 6.25e-9f;
  float torqueFactor = 0.009f;
  float inertia = 0.00000245f;
  Vec3F thrustFactor = {-0.0000111f, -0.14f, 9.55f};
  float harmonic1Amp = 0.1f;
  float harmonic2Amp = 0.3f;
  float mass = 0.0028f;
};

struct BatteryConfig {
  float batInternalR = 0.020f;
  int cellCount = 4;
  float capacityCharged = 850.0f;
  float capacity = 850.0f;
  float mass = 0.11f;
};

struct FrameConfig {
  Vec3F dragArea = {0.008f, 0.0077f, 0.008f};
  float dragConstant = 1.2f;
  float mass = 0.10f;
  Vec3F invInertia = {900.0f, -480.0f, 900.0f};
  Vec3F motorPos[4] = {
    { 0.067f, 0.00498f, -0.0555f},
    { 0.067f, 0.00498f,  0.0555f},
    {-0.067f, 0.00498f, -0.0555f},
    {-0.067f, 0.00498f,  0.0555f},
  };
  float motorDir[4] = {-1.0f, 1.0f, 1.0f, -1.0f};
  Vec4F motorVariance = {1.0f, 1.0f, 1.0f, 1.0f};
  float minPropWashSpeed = 1.0f;
  float maxPropWashSpeed = 9.0f;
  float propWashAngleOfAttack = 0.14f;
  float propWashFactor = 1.0f;
  float gyroBaseNoiseAmp = 0.015f;
  float gyrobaseNoiseFreq = 333.0f;
  float frameHarmonic1Amp = 0.0f;
  float frameHarmonic1Freq = 0.0f;
  float frameHarmonic2Amp = 0.0f;
  float frameHarmonic2Freq = 0.0f;
  float ambientTemp = 25.0f;
};

struct QuadConfig {
  FrameConfig frame;
  MotorConfig motor;
  PropellerConfig propeller;
  BatteryConfig battery;

  void applyTo(StateInit& s, bool applyVariance = true) const {
    s.frameDragArea = frame.dragArea;
    s.frameDragConstant = frame.dragConstant;
    s.quadMass = frame.mass + 4.0f * motor.mass + 4.0f * propeller.mass + battery.mass;
    s.quadInvInertia = frame.invInertia;
    s.quadInvInertia.y = -s.quadInvInertia.y;

    s.minPropWashSpeed = frame.minPropWashSpeed;
    s.maxPropWashSpeed = frame.maxPropWashSpeed;
    s.propWashAngleOfAttack = frame.propWashAngleOfAttack;
    s.propWashFactor = frame.propWashFactor;

    for (int i = 0; i < 4; i++) {
      s.quadMotorPos[i] = frame.motorPos[i];
      s.quadMotorDir[i] = frame.motorDir[i];
    }

    s.ambientTemp = frame.ambientTemp;

    const float* var = &frame.motorVariance.x;
    for (int i = 0; i < 4; i++) {
      s.motorKV[i] = applyVariance ? (motor.kv * var[i]) : motor.kv;
      s.motorR[i] = motor.r;
      s.motorI0[i] = motor.i0;
    }
    s.motorRth = motor.rth;
    s.motorCth = motor.cth;
    s.motorMaxT = motor.maxT;

    s.propBladeCount = static_cast<uint8_t>(propeller.bladeCount);
    s.propDiameter = propeller.diameter;
    s.propMaxRpm = propeller.maxRpm;
    s.propAFactor = propeller.aFactor;
    s.propTorqueFactor = propeller.torqueFactor;
    s.propInertia = propeller.inertia;
    s.propThrustFactor = propeller.thrustFactor;
    s.propHarmonic1Amp = propeller.harmonic1Amp;
    s.propHarmonic2Amp = propeller.harmonic2Amp;

    s.batInternalR = battery.batInternalR;
    s.quadBatCellCount = static_cast<uint8_t>(battery.cellCount);
    s.quadBatCapacityCharged = battery.capacityCharged;
    s.quadBatCapacity = battery.capacity;
  }

  void applyInputDefaultsTo(StateInput& s) const {
    s.gyroBaseNoiseAmp = frame.gyroBaseNoiseAmp;
    s.gyrobaseNoiseFreq = frame.gyrobaseNoiseFreq;
    s.frameHarmonic1Amp = frame.frameHarmonic1Amp;
    s.frameHarmonic1Freq = frame.frameHarmonic1Freq;
    s.frameHarmonic2Amp = frame.frameHarmonic2Amp;
    s.frameHarmonic2Freq = frame.frameHarmonic2Freq;
    for (int i = 0; i < 4; i++)
      s.motorImbalance[i] = motor.imbalance;
    s.vbat = static_cast<float>(battery.cellCount) * 4.2f;
  }
};

namespace cfg_detail {

inline std::string findConfigByName(const std::string& directory,
                                    const std::string& targetName) {
  namespace fs = std::filesystem;
  if (!fs::is_directory(directory))
    throw std::runtime_error("Config directory not found: " + directory);

  for (const auto& entry : fs::directory_iterator(directory)) {
    if (entry.path().extension() != ".json") continue;
    try {
      auto cfg = json::parseFile(entry.path().string());
      if (cfg.get("name").asString() == targetName)
        return entry.path().string();
    } catch (...) {
    }
  }
  throw std::runtime_error("Config not found matching \"" + targetName + "\" in " + directory);
}

} // namespace cfg_detail

inline QuadConfig loadQuadConfig(const std::string& quadConfigPath) {
  namespace fs = std::filesystem;
  fs::path quadPath(quadConfigPath);
  fs::path cfgRoot = quadPath.parent_path().parent_path();

  auto quad = json::parseFile(quadConfigPath);
  QuadConfig result;

  result.frame.dragArea = quad.get("frameDragArea").asVec3();
  result.frame.dragConstant = static_cast<float>(quad.get("frameDragConstant").asNumber(1.2));
  result.frame.mass = static_cast<float>(quad.get("mass").asNumber(0.29));
  result.frame.invInertia = quad.get("invInertia").asVec3();

  result.frame.minPropWashSpeed = static_cast<float>(quad.get("minPropWashSpeed").asNumber(1.0));
  result.frame.maxPropWashSpeed = static_cast<float>(quad.get("maxPropWashSpeed").asNumber(18.0));
  result.frame.propWashAngleOfAttack = static_cast<float>(quad.get("propWashAngleOfAttack").asNumber(0.5));
  result.frame.propWashFactor = static_cast<float>(quad.get("propWashFactor").asNumber(1.0));

  result.frame.motorPos[0] = quad.get("motor1Pos").asVec3();
  result.frame.motorPos[1] = quad.get("motor2Pos").asVec3();
  result.frame.motorPos[2] = quad.get("motor3Pos").asVec3();
  result.frame.motorPos[3] = quad.get("motor4Pos").asVec3();

  result.frame.motorDir[0] = static_cast<float>(quad.get("motor1Dir").asNumber(-1.0));
  result.frame.motorDir[1] = static_cast<float>(quad.get("motor2Dir").asNumber(1.0));
  result.frame.motorDir[2] = static_cast<float>(quad.get("motor3Dir").asNumber(1.0));
  result.frame.motorDir[3] = static_cast<float>(quad.get("motor4Dir").asNumber(-1.0));

  if (quad.has("motorVariance"))
    result.frame.motorVariance = quad.get("motorVariance").asVec4();

  result.frame.gyroBaseNoiseAmp = static_cast<float>(quad.get("gyroBaseNoiseAmp").asNumber(0.015));
  result.frame.gyrobaseNoiseFreq = static_cast<float>(quad.get("gyrobaseNoiseFreq").asNumber(333.0));
  result.frame.frameHarmonic1Amp = static_cast<float>(quad.get("frameHarmonic1Amp").asNumber(0.0));
  result.frame.frameHarmonic1Freq = static_cast<float>(quad.get("frameHarmonic1Freq").asNumber(0.0));
  result.frame.frameHarmonic2Amp = static_cast<float>(quad.get("frameHarmonic2Amp").asNumber(0.0));
  result.frame.frameHarmonic2Freq = static_cast<float>(quad.get("frameHarmonic2Freq").asNumber(0.0));
  result.frame.ambientTemp = static_cast<float>(quad.get("ambientTemp").asNumber(25.0));

  std::string motorName = quad.get("motor").asString();
  if (!motorName.empty()) {
    auto motor = json::parseFile(cfg_detail::findConfigByName((cfgRoot / "motor").string(), motorName));
    result.motor.kv = static_cast<float>(motor.get("motorKV").asNumber(3300.0));
    result.motor.r = static_cast<float>(motor.get("motorR").asNumber(0.135));
    result.motor.i0 = static_cast<float>(motor.get("motorI0").asNumber(0.8));
    result.motor.rth = static_cast<float>(motor.get("motorRth").asNumber(12.0));
    result.motor.cth = static_cast<float>(motor.get("motorCth").asNumber(9.5));
    result.motor.maxT = static_cast<float>(motor.get("motorMaxT").asNumber(128.0));
    result.motor.imbalance = motor.get("motorImbalance").asVec3();
    result.motor.mass = static_cast<float>(motor.get("mass").asNumber(0.019));
  }

  std::string propName = quad.get("propeller").asString();
  if (!propName.empty()) {
    auto prop = json::parseFile(cfg_detail::findConfigByName((cfgRoot / "propeller").string(), propName));
    result.propeller.bladeCount = prop.get("bladeCount").asInt(3);
    result.propeller.diameter = static_cast<float>(prop.get("propDiameter").asNumber(5.0));
    result.propeller.maxRpm = static_cast<float>(prop.get("propMaxRpm").asNumber(36000.0));
    result.propeller.aFactor = static_cast<float>(prop.get("propAFactor").asNumber(6.25e-9));
    result.propeller.torqueFactor = static_cast<float>(prop.get("propTorqueFactor").asNumber(0.009));
    result.propeller.inertia = static_cast<float>(prop.get("propInertia").asNumber(0.00000245));
    result.propeller.thrustFactor = prop.get("propThrustFactor").asVec3();
    result.propeller.harmonic1Amp = static_cast<float>(prop.get("propHarmonic1Amp").asNumber(0.1));
    result.propeller.harmonic2Amp = static_cast<float>(prop.get("propHarmonic2Amp").asNumber(0.3));
    result.propeller.mass = static_cast<float>(prop.get("mass").asNumber(0.0028));
  }

  std::string batName = quad.get("battery").asString();
  if (!batName.empty()) {
    auto bat = json::parseFile(cfg_detail::findConfigByName((cfgRoot / "battery").string(), batName));
    result.battery.batInternalR = static_cast<float>(bat.get("batInternalR").asNumber(0.020));
    result.battery.cellCount = bat.get("batCellCount").asInt(4);
    result.battery.capacityCharged = static_cast<float>(bat.get("batCapacityCharged").asNumber(850.0));
    result.battery.capacity = static_cast<float>(bat.get("batCapacity").asNumber(850.0));
    result.battery.mass = static_cast<float>(bat.get("mass").asNumber(0.11));
  }

  return result;
}
