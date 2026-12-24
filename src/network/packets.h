#ifndef SIM_PACKETS_H
#define SIM_PACKETS_H

#include <cstdint>

/*
 * SimITL public interface coordinate system (Left-Handed, Y-Up, matches Unity):
 * - World axes: +X = East (m), +Y = Up (m), +Z = North (m).
 * - Body axes:  +X = Right (m), +Y = Up (m), +Z = Forward (m).
 * - Angular velocity (rad/s, left-hand rule):
 *     +X = pitch nose down, +Y = yaw clockwise (nose right), +Z = roll left wing down.
 * - Rotation matrix (StateInput.rotation[0..2]):
 *     Row-major 3x3 body-to-world matrix (rotation[r] is row r; columns are body Right, Up, Forward).
 * - Orientation quaternion (StateOutput.orientation):
 *     Unit quaternion (x, y, z, w) matching Unity Matrix4x4.Rotate and SimITL::quat_to_mat3.
 * - Inverse inertia (StateInit.quadInvInertia):
 *     Set Y to a negative value (-abs(invInertiaY)) to match the left-handed yaw reaction sign.
 */

enum CommandType : int32_t {
  None      = 0U,
  Stop      = 1U,
  Repair    = 2U,
  Reset     = 4U,
};

enum MotorStatus : int32_t {
  MotorNone = 0U,
  MotorBurnedOut = 1U,
  MotorDamaged = 2U,
};

struct Vec3F{
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
};

struct Vec4F{
  float x = 1.0f;
  float y = 0.0f;
  float z = 0.0f;
  float w = 1.0f;
};

struct GpsData{
  // 48.420876993590745, 10.711263681338096
  int32_t lat = 484208769;
  int32_t lon = 107112636;
  int32_t alt = 0;
};

// initial quad settings.
struct StateInit{
  float motorKV[4]    = {}; // KV
  float motorR[4]     = {}; // resistance
  float motorI0[4]    = {}; // idle current
  float motorRth   = 0.0f; // thermal resistance (deg C per Watt)
  float motorCth   = 0.0f; // thermal heat capacity (joules per deg C)
  float motorMaxT  = 0.0f; // max temp in C when motor windings short out

  uint8_t propBladeCount = 0U;
  float propDiameter = 5.0f; // propeller diameter in inches
  float propMaxRpm = 0.0f;
  float propAFactor = 0.0f;
  float propTorqueFactor = 0.0f;
  float propInertia = 0.0f;
  Vec3F propThrustFactor {};
  float propHarmonic1Amp = 0.0f;
  float propHarmonic2Amp = 0.0f;

  Vec3F frameDragArea {};
  float frameDragConstant = 0.0f;

  float quadMass = 0.0f;
  // Body-frame inverse inertia diagonal (1/(kg*m^2)).
  // Set Y negative (-abs(invInertiaY)) for the left-handed yaw torque sign.
  Vec3F quadInvInertia {};
  // pack internal resistance in Ohms
  float batInternalR = 0.020f;
  uint8_t quadBatCellCount = 1;
  //charged up capacity, can be lower or higher than quadBatCapacity
  float quadBatCapacityCharged  = 0.0f;
  //battery capacacity rating
  float quadBatCapacity = 0.0f;
  // Motor positions in SimITL body frame (m): +X = Right, +Y = Up, +Z = Forward.
  Vec3F quadMotorPos[4] {};

  // motor direction 1(CW) or -1(CCW) 
  float quadMotorDir[4] = {}; 

  // prop wash starts at this speed in m/s
  float minPropWashSpeed = 1.0f; 
  // prop wash reacheas peak at this speed in m/s
  float maxPropWashSpeed = 18.0f;
  // max prop wash angle of attack (0.0 = 180 degrees in reverse trust dir)
  // > 0.0 means propwash in trust dir is concentrated more towards reverse trust dir ( less than 180 deg)
  // < 0.0 prop was angle of attack is greater than 180 degrees so even angles in thrust dir have an effect
  float propWashAngleOfAttack = 0.5f;
  // multiplier for the final prop wash effect
  float propWashFactor = 1.0f;

  float ambientTemp = 0.0f;

  GpsData gps {};

  //eeprom file name
  uint8_t eepromName[512] = {};
};

//runtime quad parameters - simulation input
struct StateInput{
  float delta = 0.0f;

  // Normalised RC channel values in the range -1.0 to 1.0.
  float rcData[8] {};

  // Open-loop motor PWM override [-1.0, 1.0].
  // When openLoop is non-zero, these values are fed directly to the physics
  // engine, bypassing the Betaflight PID controller.
  float motorPwm[4] = {-1.0f, -1.0f, -1.0f, -1.0f};

  // World position (m): +X = East, +Y = Up, +Z = North.
  Vec3F position {};
  // Row-major 3x3 body-to-world rotation matrix (rotation[r] is row r).
  Vec3F rotation[3] {};

  // World angular velocity (rad/s, left-hand rule): +X = pitch down, +Y = yaw CW, +Z = roll left.
  Vec3F angularVelocity {};
  // World linear velocity (m/s): +X = East, +Y = Up, +Z = North.
  Vec3F linearVelocity {};

  // length is amplitude per axis
  Vec3F motorImbalance[4] {};

  float gyroBaseNoiseAmp = 0.0f;
  float gyrobaseNoiseFreq = 0.0f;

  float frameHarmonic1Amp = 0.0f;
  float frameHarmonic1Freq = 0.0f;

  float frameHarmonic2Amp = 0.0f;
  float frameHarmonic2Freq = 0.0f;

  float propDamage[4] {};
  float groundEffect[4] {};

  // charged battery voltage
  float vbat = 0.0f;

  // 0: SimITL keeps its 8 kHz rotation and velocities.
  // Non-zero: SimITL adopts host rotation, linearVelocity, and angularVelocity (collision or teleport).
  uint8_t contact = 0;

  // 1: bypass Betaflight PID and use motorPwm[] directly
  uint8_t openLoop = 0;
};

// Simulation output for the host engine (SimITL left-handed Y-Up frame).
struct StateOutput{
  // Body-to-world unit quaternion (x, y, z, w) matching Unity Matrix4x4.Rotate.
  Vec4F orientation{};
  // World angular velocity (rad/s, left-hand rule): +X = pitch down, +Y = yaw CW, +Z = roll left.
  Vec3F angularVelocity {};
  // World linear velocity (m/s): +X = East, +Y = Up, +Z = North.
  Vec3F linearVelocity {};

  // motor output signal -1.0 to 1.0
  float motorOutput[4] {};

  // rpm
  float motorRpm[4] {};
  // motor torque
  float motorTorque[4] {};
  // propeller Torque
  float propellerTorque[4] {};
  // net torque
  float netTorque[4] {};
  // thrust in Nm
  float thrust[4] {};
  // amp draw in A
  float motorCurrent[4] {};
  // temperature in deg C
  float motorT[4] {};
  // status
  int32_t motorStatus[4] {};

  // battery voltage in V
  float batteryVoltage;

  // beeper on (1) / off (0)
  uint8_t beep = 0U;

  uint8_t osd[16*30] {};
};

#endif