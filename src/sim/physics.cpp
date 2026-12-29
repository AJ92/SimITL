#include "physics.h"
#include "util/SimplexNoise.h"
#include "bf.h"
#include <cassert>
#include <cstdio>
#include <cstring>

namespace SimITL{
  #ifndef M_PI
  #define M_PI 3.14159265358979
  #endif

  const auto AIR_RHO = 1.225f;

  constexpr float kTorqueConstantNumerator           = 8.3f;
  constexpr float kRpmToRadiansPerSecond             = 2.0f * static_cast<float>(M_PI) / 60.0f;
  constexpr float kEscAndWireOverheadOhm             = 0.050f;
  constexpr float kMinimumStatorResistanceFraction   = 0.45f;
  constexpr float kPhaseCopperHeatFactor             = 0.58f;
  constexpr float kCopperResistanceTempCoeffPerC     = 0.00393f;
  constexpr float kCalibrationTemperatureC           = 20.0f;
  constexpr float kMinimumCopperResistanceScale      = 0.5f;
  constexpr float kEddyWattsPerMotorConstantAtRef    = 700.0f;
  constexpr float kEddyReferenceRadiansPerSecond     = 30000.0f * kRpmToRadiansPerSecond;
  constexpr float kInverseEddyReferenceOmegaSquared  = 1.0f / (kEddyReferenceRadiansPerSecond * kEddyReferenceRadiansPerSecond);
  // Scales low-throttle effective voltage boost from discontinuous conduction mode
  // (calibrated from 3-inch, 4-inch, and 5-inch Blackbox thrust-stand logs).
  constexpr float kEscLowThrottleBoostScale          = 0.00037f;
  constexpr float kMinimumEscDutyBoost               = 0.020f;
  constexpr float kMaximumEscDutyBoost               = 0.100f;

  // -1.0 , 1.0
  inline float randf(){
    return (static_cast<float>(rand()) / static_cast <float> (RAND_MAX)) * 2.0f - 1.0f;
  }

  inline float rpmToHz(float rpm){
    return rpm / 60.0f;
  }

  inline float signedMotorPwm(const MotorState& motor) {
    if (motor.pwm == 0.0f) {
      return 0.0f;
    }
    const float spinDir = (motor.spinDirection < 0.0f) ? -1.0f : 1.0f;
    return motor.pwm * spinDir;
  }

  static int s_update_err_cnt = 0;

  bool Physics::checkSimState(){
    if(mSimState == nullptr){
      if(s_update_err_cnt % 2000 == 0){
        std::printf("Physics::update failed, no SimState set.\n");
      }
      s_update_err_cnt++;
      return false;
    }
    return true;
  }

  void Physics::setSimState(SimState* state){
    mSimState = state;
  }

  void Physics::initState(const StateInit& state){
    //copy data
    memcpy( (void *)&(mSimState->stateInit), (const void *)(&state), sizeof(StateInit) );

    // is calculated now
    mSimState->batteryState.batVoltage = 0.1f;
    mSimState->batteryState.batVoltageSag = 0.1f;
    mSimState->batteryState.batCapacity = mSimState->stateInit.quadBatCapacityCharged;
    mSimState->batteryState.mAhDrawn = 0.0;
    mSimState->batteryState.vSagFiltered = 0.0f;
    mSimState->batteryState.vPolarization = 0.0f;

    for (auto i = 0u; i < 4; i++) {
      mSimState->motorsState[i].position[0] = mSimState->stateInit.quadMotorPos[i].x;
      mSimState->motorsState[i].position[1] = mSimState->stateInit.quadMotorPos[i].y;
      mSimState->motorsState[i].position[2] = mSimState->stateInit.quadMotorPos[i].z;
      mSimState->motorsState[i].temp        = mSimState->stateInit.ambientTemp;
      mPwmDelay[i].clear();
    }

    mContactVelocityResidual = {0.0f, 0.0f, 0.0f};
    mHasRotation = false;

    initRotorAeroParams();
    initMotorElectricalParams();
  }

  void Physics::initMotorElectricalParams() {
    for (int i = 0; i < 4; i++) {
      const float coldTotal = std::max(mSimState->stateInit.motorR[i], 0.0001f);
      const float coldStator = std::max(
          coldTotal * kMinimumStatorResistanceFraction,
          coldTotal - kEscAndWireOverheadOhm
      );
      const float kv = std::max(mSimState->stateInit.motorKV[i], 0.0001f);
      const float torqueConstant = kTorqueConstantNumerator / kv;

      mMotorColdStatorR[i] = coldStator;
      mMotorOverheadR[i]   = coldTotal - coldStator;
      mMotorKm[i]          = torqueConstant / std::sqrt(coldStator);
      // Smaller stators have a shorter inductance-to-resistance time constant, so phase current
      // drops to zero more easily during PWM off-time (discontinuous conduction mode).
      // This raises effective voltage at low throttle inversely with motor constant Km.
      mMotorEscDutyBoost[i] = clamp(
          kEscLowThrottleBoostScale / std::max(mMotorKm[i], 0.0001f),
          kMinimumEscDutyBoost,
          kMaximumEscDutyBoost
      );
    }
  }

  Physics::MotorResistance Physics::motorResistanceAtTemp(int motorIndex, float tempC) const {
    // Copper winding resistance increases by 0.393% per degree C above the 20 C reference temperature.
    const float copperScale = std::max(
        kMinimumCopperResistanceScale,
        1.0f + kCopperResistanceTempCoeffPerC * (tempC - kCalibrationTemperatureC)
    );
    const float hotStator = mMotorColdStatorR[motorIndex] * copperScale;
    return {hotStator, mMotorOverheadR[motorIndex] + hotStator};
  }

  float Physics::eddyCoreLossTorque(int motorIndex, float rpm) const {
    // Eddy-current power scales with motor constant Km and speed squared, so torque scales linearly with speed.
    const float omega = std::abs(rpm) * kRpmToRadiansPerSecond;
    return (kEddyWattsPerMotorConstantAtRef * mMotorKm[motorIndex] * kInverseEddyReferenceOmegaSquared) * omega;
  }

  float Physics::escEffectiveDuty(int motorIndex, float pwm) const {
    // Model low-throttle effective voltage boost from discontinuous conduction mode
    // (winding current drops to zero during PWM off-time) and minimum ESC pulse width.
    // The curve is continuous at 0, peaks at 33% duty, and returns to linear at 100% duty.
    const float sign = (pwm < 0.0f) ? -1.0f : 1.0f;
    const float duty = clamp(std::abs(pwm), 0.0f, 1.0f);
    const float boost = mMotorEscDutyBoost[motorIndex] * std::sqrt(duty) * (1.0f - duty);
    return sign * clamp(duty + boost, 0.0f, 1.0f);
  }

  void Physics::initRotorAeroParams() {
    float armRadiusSum = 0.0f;
    for (int i = 0; i < 4; i++) {
      const float xi = mSimState->stateInit.quadMotorPos[i].x;
      const float zi = mSimState->stateInit.quadMotorPos[i].z;
      armRadiusSum += std::sqrt(xi * xi + zi * zi);
    }

    constexpr float kInchToMeter = 0.0254f;
    const float diamInch = mSimState->stateInit.propDiameter;
    mPropRadius = (diamInch > 0.0f)
        ? clamp(diamInch * kInchToMeter * 0.5f, 0.015f, 0.25f)
        : 0.06f;
    mPropDiskArea = static_cast<float>(M_PI) * mPropRadius * mPropRadius;
    mMotorArmRadiusXZ = std::max(armRadiusSum * 0.25f, 0.01f);

    const float staticMaxThrust = std::max(0.0f, mSimState->stateInit.propThrustFactor.z);
    mMaxInducedVel = std::sqrt(staticMaxThrust / std::max(2.0f * AIR_RHO * mPropDiskArea, 1e-6f));
  }

  float Physics::propInducedVel(float rpm) const {
    const float maxRpm = std::max(mSimState->stateInit.propMaxRpm, 1.0f);
    return mMaxInducedVel * (std::abs(rpm) / maxRpm);
  }

  float Physics::motorWakeInflow(int motorIndex, const vec3& localVPerp, float vPerpSpeed, float signedInflow, float leadingInducedVel) const {
    if (vPerpSpeed <= 0.5f || leadingInducedVel <= 0.01f) {
      return 0.0f;
    }
    const float invSpeed = 1.0f / vPerpSpeed;
    const float dirX = localVPerp[0] * invSpeed;
    const float dirZ = localVPerp[2] * invSpeed;

    const auto& pos = mSimState->stateInit.quadMotorPos[motorIndex];
    // Positive = leading motor (clean air); negative = trailing motor (in leading wake)
    const float alongFlow = clamp((pos.x * dirX + pos.z * dirZ) / mMotorArmRadiusXZ, -1.0f, 1.0f);
    if (alongFlow >= 0.0f) {
      return 0.0f;
    }

    const float rearFraction = -alongFlow;
    // Smooth ramp from 0 at vPerpSpeed = 0.5 m/s so crossing the threshold never causes a step jump.
    const float vEff = vPerpSpeed - 0.5f;
    const float wakeSweep = vEff / (vEff + 5.5f);
    // Wake-skew axial gate: cos^2(alpha) = v_perp^2 / (v_perp^2 + v_axial^2).
    // Full effect in a level slide (signedInflow ~ 0); attenuates smoothly to 0 in steep
    // climbs, vertical drops, or inverted high-speed dives where axial flow sweeps the
    // leading wake away from the rotor disk plane.
    const float vPerp2 = vPerpSpeed * vPerpSpeed;
    const float axialGate = vPerp2 / (vPerp2 + signedInflow * signedInflow);
    return 0.25f * wakeSweep * axialGate * rearFraction * leadingInducedVel;
  }

  float Physics::propWindmillDrag(float rpm, float signedInflow) const {
    // Only active when air flows opposite to the prop's thrust axis (signedInflow < 0).
    if (signedInflow >= 0.0f) {
      return 0.0f;
    }
    const float vUp = -signedInflow;
    const float omega = std::abs(rpm) * (2.0f * static_cast<float>(M_PI) / 60.0f);
    const float tipSpeedRatio = (omega * mPropRadius) / (vUp + 0.5f);
    // Stopped prop: blade planform drag (~0.03). Actively spinning/braking prop: windmill-brake state (up to ~0.15).
    // Kept light so it layers cleanly on top of frameDragArea.y without making lightweight racers feel floaty in drops.
    const float cdDisk = 0.03f + 0.12f * (tipSpeedRatio / (tipSpeedRatio + 1.0f));
    return 0.5f * AIR_RHO * vUp * vUp * mPropDiskArea * cdDisk;
  }

  vec3 Physics::propHorizontalDrag(float rpm, float signedInflow, const vec3& vPerp) const {
    const float vi0 = propInducedVel(rpm);
    if (vi0 <= 1e-4f) {
      return {0.0f, 0.0f, 0.0f};
    }
    // Glauert edgewise induced-velocity rolloff: vi = vi0^2 / sqrt(v_perp^2 + (max(0, v_axial) + vi0)^2).
    // Prevents linear H-force blow-up at 20-35 m/s racing speeds & high RPM, keeping flight-ID d_x/m ~ 0.10-0.18 s^-1.
    const float vAx = std::max(0.0f, signedInflow);
    const float vPerp2 = length2(vPerp);
    const float denom = std::sqrt(vPerp2 + (vAx + vi0) * (vAx + vi0));
    const float viEff = (vi0 * vi0) / std::max(denom, 1e-4f);

    constexpr float kHForceCoeff = 0.05f;
    const float dragGain = kHForceCoeff * AIR_RHO * mPropDiskArea * viEff;
    return vPerp * (-dragGain);
  }

  void Physics::updateState(const StateInput& state){
    BF::setDebugValue(E_DEBUG_SIM, 2, state.contact * 1000);

    // Single-authority coupling:
    // - contact == 0: SimITL owns 8 kHz rotation, linear velocity, and angular velocity.
    // - contact != 0: SimITL adopts 100% of host collision or teleport state.
    const bool adoptHostState = (state.contact != 0);
    const bool adoptHostRotation = adoptHostState || !mHasRotation;

    vec3 currentAngularVelocity;
    copy(currentAngularVelocity, mSimState->stateInput.angularVelocity);
    vec3 newAngularVelocity = currentAngularVelocity;

    vec3 currentLinearVelocity;
    copy(currentLinearVelocity, mSimState->stateInput.linearVelocity);
    vec3 newLinearVelocity = currentLinearVelocity;

    if (adoptHostState) {
      copy(newAngularVelocity, state.angularVelocity);
      copy(newLinearVelocity, state.linearVelocity);

      // Accumulate host contact velocity impulses so updateGyro() drains them into specific force.
      const vec3 appliedVelocityDelta = newLinearVelocity - currentLinearVelocity;
      mContactVelocityResidual = mContactVelocityResidual + appliedVelocityDelta;
    }

    mat3 preservedRotation;
    if (!adoptHostRotation) {
      copy(preservedRotation, mSimState->stateInput.rotation);
    }

    // Copy non-kinematic inputs (RC, position, noise, damage, ground effect, contact).
    memcpy((void *)&(mSimState->stateInput), (const void *)(&state), sizeof(StateInput));

    if (!adoptHostRotation) {
      copy(mSimState->stateInput.rotation, preservedRotation);
    }
    mHasRotation = true;

    copy(mSimState->stateInput.angularVelocity, newAngularVelocity);
    copy(mSimState->stateInput.linearVelocity, newLinearVelocity);
  }

  vec3 Physics::drainContactAcceleration(double dt) {
    // Drain host contact velocity impulses into acceleration with a first-order lag.
    // The integral of contactAcceleration * dt equals appliedVelocityDelta for any
    // host physics step rate or variable time step.
    constexpr float kContactImpulseTauS = 0.020f;
    constexpr float kMinResidualVelocitySq = 1e-12f;

    if (length2(mContactVelocityResidual) < kMinResidualVelocitySq) {
      mContactVelocityResidual = {0.0f, 0.0f, 0.0f};
      return {0.0f, 0.0f, 0.0f};
    }

    const float safeDt = std::max(static_cast<float>(dt), 1e-6f);
    const float drainFraction = 1.0f - std::exp(-safeDt / kContactImpulseTauS);
    const vec3 drainedVelocity = mContactVelocityResidual * drainFraction;
    mContactVelocityResidual = mContactVelocityResidual - drainedVelocity;
    return drainedVelocity / safeDt;
  }

  void Physics::updateGyro(double dt){
    updateGyroNoise(mSimState->stateInput, mSimState->gyroNoise);
    updateMotorNoise(dt, mSimState->stateInput, mSimState->motorNoise);
    mSimState->combinedNoise = mSimState->gyroNoise + mSimState->motorNoise;

    // calc gyro and acc output
    mat3 basis;
    copy(basis, mSimState->stateInput.rotation);
    mSimState->rotation = mat3_to_quat(basis);

    vec3 angularVelocity;
    copy(angularVelocity, mSimState->stateInput.angularVelocity);

    if(mSimState->stateInput.openLoop == 0){
      // only add noise in closed loop
      angularVelocity = angularVelocity + mSimState->combinedNoise;
    
      constexpr float cutoffFreq = 500.0f;
      angularVelocity[0] = mSimState->gyroLowPassFilter[0].update(angularVelocity[0], dt, cutoffFreq);
      angularVelocity[1] = mSimState->gyroLowPassFilter[1].update(angularVelocity[1], dt, cutoffFreq);
      angularVelocity[2] = mSimState->gyroLowPassFilter[2].update(angularVelocity[2], dt, cutoffFreq);
    }

    // Convert world angular velocity to SimITL body frame (X=Right, Y=Up, Z=Forward).
    mSimState->gyro = xform_inv(basis, angularVelocity);

    // An accelerometer measures specific force: a_world - g_world.
    // Gravity is (0, -9.81, 0) in SimITL world coordinates (+Y is Up),
    // so subtracting gravity adds (0, +9.81, 0).
    // Add drained host contact acceleration so ground support gives +1g
    // and crash impulses produce real G-spikes without biasing attitude.
    constexpr vec3 kUpwardGravityOffset = {0.0f, 9.81f, 0.0f};
    const vec3 contactAcceleration = drainContactAcceleration(dt);
    const vec3 worldSpecificForce =
        mSimState->acceleration + contactAcceleration + kUpwardGravityOffset;
    mSimState->acc = xform_inv(basis, worldSpecificForce);
  }

  void Physics::updatePhysics(double dt){
    float motorsTorque = calculateMotors(dt, mSimState->stateInput, mSimState->motorsState);
    mSimState->acceleration = calculatePhysics(dt, mSimState->stateInput, mSimState->motorsState, motorsTorque);

    // update battery data
    updateBat(dt);

    // prepare update packet
    mat3 basis;
    copy(basis, mSimState->stateInput.rotation);
    quat orientation = mat3_to_quat(basis);
    mSimState->stateOutput.orientation.w = orientation[3];
    mSimState->stateOutput.orientation.x = orientation[0];
    mSimState->stateOutput.orientation.y = orientation[1];
    mSimState->stateOutput.orientation.z = orientation[2];

    mSimState->stateOutput.angularVelocity = mSimState->stateInput.angularVelocity;

    mSimState->stateOutput.linearVelocity = mSimState->stateInput.linearVelocity;

    for (int i = 0; i < 4; i++) {
      mSimState->stateOutput.motorOutput[i] = signedMotorPwm(mSimState->motorsState[i]);
    }

    mSimState->stateOutput.motorRpm[0] = mSimState->motorsState[0].rpm;
    mSimState->stateOutput.motorRpm[1] = mSimState->motorsState[1].rpm;
    mSimState->stateOutput.motorRpm[2] = mSimState->motorsState[2].rpm;
    mSimState->stateOutput.motorRpm[3] = mSimState->motorsState[3].rpm;

    mSimState->stateOutput.motorTorque[0] = mSimState->motorsState[0].mTorque;
    mSimState->stateOutput.motorTorque[1] = mSimState->motorsState[1].mTorque;
    mSimState->stateOutput.motorTorque[2] = mSimState->motorsState[2].mTorque;
    mSimState->stateOutput.motorTorque[3] = mSimState->motorsState[3].mTorque;

    mSimState->stateOutput.propellerTorque[0] = mSimState->motorsState[0].pTorque;
    mSimState->stateOutput.propellerTorque[1] = mSimState->motorsState[1].pTorque;
    mSimState->stateOutput.propellerTorque[2] = mSimState->motorsState[2].pTorque;
    mSimState->stateOutput.propellerTorque[3] = mSimState->motorsState[3].pTorque;

    mSimState->stateOutput.netTorque[0] = mSimState->motorsState[0].netTorque;
    mSimState->stateOutput.netTorque[1] = mSimState->motorsState[1].netTorque;
    mSimState->stateOutput.netTorque[2] = mSimState->motorsState[2].netTorque;
    mSimState->stateOutput.netTorque[3] = mSimState->motorsState[3].netTorque;

    mSimState->stateOutput.thrust[0] = mSimState->motorsState[0].thrust;
    mSimState->stateOutput.thrust[1] = mSimState->motorsState[1].thrust;
    mSimState->stateOutput.thrust[2] = mSimState->motorsState[2].thrust;
    mSimState->stateOutput.thrust[3] = mSimState->motorsState[3].thrust;

    mSimState->stateOutput.motorCurrent[0] = mSimState->motorsState[0].current;
    mSimState->stateOutput.motorCurrent[1] = mSimState->motorsState[1].current;
    mSimState->stateOutput.motorCurrent[2] = mSimState->motorsState[2].current;
    mSimState->stateOutput.motorCurrent[3] = mSimState->motorsState[3].current;

    mSimState->stateOutput.motorT[0] = mSimState->motorsState[0].temp;
    mSimState->stateOutput.motorT[1] = mSimState->motorsState[1].temp;
    mSimState->stateOutput.motorT[2] = mSimState->motorsState[2].temp;
    mSimState->stateOutput.motorT[3] = mSimState->motorsState[3].temp;

    mSimState->stateOutput.motorStatus[0] = mSimState->motorsState[0].status;
    mSimState->stateOutput.motorStatus[1] = mSimState->motorsState[1].status;
    mSimState->stateOutput.motorStatus[2] = mSimState->motorsState[2].status;
    mSimState->stateOutput.motorStatus[3] = mSimState->motorsState[3].status;

    mSimState->stateOutput.batteryVoltage = mSimState->batteryState.batVoltage;
  }

  void Physics::updateRotation(double dt, StateInput& state) {
    // SimITL uses a left-handed Y-Up frame (X=East/Right, Y=Up, Z=North/Forward).
    // Angular velocity follows the left-hand rule (+X pitch down, +Y yaw CW, +Z roll left).
    // This quaternion integration matches Unity Matrix4x4.Rotate and Rigidbody.angularVelocity.
    vec3 angularVelocity;
    copy(angularVelocity, state.angularVelocity);
    
    // 1. Get current rotation as a quaternion
    mat3 rotation;
    copy(rotation, state.rotation);
    quat q = mat3_to_quat(rotation);

    // 2. Create a "pure" quaternion from the angular velocity (w = 0)
    quat q_w = {
        angularVelocity[0], 
        angularVelocity[1], 
        angularVelocity[2], 
        0.0f
    };

    // 3. Integrate quaternion: q_new = q + 0.5 * (w * q) * dt
    quat q_dot = quat_multiply(q_w, q);
    
    // Apply integration manually to guarantee no vec4 operator+ conflicts
    float half_dt = 0.5f * static_cast<float>(dt);
    q[0] += q_dot[0] * half_dt;
    q[1] += q_dot[1] * half_dt;
    q[2] += q_dot[2] * half_dt;
    q[3] += q_dot[3] * half_dt;

    // 4. Normalize to snap back to a perfect rigid body rotation
    q = quat_normalize(q);

    // 5. Convert back to matrix and save
    mat3 new_rotation = quat_to_mat3(q);
    copy(state.rotation, new_rotation);
  }

  /**
   * See: https://things-in-motion.blogspot.com/2018/12/how-to-estimate-torque-of-bldc-pmsm.html
   */
  float Physics::motorCurrent(float motorTorque, float kV){
    return motorTorque * kV / 8.3f;
  }

  /**
   * Calculates net electromagnetic shaft torque in Nm.
   *
   * param[in] volts Volts supplied by ESC based on PWM (vBat * duty).
   * param[in] rpm Current motor RPM.
   * param[in] kV Motor velocity constant in RPM / V.
   * param[in] R Effective motor circuit resistance in Ohm.
   * param[in] lossTorque Combined bearing, hysteresis, and eddy-current resisting torque in Nm.
   */
  float Physics::motorTorque(float volts, float rpm, float kV, float R, float lossTorque) {
    const float min_kV = std::max(kV, 0.0001f);
    const auto backEmfV = rpm / min_kV;

    // Calculate raw electrical current (active braking produces negative current).
    float current = (volts - backEmfV) / std::max(R, 0.0001f);

    // Raw electromagnetic torque in Nm.
    const float nmPerA = kTorqueConstantNumerator / min_kV;
    float torque = current * nmPerA;

    // Resisting loss torque always opposes rotation.
    if (rpm > 1.0f) {
      torque -= lossTorque;
    } else if (rpm < -1.0f) {
      torque += lossTorque;
    } else {
      // Near zero RPM: static friction resists torque up to lossTorque.
      if (torque > lossTorque) {
        torque -= lossTorque;
      } else if (torque < -lossTorque) {
        torque += lossTorque;
      } else {
        torque = 0.0f;
      }
    }

    return torque;
  }

  float Physics::propThrust(float rpm, float vel) {
    // reverse rotation (e.g. DShot spin direction reversed) produces negative
    // thrust: mirror the curve magnitude with |rpm| and apply the sign of rpm.
    // Noise/RPM consumers clamp rpm themselves (maximum(rpm, 0)), so only
    // thrust needs the negative sign.
    const float spinDir = (rpm < 0.0f) ? -1.0f : 1.0f;
    // props are less efficient in reverse (asymmetric airfoil), so scale down
    const float reverseFactor = (rpm < 0.0f) ? 0.61f : 1.0f;
    const float absRpm  = std::abs(rpm);

    const float v = std::max(0.0f, vel);
    // max thrust vs velocity: allow smooth negative continuation past propF == 0 so thrust
    // when |rpm| > propMaxRpm tapers continuously to 0 at RPM-scaled pitch speed instead of
    // dropping across a hard step cliff (which causes violent RPM chatter in inverted dives).
    const auto propF = mSimState->stateInit.propThrustFactor.x * v * v +
                       mSimState->stateInit.propThrustFactor.y * v +
                       mSimState->stateInit.propThrustFactor.z;

    const auto max_rpm = std::max(mSimState->stateInit.propMaxRpm, 0.01f);
    const auto prop_a = mSimState->stateInit.propAFactor;

    // thrust vs rpm (and max thrust), computed on |rpm| so the curve is
    // mirrored symmetrically for reverse rotation
    const auto b = (propF - prop_a * max_rpm * max_rpm ) / max_rpm;
    auto result = b * absRpm + prop_a * absRpm * absRpm;
    // Clamp to non-negative: high forward inflow unloads thrust smoothly to 0 N
    // rather than producing negative thrust/torque that artificially spins motors up.
    if (result < 0.0f) {
      result = 0.0f;
    }

    return spinDir * result * reverseFactor;
  }

  float Physics::propTorque(float rpm, float vel) {
    return propThrust(rpm, vel) * mSimState->stateInit.propTorqueFactor;
  }

  void Physics::updateBat(double dt) {
    const double batCapacityFull = std::max(mSimState->stateInit.quadBatCapacity, 1.0f);
    mSimState->batteryState.batVoltage = mBatVoltageCurve.sample(1.0f - (mSimState->batteryState.batCapacity / batCapacityFull)) * mSimState->stateInit.quadBatCellCount;
    mSimState->batteryState.batVoltage = std::max(mSimState->batteryState.batVoltage, 0.1f);

    float batteryCurrent = 0.0f;
    for(int i = 0; i < 4; i++){
      const float duty = clamp(std::abs(mSimState->motorsState[i].pwm), 0.0f, 1.0f);
      batteryCurrent += std::abs(mSimState->motorsState[i].current) * duty;
    }

    // Continuous avionics + VTX + ESC quiescent draw (~12W armed, ~5W disarmed) + small fluctuation.
    // Additive on top of motor current (FC/VTX/RX/ESC losses remain active while flying).
    const float prevVbat = std::max(mSimState->batteryState.batVoltageSag, 1.0f);
    const float baseWatts = mSimState->armed ? 12.0f : 5.0f;
    const float avionicsCurrent = (baseWatts + randf() * 0.25f) / prevVbat;
    batteryCurrent += avionicsCurrent;

    const float chargeFactorInv = 1.0f - (static_cast<float>(mSimState->batteryState.batCapacity) /
                                  std::max(mSimState->stateInit.quadBatCapacityCharged, 1.0f));

    // Physical LiPo resistance model: instantaneous ohmic R0 (70%) + slow 1-RC polarization R1 (30%).
    // Effective IR stays nearly flat across most of the pack and rises near empty.
    const float batR = std::max(0.0f, mSimState->stateInit.batInternalR);
    const float dod = clamp(chargeFactorInv, 0.0f, 1.2f);
    const float rEff = batR * (1.0f + 0.8f * dod * dod * dod);

    const float vOhmicTarget = batteryCurrent * (rEff * 0.70f);
    const float vPolTarget   = batteryCurrent * (rEff * 0.30f);

    const float fdt = std::max(0.0f, static_cast<float>(dt));
    // ~40 Hz LPF on ohmic sag prevents 1-tick algebraic oscillation between vbatSag and motor current.
    const float alphaFast = 1.0f - std::exp(-fdt * (2.0f * static_cast<float>(M_PI) * 40.0f));
    const float alphaSlow = 1.0f - std::exp(-fdt / 1.5f);

    mSimState->batteryState.vSagFiltered  += (vOhmicTarget - mSimState->batteryState.vSagFiltered)  * alphaFast;
    mSimState->batteryState.vPolarization += (vPolTarget   - mSimState->batteryState.vPolarization) * alphaSlow;

    const float vSag = mSimState->batteryState.vSagFiltered + mSimState->batteryState.vPolarization;

    // actual vbat - sag - fluctuations
    mSimState->batteryState.batVoltageSag = mSimState->batteryState.batVoltage - vSag - std::abs(randf() * 0.01f);
    mSimState->batteryState.batVoltageSag = clamp(mSimState->batteryState.batVoltageSag, 0.0f, 100.0f);

    // milliAmpSeconds * 3600 / 1000
    mSimState->batteryState.amperage = batteryCurrent;
    mSimState->batteryState.batCapacity -= batteryCurrent / 3.6 * dt; // 3.6 = current to mA / s 
    mSimState->batteryState.mAhDrawn = mSimState->stateInit.quadBatCapacityCharged - mSimState->batteryState.batCapacity;

    // negative cappa allows to drop voltage below 3.5V
    //batCapacity = std::max(batCapacity, 0.1f);
  }

  // calculates next phase 
  float Physics::shiftedPhase(const double dt, float hz, float phaseStart){
    constexpr float pi2 = M_PI * 2.0f;
    float phaseShift = (pi2 * dt * hz);
    float phaseUpdated = phaseStart + phaseShift;
    if(std::abs(phaseUpdated) > pi2){ // keep number low. is used for sin/cos anyways
      phaseUpdated = phaseUpdated - (pi2 * static_cast<int>(phaseUpdated / pi2));
    }
    return phaseUpdated;
  }

  mat3 Physics::motorNoise(const double dt, MotorState& motor){
    // update phase and harmonics
    motor.phase          = shiftedPhase(dt, rpmToHz(motor.rpm)       , motor.phase);
    motor.phaseHarmonic1 = shiftedPhase(dt, rpmToHz(motor.rpm) * 2.0f, motor.phaseHarmonic1);
    motor.phaseHarmonic2 = shiftedPhase(dt, rpmToHz(motor.rpm) * 3.0f, motor.phaseHarmonic2);

    motor.phaseSlow      = shiftedPhase(dt, rpmToHz(motor.rpm) * 0.01f, motor.phaseSlow);

    float sinPhase = sinf(motor.phase);
    float sinPhaseH1 = sinf(motor.phaseHarmonic1);
    float sinPhaseH2 = sinf(motor.phaseHarmonic2);

    float cosPhase = cosf(motor.phase);
    float cosPhaseH1 = cosf(motor.phaseHarmonic1);
    float cosPhaseH2 = cosf(motor.phaseHarmonic2);

    return {vec3{sinPhase, sinPhaseH1, sinPhaseH2}, 
            vec3{cosPhase, cosPhaseH1, cosPhaseH2},
            vec3{sinPhase + cosPhase, sinPhaseH1 + cosPhaseH1, sinPhaseH2 + cosPhaseH2}};
  }

  void Physics::updateGyroNoise(const StateInput& state, vec3& angularNoise){
    // white noise
    float whiteNoiseX = randf() * state.gyroBaseNoiseAmp;
    float whiteNoiseY = randf() * state.gyroBaseNoiseAmp;
    float whiteNoiseZ = randf() * state.gyroBaseNoiseAmp;

    angularNoise[0] = whiteNoiseX;
    angularNoise[1] = whiteNoiseY;
    angularNoise[2] = whiteNoiseZ;
  }

  void Physics::updateMotorNoise(const double dt, const StateInput& state, vec3& angularNoise){
    float maxV = mSimState->stateInit.quadBatCellCount * 4.2;

    // per motor 0 - 3
    vec4 motorKV = toVec4(mSimState->stateInit.motorKV);
    vec4 maxRpm = maximum((motorKV * maxV), 0.1f);

    vec4 motorRpm = {
      mSimState->motorsState[0].rpm,
      mSimState->motorsState[1].rpm,
      mSimState->motorsState[2].rpm,
      mSimState->motorsState[3].rpm
    };

    // abs, so reverse spinning (negative rpm) motors still produce noise.
    // floor at 0 is implied by abs itself.
    vec4 rpmAbs = maximum(abs(motorRpm), 0.0f);

    vec4 rpmFactor    = rpmAbs / maxRpm;
    vec4 rpmFactor2   = rpmFactor * rpmFactor;
    vec4 dmgFactor    = toVec4(state.propDamage) + 0.05f;
    vec4 rpmDmgFactor = dmgFactor * rpmFactor2;

    // only call once per dt, adapts motor phase!
    std::array<mat3, 4> mNoise = {
      motorNoise(dt, mSimState->motorsState[0]),
      motorNoise(dt, mSimState->motorsState[1]),
      motorNoise(dt, mSimState->motorsState[2]),
      motorNoise(dt, mSimState->motorsState[3])
    };

    vec3 noise{0.0f, 0.0f, 0.0f};
    for(int i = 0; i < 4; i++){
      noise[0] += 
        // noise
        mNoise[i][0][0] * state.motorImbalance[i].x * rpmDmgFactor[i] +
        // harmonic 1
        mNoise[i][0][1] * state.motorImbalance[i].x * rpmDmgFactor[i] * mSimState->stateInit.propHarmonic1Amp +
        // harmonic 2
        mNoise[i][0][2] * state.motorImbalance[i].x * rpmDmgFactor[i] * mSimState->stateInit.propHarmonic2Amp;

      noise[1] +=
        // motor noise
        mNoise[i][1][0] * state.motorImbalance[i].y * rpmDmgFactor[i] +
        // harmonic 1
        mNoise[i][1][1] * state.motorImbalance[i].y * rpmDmgFactor[i] * mSimState->stateInit.propHarmonic1Amp +
        // harmonic 2
        mNoise[i][1][2] * state.motorImbalance[i].y * rpmDmgFactor[i] * mSimState->stateInit.propHarmonic2Amp;

      noise[2] += ( 
        // motor noise
        mNoise[i][2][0] * state.motorImbalance[i].z * rpmDmgFactor[i] +
        //harmonic 1
        mNoise[i][2][1] * state.motorImbalance[i].z * rpmDmgFactor[i] * mSimState->stateInit.propHarmonic1Amp +
        //harmonic 2
        mNoise[i][2][2] * state.motorImbalance[i].z * rpmDmgFactor[i] * mSimState->stateInit.propHarmonic2Amp) * 0.5f;
    }

    // frame noise 
    mSimState->frameHarmonicPhase1 = shiftedPhase(dt, state.frameHarmonic1Freq + randf() * 70.0f, mSimState->frameHarmonicPhase1);
    mSimState->frameHarmonicPhase2 = shiftedPhase(dt, state.frameHarmonic2Freq + randf() * 60.0f, mSimState->frameHarmonicPhase2);

    vec4 rpmFactorHDec  = minimum(rpmAbs / (maxRpm * 0.15f), 1.0f);
    float rpmFactorH = sum(rpmFactorHDec) * 0.25f;

    vec4 rpmFactorH1Inc  = minimum(rpmAbs / (maxRpm * 0.43f), 1.0f);
    float rpmFactorH1Inv = sum(1.0f - rpmFactorH1Inc) * 0.25f;

    vec4 rpmFactorH2Inc  = minimum(rpmAbs / (maxRpm * 0.3f), 1.0f);
    float rpmFactorH2Inv =  sum(1.0f - rpmFactorH2Inc) * 0.25f;

    noise[0] += //frame harmonic 1
      ( state.motorImbalance[0].x * dmgFactor[0] +
        state.motorImbalance[1].x * dmgFactor[1] +
        state.motorImbalance[2].x * dmgFactor[2] +
        state.motorImbalance[3].x * dmgFactor[3]
      ) * 0.25f * state.frameHarmonic1Amp * sinf(mSimState->frameHarmonicPhase1) * rpmFactorH1Inv * rpmFactorH;
    noise[0] +=//frame harmonic 2
      ( state.motorImbalance[0].x * dmgFactor[0] +
        state.motorImbalance[1].x * dmgFactor[1] +
        state.motorImbalance[2].x * dmgFactor[2] +
        state.motorImbalance[3].x * dmgFactor[3]
      ) * 0.25f * state.frameHarmonic2Amp * sinf(mSimState->frameHarmonicPhase2)  * rpmFactorH2Inv * rpmFactorH;

    noise[1] += //frame harmonic 1
      ( state.motorImbalance[0].y * dmgFactor[0] +
        state.motorImbalance[1].y * dmgFactor[1] +
        state.motorImbalance[2].y * dmgFactor[2] +
        state.motorImbalance[3].y * dmgFactor[3]
      ) * 0.25f * state.frameHarmonic1Amp * cosf(mSimState->frameHarmonicPhase1) * rpmFactorH1Inv * rpmFactorH;
    noise[1] += //frame harmonic 2
      ( state.motorImbalance[0].y * dmgFactor[0] +
        state.motorImbalance[1].y * dmgFactor[1] +
        state.motorImbalance[2].y * dmgFactor[2] +
        state.motorImbalance[3].y * dmgFactor[3]
      ) * 0.25f * state.frameHarmonic2Amp * cosf(mSimState->frameHarmonicPhase2)  * rpmFactorH2Inv * rpmFactorH;

    noise[2] += //frame harmonic 1
      ( state.motorImbalance[0].z * dmgFactor[0] +
        state.motorImbalance[1].z * dmgFactor[1] +
        state.motorImbalance[2].z * dmgFactor[2] +
        state.motorImbalance[3].z * dmgFactor[3]
      ) * 0.25f * state.frameHarmonic1Amp * sinf(mSimState->frameHarmonicPhase1) * cosf(mSimState->frameHarmonicPhase1) * rpmFactorH1Inv * rpmFactorH;
    noise[2] += //frame harmonic 2
      ( state.motorImbalance[0].z * dmgFactor[0] +
        state.motorImbalance[1].z * dmgFactor[1] +
        state.motorImbalance[2].z * dmgFactor[2] +
        state.motorImbalance[3].z * dmgFactor[3]
      ) * 0.25f * state.frameHarmonic2Amp * sinf(mSimState->frameHarmonicPhase2) * cosf(mSimState->frameHarmonicPhase2) * rpmFactorH2Inv * rpmFactorH;

    //BF_DEBUG_SET(bf::DEBUG_SIM, 3, (1.0f + noiseX) * 1000.0f);
    //BF_DEBUG_SET(bf::DEBUG_SIM, 2, m1Hz);

    angularNoise = noise;
  }

  float Physics::calculateMotors(double dt,
                              StateInput& state,
                              std::array<MotorState, 4>& motors) 
  {
    float resTorque = 0;

    mat3 rotation;
    copy(rotation, state.rotation);
    const auto up = get_axis(rotation, 1);

    vec3 linVel;
    copy(linVel, state.linearVelocity);
    const float axialVel = dot(linVel, up);
    const vec3 vPerp = linVel - up * axialVel;
    const vec3 localVPerp = xform_inv(rotation, vPerp);
    const float vPerpSpeed = length(vPerp);

    // Weighted induced velocity of leading rotors (alongFlow > 0) for trailing-motor wake obscuration.
    // Using only leading rotors avoids trailing motors feeding back into their own wake.
    float leadingInducedVel = 0.0f;
    if (vPerpSpeed > 0.5f) {
      const float invSpeed = 1.0f / vPerpSpeed;
      const float dirX = localVPerp[0] * invSpeed;
      const float dirZ = localVPerp[2] * invSpeed;
      float weightSum = 0.0f;
      float weightedVi = 0.0f;
      for (int i = 0; i < 4; i++) {
        const auto& pos = mSimState->stateInit.quadMotorPos[i];
        const float along = clamp((pos.x * dirX + pos.z * dirZ) / mMotorArmRadiusXZ, -1.0f, 1.0f);
        if (along > 0.0f) {
          weightedVi += along * propInducedVel(motors[i].rpm);
          weightSum += along;
        }
      }
      if (weightSum > 1e-4f) {
        leadingInducedVel = weightedVi / weightSum;
      }
    }

    const auto ambientTemp = mSimState->stateInit.ambientTemp;
    // prevent div by 0 
    const float propWashAngleOfAttack = std::min(mSimState->stateInit.propWashAngleOfAttack, 0.99f);
    const float minPropWashSpeed = mSimState->stateInit.minPropWashSpeed;
    const float maxPropWashSpeed = std::max(mSimState->stateInit.maxPropWashSpeed, 0.001f); 
    const float propWashFactor   = mSimState->stateInit.propWashFactor;

    const float speed = std::abs(length(linVel)); // m/s
    float speedFactor = std::min(speed / maxPropWashSpeed, 1.0f);

    for (int i = 0; i < 4; i++) {

      state.propDamage[i] = clamp(state.propDamage[i], 0.0f, 1.0f);

      // 1.0 - effect
      float propHealthFactor = 1.0f - state.propDamage[i];

      // 1.0 + effect: increasing thrust close to ground
      float groundEffect = 1.0f + ((state.groundEffect[i] * state.groundEffect[i]) * 0.7f);
      
      // clamp speed so it has no propwash effect at 0 
      // positive value depending on how much thrust is given against actual movement direction of quad
      float reverseThrust = (speed > minPropWashSpeed) ? 
        std::max(0.0f, dot(normalize(linVel), normalize(motors[i].thrust * up) * -1.0f)) : 0.0f;
      // keep between 0.0 and 1.0, takes x % that point the most against movement direction
      
      reverseThrust = std::max(0.0f, (reverseThrust - propWashAngleOfAttack) / (1.0f - propWashAngleOfAttack));
      reverseThrust = reverseThrust * reverseThrust;

      float motorPhaseCompressed = static_cast<float>(static_cast<int>(motors[i].phaseSlow * 4.0f)) /  4.0f;

      float propWashNoise = motors[i].propWashLowPassFilter.update( 
        std::min(1.0f, std::max(0.0f, std::abs(SimplexNoise::noise(motorPhaseCompressed)))), 
        dt, 
        45.0f
      );

      // 1.0 - effect
      float propwashEffect = std::max(std::min(1.0f - (speedFactor * propWashNoise * reverseThrust) * propWashFactor, 1.0f), 0.0f);

      // 1.0 - effect    reusing prop wash noise to reduce thrust if motor/prop is damaged
      float motorDamageEffect = 1.0f - (std::max(0.0f, 0.5f * (SimplexNoise::noise(motors[i].phase * speed) + 1.0f)) * state.propDamage[i] * propWashNoise);

      // 1.0 - effect   reusing prop wash noise to reduce thrust if motor is damaged
      float propDamageEffect = 1.0f - (state.propDamage[i] * propWashNoise);

      auto rpm = motors[i].rpm;
      const auto kV = mSimState->stateInit.motorKV[i];
      const auto I0 = mSimState->stateInit.motorI0[i];
      const auto Rth = mSimState->stateInit.motorRth;
      const auto Cth = mSimState->stateInit.motorCth;

      //prevent division by 0
      float vbat = std::max(1.0f, mSimState->batteryState.batVoltageSag);

      float armed = mSimState->armed ? 0.0f : 1.0f;

      float volts = 0.0f;

      
      // Apply ESC spin direction before transport delay and inductive filtering
      // so mid-air 3D reversals keep timing aligned and ramp smoothly through zero.
      const float signedPwm = signedMotorPwm(motors[i]);

      if(mSimState->stateInput.openLoop == 1){
        // Apply low-throttle effective ESC duty before the inductive low-pass filter.
        const float effectiveDuty = escEffectiveDuty(i, signedPwm);
        volts = motors[i].pwmLowPassFilter.update(effectiveDuty, dt, 500.0f) * vbat;
      }
      else{
        //delayed response
        auto& pwmBuf = mPwmDelay[i];
        // 1. Push the fresh signed PWM command into the internal ring buffer
        if (pwmBuf.count == PwmDelayBuffer::kCapacity) {
            pwmBuf.head = (pwmBuf.head + 1) % PwmDelayBuffer::kCapacity;
            pwmBuf.count--;
        }
        const size_t pwmTail = (pwmBuf.head + pwmBuf.count) % PwmDelayBuffer::kCapacity;
        pwmBuf.samples[pwmTail] = signedPwm;
        pwmBuf.count++;

        // 2. The ESC latency: a DShot600 frame (27 us), the ESC's control loop and
        // one PWM period, about 0.3 ms in all. 2 ms with the 100 Hz filter below
        // added about 44 deg of phase lag at 35 Hz, and quads oscillated at full throttle.
        constexpr float esc_delay_seconds = 0.0003f;
        size_t delay_samples = static_cast<size_t>(esc_delay_seconds / std::max(dt, 0.000001));
        if (delay_samples < 1) delay_samples = 1;
        if (delay_samples >= PwmDelayBuffer::kCapacity) {
            delay_samples = PwmDelayBuffer::kCapacity - 1;
        }

        // 3. Extract the delayed PWM value once the buffer is full
        float delayed_pwm = signedPwm;
        while (pwmBuf.count > delay_samples) {
            delayed_pwm = pwmBuf.samples[pwmBuf.head];
            pwmBuf.head = (pwmBuf.head + 1) % PwmDelayBuffer::kCapacity;
            pwmBuf.count--;
        }

        // 4. Convert delayed DShot command to effective ESC duty, then filter inductive rise time
        // (inductance-to-resistance time constant of a 5-inch motor winding is about 0.15 ms, a 1 kHz corner).
        const float effectiveDuty = escEffectiveDuty(i, delayed_pwm);
        volts = motors[i].pwmLowPassFilter.update(effectiveDuty, dt, 1000.0f) * vbat;
      }

      const float min_kV = std::max(kV, 0.0001f);
      const MotorResistance resistance = motorResistanceAtTemp(i, motors[i].temp);
      const float dynamic_I0 = I0 + (state.propDamage[i] * 2.0f); // 2 extra amps of friction at 100% damage.
      const float hysteresisTorque = dynamic_I0 * (kTorqueConstantNumerator / min_kV);
      const float eddyTorque = eddyCoreLossTorque(i, rpm);
      const float totalLossTorque = hysteresisTorque + eddyTorque;

      const auto mTorque = motorTorque(volts, rpm, kV, resistance.total, totalLossTorque) * motorDamageEffect;
      // Electrical phase current includes no-load and eddy loss; mTorque already subtracts totalLossTorque.
      auto current = (std::abs(volts) < 1e-4f && std::abs(rpm) <= 1.0f)
          ? 0.0f
          : (volts - rpm / min_kV) / std::max(resistance.total, 0.0001f);

      // Per-motor effective axial inflow (positive = normal climb/forward inflow, negative = windmill descent).
      // Mirrors cleanly for bidirectional DShot reverse spin (rpm < 0).
      const float inflowDir = (rpm < 0.0f) ? -1.0f : 1.0f;
      const float signedInflow = inflowDir * axialVel;
      const float wakeInflow = motorWakeInflow(i, localVPerp, vPerpSpeed, signedInflow, leadingInducedVel);
      const float velMotor = std::max(0.0f, signedInflow) + wakeInflow;

      // Upward flow through the disk (windmill state) slightly unloads aerodynamic drag torque on the motor.
      float windmillUnload = 1.0f;
      if (signedInflow < 0.0f) {
        const float vUp = -signedInflow;
        const float vi = propInducedVel(rpm);
        windmillUnload = clamp(1.0f - 0.35f * (vUp / (vUp + vi + 2.0f)), 0.5f, 1.0f);
      }

      // The aerodynamic drag (torque) drops much less than thrust when a prop is damaged.
      float torqueHealthFactor = 1.0f - (state.propDamage[i] * 0.5f);   
      const auto pTorque = propTorque(rpm, velMotor) * torqueHealthFactor * windmillUnload;
      const auto netTorque = mTorque - pTorque;

      const auto domega = netTorque / std::max(mSimState->stateInit.propInertia, 0.00000001f);
      float drpm = (domega * dt) * 60.0f / (2.0f * float(M_PI));

      // Prevent explicit-Euler overshoot past no-load speed when moving toward it,
      // without trapping loaded deceleration at volts * kV.
      const float noLoadErr = volts * kV - rpm;
      if (drpm > 0.0f && noLoadErr > 0.0f && drpm > noLoadErr) {
        drpm = noLoadErr;
      } else if (drpm < 0.0f && noLoadErr < 0.0f && drpm < noLoadErr) {
        drpm = noLoadErr;
      }
      if (volts == 0.0f) {
        if (rpm > 0.0f && rpm + drpm < 0.0f) {
          drpm = -rpm;
        } else if (rpm < 0.0f && rpm + drpm > 0.0f) {
          drpm = -rpm;
        }
      }
      rpm += drpm;

      if((motors[i].status & MotorStatus::MotorBurnedOut) != 0){
        rpm = 0.0f;
        current = 0.0f;
      }

      float thrust = propThrust(rpm, velMotor) * propHealthFactor * groundEffect * propwashEffect * propDamageEffect;

      // 1. HEAT GENERATION
      // Active-phase copper loss uses temperature-scaled stator resistance; core loss uses actual
      // mechanical/magnetic loss power so stall produces zero core heat and coasting retains core heat.
      const float phaseR = resistance.stator * kPhaseCopperHeatFactor;
      const float omega = std::abs(rpm) * kRpmToRadiansPerSecond;
      const float coreLossPower = totalLossTorque * omega;
      float heatGenerated = (current * current * phaseR) + coreLossPower;

      // 2. CONVECTIVE COOLING MULTIPLIER
      // Forced convection over a cylindrical motor bell scales as Nu ~ sqrt(Re) ~ sqrt(v),
      // yielding ~8-10x still-air cooling at 25-35 m/s racing speeds rather than unrealistic
      // 20-25x linear scaling that prevented motors from ever overheating in flight.
      float airspeedCooling = 1.15f * std::sqrt(std::max(0.0f, speed));
      float propwashCooling = 0.85f * std::sqrt(std::max(0.0f, thrust)) * (1.0f - state.propDamage[i]);
      float coolingMultiplier = 1.0f + airspeedCooling + propwashCooling;

      // 3. HEAT DISSIPATED TO ENVIRONMENT
      // Heat leaves the motor based on its temp difference from the air and its Thermal Resistance.
      // High airflow lowers the effective thermal resistance, allowing heat to escape faster.
      float effectiveRth = Rth / coolingMultiplier;
      float heatDissipated = (motors[i].temp - ambientTemp) / effectiveRth;

      // 4. UPDATE TEMPERATURE
      // Thermodynamics: Temp += dt * (Watts_In - Watts_Out) / Joules_per_Degree
      motors[i].temp += ((heatGenerated - heatDissipated) / Cth) * dt;

      motors[i].current = current;
      motors[i].pTorque = pTorque;
      motors[i].mTorque = mTorque;
      motors[i].netTorque = netTorque;
      motors[i].thrust = thrust;
      motors[i].rpm = rpm;

      // use motor direction of quad configuration
      resTorque += mSimState->stateInit.quadMotorDir[i] * mTorque;

      if(motors[i].temp > mSimState->stateInit.motorMaxT){
        motors[i].status = motors[i].status | MotorStatus::MotorBurnedOut;
      }

      if(i == 3){
        BF::setDebugValue(E_DEBUG_SIM, 0, reverseThrust    * 1000);
        BF::setDebugValue(E_DEBUG_SIM, 1, propDamageEffect * 1000);
        // BF::setDebugValue(E_DEBUG_SIM, 2, mTorque          * 1000);
        BF::setDebugValue(E_DEBUG_SIM, 3, propwashEffect   * 1000);
      }
      
    }

    BF::setDebugValue(E_DEBUG_SIM, 4, motors[0].thrust * 1000);
    BF::setDebugValue(E_DEBUG_SIM, 5, motors[1].thrust * 1000);
    BF::setDebugValue(E_DEBUG_SIM, 6, motors[2].thrust * 1000);
    BF::setDebugValue(E_DEBUG_SIM, 7, motors[3].thrust * 1000);

    return resTorque;
  }

  vec3 Physics::calculatePhysics(
    double dt,
    StateInput& state,
    const std::array<MotorState, 4>& motors,
    float motorsTorque
  ) {
    vec3 acceleration;

    auto gravity_force = vec3{0, -9.81f * mSimState->stateInit.quadMass, 0};

    // force sum:
    vec3 total_force = gravity_force;

    // drag:
    vec3 linearVelocity;
    copy(linearVelocity, state.linearVelocity);

    float vel2 = length2(linearVelocity);
    float vel = sqrt(vel2);
    auto dir = normalize(linearVelocity);

    mat3 rotation;
    copy(rotation, state.rotation);
    auto local_dir = xform_inv(rotation, dir);

    vec3 frameDragArea;
    copy(frameDragArea, mSimState->stateInit.frameDragArea);
    // Smooth quadratic area projection: bounded in [min(Ax,Ay,Az), max(Ax,Ay,Az)] and exact for a sphere.
    // Avoids the L1 solid-brick bulge (+35% at 45 deg pitch, +68% in 3D corners) of dot(area, abs(local_dir)).
    float areaLinear = dot(frameDragArea, local_dir * local_dir);

    vec3 dragDir = dir * 0.5f * AIR_RHO * vel2 * mSimState->stateInit.frameDragConstant;
    vec3 dragLinear = dragDir * areaLinear;
    total_force = total_force - dragLinear;

    // motors: thrust + in-plane rotor H-force + negative-inflow windmill brake drag
    const vec3 upAxis = get_axis(rotation, 1);
    const float axialVel = dot(linearVelocity, upAxis);
    const vec3 vPerp = linearVelocity - upAxis * axialVel;

    std::array<vec3, 4> motorAeroForces;
    for (auto i = 0u; i < 4; i++) {
      const float healthScale = 1.0f - (state.propDamage[i] * 0.5f);
      const float inflowDir = (motors[i].rpm < 0.0f) ? -1.0f : 1.0f;
      const float windmillDrag = propWindmillDrag(motors[i].rpm, inflowDir * axialVel) * healthScale;
      const vec3 axialForce = upAxis * (motors[i].thrust + inflowDir * windmillDrag);
      const vec3 hForce = propHorizontalDrag(motors[i].rpm, inflowDir * axialVel, vPerp) * healthScale;

      motorAeroForces[i] = axialForce + hForce;
      total_force = total_force + motorAeroForces[i];
    }

    acceleration = total_force / std::max(mSimState->stateInit.quadMass, 0.001f);

    linearVelocity = linearVelocity + acceleration * dt;

    // lock quad in open loop
    if(mSimState->stateInput.openLoop == 1){
      linearVelocity = {0.0f, 0.0f, 0.0f}; 
    }

    assert(std::isfinite(length(linearVelocity)));
    copy(state.linearVelocity, linearVelocity);
    
    // moment sum around origin:
    vec3 total_moment = get_axis(rotation, 1) * motorsTorque;

    // angular drag and tumbling
    // 1. Get velocity in local frame
    vec3 local_vel = xform_inv(rotation, linearVelocity);

    // 2. Base Aerodynamic Tumbling (Munk Moment)
    vec3 drag_profile;
    copy(drag_profile, mSimState->stateInit.frameDragArea);

    vec3 local_aero_torque;
    local_aero_torque[0] = local_vel[1] * local_vel[2] * (drag_profile[2] - drag_profile[1]); // Pitch
    local_aero_torque[1] = local_vel[2] * local_vel[0] * (drag_profile[0] - drag_profile[2]); // Yaw
    local_aero_torque[2] = local_vel[0] * local_vel[1] * (drag_profile[1] - drag_profile[0]); // Roll


    // motor distance acting as lever
    vec3 motorPos;
    copy(motorPos, mSimState->stateInit.quadMotorPos[0]);
    float motorDist = length(motorPos);

    // TUNE THIS: Dynamically scale tumbling tightness based on quad mass.
    // Prevents small/light quads from washing out at high speeds.
    const float porosity = 0.066f;
    float tumbling_tightness = mSimState->stateInit.quadMass * porosity; 
    local_aero_torque = local_aero_torque * (0.5f * AIR_RHO * mSimState->stateInit.frameDragConstant * motorDist * tumbling_tightness);

    // 3. Simulate Vortex Shedding / Stall Flutter ("The Shake")
    // Real falling quadcopters flutter violently as air violently separates around the arms
    if (vel > 2.0f) {
        // Frequency increases with speed
        float flutter_freq = vel * 2.0f; 
        // Magnitude scales with dynamic pressure (v^2)
        float flutter_mag = 0.00002f * vel2 * areaLinear; 

        // Inject high-frequency wobble into Pitch and Roll (simulating moving center of pressure)
        
        //update phase
        mSimState->movingCenterOfPressurePhase1 = shiftedPhase(dt, flutter_freq, mSimState->movingCenterOfPressurePhase1);
        mSimState->movingCenterOfPressurePhase2 = shiftedPhase(dt, flutter_freq * 0.85f, mSimState->movingCenterOfPressurePhase2);

        local_aero_torque[0] += sinf(mSimState->movingCenterOfPressurePhase1) * flutter_mag; 
        local_aero_torque[2] += cosf(mSimState->movingCenterOfPressurePhase2) * flutter_mag; 
    }

    // 4. Center of Pressure (CoP) Offset
    // If the drone battery is mounted on the bottom/top, the drag center is NOT the center of mass.
    // This naturally creates a pendulum "shake".
    vec3 cop_offset = {0.0f, 0.02f, 0.0f}; // e.g., 2cm above the Center of Mass
    vec3 local_drag_force = local_dir * (-0.5f * AIR_RHO * vel2 * areaLinear * mSimState->stateInit.frameDragConstant);
    vec3 cop_torque = cross(cop_offset, local_drag_force);

    local_aero_torque = local_aero_torque + cop_torque;

    // 5. Apply to total moment
    total_moment = total_moment + xform(rotation, local_aero_torque);

    for (auto i = 0u; i < 4; i++) {
      auto rad = xform(rotation, motors[i].position);
      total_moment = total_moment + cross(rad, motorAeroForces[i]);
    }

    vec3 angularVelocity;
    copy(angularVelocity, state.angularVelocity);


    // Add a small linear damping factor to stabilize low-speed jitters
    float linear_damping = 0.000001f;

    // Angular damping in body frame.
    // Y uses a positive sign because callers pass negative quadInvInertia.y
    // to match the left-handed yaw reaction direction.
    vec3 bodyOmega = xform_inv(rotation, angularVelocity);
    vec3 rotDrag = {
        -bodyOmega[0] * (fabs(bodyOmega[0]) * 0.00001f  * frameDragArea[0]  + linear_damping),
         bodyOmega[1] * (fabs(bodyOmega[1]) * 0.000002f * frameDragArea[1]  + linear_damping),
        -bodyOmega[2] * (fabs(bodyOmega[2]) * 0.00001f  * frameDragArea[2]  + linear_damping)
    };
    // cap damping, can explode to huge values
    rotDrag = clamp(rotDrag, -2.0f, 2.0f);
    total_moment = total_moment + xform(rotation, rotDrag);

    vec3 inv_inertia;
    copy(inv_inertia, mSimState->stateInit.quadInvInertia);
    mat3 inv_tensor = {vec3{inv_inertia[0], 0, 0},
                      vec3{0, inv_inertia[1], 0},
                      vec3{0, 0, inv_inertia[2]}};
    mat3 tensor = {
        vec3{1.0f / inv_inertia[0], 0, 0},
        vec3{0, 1.0f / inv_inertia[1], 0},
        vec3{0, 0, 1.0f / inv_inertia[2]}
    };
    tensor     = rotation * tensor     * transpose(rotation);
    inv_tensor = rotation * inv_tensor * transpose(rotation);

    vec3 Iw = xform(tensor, angularVelocity);

    vec3 gyro = cross(angularVelocity, Iw);

    vec3 angularAcc = xform(
        inv_tensor,
        total_moment - gyro
    );

    assert(std::isfinite(angularAcc[0]) && std::isfinite(angularAcc[1]) &&
      std::isfinite(angularAcc[2]));

    angularVelocity = angularVelocity + angularAcc * dt;

    angularVelocity = clamp(angularVelocity, -100.0f, 100.0f);

    copy(state.angularVelocity, angularVelocity);

    updateRotation(dt, state);
    return acceleration;
  }

  void Physics::repair(){
    mSimState->batteryState.batCapacity = mSimState->stateInit.quadBatCapacityCharged;
    mSimState->batteryState.mAhDrawn = 0.0;
    mSimState->batteryState.vSagFiltered = 0.0f;
    mSimState->batteryState.vPolarization = 0.0f;
    for(int i = 0; i < 4; i++){
      mSimState->motorsState[i].temp = mSimState->stateInit.ambientTemp;
      mSimState->motorsState[i].status = MotorStatus::MotorNone;
    }
  }

  void Physics::reset(){
    mSimState->acceleration = {0.0f, 0.0f, 0.0f};
    mSimState->stateInput.linearVelocity = {0.0f, 0.0f, 0.0f};
    mSimState->stateInput.angularVelocity = {0.0f, 0.0f, 0.0f};
    mContactVelocityResidual = {0.0f, 0.0f, 0.0f};
    mHasRotation = false;
    for (auto& buf : mPwmDelay) {
      buf.clear();
    }
  }
}