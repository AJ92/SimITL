#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "bf.h"
#include "bf_bridge.h"

namespace SimITL {
  namespace BF {

    namespace {
      constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
      constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
      constexpr double kGpsDegreesDivider = 1e7;
      // Matches Betaflight EARTH_ANGLE_TO_CM (1.113195 cm per 1e-7 deg = 111319.5 m/deg).
      constexpr double kMetersPerDegreeLat = 111319.5;
      constexpr double kMinCosLat = 1e-6;
    }

    void init() {
      bf_bridge_init();
    }

    void resetRcData() {
      bf_bridge_reset_rc();
    }

    void resetBattery() {
      bf_bridge_reset_battery();
    }

    void setRcData(const float (&data)[8]) {
      bf_bridge_set_rc(data);
    }

    void setEepromFileName(const char* filename) {
      // Use stdio instead of fmt::print so a closed stdout pipe on Linux never throws across the C ABI boundary.
      std::printf("BF::setEepromFileName %.512s\n", filename ? filename : "");
      bf_bridge_set_eeprom_filename(filename);
    }

    bool update(uint64_t dt, SimState& simState) {
      bf_bridge_sensors_t sensors {};
      sensors.acc[0] = simState.acc[0];
      sensors.acc[1] = simState.acc[1];
      sensors.acc[2] = simState.acc[2];

      sensors.gyro[0] = simState.gyro[0];
      sensors.gyro[1] = simState.gyro[1];
      sensors.gyro[2] = simState.gyro[2];

      sensors.rotation[0] = simState.rotation[0];
      sensors.rotation[1] = simState.rotation[1];
      sensors.rotation[2] = simState.rotation[2];
      sensors.rotation[3] = simState.rotation[3];

      // Convert SimITL world position (X=East, Y=Up, Z=North, meters) to geodetic WGS84.
      vec3 pos;
      copy(pos, simState.stateInput.position);
      const double originLatDeg = static_cast<double>(simState.stateInit.gps.lat) / kGpsDegreesDivider;
      const double originLonDeg = static_cast<double>(simState.stateInit.gps.lon) / kGpsDegreesDivider;
      const double originAltM = static_cast<double>(simState.stateInit.gps.alt) * 0.01;
      const double cosLat0 = std::max(std::cos(originLatDeg * kDegToRad), kMinCosLat);

      sensors.gpsLatDeg = originLatDeg + (static_cast<double>(pos[2]) / kMetersPerDegreeLat);
      sensors.gpsLonDeg = originLonDeg + (static_cast<double>(pos[0]) / (kMetersPerDegreeLat * cosLat0));
      sensors.gpsAltM = originAltM + static_cast<double>(pos[1]);

      sensors.baroAltM = static_cast<float>(sensors.gpsAltM);
      sensors.baroTempDegC = simState.stateInit.ambientTemp;

      // Convert SimITL world velocity (X=East, Y=Up, Z=North) to NED and aviation course.
      vec3 linearVelocity;
      copy(linearVelocity, simState.stateInput.linearVelocity);
      const float velEast = linearVelocity[0];
      const float velNorth = linearVelocity[2];
      const float velDown = -linearVelocity[1];

      sensors.gpsVelNorthMs = velNorth;
      sensors.gpsVelEastMs = velEast;
      sensors.gpsVelDownMs = velDown;
      sensors.gpsGroundSpeedMs = std::hypot(velEast, velNorth);
      sensors.gpsSpeed3dMs = length(linearVelocity);

      double courseDeg = std::atan2(static_cast<double>(velEast), static_cast<double>(velNorth)) * kRadToDeg;
      if (courseDeg < 0.0) {
        courseDeg += 360.0;
      }
      sensors.gpsCourseDeg = static_cast<float>(courseDeg);

      sensors.batCellCount = simState.stateInit.quadBatCellCount;
      sensors.batVoltageV = simState.batteryState.batVoltage;
      sensors.batVoltageSagV = simState.batteryState.batVoltageSag;
      sensors.batCurrentA = simState.batteryState.amperage;
      sensors.batMahDrawn = simState.batteryState.mAhDrawn;

      const size_t motorCount = std::min<size_t>(simState.motorsState.size(), BF_BRIDGE_MAX_MOTORS);
      for (size_t i = 0; i < motorCount; i++) {
        sensors.motorRpm[i] = simState.motorsState[i].rpm;
        sensors.motorTempDegC[i] = simState.motorsState[i].temp;
        sensors.motorCurrentA[i] = simState.motorsState[i].current;
      }

      bf_bridge_output_t out {};
      bf_bridge_step(dt, &sensors, &out);

      std::memcpy(simState.stateOutput.osd, out.osd, BF_BRIDGE_OSD_SIZE);

      simState.armed = out.armed;
      simState.armingDisabledFlags = out.armingDisabledFlags;
      simState.microsPassed = out.microsPassed;

      for (size_t i = 0; i < motorCount; i++) {
        simState.motorsState[i].pwm = out.motorPwm[i];
        simState.motorsState[i].spinDirection = out.motorSpinDir[i];
      }

      simState.beep = out.beep;
      simState.stateOutput.beep = out.beep;

      return out.schedulerExecuted;
    }

    void setDebugValue(uint8_t mode, uint8_t index, int16_t value) {
      bf_bridge_set_debug(mode, index, value);
    }

    void updateSerial() {
      bf_bridge_update_serial();
    }

    void stopSerial() {
      bf_bridge_stop_serial();
    }

  } // namespace BF
} // namespace SimITL
