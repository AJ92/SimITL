#include <fmt/format.h>
#include <algorithm>
#include <cstring>

#include "bf.h"
#include "bf_bridge.h"

namespace SimITL {
  namespace BF {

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
      fmt::print("BF::setEepromFileName {}\n", filename);
      bf_bridge_set_eeprom_filename(filename);
    }

    bool update(uint64_t dt, SimState& simState) {
      constexpr float DISTANCE_BETWEEN_TWO_LONGITUDE_POINTS_AT_EQUATOR_IN_HUNDREDS_OF_KILOMETERS = 1.113195f;
      constexpr float cosLon0 = 0.63141842418f;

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

      vec3 pos;
      copy(pos, simState.stateInput.position);
      sensors.gpsLat = int32_t(
          pos[2] * 100.0f / DISTANCE_BETWEEN_TWO_LONGITUDE_POINTS_AT_EQUATOR_IN_HUNDREDS_OF_KILOMETERS) +
          simState.stateInit.gps.lat;
      sensors.gpsLon = int32_t(
          pos[0] * 100.0f / (cosLon0 * DISTANCE_BETWEEN_TWO_LONGITUDE_POINTS_AT_EQUATOR_IN_HUNDREDS_OF_KILOMETERS)) +
          simState.stateInit.gps.lon;
      sensors.gpsAltCm = int32_t(pos[1] * 100.0f) + simState.stateInit.gps.alt;

      vec3 linearVelocity;
      copy(linearVelocity, simState.stateInput.linearVelocity);
      sensors.gpsGroundSpeed = uint16_t(length(linearVelocity) * 100.0f);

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
