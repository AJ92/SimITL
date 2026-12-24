#ifndef SIMITL_BF_BRIDGE_H
#define SIMITL_BF_BRIDGE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BF_BRIDGE_MAX_MOTORS   4
#define BF_BRIDGE_RC_CHANNELS  8
#define BF_BRIDGE_OSD_ROWS     16
#define BF_BRIDGE_OSD_COLS     30
#define BF_BRIDGE_OSD_SIZE     (BF_BRIDGE_OSD_ROWS * BF_BRIDGE_OSD_COLS)

typedef struct {
    // Body-frame specific force (m/s^2) in SimITL body frame (X=Right, Y=Up, Z=Forward)
    float acc[3];
    // Body-frame angular velocity (rad/s) in SimITL body frame (left-hand rule)
    float gyro[3];
    // Body-to-world orientation quaternion [x, y, z, w] in SimITL frame
    float rotation[4];

    // Barometer
    float baroAltM;          // Altitude MSL (m)
    float baroTempDegC;      // Ambient temperature (deg C)

    // GPS
    double gpsLatDeg;        // Latitude (deg)
    double gpsLonDeg;        // Longitude (deg)
    double gpsAltM;          // Altitude MSL (m)
    float gpsGroundSpeedMs;  // 2D horizontal ground speed (m/s)
    float gpsSpeed3dMs;      // 3D speed (m/s)
    float gpsCourseDeg;      // Course over ground, clockwise from North [0, 360) (deg)
    float gpsVelNorthMs;     // North velocity (m/s)
    float gpsVelEastMs;      // East velocity (m/s)
    float gpsVelDownMs;      // Down velocity (m/s)

    // Battery
    uint8_t batCellCount;
    float batVoltageV;       // resting / open-circuit voltage (V)
    float batVoltageSagV;    // loaded / sagged voltage (V)
    float batCurrentA;       // total pack current (A)
    float batMahDrawn;       // cumulative mAh drawn

    // Per-motor physical state fed into DShot telemetry
    float motorRpm[BF_BRIDGE_MAX_MOTORS];
    float motorTempDegC[BF_BRIDGE_MAX_MOTORS];
    float motorCurrentA[BF_BRIDGE_MAX_MOTORS];
} bf_bridge_sensors_t;

typedef struct {
    bool schedulerExecuted;
    bool armed;
    int32_t armingDisabledFlags;
    uint64_t microsPassed;
    float motorPwm[BF_BRIDGE_MAX_MOTORS];       // [0.0, 1.0]
    float motorSpinDir[BF_BRIDGE_MAX_MOTORS];   // +1.0 normal, -1.0 reversed
    uint8_t beep;                               // 1 on, 0 off
    uint8_t osd[BF_BRIDGE_OSD_SIZE];            // 16 x 30 character screen
} bf_bridge_output_t;

void bf_bridge_set_eeprom_filename(const char *filename);
void bf_bridge_init(void);
void bf_bridge_reset_rc(void);
void bf_bridge_reset_battery(void);
void bf_bridge_set_rc(const float channels[BF_BRIDGE_RC_CHANNELS]);
void bf_bridge_step(uint64_t dtUs, const bf_bridge_sensors_t *sensors, bf_bridge_output_t *out);
void bf_bridge_set_debug(uint8_t mode, uint8_t index, int16_t value);
void bf_bridge_update_serial(void);
void bf_bridge_stop_serial(void);

// Build-time / diagnostic integrity check: returns number of CLI valueTable[]
// entries whose PGN is missing from .pg_registry (0 = all valid).
int bf_bridge_verify_cli_pgs(void);

#ifdef __cplusplus
}
#endif

#endif // SIMITL_BF_BRIDGE_H
