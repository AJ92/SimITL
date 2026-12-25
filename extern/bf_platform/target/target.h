/*
 * SimITL thin target wrapper over upstream Betaflight SIMULATOR/SITL target.
 *
 * All platform typedefs, UART/DMA stubs, and simulator defaults are inherited
 * from extern/betaflight/src/platform/SIMULATOR/target/SITL/target.h so
 * upstream refactors propagate automatically.
 */

#pragma once

#ifdef __MINGW32__
#ifndef ffs
#define ffs __builtin_ffs
#endif
#endif

// Configure upstream SITL/target.h before including it.
// Keep ENABLE_GAZEBO_BRIDGE at 0 so Betaflight uses standard multirotor defaults
// (such as AP_HOVER_THROTTLE_DEFAULT = 1275).
// Do not define SITL_ATTITUDE_DIRECT: run the real Mahony IMU (USE_IMU_CALC)
// from virtual gyro, accelerometer, and GPS course-over-ground data.
#define ENABLE_GAZEBO_BRIDGE 0

#include "target/SITL/target.h"

// SimITL runs lockstep single-threaded inside the host simulator
#undef ENABLE_SIMULATOR_MULTITHREAD
#define ENABLE_SIMULATOR_MULTITHREAD 0

// Never spin-wait in scheduler(): virtual clock only advances between calls
#undef SCHEDULER_GYRO_SPIN_WAIT
#define SCHEDULER_GYRO_SPIN_WAIT 0

// Match the virtual gyro rate to the 8 kHz (125 us) physics step in Sim::simStep().
// Upstream gyro_init.c sets gyroSampleRateHz from VIRTUAL_GYRO_SAMPLE_RATE_HZ for GYRO_VIRTUAL.
// With 8 kHz gyro sampling, PID runs at 4 kHz when pid_process_denom = 2 and 8 kHz when pid_process_denom = 1.
// Setting 4000 Hz halves both rates (4 kHz gyro / 2 kHz PID on existing pid_process_denom = 2 EEPROMs).
#undef TASK_GYROPID_DESIRED_PERIOD
#define TASK_GYROPID_DESIRED_PERIOD 125

#undef VIRTUAL_GYRO_SAMPLE_RATE_HZ
#define VIRTUAL_GYRO_SAMPLE_RATE_HZ 8000

// Dynamic EEPROM file path configured at runtime from StateInit.eepromName
#undef EEPROM_FILENAME
extern char *simitlEepromFilename;
#define EEPROM_FILENAME simitlEepromFilename

// Features enabled in SimITL
#undef DEFAULT_FEATURES
#define DEFAULT_FEATURES (FEATURE_GPS | FEATURE_TELEMETRY | FEATURE_OSD)

#define USE_GPS_NMEA
#define USE_GPS_UBLOX
#define USE_GPS_RESCUE
#define USE_GPS_PLUS_CODES
#define USE_GPS_LAP_TIMER

// Virtual ADC feeds upstream sensors/voltage.c, current.c, and battery.c
// untouched (and satisfies config.c's VOLTAGE_METER_ADC sag compensation check)
#define USE_ADC
#undef USE_ADC_INTERNAL
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC
#define USE_BATTERY_CONTINUE

// Beeper via platform PWM hooks (pwmWriteBeeper / pwmToggleBeeper)
#define USE_BEEPER
#define BEEPER_PWM_HZ 2000

// Virtual DShot device (dshot_sim.c) paired with unmodified upstream dshot.c & dshot_command.c
#define USE_DSHOT
#define USE_DSHOT_TELEMETRY
#define USE_DSHOT_TELEMETRY_STATS
#define USE_RPM_FILTER
#define USE_DYN_IDLE
#define USE_DYN_NOTCH_FILTER
#define USE_RPM_LIMIT
#undef USE_DSHOT_BITBANG
#undef USE_DSHOT_DMAR
#undef USE_ESC_SENSOR
#undef USE_ESC_SENSOR_INFO
#undef USE_ESC_SENSOR_TELEMETRY

// Flight, safety, tuning & racing features
#define USE_RC_SMOOTHING_FILTER
#define USE_BATTERY_VOLTAGE_SAG_COMPENSATION
#define USE_RC_STATS
#define USE_YAW_SPIN_RECOVERY
#define USE_GYRO_OVERFLOW_CHECK
#define USE_ACRO_TRAINER
#define USE_CHIRP
#define USE_ADVANCED_TPA
#define USE_RACE_PRO

// OSD via virtual MAX7456 DisplayPort (displayport_sim.c) so Betaflight reports
// OSD_FLAGS_OSD_HARDWARE_MAX_7456 + DEVICE_DETECTED to Configurator (all versions)
// while compiling upstream cli/settings.c and pg/max7456.c completely unmodified.
#define USE_OSD
#define USE_OSD_SD
#undef USE_OSD_HD
#define USE_MAX7456
#define ENABLE_FB_OSD 0
#define DEFAULT_VIDEO_SYSTEM VIDEO_SYSTEM_PAL
#define DEFAULT_OSD_DISPLAYPORT_DEVICE OSD_DISPLAYPORT_DEVICE_MAX7456
#define USE_CANVAS
#define USE_CMS
#define USE_CMS_FAILSAFE_MENU
#define USE_EXTENDED_CMS_MENUS
#define USE_CMS_GPS_RESCUE_MENU
#define USE_MSP_DISPLAYPORT
#define USE_OSD_OVER_MSP_DISPLAYPORT
#define USE_OSD_ADJUSTMENTS
#define USE_OSD_PROFILES
#define USE_OSD_STICK_OVERLAY
#define USE_OSD_CUSTOM_TEXT
#define ENABLE_OSD_CUSTOM_TEXT 1
#define USE_OSD_QUICK_MENU
#define USE_SPEC_PREARM_SCREEN

// Disable features not wired in SimITL
#undef USE_TELEMETRY_MAVLINK
#undef USE_SERIALRX
#undef USE_SERIALRX_MAVLINK
#undef ENABLE_MAVLINK_GCS_FAILSAFE
#define ENABLE_MAVLINK_GCS_FAILSAFE 0
#undef USE_BRUSHED_ESC_AUTODETECT

// Non-ARM hosted platform no-op BASEPRI hooks for build/atomic.h (used by drivers/dshot.c)
#define PLATFORM_CUSTOM_BASEPRI_NB
static inline void __set_BASEPRI(uint32_t basePri) { (void)basePri; }
static inline void __set_BASEPRI_MAX(uint32_t basePri) { (void)basePri; }
static inline void __set_BASEPRI_nb(uint32_t basePri) { (void)basePri; }
static inline void __set_BASEPRI_MAX_nb(uint32_t basePri) { (void)basePri; }
static inline uint32_t __get_BASEPRI(void) { return 0; }
