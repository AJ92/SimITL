/*
 * Virtual ADC backend for SimITL.
 *
 * Implements drivers/adc.h (adcInit / adcGetValue) so upstream
 * sensors/voltage.c, sensors/current.c, and sensors/battery.c run completely
 * unmodified, including battery sag compensation and presence detection.
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#ifdef USE_ADC

#include "common/maths.h"
#include "drivers/adc.h"
#include "pg/adc.h"
#include "sensors/adcinternal.h"
#include "sensors/current.h"
#include "sensors/voltage.h"

#include "adc_sim.h"

static float simVoltageV = 0.0f;
static float simCurrentA = 0.0f;

void adcSimSetBattery(float voltageV, float currentA)
{
    simVoltageV = (voltageV > 0.0f) ? voltageV : 0.0f;
    simCurrentA = (currentA > 0.0f) ? currentA : 0.0f;
}

void adcInit(const adcConfig_t *config)
{
    UNUSED(config);
}

uint16_t adcGetValue(adcSource_e source)
{
    const uint32_t vrefMv = getVrefMv();
    if (vrefMv == 0) {
        return 0;
    }

    switch (source) {
    case ADC_BATTERY: {
        // Inverse of voltageAdcToVoltage() in sensors/voltage.c:
        // vbat_cV = (raw * vbatscale * vrefMv / 10) / (4095 * vbatresdivval * vbatresdivmultiplier)
        const voltageSensorADCConfig_t *cfg = voltageSensorADCConfig(VOLTAGE_SENSOR_ADC_VBAT);
        const double denom = (double)cfg->vbatscale * (double)vrefMv;
        if (denom <= 0.0) {
            return 0;
        }
        const double vbatCv = (double)simVoltageV * 100.0;
        const double raw = (vbatCv * 10.0 * 4095.0 * (double)cfg->vbatresdivval * (double)cfg->vbatresdivmultiplier) / denom;
        if (raw <= 0.0) {
            return 0;
        }
        // Keep well below uint32_t overflow in (raw * vbatscale * vrefMv / 10)
        return (uint16_t)((raw > 40000.0) ? 40000.0 : llround(raw));
    }

    case ADC_CURRENT: {
        // Inverse of currentMeterADCToCentiamps() in sensors/current.c:
        // centiAmps = (millivolts * 10000 / scale + offset) / 10
        // millivolts = raw * vrefMv / 4096
        const currentSensorADCConfig_t *cfg = currentSensorADCConfig();
        if (cfg->scale == 0) {
            return 0;
        }
        const double centiAmps = (double)simCurrentA * 100.0;
        const double millivolts = ((centiAmps * 10.0) - (double)cfg->offset) * (double)cfg->scale / 10000.0;
        if (millivolts <= 0.0) {
            return 0;
        }
        const double raw = (millivolts * 4096.0) / (double)vrefMv;
        if (raw <= 0.0) {
            return 0;
        }
        return (uint16_t)((raw > 65535.0) ? 65535.0 : llround(raw));
    }

    default:
        return 0;
    }
}

#endif // USE_ADC
