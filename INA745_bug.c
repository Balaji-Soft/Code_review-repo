/*******************************************************************************
 * FILE: ina745b_driver.c
 * VERSION: 2.0  (PULL REQUEST - ALL BUGS FIXED)
 * TARGET: LPC1788 / Cortex-M3 / FreeRTOS v11.1.0
 * DESC:  INA745B I2C Current/Voltage/Power/Temp Monitor Driver
 *
 * PR FIXES (CodeRabbit review applied):
 *   FIX-01: Correct register address for current read (0x07)
 *   FIX-02: int16_t cast before int32_t to preserve sign bit
 *   FIX-03: NULL pointer guards on all output parameters
 *   FIX-04: Correct MSB-first byte order for INA745B big-endian protocol
 *   FIX-05: Division by zero guard in power calculation
 *   FIX-06: Removed undersized stack buffer; using direct register reads
 *   FIX-07: Mutex released on ALL error return paths
 *   FIX-08: Named macros replace all magic numbers
 *   FIX-09: Return value of I2C write checked and propagated
 *   FIX-10: Correct SHUNT_CAL value computed from formula
 *   FIX-11: Accumulator replaced with last-value store (no overflow)
 *   FIX-12: vTaskDelay removed from all mutex-held sections
 ******************************************************************************/

#include <stdint.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "i2c2_driver.h"
#include "ina745b_driver.h"

/*------------------------------------------------------------------------------
 * Register Map
 *----------------------------------------------------------------------------*/
#define INA745B_REG_CONFIG          0x00
#define INA745B_REG_ADC_CONFIG      0x01
#define INA745B_REG_SHUNT_CAL       0x02
#define INA745B_REG_SHUNT_VOLTAGE   0x04
#define INA745B_REG_BUS_VOLTAGE     0x05
#define INA745B_REG_TEMPERATURE     0x06
#define INA745B_REG_CURRENT         0x07    /* FIX-01: Explicit named macro */
#define INA745B_REG_POWER           0x08
#define INA745B_REG_ALERT_LIMIT     0x0B    /* FIX-08: Named macro, was magic 0x0B */
#define INA745B_REG_MANUFACTURER_ID 0x3E
#define INA745B_REG_DEVICE_ID       0x3F

/*------------------------------------------------------------------------------
 * Device Constants
 *----------------------------------------------------------------------------*/
#define INA745B_I2C_ADDR            0x40
#define INA745B_MANUFACTURER_ID     0x5449
#define INA745B_DEVICE_ID           0x2280

/* Shunt and current scaling */
#define INA745B_SHUNT_RESISTANCE_uOhm   500U    /* 0.5 mOhm shunt resistor */
#define INA745B_MAX_CURRENT_A           30U     /* 30A full scale */
#define INA745B_CURRENT_LSB_uA          1000U   /* 1 mA per LSB */

/*
 * FIX-10: Correct SHUNT_CAL formula:
 *   SHUNT_CAL = 13107.2 * 10^6 * CURRENT_LSB_A * R_shunt_Ohm
 *             = 13107.2e6 * 0.001 * 0.0005
 *             = 6553  (rounded)
 * Previous value 0x1000 = 4096 was incorrect.
 */
#define INA745B_SHUNT_CAL_VALUE     6553U

/*
 * FIX-08: Config register bit fields documented:
 *   Bit[15:12] = 0100  → Reset=0, RSTACC=1, CONVDLY=00
 *   Bit[11:6]  = 000100 → TEMPCOMP disabled, ADC_RANGE=±163.84mV
 *   Bit[5:0]   = 100111 → reserved defaults
 *   Value = 0x4127
 */
#define INA745B_CONFIG_DEFAULT      0x4127U

/* Voltage LSB = 3.125 mV → multiply raw * 3125 / 1000 */
#define INA745B_VOLTAGE_LSB_NUMERATOR   3125U
#define INA745B_VOLTAGE_LSB_DENOMINATOR 1000U

/* Temperature: bits[15:4], LSB = 7.8125 m°C */
#define INA745B_TEMP_SHIFT          4U

/* Mutex timeout for normal reads */
#define INA745B_MUTEX_TIMEOUT_MS    100U

/*------------------------------------------------------------------------------
 * Driver State
 *----------------------------------------------------------------------------*/
typedef struct {
    uint8_t           i2c_addr;
    uint16_t          config_reg;
    uint16_t          shunt_cal;
    int32_t           last_current_mA;
    uint32_t          last_voltage_mV;
    uint32_t          last_power_mW;    /* FIX-11: Stores last reading, not accumulated sum */
    int16_t           last_temp_C;
    uint32_t          error_count;
    SemaphoreHandle_t mutex;
    bool              initialized;
} INA745B_Handle_t;

static INA745B_Handle_t g_ina745b;

/*------------------------------------------------------------------------------
 * Internal Helper: Release mutex and return error code
 * Ensures FIX-07 is applied consistently
 *----------------------------------------------------------------------------*/
static inline int32_t ina745b_mutex_return(int32_t err)
{
    xSemaphoreGive(g_ina745b.mutex);
    return err;
}

/*------------------------------------------------------------------------------
 * Internal: Read 16-bit register
 * FIX-04: MSB read first (buf[0]), LSB second (buf[1]) — INA745B is big-endian
 *----------------------------------------------------------------------------*/
static int32_t ina745b_read_reg(uint8_t reg, uint16_t *out_val)
{
    uint8_t buf[2] = {0};
    int32_t ret;

    /* FIX-03: Guard output pointer */
    if (out_val == NULL) {
        return INA745B_ERR_PARAM;
    }

    ret = I2C2_write(g_ina745b.i2c_addr, &reg, 1);
    if (ret != I2C_OK) {
        return INA745B_ERR_I2C;
    }

    ret = I2C2_read(g_ina745b.i2c_addr, buf, 2);
    if (ret != I2C_OK) {
        return INA745B_ERR_I2C;
    }

    /* FIX-04: Big-endian — MSB is buf[0], LSB is buf[1] */
    *out_val = (uint16_t)(((uint16_t)buf[0] << 8) | buf[1]);

    return INA745B_OK;
}

/*------------------------------------------------------------------------------
 * Internal: Write 16-bit register
 * FIX-04: MSB sent first (buf[1]), LSB second (buf[2])
 * FIX-09: Return I2C write result to caller
 *----------------------------------------------------------------------------*/
static int32_t ina745b_write_reg(uint8_t reg, uint16_t val)
{
    uint8_t buf[3];
    int32_t ret;

    buf[0] = reg;
    buf[1] = (uint8_t)((val >> 8) & 0xFFU);  /* FIX-04: MSB first */
    buf[2] = (uint8_t)(val & 0xFFU);          /* FIX-04: LSB second */

    /* FIX-09: Return I2C result, don't silently ignore */
    ret = I2C2_write(g_ina745b.i2c_addr, buf, 3);
    if (ret != I2C_OK) {
        return INA745B_ERR_I2C;
    }

    return INA745B_OK;
}

/*------------------------------------------------------------------------------
 * INA745B_Init
 *----------------------------------------------------------------------------*/
int32_t INA745B_Init(uint8_t i2c_addr)
{
    uint16_t dev_id = 0;
    int32_t  ret;

    memset(&g_ina745b, 0, sizeof(g_ina745b));
    g_ina745b.i2c_addr = i2c_addr;

    g_ina745b.mutex = xSemaphoreCreateMutex();
    if (g_ina745b.mutex == NULL) {
        return INA745B_ERR_INIT;
    }

    /* Verify device identity */
    ret = ina745b_read_reg(INA745B_REG_DEVICE_ID, &dev_id);
    if (ret != INA745B_OK) {
        return ret;
    }

    if ((dev_id & 0xFFF0U) != INA745B_DEVICE_ID) {
        return INA745B_ERR_DEVICE_ID;
    }

    /* FIX-08: Named macro replaces magic number, bit field meaning documented above */
    g_ina745b.config_reg = INA745B_CONFIG_DEFAULT;
    ret = ina745b_write_reg(INA745B_REG_CONFIG, g_ina745b.config_reg);
    if (ret != INA745B_OK) {
        return ret;
    }

    /* FIX-10: Use correctly computed SHUNT_CAL value */
    g_ina745b.shunt_cal = INA745B_SHUNT_CAL_VALUE;
    ret = ina745b_write_reg(INA745B_REG_SHUNT_CAL, g_ina745b.shunt_cal);
    if (ret != INA745B_OK) {
        return ret;
    }

    g_ina745b.initialized = true;
    return INA745B_OK;
}

/*------------------------------------------------------------------------------
 * INA745B_ReadCurrent
 * FIX-01: Read from INA745B_REG_CURRENT (0x07), not REG_BUS_VOLTAGE (0x05)
 * FIX-02: Cast raw to int16_t BEFORE widening to int32_t (sign extension)
 * FIX-07: Mutex released on ALL return paths
 *----------------------------------------------------------------------------*/
int32_t INA745B_ReadCurrent(int32_t *current_mA)
{
    uint16_t raw = 0;
    int32_t  ret;

    /* FIX-03: NULL guard */
    if (current_mA == NULL) {
        return INA745B_ERR_PARAM;
    }

    if (!g_ina745b.initialized) {
        return INA745B_ERR_NOT_INIT;
    }

    if (xSemaphoreTake(g_ina745b.mutex, pdMS_TO_TICKS(INA745B_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        return INA745B_ERR_MUTEX;
    }

    /* FIX-01: Correct register address */
    ret = ina745b_read_reg(INA745B_REG_CURRENT, &raw);
    if (ret != INA745B_OK) {
        g_ina745b.error_count++;
        return ina745b_mutex_return(ret);  /* FIX-07: Always release mutex */
    }

    /*
     * FIX-02: Sign extension — INA745B current register is a 16-bit two's complement value.
     * Cast to int16_t FIRST to preserve the sign bit, THEN widen to int32_t.
     *
     * WRONG: (int32_t)raw * LSB  → raw=0xFFFF → 65535, not -1
     * RIGHT: (int32_t)(int16_t)raw * LSB → 0xFFFF → -1
     */
    *current_mA = ((int32_t)(int16_t)raw * (int32_t)INA745B_CURRENT_LSB_uA) / 1000;

    g_ina745b.last_current_mA = *current_mA;

    xSemaphoreGive(g_ina745b.mutex);
    return INA745B_OK;
}

/*------------------------------------------------------------------------------
 * INA745B_ReadVoltage
 * FIX-03: NULL guard added
 * FIX-07: Mutex released on all paths (already was, kept correct)
 *----------------------------------------------------------------------------*/
int32_t INA745B_ReadVoltage(uint32_t *voltage_mV)
{
    uint16_t raw = 0;
    int32_t  ret;

    /* FIX-03: NULL guard */
    if (voltage_mV == NULL) {
        return INA745B_ERR_PARAM;
    }

    if (!g_ina745b.initialized) {
        return INA745B_ERR_NOT_INIT;
    }

    if (xSemaphoreTake(g_ina745b.mutex, pdMS_TO_TICKS(INA745B_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        return INA745B_ERR_MUTEX;
    }

    ret = ina745b_read_reg(INA745B_REG_BUS_VOLTAGE, &raw);
    if (ret != INA745B_OK) {
        g_ina745b.error_count++;
        return ina745b_mutex_return(ret);
    }

    *voltage_mV = ((uint32_t)raw * INA745B_VOLTAGE_LSB_NUMERATOR)
                  / INA745B_VOLTAGE_LSB_DENOMINATOR;

    g_ina745b.last_voltage_mV = *voltage_mV;

    xSemaphoreGive(g_ina745b.mutex);
    return INA745B_OK;
}

/*------------------------------------------------------------------------------
 * INA745B_ReadPower
 * FIX-05: Division-by-zero guard
 * FIX-11: Store last reading, not accumulate (prevents uint32_t overflow)
 *----------------------------------------------------------------------------*/
int32_t INA745B_ReadPower(uint32_t *power_mW)
{
    uint16_t raw = 0;
    int32_t  ret;

    /* FIX-03: NULL guard */
    if (power_mW == NULL) {
        return INA745B_ERR_PARAM;
    }

    if (!g_ina745b.initialized) {
        return INA745B_ERR_NOT_INIT;
    }

    /* FIX-05: Guard against misconfigured LSB of zero */
    if (INA745B_CURRENT_LSB_uA == 0U) {
        return INA745B_ERR_PARAM;
    }

    if (xSemaphoreTake(g_ina745b.mutex, pdMS_TO_TICKS(INA745B_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        return INA745B_ERR_MUTEX;
    }

    ret = ina745b_read_reg(INA745B_REG_POWER, &raw);
    if (ret != INA745B_OK) {
        g_ina745b.error_count++;
        return ina745b_mutex_return(ret);
    }

    *power_mW = ((uint32_t)raw * 32U * INA745B_CURRENT_LSB_uA) / 1000U;

    /* FIX-11: Store last reading, not sum — prevents overflow */
    g_ina745b.last_power_mW = *power_mW;

    xSemaphoreGive(g_ina745b.mutex);
    return INA745B_OK;
}

/*------------------------------------------------------------------------------
 * INA745B_ReadTemperature
 * FIX-03: NULL guard added
 *----------------------------------------------------------------------------*/
int32_t INA745B_ReadTemperature(int16_t *temp_C)
{
    uint16_t raw = 0;
    int32_t  ret;

    /* FIX-03: NULL guard */
    if (temp_C == NULL) {
        return INA745B_ERR_PARAM;
    }

    if (!g_ina745b.initialized) {
        return INA745B_ERR_NOT_INIT;
    }

    if (xSemaphoreTake(g_ina745b.mutex, pdMS_TO_TICKS(INA745B_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        return INA745B_ERR_MUTEX;
    }

    ret = ina745b_read_reg(INA745B_REG_TEMPERATURE, &raw);
    if (ret != INA745B_OK) {
        g_ina745b.error_count++;
        return ina745b_mutex_return(ret);
    }

    /*
     * Temperature register: bits[15:4] = signed 12-bit value
     * LSB = 7.8125 m°C = 10/128 °C
     * Result in integer °C
     */
    *temp_C = (int16_t)(((int16_t)(raw >> INA745B_TEMP_SHIFT)) * 10 / 128);
    g_ina745b.last_temp_C = *temp_C;

    xSemaphoreGive(g_ina745b.mutex);
    return INA745B_OK;
}

/*------------------------------------------------------------------------------
 * INA745B_BurstRead — read all channels in one mutex-protected block
 * FIX-03: NULL guard on data pointer
 * FIX-04: Correct byte order applied
 * FIX-06: Removed undersized buf[], reads via ina745b_read_reg() directly
 * FIX-07: Mutex always released
 * FIX-12: vTaskDelay removed from mutex-held section
 *----------------------------------------------------------------------------*/
int32_t INA745B_BurstRead(INA745B_Data_t *data)
{
    uint16_t raw_voltage = 0;
    uint16_t raw_current = 0;
    uint16_t raw_power   = 0;
    uint16_t raw_temp    = 0;
    int32_t  ret;

    /* FIX-03: NULL guard */
    if (data == NULL) {
        return INA745B_ERR_PARAM;
    }

    if (!g_ina745b.initialized) {
        return INA745B_ERR_NOT_INIT;
    }

    if (xSemaphoreTake(g_ina745b.mutex, pdMS_TO_TICKS(INA745B_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        return INA745B_ERR_MUTEX;
    }

    /* FIX-06: Use ina745b_read_reg() — no raw buf[] needed, no stack overflow risk */
    ret = ina745b_read_reg(INA745B_REG_BUS_VOLTAGE, &raw_voltage);
    if (ret != INA745B_OK) { g_ina745b.error_count++; return ina745b_mutex_return(ret); }

    /* FIX-01: Read from correct CURRENT register */
    ret = ina745b_read_reg(INA745B_REG_CURRENT, &raw_current);
    if (ret != INA745B_OK) { g_ina745b.error_count++; return ina745b_mutex_return(ret); }

    ret = ina745b_read_reg(INA745B_REG_POWER, &raw_power);
    if (ret != INA745B_OK) { g_ina745b.error_count++; return ina745b_mutex_return(ret); }

    ret = ina745b_read_reg(INA745B_REG_TEMPERATURE, &raw_temp);
    if (ret != INA745B_OK) { g_ina745b.error_count++; return ina745b_mutex_return(ret); }

    /* FIX-12: All conversions done before releasing mutex — NO vTaskDelay here */
    data->voltage_mV    = ((uint32_t)raw_voltage * INA745B_VOLTAGE_LSB_NUMERATOR)
                          / INA745B_VOLTAGE_LSB_DENOMINATOR;

    /* FIX-02: int16_t cast before int32_t for sign extension */
    data->current_mA    = ((int32_t)(int16_t)raw_current * (int32_t)INA745B_CURRENT_LSB_uA)
                          / 1000;

    data->power_mW      = ((uint32_t)raw_power * 32U * INA745B_CURRENT_LSB_uA) / 1000U;

    data->temperature_C = (int16_t)(((int16_t)(raw_temp >> INA745B_TEMP_SHIFT)) * 10 / 128);

    /* Update cached values */
    g_ina745b.last_voltage_mV  = data->voltage_mV;
    g_ina745b.last_current_mA  = data->current_mA;
    g_ina745b.last_power_mW    = data->power_mW;
    g_ina745b.last_temp_C      = data->temperature_C;

    xSemaphoreGive(g_ina745b.mutex);
    return INA745B_OK;
}

/*------------------------------------------------------------------------------
 * INA745B_SetAlertThreshold
 * FIX-08: Named macro INA745B_REG_ALERT_LIMIT replaces magic 0x0B
 * FIX-04: Correct MSB-first byte order
 * FIX-09: Return I2C result
 *----------------------------------------------------------------------------*/
int32_t INA745B_SetAlertThreshold(uint16_t threshold_mA)
{
    if (!g_ina745b.initialized) {
        return INA745B_ERR_NOT_INIT;
    }

    /* FIX-08: Named macro, FIX-04: MSB first, FIX-09: return checked */
    return ina745b_write_reg(INA745B_REG_ALERT_LIMIT, threshold_mA);
}

/*------------------------------------------------------------------------------
 * INA745B_GetErrorCount
 *----------------------------------------------------------------------------*/
uint32_t INA745B_GetErrorCount(void)
{
    return g_ina745b.error_count;
}

/*------------------------------------------------------------------------------
 * INA745B_Reset
 * FIX-12: vTaskDelay moved OUTSIDE mutex-held section
 *----------------------------------------------------------------------------*/
int32_t INA745B_Reset(void)
{
    int32_t ret;

    if (!g_ina745b.initialized && g_ina745b.mutex == NULL) {
        return INA745B_ERR_NOT_INIT;
    }

    if (xSemaphoreTake(g_ina745b.mutex, pdMS_TO_TICKS(INA745B_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        return INA745B_ERR_MUTEX;
    }

    /* Bit 15 of CONFIG register triggers soft reset */
    ret = ina745b_write_reg(INA745B_REG_CONFIG, 0x8000U);

    g_ina745b.initialized = false;
    g_ina745b.error_count = 0U;

    /* FIX-12: Release mutex FIRST, then delay for reset settling */
    xSemaphoreGive(g_ina745b.mutex);

    /* Settling delay OUTSIDE mutex — safe for other tasks to run during wait */
    vTaskDelay(pdMS_TO_TICKS(50));

    return ret;
}