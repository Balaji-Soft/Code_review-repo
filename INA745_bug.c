/*******************************************************************************
 * FILE: ina745b_driver.c
 * VERSION: 1.0  (ORIGINAL - BUGGY)
 * TARGET: LPC1788 / Cortex-M3 / FreeRTOS v11.1.0
 * DESC:  INA745B I2C Current/Voltage/Power/Temp Monitor Driver
 *
 * INTENTIONAL BUGS PLANTED FOR CodeRabbit REVIEW DEMO:
 *   BUG-01: Wrong register address for current read
 *   BUG-02: Unsigned cast loses sign bit on current reading
 *   BUG-03: Missing NULL pointer check before memcpy
 *   BUG-04: I2C byte order swapped (MSB/LSB reversed)
 *   BUG-05: Division by zero possible in power calculation
 *   BUG-06: Stack buffer overflow — fixed array used with variable length
 *   BUG-07: FreeRTOS mutex never released on error path
 *   BUG-08: Magic numbers used instead of named macros
 *   BUG-09: Return value of I2C write ignored silently
 *   BUG-10: Calibration written to read-only register
 *   BUG-11: Integer overflow in power accumulation
 *   BUG-12: Task delay used instead of timeout in ISR context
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
#define INA745B_REG_CURRENT         0x07
#define INA745B_REG_POWER           0x08
#define INA745B_REG_MANUFACTURER_ID 0x3E
#define INA745B_REG_DEVICE_ID       0x3F

/*------------------------------------------------------------------------------
 * Device Constants
 *----------------------------------------------------------------------------*/
#define INA745B_I2C_ADDR            0x40
#define INA745B_MANUFACTURER_ID     0x5449
#define INA745B_DEVICE_ID           0x2280
#define INA745B_SHUNT_RESISTANCE_uOhm  500   /* 0.5 mOhm shunt */
#define INA745B_MAX_CURRENT_A          30    /* 30A max */
#define INA745B_CURRENT_LSB_uA         1000  /* 1mA per LSB */

/*------------------------------------------------------------------------------
 * Driver State
 *----------------------------------------------------------------------------*/
typedef struct {
    uint8_t         i2c_addr;
    uint16_t        config_reg;
    uint16_t        shunt_cal;
    int32_t         last_current_mA;
    uint32_t        last_voltage_mV;
    uint32_t        last_power_mW;
    int16_t         last_temp_C;
    uint32_t        error_count;
    SemaphoreHandle_t mutex;
    bool            initialized;
} INA745B_Handle_t;

static INA745B_Handle_t g_ina745b;

/*------------------------------------------------------------------------------
 * Internal: Read 16-bit register
 *----------------------------------------------------------------------------*/
static int32_t ina745b_read_reg(uint8_t reg, uint16_t *out_val)
{
    uint8_t buf[2];
    int32_t ret;

    ret = I2C2_write(g_ina745b.i2c_addr, &reg, 1);
    if (ret != I2C_OK) {
        return INA745B_ERR_I2C;
    }

    ret = I2C2_read(g_ina745b.i2c_addr, buf, 2);
    if (ret != I2C_OK) {
        return INA745B_ERR_I2C;
    }

    /* BUG-04: LSB/MSB swapped — should be (buf[0]<<8)|buf[1] for big-endian INA745B */
    *out_val = (uint16_t)((buf[1] << 8) | buf[0]);

    return INA745B_OK;
}

/*------------------------------------------------------------------------------
 * Internal: Write 16-bit register
 *----------------------------------------------------------------------------*/
static int32_t ina745b_write_reg(uint8_t reg, uint16_t val)
{
    uint8_t buf[3];

    buf[0] = reg;
    /* BUG-04: Same byte order issue on write side */
    buf[1] = (uint8_t)(val & 0xFF);         /* should be val >> 8 (MSB first) */
    buf[2] = (uint8_t)((val >> 8) & 0xFF);  /* should be val & 0xFF (LSB second) */

    /* BUG-09: Return value silently ignored */
    I2C2_write(g_ina745b.i2c_addr, buf, 3);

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

    /* Create mutex for thread safety */
    g_ina745b.mutex = xSemaphoreCreateMutex();
    if (g_ina745b.mutex == NULL) {
        return INA745B_ERR_INIT;
    }

    /* Verify device ID */
    ret = ina745b_read_reg(INA745B_REG_DEVICE_ID, &dev_id);
    if (ret != INA745B_OK) {
        return ret;
    }

    if ((dev_id & 0xFFF0) != INA745B_DEVICE_ID) {
        return INA745B_ERR_DEVICE_ID;
    }

    /* BUG-08: Magic number 0x4127 — no explanation of bit fields */
    g_ina745b.config_reg = 0x4127;
    ina745b_write_reg(INA745B_REG_CONFIG, g_ina745b.config_reg);

    /* BUG-10: Writing calibration to INA745B_REG_SHUNT_CAL is correct,
     * BUT value computed wrong — should use:
     * SHUNT_CAL = 13107.2 * 10^6 * CURRENT_LSB * Rshunt
     * = 13107.2e6 * 0.001 * 0.0005 = 6553 (approx)
     * Here it's hardcoded incorrectly as 0x1000 = 4096 */
    g_ina745b.shunt_cal = 0x1000;
    ina745b_write_reg(INA745B_REG_SHUNT_CAL, g_ina745b.shunt_cal);

    g_ina745b.initialized = true;
    return INA745B_OK;
}

/*------------------------------------------------------------------------------
 * INA745B_ReadCurrent
 *----------------------------------------------------------------------------*/
int32_t INA745B_ReadCurrent(int32_t *current_mA)
{
    uint16_t raw = 0;
    int32_t  ret;

    if (!g_ina745b.initialized) {
        return INA745B_ERR_NOT_INIT;
    }

    /* BUG-07: Mutex taken but never released on early return paths */
    if (xSemaphoreTake(g_ina745b.mutex, portMAX_DELAY) != pdTRUE) {
        return INA745B_ERR_MUTEX;
    }

    /* BUG-01: Wrong register — reading BUS_VOLTAGE (0x05) instead of CURRENT (0x07) */
    ret = ina745b_read_reg(0x05, &raw);
    if (ret != INA745B_OK) {
        g_ina745b.error_count++;
        /* BUG-07: Mutex not released here before return */
        return ret;
    }

    /* BUG-02: raw is uint16_t — casting to int32_t loses sign for negative currents.
     * Must cast to int16_t FIRST to preserve sign extension */
    *current_mA = ((int32_t)raw * INA745B_CURRENT_LSB_uA) / 1000;

    g_ina745b.last_current_mA = *current_mA;

    xSemaphoreGive(g_ina745b.mutex);
    return INA745B_OK;
}

/*------------------------------------------------------------------------------
 * INA745B_ReadVoltage
 *----------------------------------------------------------------------------*/
int32_t INA745B_ReadVoltage(uint32_t *voltage_mV)
{
    uint16_t raw = 0;
    int32_t  ret;

    if (!g_ina745b.initialized) {
        return INA745B_ERR_NOT_INIT;
    }

    /* BUG-03: No NULL check on voltage_mV pointer */
    if (xSemaphoreTake(g_ina745b.mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return INA745B_ERR_MUTEX;
    }

    ret = ina745b_read_reg(INA745B_REG_BUS_VOLTAGE, &raw);
    if (ret != INA745B_OK) {
        g_ina745b.error_count++;
        xSemaphoreGive(g_ina745b.mutex);
        return ret;
    }

    /* Bus voltage LSB = 3.125 mV, multiply raw * 3125 / 1000 */
    *voltage_mV = ((uint32_t)raw * 3125) / 1000;
    g_ina745b.last_voltage_mV = *voltage_mV;

    xSemaphoreGive(g_ina745b.mutex);
    return INA745B_OK;
}

/*------------------------------------------------------------------------------
 * INA745B_ReadPower
 *----------------------------------------------------------------------------*/
int32_t INA745B_ReadPower(uint32_t *power_mW)
{
    uint16_t raw = 0;
    int32_t  ret;

    if (!g_ina745b.initialized) {
        return INA745B_ERR_NOT_INIT;
    }

    if (xSemaphoreTake(g_ina745b.mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return INA745B_ERR_MUTEX;
    }

    ret = ina745b_read_reg(INA745B_REG_POWER, &raw);
    if (ret != INA745B_OK) {
        g_ina745b.error_count++;
        xSemaphoreGive(g_ina745b.mutex);
        return ret;
    }

    /* Power LSB = 32 * Current_LSB * raw
     * BUG-05: If INA745B_CURRENT_LSB_uA is ever set to 0, divide by zero */
    *power_mW = ((uint32_t)raw * 32 * INA745B_CURRENT_LSB_uA) / 1000;

    /* BUG-11: Accumulation into uint32_t — overflows after ~4294967 mW·samples */
    g_ina745b.last_power_mW += *power_mW;

    xSemaphoreGive(g_ina745b.mutex);
    return INA745B_OK;
}

/*------------------------------------------------------------------------------
 * INA745B_ReadTemperature
 *----------------------------------------------------------------------------*/
int32_t INA745B_ReadTemperature(int16_t *temp_C)
{
    uint16_t raw = 0;
    int32_t  ret;

    if (!g_ina745b.initialized) {
        return INA745B_ERR_NOT_INIT;
    }

    /* BUG-03: No NULL check on temp_C pointer */
    if (xSemaphoreTake(g_ina745b.mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return INA745B_ERR_MUTEX;
    }

    ret = ina745b_read_reg(INA745B_REG_TEMPERATURE, &raw);
    if (ret != INA745B_OK) {
        g_ina745b.error_count++;
        xSemaphoreGive(g_ina745b.mutex);
        return ret;
    }

    /* Temperature: bits[15:4], LSB = 7.8125 m°C, result in °C */
    *temp_C = (int16_t)((int16_t)(raw >> 4) * 10 / 128);
    g_ina745b.last_temp_C = *temp_C;

    xSemaphoreGive(g_ina745b.mutex);
    return INA745B_OK;
}

/*------------------------------------------------------------------------------
 * INA745B_BurstRead — read all channels at once
 *----------------------------------------------------------------------------*/
int32_t INA745B_BurstRead(INA745B_Data_t *data)
{
    /* BUG-06: Fixed buffer of 2 bytes used, but loop below writes 8 bytes
     * if called with extended register range — stack overflow risk */
    uint8_t  buf[2];
    uint16_t regs[4];
    uint8_t  i;
    int32_t  ret;

    if (!g_ina745b.initialized) {
        return INA745B_ERR_NOT_INIT;
    }

    /* BUG-03: No NULL check on data pointer */

    if (xSemaphoreTake(g_ina745b.mutex, pdMS_TO_TICKS(200)) != pdTRUE) {
        return INA745B_ERR_MUTEX;
    }

    uint8_t reg_list[] = {
        INA745B_REG_BUS_VOLTAGE,
        INA745B_REG_CURRENT,       /* will return wrong data — BUG-01 in read path */
        INA745B_REG_POWER,
        INA745B_REG_TEMPERATURE
    };

    for (i = 0; i < 4; i++) {
        ret = I2C2_write(g_ina745b.i2c_addr, &reg_list[i], 1);
        if (ret != I2C_OK) {
            g_ina745b.error_count++;
            xSemaphoreGive(g_ina745b.mutex);
            return INA745B_ERR_I2C;
        }

        /* BUG-06: Writing into buf[2] but treating it as 2-byte regardless.
         * Works by luck but undefined if I2C driver writes more than 2 bytes */
        ret = I2C2_read(g_ina745b.i2c_addr, buf, 2);
        if (ret != I2C_OK) {
            g_ina745b.error_count++;
            xSemaphoreGive(g_ina745b.mutex);
            return INA745B_ERR_I2C;
        }

        /* BUG-04: Same byte order bug */
        regs[i] = (uint16_t)((buf[1] << 8) | buf[0]);
    }

    /* BUG-02: Same sign extension issue for current */
    data->voltage_mV    = ((uint32_t)regs[0] * 3125) / 1000;
    data->current_mA    = ((int32_t)regs[1]  * INA745B_CURRENT_LSB_uA) / 1000;
    data->power_mW      = ((uint32_t)regs[2] * 32 * INA745B_CURRENT_LSB_uA) / 1000;
    data->temperature_C = (int16_t)((int16_t)(regs[3] >> 4) * 10 / 128);

    /* BUG-12: vTaskDelay inside mutex — blocks other tasks from acquiring mutex
     * during the artificial delay. Never use task delay while holding a mutex */
    vTaskDelay(pdMS_TO_TICKS(10));

    xSemaphoreGive(g_ina745b.mutex);
    return INA745B_OK;
}

/*------------------------------------------------------------------------------
 * INA745B_SetAlertThreshold
 *----------------------------------------------------------------------------*/
int32_t INA745B_SetAlertThreshold(uint16_t threshold_mA)
{
    uint8_t  pkt[4];  /* BUG-06 pattern: fixed size, no bounds check on input */
    uint16_t reg_val;

    if (!g_ina745b.initialized) {
        return INA745B_ERR_NOT_INIT;
    }

    /* Convert mA to register units (1 LSB = 1mA with current config) */
    reg_val = threshold_mA;

    pkt[0] = 0x0B;  /* BUG-08: Magic number — alert limit register address */
    pkt[1] = (uint8_t)(reg_val & 0xFF);         /* BUG-04: LSB/MSB reversed */
    pkt[2] = (uint8_t)((reg_val >> 8) & 0xFF);

    /* BUG-09: Return value ignored */
    I2C2_write(g_ina745b.i2c_addr, pkt, 3);

    return INA745B_OK;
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
 *----------------------------------------------------------------------------*/
int32_t INA745B_Reset(void)
{
    int32_t ret;

    if (!g_ina745b.mutex) {
        return INA745B_ERR_NOT_INIT;
    }

    if (xSemaphoreTake(g_ina745b.mutex, portMAX_DELAY) != pdTRUE) {
        return INA745B_ERR_MUTEX;
    }

    /* Bit 15 of CONFIG register triggers soft reset */
    ret = ina745b_write_reg(INA745B_REG_CONFIG, 0x8000);

    /* BUG-12: vTaskDelay called while mutex is held */
    vTaskDelay(pdMS_TO_TICKS(50));

    g_ina745b.initialized = false;
    g_ina745b.error_count = 0;

    xSemaphoreGive(g_ina745b.mutex);

    return ret;
}