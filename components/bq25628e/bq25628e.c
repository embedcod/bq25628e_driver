/**
 * @file bq25628e.c
 * @brief ESP-IDF driver for the TI BQ25628E battery charger (see bq25628e.h).
 *
 * Developer      : Eric Mulwa (embedcod)
 * Date           : 21 Dec 2026
 * Last Modified  : 21 Dec 2026
 *
 * Datasheet reference: SLUSFA4C, Section 8.6 (register map) unless noted.
 */
#include <string.h>
#include "bq25628e.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "freertos/task.h"

static const char *TAG = "bq25628e";

/* ========================================================================== */
/* Internal constants                                                         */
/* ========================================================================== */

#define LOCK_TIMEOUT_MS          1000u   /* bounded wait for the device mutex   */
#define REG_RST_POLL_INTERVAL_MS 5u
#define REG_RST_POLL_COUNT       10u     /* 50 ms upper bound                   */
#define ADC_POLL_MIN_MS          2u
#define ADC_TIMEOUT_MARGIN_MS    20u

#define FLAG_FIRST   BQ25628E_REG_CHARGER_FLAG_0
#define FLAG_COUNT   3u

/* Register descriptor flags */
#define RD_W16       (1u << 0) /* 16-bit register (LSB at even address)          */
#define RD_RO        (1u << 1) /* read-only                                       */
#define RD_RC        (1u << 2) /* clear-on-read flag register                     */

typedef struct {
    uint8_t  addr;   /* base address                                             */
    uint8_t  flags;  /* RD_*                                                     */
    uint16_t wmask;  /* writable bits                                            */
    uint16_t vmask;  /* writable bits the IC may change by itself (no verify)    */
} reg_desc_t;

/*
 * Single source of truth for access types (Section 8.6.2).
 * vmask lists self-clearing / hardware-modified bits:
 *  WD_RST, REG_RST self-clear; BATFET_CTRL may be written back to 00 by the
 *  IC; ADC_EN clears after a one-shot or is refused; ADC_AVG_INIT reads
 *  back 0 after being written 1 (observed on silicon PN=4 REV=2; the datasheet
 *  lists it as plain R/W, so it is treated as a write-to-trigger bit);
 *  TS_ADC_DIS is forced
 *  to 1 while TS_IGNORE = 1; EN_HIZ is cleared on adapter plug-in.
 */
static const reg_desc_t s_regs[] = {
    { BQ25628E_REG_CHARGE_CURRENT_LIMIT,   RD_W16, BQ25628E_REG_CHARGE_CURRENT_LIMIT_WMASK, 0 },
    { BQ25628E_REG_CHARGE_VOLTAGE_LIMIT,   RD_W16, BQ25628E_REG_CHARGE_VOLTAGE_LIMIT_WMASK, 0 },
    { BQ25628E_REG_INPUT_CURRENT_LIMIT,    RD_W16, BQ25628E_REG_INPUT_CURRENT_LIMIT_WMASK,  0 },
    { BQ25628E_REG_INPUT_VOLTAGE_LIMIT,    RD_W16, BQ25628E_REG_INPUT_VOLTAGE_LIMIT_WMASK,  0 },
    { BQ25628E_REG_MIN_SYSTEM_VOLTAGE,     RD_W16, BQ25628E_REG_MIN_SYSTEM_VOLTAGE_WMASK,   0 },
    { BQ25628E_REG_PRECHARGE_CONTROL,      RD_W16, BQ25628E_REG_PRECHARGE_CONTROL_WMASK,    0 },
    { BQ25628E_REG_TERMINATION_CONTROL,    RD_W16, BQ25628E_REG_TERMINATION_CONTROL_WMASK,  0 },
    { BQ25628E_REG_CHARGE_CONTROL,         0,      BQ25628E_REG_CHARGE_CONTROL_WMASK,       0 },
    { BQ25628E_REG_CHARGE_TIMER_CONTROL,   0,      BQ25628E_REG_CHARGE_TIMER_CONTROL_WMASK, 0 },
    { BQ25628E_REG_CHARGER_CONTROL_0,      0,      BQ25628E_REG_CHARGER_CONTROL_0_WMASK,
      BQ25628E_WD_RST_MASK | BQ25628E_EN_HIZ_MASK },
    { BQ25628E_REG_CHARGER_CONTROL_1,      0,      BQ25628E_REG_CHARGER_CONTROL_1_WMASK,
      BQ25628E_REG_RST_MASK },
    { BQ25628E_REG_CHARGER_CONTROL_2,      0,      BQ25628E_REG_CHARGER_CONTROL_2_WMASK,
      BQ25628E_BATFET_CTRL_MASK },
    { BQ25628E_REG_CHARGER_CONTROL_3,      0,      BQ25628E_REG_CHARGER_CONTROL_3_WMASK,    0 },
    { BQ25628E_REG_NTC_CONTROL_0,          0,      BQ25628E_REG_NTC_CONTROL_0_WMASK,        0 },
    { BQ25628E_REG_NTC_CONTROL_1,          0,      BQ25628E_REG_NTC_CONTROL_1_WMASK,        0 },
    { BQ25628E_REG_NTC_CONTROL_2,          0,      BQ25628E_REG_NTC_CONTROL_2_WMASK,        0 },
    { BQ25628E_REG_CHARGER_STATUS_0,       RD_RO,  0, 0 },
    { BQ25628E_REG_CHARGER_STATUS_1,       RD_RO,  0, 0 },
    { BQ25628E_REG_FAULT_STATUS_0,         RD_RO,  0, 0 },
    { BQ25628E_REG_CHARGER_FLAG_0,         RD_RO | RD_RC, 0, 0 },
    { BQ25628E_REG_CHARGER_FLAG_1,         RD_RO | RD_RC, 0, 0 },
    { BQ25628E_REG_FAULT_FLAG_0,           RD_RO | RD_RC, 0, 0 },
    { BQ25628E_REG_CHARGER_MASK_0,         0,      BQ25628E_REG_CHARGER_MASK_0_WMASK,       0 },
    { BQ25628E_REG_CHARGER_MASK_1,         0,      BQ25628E_REG_CHARGER_MASK_1_WMASK,       0 },
    { BQ25628E_REG_FAULT_MASK_0,           0,      BQ25628E_REG_FAULT_MASK_0_WMASK,         0 },
    { BQ25628E_REG_ADC_CONTROL,            0,      BQ25628E_REG_ADC_CONTROL_WMASK,
      BQ25628E_ADC_EN_MASK | BQ25628E_ADC_AVG_INIT_MASK },
    { BQ25628E_REG_ADC_FUNCTION_DISABLE_0, 0,      BQ25628E_REG_ADC_FUNCTION_DISABLE_0_WMASK,
      BQ25628E_ADC_CH_TS },
    { BQ25628E_REG_IBUS_ADC,               RD_W16 | RD_RO, 0, 0 },
    { BQ25628E_REG_IBAT_ADC,               RD_W16 | RD_RO, 0, 0 },
    { BQ25628E_REG_VBUS_ADC,               RD_W16 | RD_RO, 0, 0 },
    { BQ25628E_REG_VPMID_ADC,              RD_W16 | RD_RO, 0, 0 },
    { BQ25628E_REG_VBAT_ADC,               RD_W16 | RD_RO, 0, 0 },
    { BQ25628E_REG_VSYS_ADC,               RD_W16 | RD_RO, 0, 0 },
    { BQ25628E_REG_TS_ADC,                 RD_W16 | RD_RO, 0, 0 },
    { BQ25628E_REG_TDIE_ADC,               RD_W16 | RD_RO, 0, 0 },
    { BQ25628E_REG_PART_INFORMATION,       RD_RO,  0, 0 },
};

static const uint8_t s_flag_valid[FLAG_COUNT] = {
    BQ25628E_FLAG0_VALID_BITS, BQ25628E_FLAG1_VALID_BITS, BQ25628E_FAULT_FLAG0_VALID_BITS,
};

/* ADC channel -> result register */
typedef struct {
    uint8_t ch;
    uint8_t reg;
} adc_map_t;

static const adc_map_t s_adc_map[BQ25628E_ADC_CH_COUNT] = {
    { BQ25628E_ADC_CH_IBUS,  BQ25628E_REG_IBUS_ADC  },
    { BQ25628E_ADC_CH_IBAT,  BQ25628E_REG_IBAT_ADC  },
    { BQ25628E_ADC_CH_VBUS,  BQ25628E_REG_VBUS_ADC  },
    { BQ25628E_ADC_CH_VPMID, BQ25628E_REG_VPMID_ADC },
    { BQ25628E_ADC_CH_VBAT,  BQ25628E_REG_VBAT_ADC  },
    { BQ25628E_ADC_CH_VSYS,  BQ25628E_REG_VSYS_ADC  },
    { BQ25628E_ADC_CH_TS,    BQ25628E_REG_TS_ADC    },
    { BQ25628E_ADC_CH_TDIE,  BQ25628E_REG_TDIE_ADC  },
};

/* ADC LSB scalings from Table 8-34..8-41, as integer ratios */
#define VBUS_LSB_MV_X100  397u    /* 3.97 mV  -> mV = code * 397 / 100    */
#define VBAT_LSB_MV_X100  199u    /* 1.99 mV  -> mV = code * 199 / 100    */
#define IBUS_LSB_MA       2
#define IBAT_LSB_MA       4
#define TS_LSB_PCT_X10000 961u    /* 0.0961 % -> pct*100 = code * 961 / 100 */
#define TDIE_LSB_C_X10    5       /* 0.5 degC                               */

/* ========================================================================== */
/* Locking and descriptor helpers                                             */
/* ========================================================================== */

#define DEV_CHECK(d) \
    ESP_RETURN_ON_FALSE((d) != NULL && (d)->initialized, ESP_ERR_INVALID_ARG, TAG, "invalid device handle")
#define ARG_CHECK(c, msg) ESP_RETURN_ON_FALSE((c), ESP_ERR_INVALID_ARG, TAG, msg)

static esp_err_t dev_lock(bq25628e_t *dev)
{
    if (xSemaphoreTakeRecursive(dev->lock, pdMS_TO_TICKS(LOCK_TIMEOUT_MS)) != pdTRUE) {
        ESP_LOGE(TAG, "device lock timeout");
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

static void dev_unlock(bq25628e_t *dev)
{
    xSemaphoreGiveRecursive(dev->lock);
}

/** Find descriptor; *is_high is set when addr is the MSB of a 16-bit register. */
static const reg_desc_t *reg_find(uint8_t addr, bool *is_high)
{
    for (size_t i = 0; i < sizeof(s_regs) / sizeof(s_regs[0]); i++) {
        const reg_desc_t *d = &s_regs[i];
        if (d->addr == addr) {
            if (is_high) {
                *is_high = false;
            }
            return d;
        }
        if ((d->flags & RD_W16) && (uint8_t)(d->addr + 1u) == addr) {
            if (is_high) {
                *is_high = true;
            }
            return d;
        }
    }
    return NULL;
}

/* ========================================================================== */
/* Bus transport                                                              */
/* ========================================================================== */

/** Enforce the datasheet bus-free time / START-to-START spacing (8.5.1). */
static void bus_gap_wait(bq25628e_t *dev)
{
    const int64_t elapsed = esp_timer_get_time() - dev->last_xfer_end_us;
    if (elapsed >= 0 && elapsed < (int64_t)dev->min_xfer_gap_us) {
        esp_rom_delay_us((uint32_t)((int64_t)dev->min_xfer_gap_us - elapsed));
    }
}

/** OR any flag bytes contained in a successful read into the driver copy. */
static void latch_flags(bq25628e_t *dev, uint8_t start, const uint8_t *buf, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        const unsigned addr = (unsigned)start + i;
        if (addr >= FLAG_FIRST && addr < FLAG_FIRST + FLAG_COUNT) {
            const unsigned idx = addr - FLAG_FIRST;
            dev->flag_cache[idx] |= (uint8_t)(buf[i] & s_flag_valid[idx]);
        }
    }
}

/** Raw burst read using write(reg) + repeated START + read (Figure 8-14). */
static esp_err_t bus_read(bq25628e_t *dev, uint8_t reg, uint8_t *buf, size_t len)
{
    esp_err_t err = dev_lock(dev);
    if (err != ESP_OK) {
        return err;
    }
    bus_gap_wait(dev);
    err = i2c_master_transmit_receive(dev->i2c_dev, &reg, 1, buf, len, dev->xfer_timeout_ms);
    dev->last_xfer_end_us = esp_timer_get_time();
    if (err == ESP_OK) {
        latch_flags(dev, reg, buf, len);
    } else {
        ESP_LOGE(TAG, "I2C read reg 0x%02X len %u failed: %s", reg, (unsigned)len, esp_err_to_name(err));
    }
    dev_unlock(dev);
    return err;
}

/** Raw write of 1 or 2 data bytes starting at reg (Figures 8-11 / 8-13). */
static esp_err_t bus_write(bq25628e_t *dev, uint8_t reg, const uint8_t *data, size_t len)
{
    uint8_t tx[3];
    if (len == 0 || len > 2) {
        return ESP_ERR_INVALID_ARG;
    }
    tx[0] = reg;
    memcpy(&tx[1], data, len);

    esp_err_t err = dev_lock(dev);
    if (err != ESP_OK) {
        return err;
    }
    bus_gap_wait(dev);
    err = i2c_master_transmit(dev->i2c_dev, tx, len + 1u, dev->xfer_timeout_ms);
    dev->last_xfer_end_us = esp_timer_get_time();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C write reg 0x%02X failed: %s", reg, esp_err_to_name(err));
    }
    dev_unlock(dev);
    return err;
}

/* ========================================================================== */
/* Typed register access with access-type protection                          */
/* ========================================================================== */

static esp_err_t rd8(bq25628e_t *dev, uint8_t reg, uint8_t *v)
{
    return bus_read(dev, reg, v, 1);
}

static esp_err_t rd16(bq25628e_t *dev, uint8_t reg, uint16_t *v)
{
    uint8_t b[2];
    esp_err_t err = bus_read(dev, reg, b, 2);
    if (err == ESP_OK) {
        *v = (uint16_t)(b[0] | ((uint16_t)b[1] << 8)); /* little-endian (8.6.1) */
    }
    return err;
}

static esp_err_t wr16_raw(bq25628e_t *dev, uint8_t reg, uint16_t v)
{
    const uint8_t b[2] = { (uint8_t)(v & 0xFFu), (uint8_t)(v >> 8) };
    return bus_write(dev, reg, b, 2);
}

/**
 * Read-modify-write of the writable bits in @p mask. Reserved and other
 * fields are written back with the value just read. If verify is on, the
 * register is read back and compared (ignoring hardware-modified bits).
 */
static esp_err_t update_reg(bq25628e_t *dev, uint8_t reg, uint16_t mask, uint16_t val)
{
    bool high = false;
    const reg_desc_t *d = reg_find(reg, &high);
    if (d == NULL || high || (d->flags & RD_RO) || (mask & ~d->wmask) != 0 || mask == 0) {
        ESP_LOGE(TAG, "illegal update of reg 0x%02X mask 0x%04X", reg, mask);
        return ESP_ERR_INVALID_ARG;
    }
    const bool w16 = (d->flags & RD_W16) != 0;

    esp_err_t err = dev_lock(dev);
    if (err != ESP_OK) {
        return err;
    }
    uint16_t old = 0;
    uint8_t b8 = 0;
    if (w16) {
        err = rd16(dev, reg, &old);
    } else {
        err = rd8(dev, reg, &b8);
        old = b8;
    }
    if (err == ESP_OK) {
        const uint16_t nv = (uint16_t)((old & ~mask) | (val & mask));
        if (w16) {
            err = wr16_raw(dev, reg, nv);
        } else {
            const uint8_t b = (uint8_t)nv;
            err = bus_write(dev, reg, &b, 1);
        }
        if (err == ESP_OK && dev->verify_writes) {
            const uint16_t cmp = (uint16_t)(mask & ~d->vmask);
            if (cmp != 0) {
                uint16_t rb = 0;
                if (w16) {
                    err = rd16(dev, reg, &rb);
                } else {
                    err = rd8(dev, reg, &b8);
                    rb = b8;
                }
                if (err == ESP_OK && ((rb ^ nv) & cmp) != 0) {
                    ESP_LOGE(TAG, "verify failed reg 0x%02X: wrote 0x%04X read 0x%04X (mask 0x%04X)",
                             reg, nv, rb, cmp);
                    err = ESP_ERR_INVALID_RESPONSE;
                }
            }
        }
    }
    dev_unlock(dev);
    return err;
}

/* ========================================================================== */
/* Quantisation helpers                                                       */
/* ========================================================================== */

/** Convert engineering value to register code: code = value / step. */
static esp_err_t quantize(const bq25628e_t *dev, const char *name, uint32_t value,
                          uint32_t min, uint32_t max, uint32_t step, uint32_t *code)
{
    if (value < min || value > max) {
        ESP_LOGE(TAG, "%s=%u out of range %u..%u", name, (unsigned)value, (unsigned)min, (unsigned)max);
        return ESP_ERR_INVALID_ARG;
    }
    if ((value % step) != 0) {
        if (dev->quantization == BQ25628E_QUANT_REJECT) {
            ESP_LOGE(TAG, "%s=%u not a multiple of %u", name, (unsigned)value, (unsigned)step);
            return ESP_ERR_INVALID_ARG;
        }
        ESP_LOGD(TAG, "%s=%u rounded down to %u", name, (unsigned)value,
                 (unsigned)(value - value % step));
    }
    *code = value / step; /* min is a step multiple, so the result stays >= min */
    return ESP_OK;
}

typedef struct {
    const char *name;
    uint8_t  reg;
    uint16_t mask;
    uint8_t  shift;
    uint16_t min, max, step;
} value_field_t;

static const value_field_t F_ICHG    = { "ICHG",    BQ25628E_REG_CHARGE_CURRENT_LIMIT, BQ25628E_ICHG_MASK,    BQ25628E_ICHG_SHIFT,
                                         BQ25628E_ICHG_MIN_MA, BQ25628E_ICHG_MAX_MA, BQ25628E_ICHG_STEP_MA };
static const value_field_t F_VREG    = { "VREG",    BQ25628E_REG_CHARGE_VOLTAGE_LIMIT, BQ25628E_VREG_MASK,    BQ25628E_VREG_SHIFT,
                                         BQ25628E_VREG_MIN_MV, BQ25628E_VREG_MAX_MV, BQ25628E_VREG_STEP_MV };
static const value_field_t F_IINDPM  = { "IINDPM",  BQ25628E_REG_INPUT_CURRENT_LIMIT,  BQ25628E_IINDPM_MASK,  BQ25628E_IINDPM_SHIFT,
                                         BQ25628E_IINDPM_MIN_MA, BQ25628E_IINDPM_MAX_MA, BQ25628E_IINDPM_STEP_MA };
static const value_field_t F_VINDPM  = { "VINDPM",  BQ25628E_REG_INPUT_VOLTAGE_LIMIT,  BQ25628E_VINDPM_MASK,  BQ25628E_VINDPM_SHIFT,
                                         BQ25628E_VINDPM_MIN_MV, BQ25628E_VINDPM_MAX_MV, BQ25628E_VINDPM_STEP_MV };
static const value_field_t F_VSYSMIN = { "VSYSMIN", BQ25628E_REG_MIN_SYSTEM_VOLTAGE,   BQ25628E_VSYSMIN_MASK, BQ25628E_VSYSMIN_SHIFT,
                                         BQ25628E_VSYSMIN_MIN_MV, BQ25628E_VSYSMIN_MAX_MV, BQ25628E_VSYSMIN_STEP_MV };
static const value_field_t F_IPRECHG = { "IPRECHG", BQ25628E_REG_PRECHARGE_CONTROL,    BQ25628E_IPRECHG_MASK, BQ25628E_IPRECHG_SHIFT,
                                         BQ25628E_IPRECHG_MIN_MA, BQ25628E_IPRECHG_MAX_MA, BQ25628E_IPRECHG_STEP_MA };
static const value_field_t F_ITERM   = { "ITERM",   BQ25628E_REG_TERMINATION_CONTROL,  BQ25628E_ITERM_MASK,   BQ25628E_ITERM_SHIFT,
                                         BQ25628E_ITERM_MIN_MA, BQ25628E_ITERM_MAX_MA, BQ25628E_ITERM_STEP_MA };

static esp_err_t value_to_code(const bq25628e_t *dev, const value_field_t *f, uint32_t value, uint32_t *code)
{
    return quantize(dev, f->name, value, f->min, f->max, f->step, code);
}

static esp_err_t set_value(bq25628e_t *dev, const value_field_t *f, uint32_t value)
{
    uint32_t code;
    ESP_RETURN_ON_ERROR(value_to_code(dev, f, value, &code), TAG, "%s rejected", f->name);
    return update_reg(dev, f->reg, f->mask, (uint16_t)((code << f->shift) & f->mask));
}

static uint16_t decode_value(const value_field_t *f, uint16_t reg_val)
{
    return (uint16_t)(((reg_val & f->mask) >> f->shift) * f->step);
}

static esp_err_t get_value(bq25628e_t *dev, const value_field_t *f, uint16_t *out)
{
    uint16_t v;
    ESP_RETURN_ON_ERROR(rd16(dev, f->reg, &v), TAG, "read %s", f->name);
    *out = decode_value(f, v);
    return ESP_OK;
}

/** Change a 16-bit value field by delta, clamped to its range. */
static esp_err_t step_value(bq25628e_t *dev, const value_field_t *f, int32_t delta, uint16_t *applied)
{
    ESP_RETURN_ON_ERROR(dev_lock(dev), TAG, "lock");
    uint16_t cur = 0;
    esp_err_t err = get_value(dev, f, &cur);
    if (err == ESP_OK) {
        int32_t target = (int32_t)cur + delta;
        if (target < (int32_t)f->min) {
            target = f->min;
        }
        if (target > (int32_t)f->max) {
            target = f->max;
        }
        target -= target % (int32_t)f->step;   /* explicit floor; independent of policy */
        if ((uint32_t)target != cur) {
            err = update_reg(dev, f->reg, f->mask,
                             (uint16_t)((((uint32_t)target / f->step) << f->shift) & f->mask));
        }
        if (err == ESP_OK && applied != NULL) {
            *applied = (uint16_t)target;
        }
    }
    dev_unlock(dev);
    return err;
}

static esp_err_t set_bits8(bq25628e_t *dev, uint8_t reg, uint8_t mask, uint8_t shift, uint32_t val)
{
    return update_reg(dev, reg, mask, (uint16_t)((val << shift) & mask));
}

static esp_err_t set_flag8(bq25628e_t *dev, uint8_t reg, uint8_t mask, bool on)
{
    return update_reg(dev, reg, mask, on ? mask : 0u);
}

/** Read Q4_FULLON and reject a current below the IC's Q4_FULLON minimum. */
static esp_err_t q4_min_check(bq25628e_t *dev, const char *name, uint32_t value, uint32_t q4_min)
{
    uint8_t v;
    ESP_RETURN_ON_ERROR(rd8(dev, BQ25628E_REG_CHARGE_CONTROL, &v), TAG, "read REG0x14");
    if ((v & BQ25628E_Q4_FULLON_MASK) && value < q4_min) {
        ESP_LOGE(TAG, "%s=%u below %u mA minimum while Q4_FULLON=1", name, (unsigned)value, (unsigned)q4_min);
        return ESP_ERR_INVALID_ARG;
    }
    return ESP_OK;
}

static int32_t sign_extend(uint32_t v, unsigned bits)
{
    const uint32_t m = 1u << (bits - 1u);
    v &= (1u << bits) - 1u;
    return (int32_t)(v ^ m) - (int32_t)m;
}

/* ========================================================================== */
/* Init / deinit                                                              */
/* ========================================================================== */

esp_err_t bq25628e_init(bq25628e_t *dev, const bq25628e_config_t *cfg)
{
    ARG_CHECK(dev != NULL && cfg != NULL, "NULL argument");
    ARG_CHECK(cfg->i2c_dev != NULL || cfg->i2c_bus != NULL, "need i2c_dev or i2c_bus");
    ARG_CHECK(cfg->quantization == BQ25628E_QUANT_ROUND_DOWN || cfg->quantization == BQ25628E_QUANT_REJECT,
              "bad quantization policy");

    memset(dev, 0, sizeof(*dev));
    dev->i2c_address     = cfg->i2c_address ? cfg->i2c_address : BQ25628E_I2C_ADDRESS;
    dev->scl_speed_hz    = cfg->scl_speed_hz ? cfg->scl_speed_hz : BQ25628E_I2C_SCL_HZ_RECOMMENDED;
    dev->xfer_timeout_ms = cfg->xfer_timeout_ms > 0 ? cfg->xfer_timeout_ms : BQ25628E_I2C_DEFAULT_TIMEOUT_MS;
    dev->min_xfer_gap_us = cfg->min_xfer_gap_us ? cfg->min_xfer_gap_us : BQ25628E_I2C_DEFAULT_GAP_US;
    dev->quantization    = cfg->quantization;
    dev->verify_writes   = cfg->verify_writes;

    dev->lock = xSemaphoreCreateRecursiveMutexStatic(&dev->lock_storage);
    ESP_RETURN_ON_FALSE(dev->lock != NULL, ESP_ERR_NO_MEM, TAG, "mutex create failed");

    esp_err_t err = ESP_OK;
    if (cfg->i2c_dev != NULL) {
        dev->i2c_dev = cfg->i2c_dev;
        dev->owns_i2c_dev = false;
    } else {
        const i2c_device_config_t dcfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address  = dev->i2c_address,
            .scl_speed_hz    = dev->scl_speed_hz,
        };
        err = i2c_master_bus_add_device(cfg->i2c_bus, &dcfg, &dev->i2c_dev);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "i2c_master_bus_add_device failed: %s", esp_err_to_name(err));
            vSemaphoreDelete(dev->lock);
            dev->lock = NULL;
            return err;
        }
        dev->owns_i2c_dev = true;
    }

    if (dev->scl_speed_hz > BQ25628E_I2C_SCL_HZ_RECOMMENDED) {
        ESP_LOGW(TAG, "SCL %u Hz > %u Hz: repeated-START timing of datasheet 8.5.1 is not guaranteed",
                 (unsigned)dev->scl_speed_hz, (unsigned)BQ25628E_I2C_SCL_HZ_RECOMMENDED);
    }

    dev->initialized = true;

    uint8_t pn = 0, rev = 0;
    err = bq25628e_check_device_id(dev, &pn, &rev);
    if (err == ESP_ERR_NOT_FOUND && cfg->skip_id_check) {
        ESP_LOGW(TAG, "part number mismatch ignored (skip_id_check)");
        err = ESP_OK;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "device identification failed: %s", esp_err_to_name(err));
        bq25628e_deinit(dev);
        return err;
    }
    ESP_LOGI(TAG, "BQ25628E found at 0x%02X (PN=%u, REV=%u)", dev->i2c_address, pn, rev);
    return ESP_OK;
}

esp_err_t bq25628e_deinit(bq25628e_t *dev)
{
    ARG_CHECK(dev != NULL && dev->lock != NULL, "invalid device handle");
    esp_err_t err = ESP_OK;
    if (dev->owns_i2c_dev && dev->i2c_dev != NULL) {
        err = i2c_master_bus_rm_device(dev->i2c_dev);
    }
    dev->i2c_dev = NULL;
    dev->initialized = false;
    vSemaphoreDelete(dev->lock);
    dev->lock = NULL;
    return err;
}

/* ========================================================================== */
/* Layer A: public low-level API                                              */
/* ========================================================================== */

esp_err_t bq25628e_read_reg(bq25628e_t *dev, uint8_t reg, uint8_t *value)
{
    DEV_CHECK(dev);
    ARG_CHECK(value != NULL, "NULL value");
    ARG_CHECK(reg_find(reg, NULL) != NULL, "undocumented register");
    return rd8(dev, reg, value);
}

esp_err_t bq25628e_write_reg(bq25628e_t *dev, uint8_t reg, uint8_t value)
{
    DEV_CHECK(dev);
    bool high = false;
    const reg_desc_t *d = reg_find(reg, &high);
    ARG_CHECK(d != NULL, "undocumented register");
    ARG_CHECK(!(d->flags & RD_RO), "read-only register");
    ARG_CHECK(!(d->flags & RD_W16) && !high, "16-bit register: use bq25628e_write_reg16");
    ARG_CHECK((value & ~d->wmask) == 0, "value sets reserved bits");
    return update_reg(dev, reg, d->wmask, value);
}

esp_err_t bq25628e_read_reg16(bq25628e_t *dev, uint8_t reg, uint16_t *value)
{
    DEV_CHECK(dev);
    ARG_CHECK(value != NULL, "NULL value");
    bool high = false;
    const reg_desc_t *d = reg_find(reg, &high);
    ARG_CHECK(d != NULL && (d->flags & RD_W16) && !high, "not the base of a 16-bit register");
    return rd16(dev, reg, value);
}

esp_err_t bq25628e_write_reg16(bq25628e_t *dev, uint8_t reg, uint16_t value)
{
    DEV_CHECK(dev);
    bool high = false;
    const reg_desc_t *d = reg_find(reg, &high);
    ARG_CHECK(d != NULL && (d->flags & RD_W16) && !high, "not the base of a 16-bit register");
    ARG_CHECK(!(d->flags & RD_RO), "read-only register");
    ARG_CHECK((value & ~d->wmask) == 0, "value sets reserved bits");
    return update_reg(dev, reg, d->wmask, value);
}

esp_err_t bq25628e_update_bits(bq25628e_t *dev, uint8_t reg, uint8_t mask, uint8_t value)
{
    DEV_CHECK(dev);
    bool high = false;
    const reg_desc_t *d = reg_find(reg, &high);
    ARG_CHECK(d != NULL && !(d->flags & RD_W16) && !high, "not an 8-bit register");
    return update_reg(dev, reg, mask, value);
}

esp_err_t bq25628e_update_bits16(bq25628e_t *dev, uint8_t reg, uint16_t mask, uint16_t value)
{
    DEV_CHECK(dev);
    bool high = false;
    const reg_desc_t *d = reg_find(reg, &high);
    ARG_CHECK(d != NULL && (d->flags & RD_W16) && !high, "not the base of a 16-bit register");
    return update_reg(dev, reg, mask, value);
}

esp_err_t bq25628e_read_regs(bq25628e_t *dev, uint8_t start, uint8_t *buf, size_t len)
{
    DEV_CHECK(dev);
    ARG_CHECK(buf != NULL && len > 0, "bad buffer");
    ARG_CHECK(start >= BQ25628E_REG_FIRST && (size_t)start + len - 1u <= BQ25628E_REG_LAST,
              "range outside 0x02..0x38");
    return bus_read(dev, start, buf, len);
}

esp_err_t bq25628e_dump_registers(bq25628e_t *dev, uint8_t map[BQ25628E_REG_MAP_SIZE])
{
    DEV_CHECK(dev);
    ARG_CHECK(map != NULL, "NULL map");
    /* Contiguous documented blocks only (gaps 0x0A..0x0D and 0x37 skipped). */
    static const struct { uint8_t start, len; } blocks[] = {
        { 0x02, 8 }, { 0x0E, 6 }, { 0x14, 20 }, { 0x28, 16 }, { 0x38, 1 },
    };
    memset(map, 0, BQ25628E_REG_MAP_SIZE);
    ESP_RETURN_ON_ERROR(dev_lock(dev), TAG, "lock");
    esp_err_t err = ESP_OK;
    for (size_t i = 0; i < sizeof(blocks) / sizeof(blocks[0]) && err == ESP_OK; i++) {
        err = bus_read(dev, blocks[i].start, &map[blocks[i].start], blocks[i].len);
    }
    dev_unlock(dev);
    return err;
}

/* ========================================================================== */
/* Charging                                                                   */
/* ========================================================================== */

static esp_err_t validate_ts_config(const bq25628e_ts_config_t *c)
{
    ARG_CHECK((unsigned)c->th123 <= 7u && (unsigned)c->th456 <= 7u, "bad TS threshold selection");
    ARG_CHECK((unsigned)c->iset_cool <= 3u && (unsigned)c->iset_precool <= 3u &&
              (unsigned)c->iset_prewarm <= 3u && (unsigned)c->iset_warm <= 3u, "bad TS_ISET");
    ARG_CHECK((unsigned)c->vset_prewarm <= 3u && (unsigned)c->vset_warm <= 3u, "bad TS_VSET");
    ARG_CHECK((unsigned)c->chg_rate <= 3u, "bad CHG_RATE");
    return ESP_OK;
}

void bq25628e_get_default_charge_config(bq25628e_charge_config_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    const bq25628e_ts_config_t ts = BQ25628E_TS_CONFIG_DEFAULT();
    memset(cfg, 0, sizeof(*cfg));
    cfg->charge_voltage_mv      = BQ25628E_VREG_POR_MV;
    cfg->charge_current_ma      = BQ25628E_ICHG_POR_MA;
    cfg->precharge_current_ma   = BQ25628E_IPRECHG_POR_MA;
    cfg->termination_current_ma = BQ25628E_ITERM_POR_MA;
    cfg->trickle_current        = BQ25628E_TRICKLE_10MA;
    cfg->recharge_offset        = BQ25628E_RECHG_100MV;
    cfg->termination_enable     = true;
    cfg->topoff_timer           = BQ25628E_TOPOFF_DISABLED;
    cfg->safety_timers_enable   = true;
    cfg->precharge_timer        = BQ25628E_PRECHG_TMR_2H30;
    cfg->fastcharge_timer       = BQ25628E_FASTCHG_TMR_14H30;
    cfg->timer_half_rate_in_dpm = true;
    cfg->apply_ts_config        = false;
    cfg->ts                     = ts;
    cfg->enable_charging        = false; /* POR has EN_CHG=1; the app decides */
}

static esp_err_t apply_ts_config_locked(bq25628e_t *dev, const bq25628e_ts_config_t *c)
{
    ESP_RETURN_ON_ERROR(update_reg(dev, BQ25628E_REG_NTC_CONTROL_0,
                                   BQ25628E_TS_IGNORE_MASK | BQ25628E_TS_ISET_WARM_MASK | BQ25628E_TS_ISET_COOL_MASK,
                                   (uint16_t)(BQ25628E_FIELD_PREP(BQ25628E_TS_IGNORE, c->ts_ignore ? 1 : 0) |
                                              BQ25628E_FIELD_PREP(BQ25628E_TS_ISET_WARM, c->iset_warm) |
                                              BQ25628E_FIELD_PREP(BQ25628E_TS_ISET_COOL, c->iset_cool))),
                        TAG, "NTC_CONTROL_0");
    ESP_RETURN_ON_ERROR(update_reg(dev, BQ25628E_REG_NTC_CONTROL_1,
                                   BQ25628E_TS_TH1_TH2_TH3_MASK | BQ25628E_TS_TH4_TH5_TH6_MASK | BQ25628E_TS_VSET_WARM_MASK,
                                   (uint16_t)(BQ25628E_FIELD_PREP(BQ25628E_TS_TH1_TH2_TH3, c->th123) |
                                              BQ25628E_FIELD_PREP(BQ25628E_TS_TH4_TH5_TH6, c->th456) |
                                              BQ25628E_FIELD_PREP(BQ25628E_TS_VSET_WARM, c->vset_warm))),
                        TAG, "NTC_CONTROL_1");
    ESP_RETURN_ON_ERROR(update_reg(dev, BQ25628E_REG_NTC_CONTROL_2,
                                   BQ25628E_TS_VSET_SYM_MASK | BQ25628E_TS_VSET_PREWARM_MASK |
                                   BQ25628E_TS_ISET_PREWARM_MASK | BQ25628E_TS_ISET_PRECOOL_MASK,
                                   (uint16_t)(BQ25628E_FIELD_PREP(BQ25628E_TS_VSET_SYM, c->vset_symmetric ? 1 : 0) |
                                              BQ25628E_FIELD_PREP(BQ25628E_TS_VSET_PREWARM, c->vset_prewarm) |
                                              BQ25628E_FIELD_PREP(BQ25628E_TS_ISET_PREWARM, c->iset_prewarm) |
                                              BQ25628E_FIELD_PREP(BQ25628E_TS_ISET_PRECOOL, c->iset_precool))),
                        TAG, "NTC_CONTROL_2");
    return set_bits8(dev, BQ25628E_REG_CHARGER_CONTROL_3, BQ25628E_CHG_RATE_MASK, BQ25628E_CHG_RATE_SHIFT,
                     c->chg_rate);
}

esp_err_t bq25628e_configure_charging(bq25628e_t *dev, const bq25628e_charge_config_t *cfg)
{
    DEV_CHECK(dev);
    ARG_CHECK(cfg != NULL, "NULL config");

    /* 1. Validate everything before touching the device. */
    uint32_t c_vreg, c_ichg, c_ipre, c_iterm;
    ESP_RETURN_ON_ERROR(value_to_code(dev, &F_VREG, cfg->charge_voltage_mv, &c_vreg), TAG, "VREG");
    ESP_RETURN_ON_ERROR(value_to_code(dev, &F_ICHG, cfg->charge_current_ma, &c_ichg), TAG, "ICHG");
    ESP_RETURN_ON_ERROR(value_to_code(dev, &F_IPRECHG, cfg->precharge_current_ma, &c_ipre), TAG, "IPRECHG");
    ESP_RETURN_ON_ERROR(value_to_code(dev, &F_ITERM, cfg->termination_current_ma, &c_iterm), TAG, "ITERM");
    ARG_CHECK((unsigned)cfg->trickle_current <= 1u, "bad trickle current");
    ARG_CHECK((unsigned)cfg->recharge_offset <= 1u, "bad recharge offset");
    ARG_CHECK((unsigned)cfg->topoff_timer <= 3u, "bad top-off timer");
    ARG_CHECK((unsigned)cfg->precharge_timer <= 1u, "bad pre-charge timer");
    ARG_CHECK((unsigned)cfg->fastcharge_timer <= 1u, "bad fast-charge timer");
    if (cfg->apply_ts_config) {
        ESP_RETURN_ON_ERROR(validate_ts_config(&cfg->ts), TAG, "TS config");
    }

    ESP_RETURN_ON_ERROR(dev_lock(dev), TAG, "lock");
    esp_err_t err;

    /* 2. Respect the IC's Q4_FULLON minimums. */
    err = q4_min_check(dev, "ICHG", c_ichg * F_ICHG.step, BQ25628E_Q4_FULLON_ICHG_MIN_MA);
    if (err == ESP_OK) {
        err = q4_min_check(dev, "IPRECHG", c_ipre * F_IPRECHG.step, BQ25628E_Q4_FULLON_IPRECHG_MIN_MA);
    }
    if (err == ESP_OK) {
        err = q4_min_check(dev, "ITERM", c_iterm * F_ITERM.step, BQ25628E_Q4_FULLON_ITERM_MIN_MA);
    }
    /* 3. Suspend charging while parameters change. */
    if (err == ESP_OK) {
        err = set_flag8(dev, BQ25628E_REG_CHARGER_CONTROL_0, BQ25628E_EN_CHG_MASK, false);
    }
    /* 4. Safety timers. */
    if (err == ESP_OK) {
        err = update_reg(dev, BQ25628E_REG_CHARGE_TIMER_CONTROL,
                         BQ25628E_TMR2X_EN_MASK | BQ25628E_EN_SAFETY_TMRS_MASK |
                         BQ25628E_PRECHG_TMR_MASK | BQ25628E_CHG_TMR_MASK,
                         (uint16_t)(BQ25628E_FIELD_PREP(BQ25628E_TMR2X_EN, cfg->timer_half_rate_in_dpm ? 1 : 0) |
                                    BQ25628E_FIELD_PREP(BQ25628E_EN_SAFETY_TMRS, cfg->safety_timers_enable ? 1 : 0) |
                                    BQ25628E_FIELD_PREP(BQ25628E_PRECHG_TMR, cfg->precharge_timer) |
                                    BQ25628E_FIELD_PREP(BQ25628E_CHG_TMR, cfg->fastcharge_timer)));
    }
    /* 5. Voltage first, then currents. */
    if (err == ESP_OK) {
        err = update_reg(dev, F_VREG.reg, F_VREG.mask, (uint16_t)(c_vreg << F_VREG.shift));
    }
    if (err == ESP_OK) {
        err = update_reg(dev, F_ICHG.reg, F_ICHG.mask, (uint16_t)(c_ichg << F_ICHG.shift));
    }
    if (err == ESP_OK) {
        err = update_reg(dev, F_IPRECHG.reg, F_IPRECHG.mask, (uint16_t)(c_ipre << F_IPRECHG.shift));
    }
    if (err == ESP_OK) {
        err = update_reg(dev, F_ITERM.reg, F_ITERM.mask, (uint16_t)(c_iterm << F_ITERM.shift));
    }
    /* 6. Charge-control bits (Q1/Q4/VINDPM tracking are input settings: untouched). */
    if (err == ESP_OK) {
        err = update_reg(dev, BQ25628E_REG_CHARGE_CONTROL,
                         BQ25628E_ITRICKLE_MASK | BQ25628E_TOPOFF_TMR_MASK | BQ25628E_EN_TERM_MASK | BQ25628E_VRECHG_MASK,
                         (uint16_t)(BQ25628E_FIELD_PREP(BQ25628E_ITRICKLE, cfg->trickle_current) |
                                    BQ25628E_FIELD_PREP(BQ25628E_TOPOFF_TMR, cfg->topoff_timer) |
                                    BQ25628E_FIELD_PREP(BQ25628E_EN_TERM, cfg->termination_enable ? 1 : 0) |
                                    BQ25628E_FIELD_PREP(BQ25628E_VRECHG, cfg->recharge_offset)));
    }
    /* 7. Temperature profile. */
    if (err == ESP_OK && cfg->apply_ts_config) {
        err = apply_ts_config_locked(dev, &cfg->ts);
    }
    /* 8. Charge enable only on explicit request. */
    if (err == ESP_OK && cfg->enable_charging) {
        err = set_flag8(dev, BQ25628E_REG_CHARGER_CONTROL_0, BQ25628E_EN_CHG_MASK, true);
    }
    dev_unlock(dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "configure_charging aborted: %s (charging left disabled)", esp_err_to_name(err));
    }
    return err;
}

static void decode_ts_config(const uint8_t *r14_1c, bq25628e_ts_config_t *ts)
{
    /* r14_1c[i] holds register 0x14 + i */
    const uint8_t n0 = r14_1c[BQ25628E_REG_NTC_CONTROL_0 - BQ25628E_REG_CHARGE_CONTROL];
    const uint8_t n1 = r14_1c[BQ25628E_REG_NTC_CONTROL_1 - BQ25628E_REG_CHARGE_CONTROL];
    const uint8_t n2 = r14_1c[BQ25628E_REG_NTC_CONTROL_2 - BQ25628E_REG_CHARGE_CONTROL];
    const uint8_t c3 = r14_1c[BQ25628E_REG_CHARGER_CONTROL_3 - BQ25628E_REG_CHARGE_CONTROL];
    ts->ts_ignore      = BQ25628E_FIELD_GET(BQ25628E_TS_IGNORE, n0) != 0;
    ts->iset_warm      = (bq25628e_ts_iset_t)BQ25628E_FIELD_GET(BQ25628E_TS_ISET_WARM, n0);
    ts->iset_cool      = (bq25628e_ts_iset_t)BQ25628E_FIELD_GET(BQ25628E_TS_ISET_COOL, n0);
    ts->th123          = (bq25628e_ts_th123_t)BQ25628E_FIELD_GET(BQ25628E_TS_TH1_TH2_TH3, n1);
    ts->th456          = (bq25628e_ts_th456_t)BQ25628E_FIELD_GET(BQ25628E_TS_TH4_TH5_TH6, n1);
    ts->vset_warm      = (bq25628e_ts_vset_t)BQ25628E_FIELD_GET(BQ25628E_TS_VSET_WARM, n1);
    ts->vset_symmetric = BQ25628E_FIELD_GET(BQ25628E_TS_VSET_SYM, n2) != 0;
    ts->vset_prewarm   = (bq25628e_ts_vset_t)BQ25628E_FIELD_GET(BQ25628E_TS_VSET_PREWARM, n2);
    ts->iset_prewarm   = (bq25628e_ts_iset_t)BQ25628E_FIELD_GET(BQ25628E_TS_ISET_PREWARM, n2);
    ts->iset_precool   = (bq25628e_ts_iset_t)BQ25628E_FIELD_GET(BQ25628E_TS_ISET_PRECOOL, n2);
    ts->chg_rate       = (bq25628e_chg_rate_t)BQ25628E_FIELD_GET(BQ25628E_CHG_RATE, c3);
}

esp_err_t bq25628e_get_charging_config(bq25628e_t *dev, bq25628e_charge_config_t *cfg)
{
    DEV_CHECK(dev);
    ARG_CHECK(cfg != NULL, "NULL config");
    uint8_t a[4], p[4], r[9];
    ESP_RETURN_ON_ERROR(dev_lock(dev), TAG, "lock");
    esp_err_t err = bus_read(dev, BQ25628E_REG_CHARGE_CURRENT_LIMIT, a, sizeof(a));   /* 0x02..0x05 */
    if (err == ESP_OK) {
        err = bus_read(dev, BQ25628E_REG_PRECHARGE_CONTROL, p, sizeof(p));         /* 0x10..0x13 */
    }
    if (err == ESP_OK) {
        err = bus_read(dev, BQ25628E_REG_CHARGE_CONTROL, r, sizeof(r));            /* 0x14..0x1C */
    }
    dev_unlock(dev);
    ESP_RETURN_ON_ERROR(err, TAG, "read charging config");

    const uint16_t ichg = (uint16_t)(a[0] | (a[1] << 8));
    const uint16_t vreg = (uint16_t)(a[2] | (a[3] << 8));
    const uint16_t ipre = (uint16_t)(p[0] | (p[1] << 8));
    const uint16_t iterm = (uint16_t)(p[2] | (p[3] << 8));
    const uint8_t cc = r[0], tc = r[1], c0 = r[2];

    memset(cfg, 0, sizeof(*cfg));
    cfg->charge_current_ma      = decode_value(&F_ICHG, ichg);
    cfg->charge_voltage_mv      = decode_value(&F_VREG, vreg);
    cfg->precharge_current_ma   = decode_value(&F_IPRECHG, ipre);
    cfg->termination_current_ma = decode_value(&F_ITERM, iterm);
    cfg->trickle_current        = (bq25628e_trickle_current_t)BQ25628E_FIELD_GET(BQ25628E_ITRICKLE, cc);
    cfg->topoff_timer           = (bq25628e_topoff_timer_t)BQ25628E_FIELD_GET(BQ25628E_TOPOFF_TMR, cc);
    cfg->termination_enable     = BQ25628E_FIELD_GET(BQ25628E_EN_TERM, cc) != 0;
    cfg->recharge_offset        = (bq25628e_recharge_offset_t)BQ25628E_FIELD_GET(BQ25628E_VRECHG, cc);
    cfg->timer_half_rate_in_dpm = BQ25628E_FIELD_GET(BQ25628E_TMR2X_EN, tc) != 0;
    cfg->safety_timers_enable   = BQ25628E_FIELD_GET(BQ25628E_EN_SAFETY_TMRS, tc) != 0;
    cfg->precharge_timer        = (bq25628e_precharge_timer_t)BQ25628E_FIELD_GET(BQ25628E_PRECHG_TMR, tc);
    cfg->fastcharge_timer       = (bq25628e_fastcharge_timer_t)BQ25628E_FIELD_GET(BQ25628E_CHG_TMR, tc);
    cfg->enable_charging        = BQ25628E_FIELD_GET(BQ25628E_EN_CHG, c0) != 0;
    cfg->apply_ts_config        = true;
    decode_ts_config(r, &cfg->ts);
    return ESP_OK;
}

esp_err_t bq25628e_set_charge_voltage(bq25628e_t *dev, uint16_t mv)
{
    DEV_CHECK(dev);
    return set_value(dev, &F_VREG, mv);
}

esp_err_t bq25628e_get_charge_voltage(bq25628e_t *dev, uint16_t *mv)
{
    DEV_CHECK(dev);
    ARG_CHECK(mv != NULL, "NULL out");
    return get_value(dev, &F_VREG, mv);
}

/** Set a charge-current field after checking the Q4_FULLON minimum. */
static esp_err_t set_current_q4(bq25628e_t *dev, const value_field_t *f, uint16_t ma, uint32_t q4_min)
{
    uint32_t code;
    ESP_RETURN_ON_ERROR(value_to_code(dev, f, ma, &code), TAG, "%s", f->name);
    ESP_RETURN_ON_ERROR(dev_lock(dev), TAG, "lock");
    esp_err_t err = q4_min_check(dev, f->name, code * f->step, q4_min);
    if (err == ESP_OK) {
        err = update_reg(dev, f->reg, f->mask, (uint16_t)((code << f->shift) & f->mask));
    }
    dev_unlock(dev);
    return err;
}

esp_err_t bq25628e_set_charge_current(bq25628e_t *dev, uint16_t ma)
{
    DEV_CHECK(dev);
    return set_current_q4(dev, &F_ICHG, ma, BQ25628E_Q4_FULLON_ICHG_MIN_MA);
}

esp_err_t bq25628e_get_charge_current(bq25628e_t *dev, uint16_t *ma)
{
    DEV_CHECK(dev);
    ARG_CHECK(ma != NULL, "NULL out");
    return get_value(dev, &F_ICHG, ma);
}

esp_err_t bq25628e_set_precharge_current(bq25628e_t *dev, uint16_t ma)
{
    DEV_CHECK(dev);
    return set_current_q4(dev, &F_IPRECHG, ma, BQ25628E_Q4_FULLON_IPRECHG_MIN_MA);
}

esp_err_t bq25628e_get_precharge_current(bq25628e_t *dev, uint16_t *ma)
{
    DEV_CHECK(dev);
    ARG_CHECK(ma != NULL, "NULL out");
    return get_value(dev, &F_IPRECHG, ma);
}

esp_err_t bq25628e_set_termination_current(bq25628e_t *dev, uint16_t ma)
{
    DEV_CHECK(dev);
    return set_current_q4(dev, &F_ITERM, ma, BQ25628E_Q4_FULLON_ITERM_MIN_MA);
}

esp_err_t bq25628e_get_termination_current(bq25628e_t *dev, uint16_t *ma)
{
    DEV_CHECK(dev);
    ARG_CHECK(ma != NULL, "NULL out");
    return get_value(dev, &F_ITERM, ma);
}

esp_err_t bq25628e_set_trickle_current(bq25628e_t *dev, bq25628e_trickle_current_t sel)
{
    DEV_CHECK(dev);
    ARG_CHECK((unsigned)sel <= 1u, "bad ITRICKLE");
    return set_bits8(dev, BQ25628E_REG_CHARGE_CONTROL, BQ25628E_ITRICKLE_MASK, BQ25628E_ITRICKLE_SHIFT, sel);
}

esp_err_t bq25628e_set_recharge_offset(bq25628e_t *dev, bq25628e_recharge_offset_t sel)
{
    DEV_CHECK(dev);
    ARG_CHECK((unsigned)sel <= 1u, "bad VRECHG");
    return set_bits8(dev, BQ25628E_REG_CHARGE_CONTROL, BQ25628E_VRECHG_MASK, BQ25628E_VRECHG_SHIFT, sel);
}

esp_err_t bq25628e_set_termination_enable(bq25628e_t *dev, bool enable)
{
    DEV_CHECK(dev);
    return set_flag8(dev, BQ25628E_REG_CHARGE_CONTROL, BQ25628E_EN_TERM_MASK, enable);
}

esp_err_t bq25628e_set_topoff_timer(bq25628e_t *dev, bq25628e_topoff_timer_t sel)
{
    DEV_CHECK(dev);
    ARG_CHECK((unsigned)sel <= 3u, "bad TOPOFF_TMR");
    return set_bits8(dev, BQ25628E_REG_CHARGE_CONTROL, BQ25628E_TOPOFF_TMR_MASK, BQ25628E_TOPOFF_TMR_SHIFT, sel);
}

esp_err_t bq25628e_set_safety_timers_enable(bq25628e_t *dev, bool enable)
{
    DEV_CHECK(dev);
    return set_flag8(dev, BQ25628E_REG_CHARGE_TIMER_CONTROL, BQ25628E_EN_SAFETY_TMRS_MASK, enable);
}

esp_err_t bq25628e_set_precharge_timer(bq25628e_t *dev, bq25628e_precharge_timer_t sel)
{
    DEV_CHECK(dev);
    ARG_CHECK((unsigned)sel <= 1u, "bad PRECHG_TMR");
    return set_bits8(dev, BQ25628E_REG_CHARGE_TIMER_CONTROL, BQ25628E_PRECHG_TMR_MASK, BQ25628E_PRECHG_TMR_SHIFT, sel);
}

esp_err_t bq25628e_set_fastcharge_timer(bq25628e_t *dev, bq25628e_fastcharge_timer_t sel)
{
    DEV_CHECK(dev);
    ARG_CHECK((unsigned)sel <= 1u, "bad CHG_TMR");
    return set_bits8(dev, BQ25628E_REG_CHARGE_TIMER_CONTROL, BQ25628E_CHG_TMR_MASK, BQ25628E_CHG_TMR_SHIFT, sel);
}

esp_err_t bq25628e_set_timer_half_rate(bq25628e_t *dev, bool enable)
{
    DEV_CHECK(dev);
    return set_flag8(dev, BQ25628E_REG_CHARGE_TIMER_CONTROL, BQ25628E_TMR2X_EN_MASK, enable);
}

esp_err_t bq25628e_set_charge_enable(bq25628e_t *dev, bool enable)
{
    DEV_CHECK(dev);
    return set_flag8(dev, BQ25628E_REG_CHARGER_CONTROL_0, BQ25628E_EN_CHG_MASK, enable);
}

esp_err_t bq25628e_get_charge_enable(bq25628e_t *dev, bool *enable)
{
    DEV_CHECK(dev);
    ARG_CHECK(enable != NULL, "NULL out");
    uint8_t v;
    ESP_RETURN_ON_ERROR(rd8(dev, BQ25628E_REG_CHARGER_CONTROL_0, &v), TAG, "read REG0x16");
    *enable = (v & BQ25628E_EN_CHG_MASK) != 0;
    return ESP_OK;
}

esp_err_t bq25628e_enable_charging(bq25628e_t *dev)
{
    return bq25628e_set_charge_enable(dev, true);
}

esp_err_t bq25628e_disable_charging(bq25628e_t *dev)
{
    return bq25628e_set_charge_enable(dev, false);
}

/* ========================================================================== */
/* Input / power path                                                         */
/* ========================================================================== */

esp_err_t bq25628e_configure_input(bq25628e_t *dev, const bq25628e_input_config_t *cfg)
{
    DEV_CHECK(dev);
    ARG_CHECK(cfg != NULL, "NULL config");
    uint32_t c_iin, c_vin, c_vsys;
    ESP_RETURN_ON_ERROR(value_to_code(dev, &F_IINDPM, cfg->input_current_limit_ma, &c_iin), TAG, "IINDPM");
    ESP_RETURN_ON_ERROR(value_to_code(dev, &F_VINDPM, cfg->input_voltage_limit_mv, &c_vin), TAG, "VINDPM");
    ESP_RETURN_ON_ERROR(value_to_code(dev, &F_VSYSMIN, cfg->min_system_voltage_mv, &c_vsys), TAG, "VSYSMIN");
    ARG_CHECK((unsigned)cfg->vbus_ovp <= 1u, "bad VBUS_OVP");

    ESP_RETURN_ON_ERROR(dev_lock(dev), TAG, "lock");
    esp_err_t err = set_bits8(dev, BQ25628E_REG_CHARGER_CONTROL_1, BQ25628E_VBUS_OVP_MASK, BQ25628E_VBUS_OVP_SHIFT,
                              cfg->vbus_ovp);
    if (err == ESP_OK) {
        err = update_reg(dev, F_VINDPM.reg, F_VINDPM.mask, (uint16_t)(c_vin << F_VINDPM.shift));
    }
    if (err == ESP_OK) {
        err = update_reg(dev, F_IINDPM.reg, F_IINDPM.mask, (uint16_t)(c_iin << F_IINDPM.shift));
    }
    if (err == ESP_OK) {
        err = set_flag8(dev, BQ25628E_REG_CHARGER_CONTROL_3, BQ25628E_EN_EXTILIM_MASK, cfg->ext_ilim_enable);
    }
    if (err == ESP_OK) {
        err = update_reg(dev, F_VSYSMIN.reg, F_VSYSMIN.mask, (uint16_t)(c_vsys << F_VSYSMIN.shift));
    }
    if (err == ESP_OK) {
        err = update_reg(dev, BQ25628E_REG_CHARGE_CONTROL,
                         BQ25628E_VINDPM_BAT_TRACK_MASK | BQ25628E_Q1_FULLON_MASK,
                         (uint16_t)(BQ25628E_FIELD_PREP(BQ25628E_VINDPM_BAT_TRACK, cfg->vindpm_bat_track ? 1 : 0) |
                                    BQ25628E_FIELD_PREP(BQ25628E_Q1_FULLON, cfg->q1_full_on ? 1 : 0)));
    }
    dev_unlock(dev);
    return err;
}

esp_err_t bq25628e_get_input_config(bq25628e_t *dev, bq25628e_input_config_t *cfg)
{
    DEV_CHECK(dev);
    ARG_CHECK(cfg != NULL, "NULL config");
    uint8_t a[4], m[2], r[6];
    ESP_RETURN_ON_ERROR(dev_lock(dev), TAG, "lock");
    esp_err_t err = bus_read(dev, BQ25628E_REG_INPUT_CURRENT_LIMIT, a, sizeof(a)); /* 0x06..0x09 */
    if (err == ESP_OK) {
        err = bus_read(dev, BQ25628E_REG_MIN_SYSTEM_VOLTAGE, m, sizeof(m));    /* 0x0E..0x0F */
    }
    if (err == ESP_OK) {
        err = bus_read(dev, BQ25628E_REG_CHARGE_CONTROL, r, sizeof(r));        /* 0x14..0x19 */
    }
    dev_unlock(dev);
    ESP_RETURN_ON_ERROR(err, TAG, "read input config");

    memset(cfg, 0, sizeof(*cfg));
    cfg->input_current_limit_ma = decode_value(&F_IINDPM, (uint16_t)(a[0] | (a[1] << 8)));
    cfg->input_voltage_limit_mv = decode_value(&F_VINDPM, (uint16_t)(a[2] | (a[3] << 8)));
    cfg->min_system_voltage_mv  = decode_value(&F_VSYSMIN, (uint16_t)(m[0] | (m[1] << 8)));
    cfg->vindpm_bat_track       = BQ25628E_FIELD_GET(BQ25628E_VINDPM_BAT_TRACK, r[0]) != 0;
    cfg->q1_full_on             = BQ25628E_FIELD_GET(BQ25628E_Q1_FULLON, r[0]) != 0;
    cfg->vbus_ovp               = (bq25628e_vbus_ovp_t)BQ25628E_FIELD_GET(BQ25628E_VBUS_OVP, r[3]);
    cfg->ext_ilim_enable        = BQ25628E_FIELD_GET(BQ25628E_EN_EXTILIM, r[5]) != 0;
    return ESP_OK;
}

esp_err_t bq25628e_set_input_current_limit(bq25628e_t *dev, uint16_t ma)
{
    DEV_CHECK(dev);
    return set_value(dev, &F_IINDPM, ma);
}

esp_err_t bq25628e_get_input_current_limit(bq25628e_t *dev, uint16_t *ma)
{
    DEV_CHECK(dev);
    ARG_CHECK(ma != NULL, "NULL out");
    return get_value(dev, &F_IINDPM, ma);
}

esp_err_t bq25628e_step_input_current_limit(bq25628e_t *dev, int32_t delta_ma, uint16_t *applied_ma)
{
    DEV_CHECK(dev);
    return step_value(dev, &F_IINDPM, delta_ma, applied_ma);
}

esp_err_t bq25628e_set_input_voltage_limit(bq25628e_t *dev, uint16_t mv)
{
    DEV_CHECK(dev);
    return set_value(dev, &F_VINDPM, mv);
}

esp_err_t bq25628e_get_input_voltage_limit(bq25628e_t *dev, uint16_t *mv)
{
    DEV_CHECK(dev);
    ARG_CHECK(mv != NULL, "NULL out");
    return get_value(dev, &F_VINDPM, mv);
}

esp_err_t bq25628e_step_input_voltage_limit(bq25628e_t *dev, int32_t delta_mv, uint16_t *applied_mv)
{
    DEV_CHECK(dev);
    return step_value(dev, &F_VINDPM, delta_mv, applied_mv);
}

esp_err_t bq25628e_set_vindpm_bat_track(bq25628e_t *dev, bool enable)
{
    DEV_CHECK(dev);
    return set_flag8(dev, BQ25628E_REG_CHARGE_CONTROL, BQ25628E_VINDPM_BAT_TRACK_MASK, enable);
}

esp_err_t bq25628e_set_ext_ilim_enable(bq25628e_t *dev, bool enable)
{
    DEV_CHECK(dev);
    return set_flag8(dev, BQ25628E_REG_CHARGER_CONTROL_3, BQ25628E_EN_EXTILIM_MASK, enable);
}

esp_err_t bq25628e_set_vbus_ovp(bq25628e_t *dev, bq25628e_vbus_ovp_t sel)
{
    DEV_CHECK(dev);
    ARG_CHECK((unsigned)sel <= 1u, "bad VBUS_OVP");
    return set_bits8(dev, BQ25628E_REG_CHARGER_CONTROL_1, BQ25628E_VBUS_OVP_MASK, BQ25628E_VBUS_OVP_SHIFT, sel);
}

esp_err_t bq25628e_set_min_system_voltage(bq25628e_t *dev, uint16_t mv)
{
    DEV_CHECK(dev);
    return set_value(dev, &F_VSYSMIN, mv);
}

esp_err_t bq25628e_get_min_system_voltage(bq25628e_t *dev, uint16_t *mv)
{
    DEV_CHECK(dev);
    ARG_CHECK(mv != NULL, "NULL out");
    return get_value(dev, &F_VSYSMIN, mv);
}

esp_err_t bq25628e_set_hiz(bq25628e_t *dev, bool enable)
{
    DEV_CHECK(dev);
    return set_flag8(dev, BQ25628E_REG_CHARGER_CONTROL_0, BQ25628E_EN_HIZ_MASK, enable);
}

esp_err_t bq25628e_enable_hiz(bq25628e_t *dev)
{
    return bq25628e_set_hiz(dev, true);
}

esp_err_t bq25628e_disable_hiz(bq25628e_t *dev)
{
    return bq25628e_set_hiz(dev, false);
}

esp_err_t bq25628e_set_rbfet_full_on(bq25628e_t *dev, bool enable)
{
    DEV_CHECK(dev);
    return set_flag8(dev, BQ25628E_REG_CHARGE_CONTROL, BQ25628E_Q1_FULLON_MASK, enable);
}

esp_err_t bq25628e_set_batfet_full_on(bq25628e_t *dev, bool enable)
{
    DEV_CHECK(dev);
    ESP_RETURN_ON_ERROR(dev_lock(dev), TAG, "lock");
    esp_err_t err = ESP_OK;
    if (enable) {
        uint16_t ichg = 0, ipre = 0, iterm = 0;
        err = get_value(dev, &F_ICHG, &ichg);
        if (err == ESP_OK) {
            err = get_value(dev, &F_IPRECHG, &ipre);
        }
        if (err == ESP_OK) {
            err = get_value(dev, &F_ITERM, &iterm);
        }
        if (err == ESP_OK && (ichg < BQ25628E_Q4_FULLON_ICHG_MIN_MA || ipre < BQ25628E_Q4_FULLON_IPRECHG_MIN_MA ||
                              iterm < BQ25628E_Q4_FULLON_ITERM_MIN_MA)) {
            ESP_LOGW(TAG, "Q4_FULLON: IC raises ICHG/IPRECHG/ITERM to >= 80/80/60 mA (now %u/%u/%u)",
                     ichg, ipre, iterm);
        }
    }
    if (err == ESP_OK) {
        err = set_flag8(dev, BQ25628E_REG_CHARGE_CONTROL, BQ25628E_Q4_FULLON_MASK, enable);
    }
    dev_unlock(dev);
    return err;
}

uint32_t bq25628e_ilim_resistor_to_ma(uint32_t rilim_ohm)
{
    if (rilim_ohm == 0) {
        return 0;
    }
    return (uint32_t)(((uint64_t)BQ25628E_KILIM_TYP_A_OHM * 1000u) / rilim_ohm);
}

/* ========================================================================== */
/* Protection / converter                                                     */
/* ========================================================================== */

esp_err_t bq25628e_configure_protection(bq25628e_t *dev, const bq25628e_protection_config_t *cfg)
{
    DEV_CHECK(dev);
    ARG_CHECK(cfg != NULL, "NULL config");
    ARG_CHECK(cfg->ibat_peak_limit == BQ25628E_IBAT_PK_6A || cfg->ibat_peak_limit == BQ25628E_IBAT_PK_12A,
              "IBAT_PK codes 00/01 are reserved");
    ARG_CHECK((unsigned)cfg->vbat_uvlo <= 1u && (unsigned)cfg->thermal_regulation <= 1u, "bad selection");

    ESP_RETURN_ON_ERROR(dev_lock(dev), TAG, "lock");
    esp_err_t err = update_reg(dev, BQ25628E_REG_CHARGER_CONTROL_3, BQ25628E_IBAT_PK_MASK | BQ25628E_VBAT_UVLO_MASK,
                               (uint16_t)(BQ25628E_FIELD_PREP(BQ25628E_IBAT_PK, cfg->ibat_peak_limit) |
                                          BQ25628E_FIELD_PREP(BQ25628E_VBAT_UVLO, cfg->vbat_uvlo)));
    if (err == ESP_OK) {
        err = set_flag8(dev, BQ25628E_REG_CHARGER_CONTROL_0, BQ25628E_EN_AUTO_IBATDIS_MASK,
                        cfg->auto_bat_discharge_on_ovp);
    }
    if (err == ESP_OK) {
        err = set_bits8(dev, BQ25628E_REG_CHARGER_CONTROL_1, BQ25628E_TREG_MASK, BQ25628E_TREG_SHIFT,
                        cfg->thermal_regulation);
    }
    dev_unlock(dev);
    return err;
}

esp_err_t bq25628e_get_protection_config(bq25628e_t *dev, bq25628e_protection_config_t *cfg)
{
    DEV_CHECK(dev);
    ARG_CHECK(cfg != NULL, "NULL config");
    uint8_t r[4];
    ESP_RETURN_ON_ERROR(bus_read(dev, BQ25628E_REG_CHARGER_CONTROL_0, r, sizeof(r)), TAG, "read"); /* 0x16..0x19 */
    cfg->auto_bat_discharge_on_ovp = BQ25628E_FIELD_GET(BQ25628E_EN_AUTO_IBATDIS, r[0]) != 0;
    cfg->thermal_regulation        = (bq25628e_treg_t)BQ25628E_FIELD_GET(BQ25628E_TREG, r[1]);
    cfg->ibat_peak_limit           = (bq25628e_ibat_pk_t)BQ25628E_FIELD_GET(BQ25628E_IBAT_PK, r[3]);
    cfg->vbat_uvlo                 = (bq25628e_vbat_uvlo_t)BQ25628E_FIELD_GET(BQ25628E_VBAT_UVLO, r[3]);
    return ESP_OK;
}

esp_err_t bq25628e_set_ibat_peak_limit(bq25628e_t *dev, bq25628e_ibat_pk_t sel)
{
    DEV_CHECK(dev);
    ARG_CHECK(sel == BQ25628E_IBAT_PK_6A || sel == BQ25628E_IBAT_PK_12A, "IBAT_PK codes 00/01 are reserved");
    return set_bits8(dev, BQ25628E_REG_CHARGER_CONTROL_3, BQ25628E_IBAT_PK_MASK, BQ25628E_IBAT_PK_SHIFT, sel);
}

esp_err_t bq25628e_set_vbat_uvlo(bq25628e_t *dev, bq25628e_vbat_uvlo_t sel)
{
    DEV_CHECK(dev);
    ARG_CHECK((unsigned)sel <= 1u, "bad VBAT_UVLO");
    return set_bits8(dev, BQ25628E_REG_CHARGER_CONTROL_3, BQ25628E_VBAT_UVLO_MASK, BQ25628E_VBAT_UVLO_SHIFT, sel);
}

esp_err_t bq25628e_set_auto_bat_discharge(bq25628e_t *dev, bool enable)
{
    DEV_CHECK(dev);
    return set_flag8(dev, BQ25628E_REG_CHARGER_CONTROL_0, BQ25628E_EN_AUTO_IBATDIS_MASK, enable);
}

esp_err_t bq25628e_set_force_bat_discharge(bq25628e_t *dev, bool enable)
{
    DEV_CHECK(dev);
    return set_flag8(dev, BQ25628E_REG_CHARGER_CONTROL_0, BQ25628E_FORCE_IBATDIS_MASK, enable);
}

esp_err_t bq25628e_set_force_pmid_discharge(bq25628e_t *dev, bool enable)
{
    DEV_CHECK(dev);
    return set_flag8(dev, BQ25628E_REG_CHARGER_CONTROL_0, BQ25628E_FORCE_PMID_DIS_MASK, enable);
}

esp_err_t bq25628e_set_thermal_regulation(bq25628e_t *dev, bq25628e_treg_t sel)
{
    DEV_CHECK(dev);
    ARG_CHECK((unsigned)sel <= 1u, "bad TREG");
    return set_bits8(dev, BQ25628E_REG_CHARGER_CONTROL_1, BQ25628E_TREG_MASK, BQ25628E_TREG_SHIFT, sel);
}

esp_err_t bq25628e_set_converter_frequency(bq25628e_t *dev, bq25628e_conv_freq_t sel)
{
    DEV_CHECK(dev);
    ARG_CHECK((unsigned)sel <= 2u, "SET_CONV_FREQ code 11 is reserved");
    return set_bits8(dev, BQ25628E_REG_CHARGER_CONTROL_1, BQ25628E_SET_CONV_FREQ_MASK, BQ25628E_SET_CONV_FREQ_SHIFT,
                     sel);
}

esp_err_t bq25628e_set_converter_drive_strength(bq25628e_t *dev, bq25628e_conv_strength_t sel)
{
    DEV_CHECK(dev);
    ARG_CHECK(sel == BQ25628E_CONV_STRENGTH_WEAK || sel == BQ25628E_CONV_STRENGTH_NORMAL ||
              sel == BQ25628E_CONV_STRENGTH_STRONG, "SET_CONV_STRN code 10 is reserved");
    return set_bits8(dev, BQ25628E_REG_CHARGER_CONTROL_1, BQ25628E_SET_CONV_STRN_MASK, BQ25628E_SET_CONV_STRN_SHIFT,
                     sel);
}

esp_err_t bq25628e_set_pfm_disable(bq25628e_t *dev, bool disable)
{
    DEV_CHECK(dev);
    return set_flag8(dev, BQ25628E_REG_CHARGER_CONTROL_2, BQ25628E_PFM_FWD_DIS_MASK, disable);
}

esp_err_t bq25628e_set_stat_pin_disable(bq25628e_t *dev, bool disable)
{
    DEV_CHECK(dev);
    return set_flag8(dev, BQ25628E_REG_CHARGE_TIMER_CONTROL, BQ25628E_DIS_STAT_MASK, disable);
}

/* ========================================================================== */
/* Watchdog / device management                                               */
/* ========================================================================== */

esp_err_t bq25628e_set_watchdog(bq25628e_t *dev, bq25628e_watchdog_t sel)
{
    DEV_CHECK(dev);
    ARG_CHECK((unsigned)sel <= 3u, "bad WATCHDOG");
    return set_bits8(dev, BQ25628E_REG_CHARGER_CONTROL_0, BQ25628E_WATCHDOG_MASK, BQ25628E_WATCHDOG_SHIFT, sel);
}

esp_err_t bq25628e_get_watchdog(bq25628e_t *dev, bq25628e_watchdog_t *sel)
{
    DEV_CHECK(dev);
    ARG_CHECK(sel != NULL, "NULL out");
    uint8_t v;
    ESP_RETURN_ON_ERROR(rd8(dev, BQ25628E_REG_CHARGER_CONTROL_0, &v), TAG, "read REG0x16");
    *sel = (bq25628e_watchdog_t)BQ25628E_FIELD_GET(BQ25628E_WATCHDOG, v);
    return ESP_OK;
}

esp_err_t bq25628e_kick_watchdog(bq25628e_t *dev)
{
    DEV_CHECK(dev);
    return set_flag8(dev, BQ25628E_REG_CHARGER_CONTROL_0, BQ25628E_WD_RST_MASK, true);
}

esp_err_t bq25628e_register_reset(bq25628e_t *dev)
{
    DEV_CHECK(dev);
    ESP_RETURN_ON_ERROR(set_flag8(dev, BQ25628E_REG_CHARGER_CONTROL_1, BQ25628E_REG_RST_MASK, true), TAG,
                        "REG_RST write");
    for (unsigned i = 0; i < REG_RST_POLL_COUNT; i++) {
        uint8_t v;
        ESP_RETURN_ON_ERROR(rd8(dev, BQ25628E_REG_CHARGER_CONTROL_1, &v), TAG, "REG_RST poll");
        if ((v & BQ25628E_REG_RST_MASK) == 0) {
            return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(REG_RST_POLL_INTERVAL_MS) ? pdMS_TO_TICKS(REG_RST_POLL_INTERVAL_MS) : 1);
    }
    ESP_LOGE(TAG, "REG_RST did not self-clear");
    return ESP_ERR_TIMEOUT;
}

esp_err_t bq25628e_check_device_id(bq25628e_t *dev, uint8_t *part_number, uint8_t *revision)
{
    DEV_CHECK(dev);
    uint8_t v;
    ESP_RETURN_ON_ERROR(rd8(dev, BQ25628E_REG_PART_INFORMATION, &v), TAG, "read part information");
    dev->part_number     = (uint8_t)BQ25628E_FIELD_GET(BQ25628E_PN, v);
    dev->device_revision = (uint8_t)BQ25628E_FIELD_GET(BQ25628E_DEV_REV, v);
    if (part_number) {
        *part_number = dev->part_number;
    }
    if (revision) {
        *revision = dev->device_revision;
    }
    if (dev->part_number != BQ25628E_PART_NUMBER) {
        ESP_LOGE(TAG, "REG0x38=0x%02X: PN=%u, expected %u (BQ25628E)", v, dev->part_number,
                 (unsigned)BQ25628E_PART_NUMBER);
        return ESP_ERR_NOT_FOUND;
    }
    return ESP_OK;
}

esp_err_t bq25628e_read_device_config(bq25628e_t *dev, bq25628e_device_config_t *cfg)
{
    DEV_CHECK(dev);
    ARG_CHECK(cfg != NULL, "NULL config");
    memset(cfg, 0, sizeof(*cfg));
    uint8_t r[9], m[5], pi;
    ESP_RETURN_ON_ERROR(dev_lock(dev), TAG, "lock");
    esp_err_t err = bq25628e_get_charging_config(dev, &cfg->charge);
    if (err == ESP_OK) {
        err = bq25628e_get_input_config(dev, &cfg->input);
    }
    if (err == ESP_OK) {
        err = bq25628e_get_protection_config(dev, &cfg->protection);
    }
    if (err == ESP_OK) {
        err = bq25628e_get_adc_config(dev, &cfg->adc);
    }
    if (err == ESP_OK) {
        err = bus_read(dev, BQ25628E_REG_CHARGE_CONTROL, r, sizeof(r));         /* 0x14..0x1C */
    }
    if (err == ESP_OK) {
        err = bus_read(dev, BQ25628E_REG_CHARGER_MASK_0, m, 3);                /* 0x23..0x25 */
    }
    if (err == ESP_OK) {
        err = rd8(dev, BQ25628E_REG_PART_INFORMATION, &pi);
    }
    dev_unlock(dev);
    ESP_RETURN_ON_ERROR(err, TAG, "read device config");

    const uint8_t cc = r[0], tc = r[1], c0 = r[2], c1 = r[3], c2 = r[4];
    cfg->watchdog              = (bq25628e_watchdog_t)BQ25628E_FIELD_GET(BQ25628E_WATCHDOG, c0);
    cfg->hiz_enabled           = BQ25628E_FIELD_GET(BQ25628E_EN_HIZ, c0) != 0;
    cfg->force_bat_discharge   = BQ25628E_FIELD_GET(BQ25628E_FORCE_IBATDIS, c0) != 0;
    cfg->force_pmid_discharge  = BQ25628E_FIELD_GET(BQ25628E_FORCE_PMID_DIS, c0) != 0;
    cfg->q4_full_on            = BQ25628E_FIELD_GET(BQ25628E_Q4_FULLON, cc) != 0;
    cfg->stat_pin_disabled     = BQ25628E_FIELD_GET(BQ25628E_DIS_STAT, tc) != 0;
    cfg->conv_freq             = (bq25628e_conv_freq_t)BQ25628E_FIELD_GET(BQ25628E_SET_CONV_FREQ, c1);
    cfg->conv_strength         = (uint8_t)BQ25628E_FIELD_GET(BQ25628E_SET_CONV_STRN, c1);
    cfg->pfm_disabled          = BQ25628E_FIELD_GET(BQ25628E_PFM_FWD_DIS, c2) != 0;
    cfg->batfet_ctrl_with_vbus = BQ25628E_FIELD_GET(BQ25628E_BATFET_CTRL_WVBUS, c2) != 0;
    cfg->batfet_delay          = (bq25628e_batfet_delay_t)BQ25628E_FIELD_GET(BQ25628E_BATFET_DLY, c2);
    cfg->batfet_mode           = (bq25628e_batfet_mode_t)BQ25628E_FIELD_GET(BQ25628E_BATFET_CTRL, c2);
    cfg->interrupt_mask        = (uint32_t)(m[0] & BQ25628E_FLAG0_VALID_BITS) |
                                 ((uint32_t)(m[1] & BQ25628E_FLAG1_VALID_BITS) << 8) |
                                 ((uint32_t)(m[2] & BQ25628E_FAULT_FLAG0_VALID_BITS) << 16);
    cfg->part_number           = (uint8_t)BQ25628E_FIELD_GET(BQ25628E_PN, pi);
    cfg->device_revision       = (uint8_t)BQ25628E_FIELD_GET(BQ25628E_DEV_REV, pi);
    return ESP_OK;
}

/* ========================================================================== */
/* ADC                                                                        */
/* ========================================================================== */

uint32_t bq25628e_adc_conversion_time_us(bq25628e_adc_resolution_t res)
{
    switch (res) {
    case BQ25628E_ADC_RES_12BIT: return 30000u;
    case BQ25628E_ADC_RES_11BIT: return 15000u;
    case BQ25628E_ADC_RES_10BIT: return 7500u;
    case BQ25628E_ADC_RES_9BIT:  return 3750u;
    default:                     return 30000u;
    }
}

esp_err_t bq25628e_configure_adc(bq25628e_t *dev, const bq25628e_adc_config_t *cfg)
{
    DEV_CHECK(dev);
    ARG_CHECK(cfg != NULL, "NULL config");
    ARG_CHECK((unsigned)cfg->mode <= 1u && (unsigned)cfg->resolution <= 3u && (unsigned)cfg->avg_init <= 1u,
              "bad ADC selection");

    ESP_RETURN_ON_ERROR(dev_lock(dev), TAG, "lock");
    /* Channels first, so a one-shot started below converts the right set. */
    esp_err_t err = update_reg(dev, BQ25628E_REG_ADC_FUNCTION_DISABLE_0, BQ25628E_REG_ADC_FUNCTION_DISABLE_0_WMASK,
                               (uint16_t)(uint8_t)~cfg->channels);
    if (err == ESP_OK) {
        err = update_reg(dev, BQ25628E_REG_ADC_CONTROL,
                         BQ25628E_ADC_EN_MASK | BQ25628E_ADC_RATE_MASK | BQ25628E_ADC_SAMPLE_MASK |
                         BQ25628E_ADC_AVG_MASK | BQ25628E_ADC_AVG_INIT_MASK,
                         (uint16_t)(BQ25628E_FIELD_PREP(BQ25628E_ADC_EN, cfg->enable ? 1 : 0) |
                                    BQ25628E_FIELD_PREP(BQ25628E_ADC_RATE, cfg->mode) |
                                    BQ25628E_FIELD_PREP(BQ25628E_ADC_SAMPLE, cfg->resolution) |
                                    BQ25628E_FIELD_PREP(BQ25628E_ADC_AVG, cfg->averaging ? 1 : 0) |
                                    BQ25628E_FIELD_PREP(BQ25628E_ADC_AVG_INIT, cfg->avg_init)));
    }
    if (err == ESP_OK && cfg->enable && cfg->mode == BQ25628E_ADC_MODE_CONTINUOUS) {
        uint8_t v = 0;
        err = rd8(dev, BQ25628E_REG_ADC_CONTROL, &v);
        if (err == ESP_OK && !(v & BQ25628E_ADC_EN_MASK)) {
            ESP_LOGW(TAG, "ADC_EN refused by IC (needs VBUS > VPOORSRC or VBAT > VBAT_LOWV; suspended in HIZ)");
            err = ESP_ERR_INVALID_STATE;
        }
    }
    dev_unlock(dev);
    return err;
}

esp_err_t bq25628e_get_adc_config(bq25628e_t *dev, bq25628e_adc_config_t *cfg)
{
    DEV_CHECK(dev);
    ARG_CHECK(cfg != NULL, "NULL config");
    uint8_t r[2];
    ESP_RETURN_ON_ERROR(bus_read(dev, BQ25628E_REG_ADC_CONTROL, r, sizeof(r)), TAG, "read ADC config");
    cfg->enable     = BQ25628E_FIELD_GET(BQ25628E_ADC_EN, r[0]) != 0;
    cfg->mode       = (bq25628e_adc_mode_t)BQ25628E_FIELD_GET(BQ25628E_ADC_RATE, r[0]);
    cfg->resolution = (bq25628e_adc_resolution_t)BQ25628E_FIELD_GET(BQ25628E_ADC_SAMPLE, r[0]);
    cfg->averaging  = BQ25628E_FIELD_GET(BQ25628E_ADC_AVG, r[0]) != 0;
    cfg->avg_init   = (bq25628e_adc_avg_init_t)BQ25628E_FIELD_GET(BQ25628E_ADC_AVG_INIT, r[0]);
    cfg->channels   = (uint8_t)~r[1];
    return ESP_OK;
}

esp_err_t bq25628e_set_adc_enable(bq25628e_t *dev, bool enable)
{
    DEV_CHECK(dev);
    return set_flag8(dev, BQ25628E_REG_ADC_CONTROL, BQ25628E_ADC_EN_MASK, enable);
}

esp_err_t bq25628e_set_adc_channels(bq25628e_t *dev, uint8_t enabled_channels)
{
    DEV_CHECK(dev);
    return update_reg(dev, BQ25628E_REG_ADC_FUNCTION_DISABLE_0, BQ25628E_REG_ADC_FUNCTION_DISABLE_0_WMASK,
                      (uint16_t)(uint8_t)~enabled_channels);
}

static unsigned popcount8(uint8_t v)
{
    unsigned n = 0;
    while (v) {
        n += v & 1u;
        v >>= 1;
    }
    return n;
}

esp_err_t bq25628e_adc_oneshot(bq25628e_t *dev, uint32_t timeout_ms)
{
    DEV_CHECK(dev);
    uint8_t ctl[2];
    uint8_t flag0 = 0;

    ESP_RETURN_ON_ERROR(dev_lock(dev), TAG, "lock");
    esp_err_t err = bus_read(dev, BQ25628E_REG_ADC_CONTROL, ctl, sizeof(ctl));
    if (err == ESP_OK) {
        /* Clear the hardware flag register so a new ADC_DONE is detectable;
         * anything already pending is preserved in the driver copy. */
        err = rd8(dev, BQ25628E_REG_CHARGER_FLAG_0, &flag0);
    }
    if (err == ESP_OK) {
        err = update_reg(dev, BQ25628E_REG_ADC_CONTROL, BQ25628E_ADC_EN_MASK | BQ25628E_ADC_RATE_MASK,
                         BQ25628E_ADC_EN_MASK | BQ25628E_ADC_RATE_MASK);
    }
    dev_unlock(dev);
    ESP_RETURN_ON_ERROR(err, TAG, "one-shot start");

    const bq25628e_adc_resolution_t res =
        (bq25628e_adc_resolution_t)BQ25628E_FIELD_GET(BQ25628E_ADC_SAMPLE, ctl[0]);
    const unsigned n = popcount8((uint8_t)~ctl[1]);
    const uint32_t conv_us = bq25628e_adc_conversion_time_us(res);
    if (timeout_ms == 0) {
        timeout_ms = (uint32_t)((2u * (n ? n : 1u) * conv_us) / 1000u) + ADC_TIMEOUT_MARGIN_MS;
    }
    uint32_t poll_ms = conv_us / 2000u;
    if (poll_ms < ADC_POLL_MIN_MS) {
        poll_ms = ADC_POLL_MIN_MS;
    }
    TickType_t poll_ticks = pdMS_TO_TICKS(poll_ms);
    if (poll_ticks == 0) {
        poll_ticks = 1;
    }

    const int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    while (true) {
        vTaskDelay(poll_ticks);
        uint8_t adc_ctl = 0, st0 = 0;
        ESP_RETURN_ON_ERROR(rd8(dev, BQ25628E_REG_ADC_CONTROL, &adc_ctl), TAG, "poll ADC_EN");
        ESP_RETURN_ON_ERROR(rd8(dev, BQ25628E_REG_CHARGER_FLAG_0, &flag0), TAG, "poll flags");
        if (flag0 & (uint8_t)BQ25628E_EVT_ADC_DONE) {
            return ESP_OK;
        }
        if (!(adc_ctl & BQ25628E_ADC_EN_MASK)) {
            /* ADC_EN cleared: either done (flag consumed by another reader) or refused. */
            ESP_RETURN_ON_ERROR(rd8(dev, BQ25628E_REG_CHARGER_STATUS_0, &st0), TAG, "poll status");
            if (st0 & BQ25628E_ADC_DONE_STAT_MASK) {
                return ESP_OK;
            }
            ESP_LOGW(TAG, "one-shot refused: ADC_EN cleared without ADC_DONE");
            return ESP_ERR_INVALID_STATE;
        }
        if (esp_timer_get_time() >= deadline) {
            ESP_LOGE(TAG, "one-shot conversion timeout (%u ms)", (unsigned)timeout_ms);
            return ESP_ERR_TIMEOUT;
        }
    }
}

/** Decode ADC results from a burst starting at REG0x26. */
static void decode_telemetry(const uint8_t *blk, size_t len, uint8_t channels, bq25628e_telemetry_t *t)
{
    memset(t, 0, sizeof(*t));
    t->requested_channels = channels;
    t->adc_enabled  = BQ25628E_FIELD_GET(BQ25628E_ADC_EN, blk[0]) != 0;
    t->adc_one_shot = BQ25628E_FIELD_GET(BQ25628E_ADC_RATE, blk[0]) != 0;
    const uint8_t enabled = (uint8_t)~blk[1];

    for (size_t i = 0; i < BQ25628E_ADC_CH_COUNT; i++) {
        const adc_map_t *m = &s_adc_map[i];
        const size_t off = (size_t)(m->reg - BQ25628E_REG_ADC_CONTROL);
        if (!(channels & m->ch) || off + 1u >= len) {
            continue;
        }
        const uint16_t raw = (uint16_t)(blk[off] | ((uint16_t)blk[off + 1u] << 8));
        bool ok = (enabled & m->ch) != 0;
        switch (m->ch) {
        case BQ25628E_ADC_CH_IBUS:
            t->input_current_ma = sign_extend(BQ25628E_FIELD_GET(BQ25628E_IBUS_ADC, raw), BQ25628E_IBUS_ADC_BITS) *
                                  IBUS_LSB_MA;
            break;
        case BQ25628E_ADC_CH_IBAT:
            if (raw == BQ25628E_IBAT_ADC_ABORTED_RAW) {
                t->ibat_aborted = true;
                ok = false;
            } else {
                t->battery_current_ma =
                    sign_extend(BQ25628E_FIELD_GET(BQ25628E_IBAT_ADC, raw), BQ25628E_IBAT_ADC_BITS) * IBAT_LSB_MA;
            }
            break;
        case BQ25628E_ADC_CH_VBUS:
            t->input_voltage_mv = (BQ25628E_FIELD_GET(BQ25628E_VBUS_ADC, raw) * VBUS_LSB_MV_X100 + 50u) / 100u;
            break;
        case BQ25628E_ADC_CH_VPMID:
            t->pmid_voltage_mv = (BQ25628E_FIELD_GET(BQ25628E_VPMID_ADC, raw) * VBUS_LSB_MV_X100 + 50u) / 100u;
            break;
        case BQ25628E_ADC_CH_VBAT:
            t->battery_voltage_mv = (BQ25628E_FIELD_GET(BQ25628E_VBAT_ADC, raw) * VBAT_LSB_MV_X100 + 50u) / 100u;
            break;
        case BQ25628E_ADC_CH_VSYS:
            t->system_voltage_mv = (BQ25628E_FIELD_GET(BQ25628E_VSYS_ADC, raw) * VBAT_LSB_MV_X100 + 50u) / 100u;
            break;
        case BQ25628E_ADC_CH_TS:
            t->ts_percent_x100 = (BQ25628E_FIELD_GET(BQ25628E_TS_ADC, raw) * TS_LSB_PCT_X10000 + 50u) / 100u;
            break;
        case BQ25628E_ADC_CH_TDIE:
            t->die_temp_c_x10 = sign_extend(BQ25628E_FIELD_GET(BQ25628E_TDIE_ADC, raw), BQ25628E_TDIE_ADC_BITS) *
                                TDIE_LSB_C_X10;
            break;
        default:
            ok = false;
            break;
        }
        if (ok) {
            t->valid_channels |= m->ch;
        }
    }
}

esp_err_t bq25628e_read_adc_channels(bq25628e_t *dev, uint8_t channels, bq25628e_telemetry_t *tel)
{
    DEV_CHECK(dev);
    ARG_CHECK(tel != NULL && channels != 0, "bad arguments");
    uint8_t last_reg = BQ25628E_REG_ADC_FUNCTION_DISABLE_0;
    for (size_t i = 0; i < BQ25628E_ADC_CH_COUNT; i++) {
        if ((channels & s_adc_map[i].ch) && s_adc_map[i].reg > last_reg) {
            last_reg = s_adc_map[i].reg;
        }
    }
    /* One burst: ADC_CONTROL, ADC_FUNCTION_DISABLE and the results (<= 18 bytes). */
    uint8_t blk[BQ25628E_REG_TDIE_ADC + 2u - BQ25628E_REG_ADC_CONTROL];
    const size_t len = (size_t)(last_reg + 2u - BQ25628E_REG_ADC_CONTROL);
    ESP_RETURN_ON_ERROR(bus_read(dev, BQ25628E_REG_ADC_CONTROL, blk, len), TAG, "ADC burst read");
    decode_telemetry(blk, len, channels, tel);
    return ESP_OK;
}

esp_err_t bq25628e_read_telemetry(bq25628e_t *dev, bq25628e_telemetry_t *tel)
{
    return bq25628e_read_adc_channels(dev, BQ25628E_ADC_CH_ALL, tel);
}

esp_err_t bq25628e_read_input_power(bq25628e_t *dev, bq25628e_input_power_t *p)
{
    DEV_CHECK(dev);
    ARG_CHECK(p != NULL, "NULL out");
    bq25628e_telemetry_t t;
    ESP_RETURN_ON_ERROR(bq25628e_read_adc_channels(dev, BQ25628E_ADC_CH_VBUS | BQ25628E_ADC_CH_IBUS, &t), TAG,
                        "read VBUS/IBUS");
    const uint8_t need = BQ25628E_ADC_CH_VBUS | BQ25628E_ADC_CH_IBUS;
    p->vbus_mv  = t.input_voltage_mv;
    p->ibus_ma  = t.input_current_ma;
    p->power_mw = (int32_t)(((int64_t)t.input_voltage_mv * t.input_current_ma) / 1000);
    p->valid    = (t.valid_channels & need) == need;
    return ESP_OK;
}

/** Read one channel and return ESP_ERR_INVALID_STATE if it is disabled. */
static esp_err_t read_one(bq25628e_t *dev, uint8_t ch, bq25628e_telemetry_t *t)
{
    ESP_RETURN_ON_ERROR(bq25628e_read_adc_channels(dev, ch, t), TAG, "ADC read");
    if (t->ibat_aborted) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    if (!(t->valid_channels & ch)) {
        ESP_LOGW(TAG, "ADC channel 0x%02X is disabled", ch);
        return ESP_ERR_INVALID_STATE;
    }
    return ESP_OK;
}

esp_err_t bq25628e_read_ibus_ma(bq25628e_t *dev, int32_t *ma)
{
    DEV_CHECK(dev);
    ARG_CHECK(ma != NULL, "NULL out");
    bq25628e_telemetry_t t;
    ESP_RETURN_ON_ERROR(read_one(dev, BQ25628E_ADC_CH_IBUS, &t), TAG, "IBUS");
    *ma = t.input_current_ma;
    return ESP_OK;
}

esp_err_t bq25628e_read_ibat_ma(bq25628e_t *dev, int32_t *ma)
{
    DEV_CHECK(dev);
    ARG_CHECK(ma != NULL, "NULL out");
    bq25628e_telemetry_t t;
    ESP_RETURN_ON_ERROR(read_one(dev, BQ25628E_ADC_CH_IBAT, &t), TAG, "IBAT");
    *ma = t.battery_current_ma;
    return ESP_OK;
}

esp_err_t bq25628e_read_vbus_mv(bq25628e_t *dev, uint32_t *mv)
{
    DEV_CHECK(dev);
    ARG_CHECK(mv != NULL, "NULL out");
    bq25628e_telemetry_t t;
    ESP_RETURN_ON_ERROR(read_one(dev, BQ25628E_ADC_CH_VBUS, &t), TAG, "VBUS");
    *mv = t.input_voltage_mv;
    return ESP_OK;
}

esp_err_t bq25628e_read_vpmid_mv(bq25628e_t *dev, uint32_t *mv)
{
    DEV_CHECK(dev);
    ARG_CHECK(mv != NULL, "NULL out");
    bq25628e_telemetry_t t;
    ESP_RETURN_ON_ERROR(read_one(dev, BQ25628E_ADC_CH_VPMID, &t), TAG, "VPMID");
    *mv = t.pmid_voltage_mv;
    return ESP_OK;
}

esp_err_t bq25628e_read_vbat_mv(bq25628e_t *dev, uint32_t *mv)
{
    DEV_CHECK(dev);
    ARG_CHECK(mv != NULL, "NULL out");
    bq25628e_telemetry_t t;
    ESP_RETURN_ON_ERROR(read_one(dev, BQ25628E_ADC_CH_VBAT, &t), TAG, "VBAT");
    *mv = t.battery_voltage_mv;
    return ESP_OK;
}

esp_err_t bq25628e_read_vsys_mv(bq25628e_t *dev, uint32_t *mv)
{
    DEV_CHECK(dev);
    ARG_CHECK(mv != NULL, "NULL out");
    bq25628e_telemetry_t t;
    ESP_RETURN_ON_ERROR(read_one(dev, BQ25628E_ADC_CH_VSYS, &t), TAG, "VSYS");
    *mv = t.system_voltage_mv;
    return ESP_OK;
}

esp_err_t bq25628e_read_ts_percent_x100(bq25628e_t *dev, uint32_t *pct_x100)
{
    DEV_CHECK(dev);
    ARG_CHECK(pct_x100 != NULL, "NULL out");
    bq25628e_telemetry_t t;
    ESP_RETURN_ON_ERROR(read_one(dev, BQ25628E_ADC_CH_TS, &t), TAG, "TS");
    *pct_x100 = t.ts_percent_x100;
    return ESP_OK;
}

esp_err_t bq25628e_read_die_temp_c_x10(bq25628e_t *dev, int32_t *c_x10)
{
    DEV_CHECK(dev);
    ARG_CHECK(c_x10 != NULL, "NULL out");
    bq25628e_telemetry_t t;
    ESP_RETURN_ON_ERROR(read_one(dev, BQ25628E_ADC_CH_TDIE, &t), TAG, "TDIE");
    *c_x10 = t.die_temp_c_x10;
    return ESP_OK;
}

/* ========================================================================== */
/* Thermistor                                                                 */
/* ========================================================================== */

esp_err_t bq25628e_configure_ts(bq25628e_t *dev, const bq25628e_ts_config_t *cfg)
{
    DEV_CHECK(dev);
    ARG_CHECK(cfg != NULL, "NULL config");
    ESP_RETURN_ON_ERROR(validate_ts_config(cfg), TAG, "TS config");
    ESP_RETURN_ON_ERROR(dev_lock(dev), TAG, "lock");
    const esp_err_t err = apply_ts_config_locked(dev, cfg);
    dev_unlock(dev);
    return err;
}

esp_err_t bq25628e_get_ts_config(bq25628e_t *dev, bq25628e_ts_config_t *cfg)
{
    DEV_CHECK(dev);
    ARG_CHECK(cfg != NULL, "NULL config");
    uint8_t r[9];
    ESP_RETURN_ON_ERROR(bus_read(dev, BQ25628E_REG_CHARGE_CONTROL, r, sizeof(r)), TAG, "read TS config");
    decode_ts_config(r, cfg);
    return ESP_OK;
}

esp_err_t bq25628e_set_ts_ignore(bq25628e_t *dev, bool ignore)
{
    DEV_CHECK(dev);
    return set_flag8(dev, BQ25628E_REG_NTC_CONTROL_0, BQ25628E_TS_IGNORE_MASK, ignore);
}

esp_err_t bq25628e_get_ts_thresholds(bq25628e_ts_th123_t th123, bq25628e_ts_th456_t th456,
                                     bq25628e_ts_thresholds_t *o)
{
    ARG_CHECK(o != NULL && (unsigned)th123 <= 7u && (unsigned)th456 <= 7u, "bad arguments");
    /* Typical values from Section 7.5 "THERMISTOR COMPARATORS", in % x10. */
    const unsigned a = (unsigned)th123, b = (unsigned)th456;

    /* TH1 */
    if (a == 4 || a == 5 || a == 6) {
        o->cold_pct_x10 = 755; o->cold_exit_pct_x10 = 744; o->th1_c = -5;
    } else {
        o->cold_pct_x10 = 733; o->cold_exit_pct_x10 = 722; o->th1_c = 0;
    }
    /* TH2 */
    if (a == 0 || a == 4) {
        o->cool_pct_x10 = 711; o->cool_exit_pct_x10 = 698; o->th2_c = 5;
    } else if (a == 2) {
        o->cool_pct_x10 = 655; o->cool_exit_pct_x10 = 642; o->th2_c = 15;
    } else if (a == 3) {
        o->cool_pct_x10 = 624; o->cool_exit_pct_x10 = 611; o->th2_c = 20;
    } else { /* 1, 5, 6, 7 */
        o->cool_pct_x10 = 684; o->cool_exit_pct_x10 = 671; o->th2_c = 10;
    }
    /* TH3 */
    if (a == 0 || a == 1 || a == 4 || a == 5) {
        o->precool_pct_x10 = 655; o->precool_exit_pct_x10 = 642; o->th3_c = 15;
    } else {
        o->precool_pct_x10 = 624; o->precool_exit_pct_x10 = 611; o->th3_c = 20;
    }
    /* TH4 */
    if (b == 3 || b == 6 || b == 7) {
        o->prewarm_pct_x10 = 484; o->prewarm_exit_pct_x10 = 497; o->th4_c = 40;
    } else {
        o->prewarm_pct_x10 = 520; o->prewarm_exit_pct_x10 = 538; o->th4_c = 35;
    }
    /* TH5 */
    if (b == 0 || b == 4) {
        o->warm_pct_x10 = 484; o->warm_exit_pct_x10 = 497; o->th5_c = 40;
    } else if (b == 2 || b == 7) {
        o->warm_pct_x10 = 412; o->warm_exit_pct_x10 = 425; o->th5_c = 50;
    } else if (b == 3) {
        o->warm_pct_x10 = 377; o->warm_exit_pct_x10 = 390; o->th5_c = 55;
    } else { /* 1, 5, 6 */
        o->warm_pct_x10 = 448; o->warm_exit_pct_x10 = 461; o->th5_c = 45;
    }
    /* TH6 */
    if (b == 4 || b == 5) {
        o->hot_pct_x10 = 412; o->hot_exit_pct_x10 = 425; o->th6_c = 50;
    } else {
        o->hot_pct_x10 = 344; o->hot_exit_pct_x10 = 357; o->th6_c = 60;
    }
    return ESP_OK;
}

esp_err_t bq25628e_ts_percent_to_ntc_ohm(uint32_t ts_percent_x100, uint32_t rt1_ohm, uint32_t rt2_ohm,
                                         uint32_t *ntc_ohm)
{
    ARG_CHECK(ntc_ohm != NULL && rt1_ohm != 0, "bad arguments");
    ARG_CHECK(ts_percent_x100 > 0 && ts_percent_x100 < 10000u, "TS reading outside 0..100 percent");
    /* Vts/Vbias = Rp / (RT1 + Rp)  =>  Rp = RT1 * x / (1 - x) */
    const uint64_t rp = ((uint64_t)rt1_ohm * ts_percent_x100) / (10000u - ts_percent_x100);
    if (rt2_ohm == 0) {
        ARG_CHECK(rp <= UINT32_MAX, "result overflow");
        *ntc_ohm = (uint32_t)rp;
        return ESP_OK;
    }
    /* Rp = RT2 || RNTC  =>  RNTC = Rp * RT2 / (RT2 - Rp) */
    ARG_CHECK(rp < rt2_ohm, "TS reading implies open thermistor");
    const uint64_t r = (rp * rt2_ohm) / ((uint64_t)rt2_ohm - rp);
    ARG_CHECK(r <= UINT32_MAX, "result overflow");
    *ntc_ohm = (uint32_t)r;
    return ESP_OK;
}

/* ========================================================================== */
/* Status, faults, flags, interrupts                                          */
/* ========================================================================== */

static void decode_faults(uint8_t f, bq25628e_faults_t *o)
{
    o->vbus_fault       = BQ25628E_FIELD_GET(BQ25628E_VBUS_FAULT_STAT, f) != 0;
    o->bat_fault        = BQ25628E_FIELD_GET(BQ25628E_BAT_FAULT_STAT, f) != 0;
    o->sys_fault        = BQ25628E_FIELD_GET(BQ25628E_SYS_FAULT_STAT, f) != 0;
    o->thermal_shutdown = BQ25628E_FIELD_GET(BQ25628E_TSHUT_STAT, f) != 0;
    o->ts_zone          = (bq25628e_ts_zone_t)BQ25628E_FIELD_GET(BQ25628E_TS_STAT, f);
    o->any = o->vbus_fault || o->bat_fault || o->sys_fault || o->thermal_shutdown ||
             o->ts_zone == BQ25628E_TS_ZONE_COLD || o->ts_zone == BQ25628E_TS_ZONE_HOT ||
             o->ts_zone == BQ25628E_TS_ZONE_BIAS_FAULT;
}

static void decode_status(const uint8_t r[3], bq25628e_status_t *s)
{
    memset(s, 0, sizeof(*s));
    s->raw[0] = r[0];
    s->raw[1] = r[1];
    s->raw[2] = r[2];
    s->adc_done             = BQ25628E_FIELD_GET(BQ25628E_ADC_DONE_STAT, r[0]) != 0;
    s->thermal_regulation   = BQ25628E_FIELD_GET(BQ25628E_TREG_STAT, r[0]) != 0;
    s->vsysmin_regulation   = BQ25628E_FIELD_GET(BQ25628E_VSYS_STAT, r[0]) != 0;
    s->iindpm_regulation    = BQ25628E_FIELD_GET(BQ25628E_IINDPM_STAT, r[0]) != 0;
    s->vindpm_regulation    = BQ25628E_FIELD_GET(BQ25628E_VINDPM_STAT, r[0]) != 0;
    s->safety_timer_expired = BQ25628E_FIELD_GET(BQ25628E_SAFETY_TMR_STAT, r[0]) != 0;
    s->watchdog_expired     = BQ25628E_FIELD_GET(BQ25628E_WD_STAT, r[0]) != 0;
    s->charge_state         = (bq25628e_charge_state_t)BQ25628E_FIELD_GET(BQ25628E_CHG_STAT, r[1]);
    s->vbus_status          = (uint8_t)BQ25628E_FIELD_GET(BQ25628E_VBUS_STAT, r[1]);
    s->vbus_present         = s->vbus_status != BQ25628E_VBUS_STAT_NONE;
    decode_faults(r[2], &s->faults);
}

/** Return and clear the driver's latched events. Caller holds the lock. */
static uint32_t take_events(bq25628e_t *dev)
{
    const uint32_t e = (uint32_t)dev->flag_cache[0] | ((uint32_t)dev->flag_cache[1] << 8) |
                       ((uint32_t)dev->flag_cache[2] << 16);
    memset(dev->flag_cache, 0, sizeof(dev->flag_cache));
    return e;
}

esp_err_t bq25628e_read_status(bq25628e_t *dev, bq25628e_status_t *status)
{
    DEV_CHECK(dev);
    ARG_CHECK(status != NULL, "NULL out");
    uint8_t r[3];
    ESP_RETURN_ON_ERROR(bus_read(dev, BQ25628E_REG_CHARGER_STATUS_0, r, sizeof(r)), TAG, "read status");
    decode_status(r, status);
    return ESP_OK;
}

esp_err_t bq25628e_read_faults(bq25628e_t *dev, bq25628e_faults_t *faults)
{
    DEV_CHECK(dev);
    ARG_CHECK(faults != NULL, "NULL out");
    uint8_t f;
    ESP_RETURN_ON_ERROR(rd8(dev, BQ25628E_REG_FAULT_STATUS_0, &f), TAG, "read faults");
    decode_faults(f, faults);
    return ESP_OK;
}

esp_err_t bq25628e_read_flags(bq25628e_t *dev, uint32_t *events)
{
    DEV_CHECK(dev);
    ARG_CHECK(events != NULL, "NULL out");
    uint8_t r[FLAG_COUNT];
    ESP_RETURN_ON_ERROR(dev_lock(dev), TAG, "lock");
    const esp_err_t err = bus_read(dev, FLAG_FIRST, r, sizeof(r)); /* latches into flag_cache */
    if (err == ESP_OK) {
        *events = take_events(dev);
    }
    dev_unlock(dev);
    return err;
}

esp_err_t bq25628e_clear_flags(bq25628e_t *dev)
{
    uint32_t discard;
    return bq25628e_read_flags(dev, &discard);
}

esp_err_t bq25628e_service_interrupt(bq25628e_t *dev, bq25628e_irq_info_t *info)
{
    DEV_CHECK(dev);
    ARG_CHECK(info != NULL, "NULL out");
    uint8_t r[6]; /* 0x1D..0x22: status then flags, one consistent snapshot */
    ESP_RETURN_ON_ERROR(dev_lock(dev), TAG, "lock");
    const esp_err_t err = bus_read(dev, BQ25628E_REG_CHARGER_STATUS_0, r, sizeof(r));
    if (err == ESP_OK) {
        info->events = take_events(dev);
        decode_status(r, &info->status);
    }
    dev_unlock(dev);
    return err;
}

esp_err_t bq25628e_set_interrupt_mask(bq25628e_t *dev, uint32_t masked_events)
{
    DEV_CHECK(dev);
    ARG_CHECK((masked_events & ~(uint32_t)BQ25628E_EVT_ALL) == 0, "unknown event bits");
    ESP_RETURN_ON_ERROR(dev_lock(dev), TAG, "lock");
    esp_err_t err = update_reg(dev, BQ25628E_REG_CHARGER_MASK_0, BQ25628E_FLAG0_VALID_BITS,
                               (uint16_t)(masked_events & 0xFFu));
    if (err == ESP_OK) {
        err = update_reg(dev, BQ25628E_REG_CHARGER_MASK_1, BQ25628E_FLAG1_VALID_BITS,
                         (uint16_t)((masked_events >> 8) & 0xFFu));
    }
    if (err == ESP_OK) {
        err = update_reg(dev, BQ25628E_REG_FAULT_MASK_0, BQ25628E_FAULT_FLAG0_VALID_BITS,
                         (uint16_t)((masked_events >> 16) & 0xFFu));
    }
    dev_unlock(dev);
    return err;
}

esp_err_t bq25628e_get_interrupt_mask(bq25628e_t *dev, uint32_t *masked_events)
{
    DEV_CHECK(dev);
    ARG_CHECK(masked_events != NULL, "NULL out");
    uint8_t m[3];
    ESP_RETURN_ON_ERROR(bus_read(dev, BQ25628E_REG_CHARGER_MASK_0, m, sizeof(m)), TAG, "read masks");
    *masked_events = (uint32_t)(m[0] & BQ25628E_FLAG0_VALID_BITS) |
                     ((uint32_t)(m[1] & BQ25628E_FLAG1_VALID_BITS) << 8) |
                     ((uint32_t)(m[2] & BQ25628E_FAULT_FLAG0_VALID_BITS) << 16);
    return ESP_OK;
}

const char *bq25628e_charge_state_str(bq25628e_charge_state_t s)
{
    switch (s) {
    case BQ25628E_CHG_STATE_NOT_CHARGING: return "not charging/terminated";
    case BQ25628E_CHG_STATE_CC:           return "CC (trickle/pre/fast)";
    case BQ25628E_CHG_STATE_CV:           return "CV (taper)";
    case BQ25628E_CHG_STATE_TOPOFF:       return "top-off";
    default:                              return "invalid";
    }
}

const char *bq25628e_ts_zone_str(bq25628e_ts_zone_t z)
{
    switch (z) {
    case BQ25628E_TS_ZONE_NORMAL:     return "normal";
    case BQ25628E_TS_ZONE_COLD:       return "cold/no bias";
    case BQ25628E_TS_ZONE_HOT:        return "hot";
    case BQ25628E_TS_ZONE_COOL:       return "cool";
    case BQ25628E_TS_ZONE_WARM:       return "warm";
    case BQ25628E_TS_ZONE_PRECOOL:    return "precool";
    case BQ25628E_TS_ZONE_PREWARM:    return "prewarm";
    case BQ25628E_TS_ZONE_BIAS_FAULT: return "bias fault";
    default:                          return "invalid";
    }
}

const char *bq25628e_vbus_status_str(uint8_t vbus_stat)
{
    switch (vbus_stat) {
    case BQ25628E_VBUS_STAT_NONE:            return "no input";
    case BQ25628E_VBUS_STAT_UNKNOWN_ADAPTER: return "unknown adapter";
    default:                                 return "reserved code";
    }
}

const char *bq25628e_event_str(bq25628e_event_t e)
{
    switch (e) {
    case BQ25628E_EVT_WD:         return "WATCHDOG";
    case BQ25628E_EVT_SAFETY_TMR: return "SAFETY_TIMER";
    case BQ25628E_EVT_VINDPM:     return "VINDPM";
    case BQ25628E_EVT_IINDPM:     return "IINDPM";
    case BQ25628E_EVT_VSYS:       return "VSYSMIN";
    case BQ25628E_EVT_TREG:       return "TREG";
    case BQ25628E_EVT_ADC_DONE:   return "ADC_DONE";
    case BQ25628E_EVT_VBUS:       return "VBUS";
    case BQ25628E_EVT_CHG:        return "CHARGE";
    case BQ25628E_EVT_TS:         return "TS";
    case BQ25628E_EVT_TSHUT:      return "TSHUT";
    case BQ25628E_EVT_SYS_FAULT:  return "SYS_FAULT";
    case BQ25628E_EVT_BAT_FAULT:  return "BAT_FAULT";
    case BQ25628E_EVT_VBUS_FAULT: return "VBUS_FAULT";
    default:                      return "UNKNOWN";
    }
}

/* ========================================================================== */
/* Power management (BATFET)                                                  */
/* ========================================================================== */

esp_err_t bq25628e_set_batfet_delay(bq25628e_t *dev, bq25628e_batfet_delay_t sel)
{
    DEV_CHECK(dev);
    ARG_CHECK((unsigned)sel <= 1u, "bad BATFET_DLY");
    return set_bits8(dev, BQ25628E_REG_CHARGER_CONTROL_2, BQ25628E_BATFET_DLY_MASK, BQ25628E_BATFET_DLY_SHIFT, sel);
}

esp_err_t bq25628e_set_batfet_ctrl_with_vbus(bq25628e_t *dev, bool allow)
{
    DEV_CHECK(dev);
    return set_flag8(dev, BQ25628E_REG_CHARGER_CONTROL_2, BQ25628E_BATFET_CTRL_WVBUS_MASK, allow);
}

esp_err_t bq25628e_get_batfet_mode(bq25628e_t *dev, bq25628e_batfet_mode_t *mode)
{
    DEV_CHECK(dev);
    ARG_CHECK(mode != NULL, "NULL out");
    uint8_t v;
    ESP_RETURN_ON_ERROR(rd8(dev, BQ25628E_REG_CHARGER_CONTROL_2, &v), TAG, "read REG0x18");
    *mode = (bq25628e_batfet_mode_t)BQ25628E_FIELD_GET(BQ25628E_BATFET_CTRL, v);
    return ESP_OK;
}

/**
 * Write BATFET_CTRL and, if requested, read it back to detect the IC's
 * "ignored, reset to 00" response (Table 8-4).
 */
static esp_err_t batfet_request(bq25628e_t *dev, bq25628e_batfet_mode_t mode, bool check_ignored)
{
    ESP_RETURN_ON_ERROR(dev_lock(dev), TAG, "lock");
    esp_err_t err = set_bits8(dev, BQ25628E_REG_CHARGER_CONTROL_2, BQ25628E_BATFET_CTRL_MASK,
                              BQ25628E_BATFET_CTRL_SHIFT, mode);
    if (err == ESP_OK && check_ignored) {
        uint8_t v = 0;
        err = rd8(dev, BQ25628E_REG_CHARGER_CONTROL_2, &v);
        if (err == ESP_OK && BQ25628E_FIELD_GET(BQ25628E_BATFET_CTRL, v) == BQ25628E_BATFET_NORMAL) {
            ESP_LOGW(TAG, "BATFET_CTRL=%u ignored by IC (adapter present?)", (unsigned)mode);
            err = ESP_ERR_INVALID_STATE;
        }
    }
    dev_unlock(dev);
    return err;
}

esp_err_t bq25628e_enter_ship_mode(bq25628e_t *dev)
{
    DEV_CHECK(dev);
    ESP_LOGW(TAG, "ship mode requested: SYS will lose battery power after BATFET_DLY");
    return batfet_request(dev, BQ25628E_BATFET_SHIP, false);
}

esp_err_t bq25628e_exit_ship_mode(bq25628e_t *dev)
{
    DEV_CHECK(dev);
    return batfet_request(dev, BQ25628E_BATFET_NORMAL, false);
}

esp_err_t bq25628e_enter_shutdown_mode(bq25628e_t *dev)
{
    DEV_CHECK(dev);
    ESP_LOGW(TAG, "shutdown mode requested: only adapter plug-in wakes the IC");
    return batfet_request(dev, BQ25628E_BATFET_SHUTDOWN, true);
}

esp_err_t bq25628e_system_power_reset(bq25628e_t *dev)
{
    DEV_CHECK(dev);
    ESP_LOGW(TAG, "system power reset requested: SYS will be power-cycled after BATFET_DLY");
    return batfet_request(dev, BQ25628E_BATFET_SYSTEM_RESET, true);
}
