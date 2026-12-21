/**
 * @file main.c
 * @brief Demonstration / bring-up application for the BQ25628E driver.
 *
 * Developer      : Eric Mulwa (embedcod)
 * Date           : 21 Dec 2026
 * Last Modified  : 21 Dec 2026
 *
 * What it shows:
 *   1. I2C master bus creation (the application owns the bus)
 *   2. Driver attach + part-number verification
 *   3. Dump of the initial register map and decoded configuration
 *   4. Watchdog, input, charging, TS (JEITA), protection and ADC configuration
 *   5. Enabling charging explicitly
 *   6. A FreeRTOS monitor task: periodic telemetry + status, watchdog kick,
 *      INT-pin driven event handling, re-applying settings after VBUS
 *      re-attach or watchdog expiry, charge disable/enable demonstration,
 *      and recovery from I2C errors.
 *
 * All values below are EXAMPLES for a 2500mAh 1S Li-ion cell.
 */
#include <stdio.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_check.h"
#include "bq25628e.h"

static const char *TAG = "BQ25628";

/* ========================================================================== */
/* Board configuration - change to match your hardware                        */
/* ========================================================================== */
#define I2C_PORT            I2C_NUM_0
#define PIN_I2C_SDA         GPIO_NUM_2  
#define PIN_I2C_SCL         GPIO_NUM_1
#define I2C_SCL_HZ          100000u       /* see BQ25628E_I2C_SCL_HZ_RECOMMENDED   */
/* Optional pins: plain GPIO numbers, or -1 if the signal is not wired to the MCU. */
#define PIN_BQ_INT          6             /* BQ25628E INT (open drain, 256 us low pulse). -1 = poll only */
#define PIN_BQ_PG           14            /* BQ25628E PG (open drain, LOW = good input).  -1 if unused    */
#define PIN_BQ_CE           7             /* BQ25628E CE (LOW = charge allowed).          -1 if hard-wired LOW    */
#define BOARD_HAS_NTC       1             /* 0: TS pin not connected to a thermistor -> TS_IGNORE */

/* ========================================================================== */
/* Battery and input profile - EXAMPLE 1S Li-ion, 2500 mAh                    */
/* ========================================================================== */
#define BATT_VREG_MV            4200u   /* charge voltage                      */
#define BATT_ICHG_MA            1000u   /* fast charge current (0.5 C)         */
#define BATT_IPRECHG_MA         100u    /* pre-charge current                  */
#define BATT_ITERM_MA           100u    /* termination current                 */
#define INPUT_IINDPM_MA         1500u   /* input current limit                 */
#define INPUT_VINDPM_MV         4600u   /* input voltage limit                 */
#define SYS_MIN_MV              3520u   /* minimum system voltage              */

#define MONITOR_PERIOD_MS       2000u
#define CHARGE_TOGGLE_EVERY     30u     /* periods between charge disable demos */
#define CHARGE_PAUSE_PERIODS    3u      /* periods charging stays disabled     */
#define MAX_CONSECUTIVE_ERRORS  5u      /* then the driver is re-initialised   */
#define BRINGUP_RETRIES         5u

/* ========================================================================== */
/* Application state                                                          */
/* ========================================================================== */
static i2c_master_bus_handle_t s_bus;
static bq25628e_t s_charger;            /* driver context: static storage */
static TaskHandle_t s_monitor_task;

static const bq25628e_input_config_t s_input_cfg = {
    .input_current_limit_ma = INPUT_IINDPM_MA,
    .input_voltage_limit_mv = INPUT_VINDPM_MV,
    .vindpm_bat_track       = true,                 /* keep VBUS >= VBAT + 400 mV */
    .ext_ilim_enable        = true,                 /* also honour the ILIM resistor */
    .vbus_ovp               = BQ25628E_VBUS_OVP_18V5,
    .min_system_voltage_mv  = SYS_MIN_MV,
    .q1_full_on             = false,
};

static const bq25628e_protection_config_t s_prot_cfg = {
    .ibat_peak_limit           = BQ25628E_IBAT_PK_6A,
    .vbat_uvlo                 = BQ25628E_VBAT_UVLO_2V2,
    .auto_bat_discharge_on_ovp = true,
    .thermal_regulation        = BQ25628E_TREG_120C,
};

static const bq25628e_adc_config_t s_adc_cfg = {
    .enable     = true,
    .mode       = BQ25628E_ADC_MODE_CONTINUOUS,
    .resolution = BQ25628E_ADC_RES_12BIT,           /* 30 ms per channel */
    .averaging  = false,
    .avg_init   = BQ25628E_ADC_AVG_INIT_NEW,
    .channels   = BQ25628E_ADC_CH_ALL,
};

static void build_charge_config(bq25628e_charge_config_t *c)
{
    bq25628e_get_default_charge_config(c);          /* start from POR defaults */
    c->charge_voltage_mv      = BATT_VREG_MV;
    c->charge_current_ma      = BATT_ICHG_MA;
    c->precharge_current_ma   = BATT_IPRECHG_MA;
    c->termination_current_ma = BATT_ITERM_MA;
    c->trickle_current        = BQ25628E_TRICKLE_10MA;
    c->recharge_offset        = BQ25628E_RECHG_100MV;
    c->termination_enable     = true;
    c->topoff_timer           = BQ25628E_TOPOFF_DISABLED;
    c->safety_timers_enable   = true;
    c->precharge_timer        = BQ25628E_PRECHG_TMR_2H30;
    c->fastcharge_timer       = BQ25628E_FASTCHG_TMR_14H30;
    c->timer_half_rate_in_dpm = true;

    /* JEITA-style profile (temperatures assume 103AT NTC + datasheet RT1/RT2). */
    c->apply_ts_config     = true;
    c->ts.ts_ignore        = (BOARD_HAS_NTC == 0);
    c->ts.th123            = BQ25628E_TS_TH123_0C_10C_15C;
    c->ts.th456            = BQ25628E_TS_TH456_35C_45C_60C;
    c->ts.iset_cool        = BQ25628E_TS_ISET_20PCT;      /* 0..10 degC  */
    c->ts.iset_precool     = BQ25628E_TS_ISET_UNCHANGED;  /* 10..15 degC */
    c->ts.iset_prewarm     = BQ25628E_TS_ISET_UNCHANGED;  /* 35..45 degC */
    c->ts.iset_warm        = BQ25628E_TS_ISET_40PCT;      /* 45..60 degC */
    c->ts.vset_prewarm     = BQ25628E_TS_VSET_UNCHANGED;
    c->ts.vset_warm        = BQ25628E_TS_VSET_MINUS_100MV;
    c->ts.vset_symmetric   = false;
    c->ts.chg_rate         = BQ25628E_CHG_RATE_1C;

    c->enable_charging = false;  /* enabled explicitly later in bring-up */
}

/* ========================================================================== */
/* Helpers                                                                    */
/* ========================================================================== */

static void IRAM_ATTR bq_int_isr(void *arg)
{
    BaseType_t woken = pdFALSE;
    if (s_monitor_task != NULL) {
        vTaskNotifyGiveFromISR(s_monitor_task, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

static esp_err_t board_gpio_init(void)
{
#if PIN_BQ_CE >= 0
    const gpio_config_t ce = {
        .pin_bit_mask = 1ULL << PIN_BQ_CE,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&ce), TAG, "CE gpio");
    ESP_RETURN_ON_ERROR(gpio_set_level((gpio_num_t)PIN_BQ_CE, 0), TAG, "CE low");
#endif
#if PIN_BQ_PG >= 0
    const gpio_config_t pg = {
        .pin_bit_mask = 1ULL << PIN_BQ_PG,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,           /* external 10 k recommended */
    };
    ESP_RETURN_ON_ERROR(gpio_config(&pg), TAG, "PG gpio");
#endif
    return ESP_OK;
}

static esp_err_t board_int_init(void)
{
#if PIN_BQ_INT < 0
    return ESP_OK;
#else
    const gpio_config_t io = {
        .pin_bit_mask = 1ULL << PIN_BQ_INT,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .intr_type = GPIO_INTR_NEGEDGE,              /* INT is a 256 us low pulse */
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io), TAG, "INT gpio");
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) { /* already installed is fine */
        return err;
    }
    return gpio_isr_handler_add((gpio_num_t)PIN_BQ_INT, bq_int_isr, NULL);
#endif
}

static void log_register_dump(void)
{
    uint8_t map[BQ25628E_REG_MAP_SIZE];
    if (bq25628e_dump_registers(&s_charger, map) != ESP_OK) {
        ESP_LOGW(TAG, "register dump failed");
        return;
    }
    char line[80];
    for (unsigned base = 0; base < BQ25628E_REG_MAP_SIZE; base += 8) {
        int n = snprintf(line, sizeof(line), "0x%02X:", base);
        for (unsigned i = base; i < base + 8 && i < BQ25628E_REG_MAP_SIZE; i++) {
            n += snprintf(line + n, sizeof(line) - (size_t)n, " %02X", map[i]);
        }
        ESP_LOGI(TAG, "%s", line);
    }
}

static void log_device_config(void)
{
    bq25628e_device_config_t c;
    if (bq25628e_read_device_config(&s_charger, &c) != ESP_OK) {
        ESP_LOGW(TAG, "config read failed");
        return;
    }
    ESP_LOGI(TAG, "VREG=%u mV ICHG=%u mA IPRE=%u mA ITERM=%u mA EN_CHG=%d TERM=%d",
             c.charge.charge_voltage_mv, c.charge.charge_current_ma, c.charge.precharge_current_ma,
             c.charge.termination_current_ma, c.charge.enable_charging, c.charge.termination_enable);
    ESP_LOGI(TAG, "IINDPM=%u mA VINDPM=%u mV VSYSMIN=%u mV TRACK=%d EXTILIM=%d HIZ=%d WD=%d",
             c.input.input_current_limit_ma, c.input.input_voltage_limit_mv, c.input.min_system_voltage_mv,
             c.input.vindpm_bat_track, c.input.ext_ilim_enable, c.hiz_enabled, (int)c.watchdog);
    ESP_LOGI(TAG, "ADC en=%d oneshot=%d res=%d ch=0x%02X  TS ignore=%d th123=%d th456=%d  INT mask=0x%06" PRIX32,
             c.adc.enable, (int)c.adc.mode, (int)c.adc.resolution, c.adc.channels, c.charge.ts.ts_ignore,
             (int)c.charge.ts.th123, (int)c.charge.ts.th456, c.interrupt_mask);
}

/** Apply every setting the application relies on. Safe to call again. */
static esp_err_t charger_apply_configuration(void)
{
    bq25628e_charge_config_t chg;
    build_charge_config(&chg);

    /* The first write starts the watchdog: set the period first. */
    ESP_RETURN_ON_ERROR(bq25628e_set_watchdog(&s_charger, BQ25628E_WATCHDOG_200S), TAG, "watchdog");
    ESP_RETURN_ON_ERROR(bq25628e_configure_input(&s_charger, &s_input_cfg), TAG, "input");
    ESP_RETURN_ON_ERROR(bq25628e_configure_protection(&s_charger, &s_prot_cfg), TAG, "protection");
    ESP_RETURN_ON_ERROR(bq25628e_configure_charging(&s_charger, &chg), TAG, "charging");

    /* ADC may legitimately be refused (no VBUS and battery below VBAT_LOWV). */
    esp_err_t err = bq25628e_configure_adc(&s_charger, &s_adc_cfg);
    if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "ADC not running yet (no valid source); will retry");
    } else {
        ESP_RETURN_ON_ERROR(err, TAG, "adc");
    }

    /* Interrupts we do not need as pulses: frequent DPM entries. Flags still latch. */
    ESP_RETURN_ON_ERROR(bq25628e_set_interrupt_mask(&s_charger, BQ25628E_EVT_IINDPM | BQ25628E_EVT_VINDPM), TAG,
                        "int mask");
    ESP_RETURN_ON_ERROR(bq25628e_clear_flags(&s_charger), TAG, "clear flags");

    /* Charging is enabled only here, explicitly, after everything is in place. */
    return bq25628e_enable_charging(&s_charger);
}

static esp_err_t charger_bringup(void)
{
    bq25628e_config_t cfg = BQ25628E_CONFIG_DEFAULT();
    cfg.i2c_bus = s_bus;            /* driver attaches the device to OUR bus */
    cfg.scl_speed_hz = I2C_SCL_HZ;
    /* Alternative: create the device yourself with i2c_master_bus_add_device()
     * and pass it as cfg.i2c_dev; the driver will then never remove it. */

    ESP_RETURN_ON_ERROR(bq25628e_init(&s_charger, &cfg), TAG, "driver init / ID check");

    uint8_t pn = 0, rev = 0;
    ESP_RETURN_ON_ERROR(bq25628e_check_device_id(&s_charger, &pn, &rev), TAG, "ID");
    ESP_LOGI(TAG, "BQ25628E verified: PN=%u REV=%u", pn, rev);

    ESP_LOGI(TAG, "--- initial register map ---");
    log_register_dump();
    log_device_config();

    esp_err_t err = charger_apply_configuration();
    if (err != ESP_OK) {
        /* Leave the IC in a safe state: charging off. Ignore the result, we
         * are already reporting a failure. */
        (void)bq25628e_disable_charging(&s_charger);
        bq25628e_deinit(&s_charger);
        return err;
    }
    ESP_LOGI(TAG, "--- configuration applied ---");
    log_device_config();
    return ESP_OK;
}

static void log_events(uint32_t ev)
{
    for (unsigned b = 0; b < 24; b++) {
        if (ev & (1u << b)) {
            ESP_LOGI(TAG, "event: %s", bq25628e_event_str((bq25628e_event_t)(1u << b)));
        }
    }
}

/** React to latched events. Returns an error only on I2C failure. */
static esp_err_t handle_events(const bq25628e_irq_info_t *info)
{
    const uint32_t ev = info->events;
    if (ev == 0) {
        return ESP_OK;
    }
    log_events(ev);

    if (ev & BQ25628E_EVT_WD) {
        /* Watchdog expired: ICHG was halved and several fields were reset. */
        ESP_LOGW(TAG, "charger watchdog expired - re-applying configuration");
        return charger_apply_configuration();
    }
    if ((ev & BQ25628E_EVT_VBUS) && info->status.vbus_present) {
        /* IINDPM resets to 3.2 A on adapter removal: restore our limits. */
        ESP_LOGI(TAG, "input attached (%s) - restoring input limits",
                 bq25628e_vbus_status_str(info->status.vbus_status));
        ESP_RETURN_ON_ERROR(bq25628e_configure_input(&s_charger, &s_input_cfg), TAG, "input");
        esp_err_t err = bq25628e_configure_adc(&s_charger, &s_adc_cfg);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            return err;
        }
    }
    const bq25628e_faults_t *f = &info->status.faults;
    if (f->any) {
        ESP_LOGW(TAG, "FAULT: vbus=%d bat=%d sys=%d tshut=%d ts=%s", f->vbus_fault, f->bat_fault, f->sys_fault,
                 f->thermal_shutdown, bq25628e_ts_zone_str(f->ts_zone));
    }
    if (ev & BQ25628E_EVT_SAFETY_TMR) {
        ESP_LOGW(TAG, "safety timer expired: toggle EN_CHG or CE to start a new cycle");
    }
    return ESP_OK;
}

static esp_err_t periodic_report(void)
{
    bq25628e_telemetry_t t;
    bq25628e_status_t s;
    ESP_RETURN_ON_ERROR(bq25628e_read_telemetry(&s_charger, &t), TAG, "telemetry");
    ESP_RETURN_ON_ERROR(bq25628e_read_status(&s_charger, &s), TAG, "status");

#if PIN_BQ_PG >= 0
    const int pg = (gpio_get_level((gpio_num_t)PIN_BQ_PG) == 0); /* PG is active low */
#else
    const int pg = -1;                                           /* not wired */
#endif

    if (!t.adc_enabled) {
        ESP_LOGW(TAG, "ADC stopped (WD/HIZ/no source) - values below may be stale");
        esp_err_t err = bq25628e_configure_adc(&s_charger, &s_adc_cfg);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            return err;
        }
    }
    ESP_LOGI(TAG, "VBUS=%" PRIu32 "mV IBUS=%" PRId32 "mA PMID=%" PRIu32 "mV | VBAT=%" PRIu32 "mV IBAT=%" PRId32
                  "mA%s | VSYS=%" PRIu32 "mV | TS=%" PRIu32 ".%02" PRIu32 "%% TDIE=%" PRId32 ".%" PRId32 "C",
             t.input_voltage_mv, t.input_current_ma, t.pmid_voltage_mv, t.battery_voltage_mv,
             t.battery_current_ma, t.ibat_aborted ? "(aborted)" : "", t.system_voltage_mv,
             t.ts_percent_x100 / 100u, t.ts_percent_x100 % 100u,
             t.die_temp_c_x10 / 10, (t.die_temp_c_x10 < 0 ? -t.die_temp_c_x10 : t.die_temp_c_x10) % 10);
    ESP_LOGI(TAG, "state=%s vbus=%s PG=%d DPM[I=%d V=%d] VSYSMIN=%d TREG=%d WD=%d TMR=%d TS=%s",
             bq25628e_charge_state_str(s.charge_state), bq25628e_vbus_status_str(s.vbus_status), pg,
             s.iindpm_regulation, s.vindpm_regulation, s.vsysmin_regulation, s.thermal_regulation,
             s.watchdog_expired, s.safety_timer_expired, bq25628e_ts_zone_str(s.faults.ts_zone));
    return ESP_OK;
}

/* ========================================================================== */
/* Monitor task                                                               */
/* ========================================================================== */
static void monitor_task(void *arg)
{
    unsigned period = 0;
    unsigned errors = 0;
    unsigned pause_left = 0;

    for (;;) {
        /* Wake on INT pulse or on the period. */
        const uint32_t notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(MONITOR_PERIOD_MS));
        esp_err_t err;

        /* Events are serviced on every wake-up, so a missed INT edge or a
         * board without the INT line still works. */
        bq25628e_irq_info_t info;
        err = bq25628e_service_interrupt(&s_charger, &info);
        if (err == ESP_OK) {
            err = handle_events(&info);
        }

        if (err == ESP_OK && !notified) {
            period++;
            err = bq25628e_kick_watchdog(&s_charger);
            if (err == ESP_OK) {
                err = periodic_report();
            }
            /* Charge disable/enable demonstration. */
            if (err == ESP_OK && pause_left == 0 && (period % CHARGE_TOGGLE_EVERY) == 0) {
                ESP_LOGI(TAG, "demo: disabling charging for %u periods", CHARGE_PAUSE_PERIODS);
                err = bq25628e_disable_charging(&s_charger);
                pause_left = CHARGE_PAUSE_PERIODS;
            } else if (err == ESP_OK && pause_left > 0 && --pause_left == 0) {
                ESP_LOGI(TAG, "demo: re-enabling charging");
                err = bq25628e_enable_charging(&s_charger);
            }
        }

        if (err == ESP_OK) {
            errors = 0;
            continue;
        }
        ESP_LOGE(TAG, "charger access failed: %s (%u consecutive)", esp_err_to_name(err), errors + 1);
        if (++errors >= MAX_CONSECUTIVE_ERRORS) {
            ESP_LOGE(TAG, "re-initialising charger driver");
            (void)bq25628e_deinit(&s_charger);
            err = charger_bringup();
            errors = (err == ESP_OK) ? 0 : errors;
            if (err != ESP_OK) {
                vTaskDelay(pdMS_TO_TICKS(5000));
            }
        }
    }
}

/* ========================================================================== */
/* Entry point                                                                */
/* ========================================================================== */
void app_main(void)
{
    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_PORT,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,  /* weak; fit 10 k externals as per datasheet */
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &s_bus));
    ESP_ERROR_CHECK(board_gpio_init());

    esp_err_t err = ESP_FAIL;
    for (unsigned attempt = 1; attempt <= BRINGUP_RETRIES; attempt++) {
        err = charger_bringup();
        if (err == ESP_OK) {
            break;
        }
        ESP_LOGE(TAG, "bring-up attempt %u failed: %s", attempt, esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "BQ25628E not available - check wiring, pull-ups and power. Giving up.");
        return;
    }

    if (xTaskCreate(monitor_task, "bq_monitor", 4096, NULL, 5, &s_monitor_task) != pdPASS) {
        ESP_LOGE(TAG, "could not create monitor task");
        return;
    }
    err = board_int_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "INT pin setup failed (%s): falling back to polling", esp_err_to_name(err));
    }
}
