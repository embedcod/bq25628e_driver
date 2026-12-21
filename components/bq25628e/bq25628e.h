/**
 * @file bq25628e.h
 * @brief ESP-IDF driver for the Texas Instruments BQ25628E I2C-controlled
 *        1-cell, 2 A buck battery charger with NVDC power-path management.
 *
 * Developer      : Eric Mulwa (embedcod)
 * Date           : 21 Dec 2026
 * Last Modified  : 21 Dec 2026
 *
 * Reference: TI datasheet SLUSFA4C (June 2023, revised February 2025).
 * All register addresses, field positions, reset values, ranges, steps and
 * ADC scalings in this file are taken from Section 8.6 of that document.
 *
 * Requirements: ESP-IDF v5.2 or later (new I2C master driver,
 * driver/i2c_master.h).
 *
 * The driver is split into two layers:
 *   - Layer A (low level): raw 8/16-bit register access with access-type
 *     protection (reserved bits, read-only registers, read-to-clear flags).
 *   - Layer B (high level): engineering-unit configuration, ADC telemetry,
 *     status/fault/interrupt handling and power-mode control.
 *
 * Thread safety: every public function that takes a device handle is
 * serialised by a per-device recursive mutex (statically allocated inside
 * bq25628e_t), so one device may be used from several FreeRTOS tasks.
 * No function in this driver may be called from an ISR.
 *
 * IMPORTANT behavioural notes (see the README for the full discussion):
 *   - After POR the device is in "default mode" with the I2C watchdog
 *     expired. The FIRST I2C WRITE of any register puts it in host mode and
 *     starts the watchdog (50 s at POR). If the host neither kicks
 *     (bq25628e_kick_watchdog) nor disables (bq25628e_set_watchdog) it,
 *     ICHG is halved and several bits return to POR values on expiry.
 *   - Flag registers (0x20..0x22) are cleared by reading them. The driver
 *     keeps a software copy of every flag it reads so that no event is lost
 *     by an incidental read; the copy is handed to the application and
 *     cleared only by bq25628e_read_flags()/bq25628e_clear_flags()/
 *     bq25628e_service_interrupt().
 *   - The BQ25628E has NO OTG/boost converter, NO D+/D- detection and
 *     NO MPPT algorithm. None are implemented or emulated here.
 */
#pragma once

/* ========================================================================== */
/* 1. Includes and dependencies                                               */
/* ========================================================================== */
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/* 2. Device constants                                                        */
/* ========================================================================== */

/** 7-bit I2C address (datasheet 8.5.1 / 8.6). Not configurable on the IC. */
#define BQ25628E_I2C_ADDRESS                0x6A

/**
 * Recommended maximum SCL frequency for this driver.
 * The datasheet (8.5.1) requires >= 90 us between any two START conditions
 * and tSU:STA >= 68 us (400 kHz) / 81 us (1 MHz) for repeated starts. A
 * register read always uses a repeated START (Figure 8-12); at 100 kHz the
 * address + register byte take ~180 us, which satisfies the requirement.
 * The ESP-IDF I2C master API cannot stretch tSU:STA, so faster clocks are
 * not guaranteed to meet the timing. The driver warns when configured above
 * this value.
 */
#define BQ25628E_I2C_SCL_HZ_RECOMMENDED     100000u

/** Default minimum bus-idle gap enforced between two transactions (us). */
#define BQ25628E_I2C_DEFAULT_GAP_US         100u
/** Default I2C transaction timeout (ms). */
#define BQ25628E_I2C_DEFAULT_TIMEOUT_MS     50

/** Expected PN field value in REG0x38 for the BQ25628E (Table 8-42). */
#define BQ25628E_PART_NUMBER                0x4u

/** Lowest/highest documented register address (8.5.1). */
#define BQ25628E_REG_FIRST                  0x02u
#define BQ25628E_REG_LAST                   0x38u
/** Size of a buffer indexed directly by register address (0x00..0x38). */
#define BQ25628E_REG_MAP_SIZE               (BQ25628E_REG_LAST + 1u)

/* ---- Engineering limits of the programmable fields (Section 8.6.2) ---- */
#define BQ25628E_ICHG_MIN_MA                40u     /**< REG0x02, 1h  */
#define BQ25628E_ICHG_MAX_MA                2000u   /**< REG0x02, 32h */
#define BQ25628E_ICHG_STEP_MA               40u
#define BQ25628E_ICHG_POR_MA                320u

#define BQ25628E_VREG_MIN_MV                3500u   /**< REG0x04, 15Eh */
#define BQ25628E_VREG_MAX_MV                4800u   /**< REG0x04, 1E0h */
#define BQ25628E_VREG_STEP_MV               10u
#define BQ25628E_VREG_POR_MV                4200u

#define BQ25628E_IINDPM_MIN_MA              100u    /**< REG0x06, 5h  */
#define BQ25628E_IINDPM_MAX_MA              3200u   /**< REG0x06, A0h */
#define BQ25628E_IINDPM_STEP_MA             20u
#define BQ25628E_IINDPM_POR_MA              3200u

#define BQ25628E_VINDPM_MIN_MV              3800u   /**< REG0x08, 5Fh  */
#define BQ25628E_VINDPM_MAX_MV              16800u  /**< REG0x08, 1A4h */
#define BQ25628E_VINDPM_STEP_MV             40u
#define BQ25628E_VINDPM_POR_MV              4600u

#define BQ25628E_VSYSMIN_MIN_MV             2560u   /**< REG0x0E, 20h */
#define BQ25628E_VSYSMIN_MAX_MV             3840u   /**< REG0x0E, 30h */
#define BQ25628E_VSYSMIN_STEP_MV            80u
#define BQ25628E_VSYSMIN_POR_MV             3520u

#define BQ25628E_IPRECHG_MIN_MA             10u     /**< REG0x10, 1h  */
#define BQ25628E_IPRECHG_MAX_MA             310u    /**< REG0x10, 1Fh */
#define BQ25628E_IPRECHG_STEP_MA            10u
#define BQ25628E_IPRECHG_POR_MA             30u

#define BQ25628E_ITERM_MIN_MA               5u      /**< REG0x12, 1h  */
#define BQ25628E_ITERM_MAX_MA               310u    /**< REG0x12, 3Eh */
#define BQ25628E_ITERM_STEP_MA              5u
#define BQ25628E_ITERM_POR_MA               20u

/** Minimum values enforced by the IC while Q4_FULLON = 1 (Tables 8-7/12/13). */
#define BQ25628E_Q4_FULLON_ICHG_MIN_MA      80u
#define BQ25628E_Q4_FULLON_IPRECHG_MIN_MA   80u
#define BQ25628E_Q4_FULLON_ITERM_MIN_MA     60u

/** Typical ILIM pin scale factor KILIM in A*Ohm (2250..2750, 7.5). */
#define BQ25628E_KILIM_TYP_A_OHM            2500u

/* ========================================================================== */
/* 3. Register definitions                                                    */
/* ========================================================================== */
/*
 * Generic field helpers. "field" is the field prefix, e.g. BQ25628E_ICHG,
 * for which BQ25628E_ICHG_MASK and BQ25628E_ICHG_SHIFT exist.
 * Masks are expressed in the register's own width (8 or 16 bits).
 * 16-bit registers are little-endian: LSB at the even address (8.6.1).
 */
#define BQ25628E_FIELD_GET(field, reg_val) \
    ((uint32_t)(((uint32_t)(reg_val) & (field##_MASK)) >> (field##_SHIFT)))
#define BQ25628E_FIELD_PREP(field, val) \
    ((uint32_t)(((uint32_t)(val) << (field##_SHIFT)) & (field##_MASK)))

/* ---- Register addresses (Table 8-5) ------------------------------------- */
#define BQ25628E_REG_CHARGE_CURRENT_LIMIT   0x02u /**< 16 bit, R/W */
#define BQ25628E_REG_CHARGE_VOLTAGE_LIMIT   0x04u /**< 16 bit, R/W */
#define BQ25628E_REG_INPUT_CURRENT_LIMIT    0x06u /**< 16 bit, R/W */
#define BQ25628E_REG_INPUT_VOLTAGE_LIMIT    0x08u /**< 16 bit, R/W */
#define BQ25628E_REG_MIN_SYSTEM_VOLTAGE     0x0Eu /**< 16 bit, R/W */
#define BQ25628E_REG_PRECHARGE_CONTROL      0x10u /**< 16 bit, R/W */
#define BQ25628E_REG_TERMINATION_CONTROL    0x12u /**< 16 bit, R/W */
#define BQ25628E_REG_CHARGE_CONTROL         0x14u /**< 8 bit,  R/W */
#define BQ25628E_REG_CHARGE_TIMER_CONTROL   0x15u /**< 8 bit,  R/W */
#define BQ25628E_REG_CHARGER_CONTROL_0      0x16u /**< 8 bit,  R/W */
#define BQ25628E_REG_CHARGER_CONTROL_1      0x17u /**< 8 bit,  R/W */
#define BQ25628E_REG_CHARGER_CONTROL_2      0x18u /**< 8 bit,  R/W */
#define BQ25628E_REG_CHARGER_CONTROL_3      0x19u /**< 8 bit,  R/W */
#define BQ25628E_REG_NTC_CONTROL_0          0x1Au /**< 8 bit,  R/W */
#define BQ25628E_REG_NTC_CONTROL_1          0x1Bu /**< 8 bit,  R/W */
#define BQ25628E_REG_NTC_CONTROL_2          0x1Cu /**< 8 bit,  R/W */
#define BQ25628E_REG_CHARGER_STATUS_0       0x1Du /**< 8 bit,  R   */
#define BQ25628E_REG_CHARGER_STATUS_1       0x1Eu /**< 8 bit,  R   */
#define BQ25628E_REG_FAULT_STATUS_0         0x1Fu /**< 8 bit,  R   */
#define BQ25628E_REG_CHARGER_FLAG_0         0x20u /**< 8 bit,  R, clear-on-read */
#define BQ25628E_REG_CHARGER_FLAG_1         0x21u /**< 8 bit,  R, clear-on-read */
#define BQ25628E_REG_FAULT_FLAG_0           0x22u /**< 8 bit,  R, clear-on-read */
#define BQ25628E_REG_CHARGER_MASK_0         0x23u /**< 8 bit,  R/W */
#define BQ25628E_REG_CHARGER_MASK_1         0x24u /**< 8 bit,  R/W */
#define BQ25628E_REG_FAULT_MASK_0           0x25u /**< 8 bit,  R/W */
#define BQ25628E_REG_ADC_CONTROL            0x26u /**< 8 bit,  R/W */
#define BQ25628E_REG_ADC_FUNCTION_DISABLE_0 0x27u /**< 8 bit,  R/W */
#define BQ25628E_REG_IBUS_ADC               0x28u /**< 16 bit, R   */
#define BQ25628E_REG_IBAT_ADC               0x2Au /**< 16 bit, R   */
#define BQ25628E_REG_VBUS_ADC               0x2Cu /**< 16 bit, R   */
#define BQ25628E_REG_VPMID_ADC              0x2Eu /**< 16 bit, R   */
#define BQ25628E_REG_VBAT_ADC               0x30u /**< 16 bit, R   */
#define BQ25628E_REG_VSYS_ADC               0x32u /**< 16 bit, R   */
#define BQ25628E_REG_TS_ADC                 0x34u /**< 16 bit, R   */
#define BQ25628E_REG_TDIE_ADC               0x36u /**< 16 bit, R   */
#define BQ25628E_REG_PART_INFORMATION       0x38u /**< 8 bit,  R   */

/* ---- Reset (POR) values as printed in Section 8.6.2 ---------------------- */
#define BQ25628E_REG_CHARGE_CURRENT_LIMIT_RESET   0x0100u
#define BQ25628E_REG_CHARGE_VOLTAGE_LIMIT_RESET   0x0D20u
#define BQ25628E_REG_INPUT_CURRENT_LIMIT_RESET    0x0A00u
#define BQ25628E_REG_INPUT_VOLTAGE_LIMIT_RESET    0x0E60u
#define BQ25628E_REG_MIN_SYSTEM_VOLTAGE_RESET     0x0B00u
#define BQ25628E_REG_PRECHARGE_CONTROL_RESET      0x0018u
#define BQ25628E_REG_TERMINATION_CONTROL_RESET    0x0010u
#define BQ25628E_REG_CHARGE_CONTROL_RESET         0x06u
#define BQ25628E_REG_CHARGE_TIMER_CONTROL_RESET   0x0Cu
#define BQ25628E_REG_CHARGER_CONTROL_0_RESET      0xA1u
/** Header says 4Fh, but the field table sums to 4Dh (bit 1 is "reserved,
 *  reset 0"). Bit 1 is never written by this driver. */
#define BQ25628E_REG_CHARGER_CONTROL_1_RESET      0x4Fu
#define BQ25628E_REG_CHARGER_CONTROL_2_RESET      0x04u
#define BQ25628E_REG_CHARGER_CONTROL_3_RESET      0xC4u
#define BQ25628E_REG_NTC_CONTROL_0_RESET          0x0Du
#define BQ25628E_REG_NTC_CONTROL_1_RESET          0x25u
#define BQ25628E_REG_NTC_CONTROL_2_RESET          0x3Fu
#define BQ25628E_REG_CHARGER_STATUS_0_RESET       0x00u
#define BQ25628E_REG_CHARGER_STATUS_1_RESET       0x00u
#define BQ25628E_REG_FAULT_STATUS_0_RESET         0x00u
#define BQ25628E_REG_CHARGER_FLAG_0_RESET         0x00u
#define BQ25628E_REG_CHARGER_FLAG_1_RESET         0x00u
#define BQ25628E_REG_FAULT_FLAG_0_RESET           0x00u
#define BQ25628E_REG_CHARGER_MASK_0_RESET         0x00u
#define BQ25628E_REG_CHARGER_MASK_1_RESET         0x00u
#define BQ25628E_REG_FAULT_MASK_0_RESET           0x00u
#define BQ25628E_REG_ADC_CONTROL_RESET            0x30u
#define BQ25628E_REG_ADC_FUNCTION_DISABLE_0_RESET 0x00u
#define BQ25628E_REG_ADC_RESULT_RESET             0x0000u /**< all ADC result registers */
/** Header says 02h although the PN field description identifies the
 *  BQ25628E as PN = 4h. Identification therefore checks PN only. */
#define BQ25628E_REG_PART_INFORMATION_RESET       0x02u

/* ---- Writable-bit masks (all other bits are reserved/read-only) --------- */
#define BQ25628E_REG_CHARGE_CURRENT_LIMIT_WMASK   0x07E0u
#define BQ25628E_REG_CHARGE_VOLTAGE_LIMIT_WMASK   0x0FF8u
#define BQ25628E_REG_INPUT_CURRENT_LIMIT_WMASK    0x0FF0u
#define BQ25628E_REG_INPUT_VOLTAGE_LIMIT_WMASK    0x3FE0u
#define BQ25628E_REG_MIN_SYSTEM_VOLTAGE_WMASK     0x0FC0u
#define BQ25628E_REG_PRECHARGE_CONTROL_WMASK      0x00F8u
#define BQ25628E_REG_TERMINATION_CONTROL_WMASK    0x00FCu
#define BQ25628E_REG_CHARGE_CONTROL_WMASK         0xFFu
#define BQ25628E_REG_CHARGE_TIMER_CONTROL_WMASK   0x8Fu
#define BQ25628E_REG_CHARGER_CONTROL_0_WMASK      0xFFu
#define BQ25628E_REG_CHARGER_CONTROL_1_WMASK      0xFDu
#define BQ25628E_REG_CHARGER_CONTROL_2_WMASK      0x1Fu
#define BQ25628E_REG_CHARGER_CONTROL_3_WMASK      0xE7u
#define BQ25628E_REG_NTC_CONTROL_0_WMASK          0x8Fu
#define BQ25628E_REG_NTC_CONTROL_1_WMASK          0xFFu
#define BQ25628E_REG_NTC_CONTROL_2_WMASK          0x7Fu
#define BQ25628E_REG_CHARGER_MASK_0_WMASK         0x7Fu
#define BQ25628E_REG_CHARGER_MASK_1_WMASK         0x09u
#define BQ25628E_REG_FAULT_MASK_0_WMASK           0xE9u
#define BQ25628E_REG_ADC_CONTROL_WMASK            0xFCu
#define BQ25628E_REG_ADC_FUNCTION_DISABLE_0_WMASK 0xFFu

/* ---- REG0x02 Charge Current Limit (16 bit) ------------------------------ */
#define BQ25628E_ICHG_MASK                  0x07E0u /**< bits 10:5, 40 mA/LSB */
#define BQ25628E_ICHG_SHIFT                 5
/* ---- REG0x04 Charge Voltage Limit (16 bit) ------------------------------ */
#define BQ25628E_VREG_MASK                  0x0FF8u /**< bits 11:3, 10 mV/LSB */
#define BQ25628E_VREG_SHIFT                 3
/* ---- REG0x06 Input Current Limit (16 bit) ------------------------------- */
#define BQ25628E_IINDPM_MASK                0x0FF0u /**< bits 11:4, 20 mA/LSB */
#define BQ25628E_IINDPM_SHIFT               4
/* ---- REG0x08 Input Voltage Limit (16 bit) ------------------------------- */
#define BQ25628E_VINDPM_MASK                0x3FE0u /**< bits 13:5, 40 mV/LSB */
#define BQ25628E_VINDPM_SHIFT               5
/* ---- REG0x0E Minimal System Voltage (16 bit) ---------------------------- */
#define BQ25628E_VSYSMIN_MASK               0x0FC0u /**< bits 11:6, 80 mV/LSB */
#define BQ25628E_VSYSMIN_SHIFT              6
/* ---- REG0x10 Pre-charge Control (16 bit) -------------------------------- */
#define BQ25628E_IPRECHG_MASK               0x00F8u /**< bits 7:3, 10 mA/LSB */
#define BQ25628E_IPRECHG_SHIFT              3
/* ---- REG0x12 Termination Control (16 bit) ------------------------------- */
#define BQ25628E_ITERM_MASK                 0x00FCu /**< bits 7:2, 5 mA/LSB */
#define BQ25628E_ITERM_SHIFT                2

/* ---- REG0x14 Charge Control --------------------------------------------- */
#define BQ25628E_Q1_FULLON_MASK             0x80u
#define BQ25628E_Q1_FULLON_SHIFT            7
#define BQ25628E_Q4_FULLON_MASK             0x40u
#define BQ25628E_Q4_FULLON_SHIFT            6
#define BQ25628E_ITRICKLE_MASK              0x20u
#define BQ25628E_ITRICKLE_SHIFT             5
#define BQ25628E_TOPOFF_TMR_MASK            0x18u
#define BQ25628E_TOPOFF_TMR_SHIFT           3
#define BQ25628E_EN_TERM_MASK               0x04u
#define BQ25628E_EN_TERM_SHIFT              2
#define BQ25628E_VINDPM_BAT_TRACK_MASK      0x02u
#define BQ25628E_VINDPM_BAT_TRACK_SHIFT     1
#define BQ25628E_VRECHG_MASK                0x01u
#define BQ25628E_VRECHG_SHIFT               0
/* ---- REG0x15 Charge Timer Control --------------------------------------- */
#define BQ25628E_DIS_STAT_MASK              0x80u
#define BQ25628E_DIS_STAT_SHIFT             7
#define BQ25628E_TMR2X_EN_MASK              0x08u
#define BQ25628E_TMR2X_EN_SHIFT             3
#define BQ25628E_EN_SAFETY_TMRS_MASK        0x04u
#define BQ25628E_EN_SAFETY_TMRS_SHIFT       2
#define BQ25628E_PRECHG_TMR_MASK            0x02u
#define BQ25628E_PRECHG_TMR_SHIFT           1
#define BQ25628E_CHG_TMR_MASK               0x01u
#define BQ25628E_CHG_TMR_SHIFT              0
/* ---- REG0x16 Charger Control 0 ------------------------------------------ */
#define BQ25628E_EN_AUTO_IBATDIS_MASK       0x80u
#define BQ25628E_EN_AUTO_IBATDIS_SHIFT      7
#define BQ25628E_FORCE_IBATDIS_MASK         0x40u
#define BQ25628E_FORCE_IBATDIS_SHIFT        6
#define BQ25628E_EN_CHG_MASK                0x20u
#define BQ25628E_EN_CHG_SHIFT               5
#define BQ25628E_EN_HIZ_MASK                0x10u
#define BQ25628E_EN_HIZ_SHIFT               4
#define BQ25628E_FORCE_PMID_DIS_MASK        0x08u
#define BQ25628E_FORCE_PMID_DIS_SHIFT       3
#define BQ25628E_WD_RST_MASK                0x04u /**< self-clearing */
#define BQ25628E_WD_RST_SHIFT               2
#define BQ25628E_WATCHDOG_MASK              0x03u
#define BQ25628E_WATCHDOG_SHIFT             0
/* ---- REG0x17 Charger Control 1 ------------------------------------------ */
#define BQ25628E_REG_RST_MASK               0x80u /**< self-clearing */
#define BQ25628E_REG_RST_SHIFT              7
#define BQ25628E_TREG_MASK                  0x40u
#define BQ25628E_TREG_SHIFT                 6
#define BQ25628E_SET_CONV_FREQ_MASK         0x30u
#define BQ25628E_SET_CONV_FREQ_SHIFT        4
#define BQ25628E_SET_CONV_STRN_MASK         0x0Cu
#define BQ25628E_SET_CONV_STRN_SHIFT        2
#define BQ25628E_VBUS_OVP_MASK              0x01u
#define BQ25628E_VBUS_OVP_SHIFT             0
/* ---- REG0x18 Charger Control 2 ------------------------------------------ */
#define BQ25628E_PFM_FWD_DIS_MASK           0x10u
#define BQ25628E_PFM_FWD_DIS_SHIFT          4
#define BQ25628E_BATFET_CTRL_WVBUS_MASK     0x08u
#define BQ25628E_BATFET_CTRL_WVBUS_SHIFT    3
#define BQ25628E_BATFET_DLY_MASK            0x04u
#define BQ25628E_BATFET_DLY_SHIFT           2
#define BQ25628E_BATFET_CTRL_MASK           0x03u
#define BQ25628E_BATFET_CTRL_SHIFT          0
/* ---- REG0x19 Charger Control 3 ------------------------------------------ */
#define BQ25628E_IBAT_PK_MASK               0xC0u
#define BQ25628E_IBAT_PK_SHIFT              6
#define BQ25628E_VBAT_UVLO_MASK             0x20u
#define BQ25628E_VBAT_UVLO_SHIFT            5
#define BQ25628E_EN_EXTILIM_MASK            0x04u
#define BQ25628E_EN_EXTILIM_SHIFT           2
#define BQ25628E_CHG_RATE_MASK              0x03u
#define BQ25628E_CHG_RATE_SHIFT             0
/* ---- REG0x1A NTC Control 0 ---------------------------------------------- */
#define BQ25628E_TS_IGNORE_MASK             0x80u
#define BQ25628E_TS_IGNORE_SHIFT            7
#define BQ25628E_TS_ISET_WARM_MASK          0x0Cu
#define BQ25628E_TS_ISET_WARM_SHIFT         2
#define BQ25628E_TS_ISET_COOL_MASK          0x03u
#define BQ25628E_TS_ISET_COOL_SHIFT         0
/* ---- REG0x1B NTC Control 1 ---------------------------------------------- */
#define BQ25628E_TS_TH1_TH2_TH3_MASK        0xE0u
#define BQ25628E_TS_TH1_TH2_TH3_SHIFT       5
#define BQ25628E_TS_TH4_TH5_TH6_MASK        0x1Cu
#define BQ25628E_TS_TH4_TH5_TH6_SHIFT       2
#define BQ25628E_TS_VSET_WARM_MASK          0x03u
#define BQ25628E_TS_VSET_WARM_SHIFT         0
/* ---- REG0x1C NTC Control 2 ---------------------------------------------- */
#define BQ25628E_TS_VSET_SYM_MASK           0x40u
#define BQ25628E_TS_VSET_SYM_SHIFT          6
#define BQ25628E_TS_VSET_PREWARM_MASK       0x30u
#define BQ25628E_TS_VSET_PREWARM_SHIFT      4
#define BQ25628E_TS_ISET_PREWARM_MASK       0x0Cu
#define BQ25628E_TS_ISET_PREWARM_SHIFT      2
#define BQ25628E_TS_ISET_PRECOOL_MASK       0x03u
#define BQ25628E_TS_ISET_PRECOOL_SHIFT      0
/* ---- REG0x1D Charger Status 0 ------------------------------------------- */
#define BQ25628E_ADC_DONE_STAT_MASK         0x40u
#define BQ25628E_ADC_DONE_STAT_SHIFT        6
#define BQ25628E_TREG_STAT_MASK             0x20u
#define BQ25628E_TREG_STAT_SHIFT            5
#define BQ25628E_VSYS_STAT_MASK             0x10u
#define BQ25628E_VSYS_STAT_SHIFT            4
#define BQ25628E_IINDPM_STAT_MASK           0x08u
#define BQ25628E_IINDPM_STAT_SHIFT          3
#define BQ25628E_VINDPM_STAT_MASK           0x04u
#define BQ25628E_VINDPM_STAT_SHIFT          2
#define BQ25628E_SAFETY_TMR_STAT_MASK       0x02u
#define BQ25628E_SAFETY_TMR_STAT_SHIFT      1
#define BQ25628E_WD_STAT_MASK               0x01u
#define BQ25628E_WD_STAT_SHIFT              0
/* ---- REG0x1E Charger Status 1 ------------------------------------------- */
#define BQ25628E_CHG_STAT_MASK              0x18u
#define BQ25628E_CHG_STAT_SHIFT             3
#define BQ25628E_VBUS_STAT_MASK             0x07u
#define BQ25628E_VBUS_STAT_SHIFT            0
/* ---- REG0x1F FAULT Status 0 --------------------------------------------- */
#define BQ25628E_VBUS_FAULT_STAT_MASK       0x80u
#define BQ25628E_VBUS_FAULT_STAT_SHIFT      7
#define BQ25628E_BAT_FAULT_STAT_MASK        0x40u
#define BQ25628E_BAT_FAULT_STAT_SHIFT       6
#define BQ25628E_SYS_FAULT_STAT_MASK        0x20u
#define BQ25628E_SYS_FAULT_STAT_SHIFT       5
#define BQ25628E_TSHUT_STAT_MASK            0x08u
#define BQ25628E_TSHUT_STAT_SHIFT           3
#define BQ25628E_TS_STAT_MASK               0x07u
#define BQ25628E_TS_STAT_SHIFT              0
/*
 * ---- REG0x20..0x22 flags and REG0x23..0x25 masks -------------------------
 * Flag register n (0x20+n) and mask register n (0x23+n) share one bit
 * layout. The driver maps byte n onto bits [8n+7:8n] of a 32-bit event word,
 * so the bit positions are given once, by bq25628e_event_t below.
 */
#define BQ25628E_FLAG0_VALID_BITS           0x7Fu /**< REG0x20 / REG0x23 */
#define BQ25628E_FLAG1_VALID_BITS           0x09u /**< REG0x21 / REG0x24 */
#define BQ25628E_FAULT_FLAG0_VALID_BITS     0xE9u /**< REG0x22 / REG0x25 */
/* ---- REG0x26 ADC Control ------------------------------------------------ */
#define BQ25628E_ADC_EN_MASK                0x80u
#define BQ25628E_ADC_EN_SHIFT               7
#define BQ25628E_ADC_RATE_MASK              0x40u
#define BQ25628E_ADC_RATE_SHIFT             6
#define BQ25628E_ADC_SAMPLE_MASK            0x30u
#define BQ25628E_ADC_SAMPLE_SHIFT           4
#define BQ25628E_ADC_AVG_MASK               0x08u
#define BQ25628E_ADC_AVG_SHIFT              3
#define BQ25628E_ADC_AVG_INIT_MASK          0x04u
#define BQ25628E_ADC_AVG_INIT_SHIFT         2
/* ---- REG0x27 ADC Function Disable 0: bit layout = bq25628e_adc_channel_t */
/* ---- ADC result registers (16 bit) -------------------------------------- */
#define BQ25628E_IBUS_ADC_MASK              0xFFFEu /**< 15:1, 2's compl., 2 mA/LSB    */
#define BQ25628E_IBUS_ADC_SHIFT             1
#define BQ25628E_IBUS_ADC_BITS              15
#define BQ25628E_IBAT_ADC_MASK              0xFFFCu /**< 15:2, 2's compl., 4 mA/LSB    */
#define BQ25628E_IBAT_ADC_SHIFT             2
#define BQ25628E_IBAT_ADC_BITS              14
#define BQ25628E_IBAT_ADC_ABORTED_RAW       0x8000u /**< polarity changed during conversion */
#define BQ25628E_VBUS_ADC_MASK              0x7FFCu /**< 14:2, 3.97 mV/LSB            */
#define BQ25628E_VBUS_ADC_SHIFT             2
#define BQ25628E_VPMID_ADC_MASK             0x7FFCu /**< 14:2, 3.97 mV/LSB            */
#define BQ25628E_VPMID_ADC_SHIFT            2
#define BQ25628E_VBAT_ADC_MASK              0x1FFEu /**< 12:1, 1.99 mV/LSB            */
#define BQ25628E_VBAT_ADC_SHIFT             1
#define BQ25628E_VSYS_ADC_MASK              0x1FFEu /**< 12:1, 1.99 mV/LSB            */
#define BQ25628E_VSYS_ADC_SHIFT             1
#define BQ25628E_TS_ADC_MASK                0x0FFFu /**< 11:0, 0.0961 %/LSB           */
#define BQ25628E_TS_ADC_SHIFT               0
#define BQ25628E_TDIE_ADC_MASK              0x0FFFu /**< 11:0, 2's compl., 0.5 degC   */
#define BQ25628E_TDIE_ADC_SHIFT             0
#define BQ25628E_TDIE_ADC_BITS              12
/* ---- REG0x38 Part Information ------------------------------------------- */
#define BQ25628E_PN_MASK                    0x38u
#define BQ25628E_PN_SHIFT                   3
#define BQ25628E_DEV_REV_MASK               0x07u
#define BQ25628E_DEV_REV_SHIFT              0

/* ========================================================================== */
/* 4. Enumerations                                                            */
/* ========================================================================== */

/** Policy for engineering values that are not an exact multiple of the step. */
typedef enum {
    BQ25628E_QUANT_ROUND_DOWN = 0, /**< Round toward the next lower step (default). */
    BQ25628E_QUANT_REJECT     = 1, /**< Return ESP_ERR_INVALID_ARG.                 */
} bq25628e_quantization_t;

/** CHG_STAT, REG0x1E[4:3]. */
typedef enum {
    BQ25628E_CHG_STATE_NOT_CHARGING = 0, /**< Not charging or charge terminated */
    BQ25628E_CHG_STATE_CC           = 1, /**< Trickle, pre-charge or fast charge (CC) */
    BQ25628E_CHG_STATE_CV           = 2, /**< Taper charge (CV) */
    BQ25628E_CHG_STATE_TOPOFF       = 3, /**< Top-off timer active */
} bq25628e_charge_state_t;

/** VBUS_STAT, REG0x1E[2:0]. Only two codes are documented. */
typedef enum {
    BQ25628E_VBUS_STAT_NONE            = 0, /**< Not powered from VBUS */
    BQ25628E_VBUS_STAT_UNKNOWN_ADAPTER = 4, /**< Unknown adapter (default IINDPM) */
} bq25628e_vbus_status_t;

/** TS_STAT, REG0x1F[2:0]. */
typedef enum {
    BQ25628E_TS_ZONE_NORMAL     = 0,
    BQ25628E_TS_ZONE_COLD       = 1, /**< Cold, or TS bias rail not available */
    BQ25628E_TS_ZONE_HOT        = 2,
    BQ25628E_TS_ZONE_COOL       = 3,
    BQ25628E_TS_ZONE_WARM       = 4,
    BQ25628E_TS_ZONE_PRECOOL    = 5,
    BQ25628E_TS_ZONE_PREWARM    = 6,
    BQ25628E_TS_ZONE_BIAS_FAULT = 7, /**< TS pin bias reference fault */
} bq25628e_ts_zone_t;

/** ITRICKLE, REG0x14[5]. Applies while VBAT < VBAT_SHORTZ (2.25 V typ). */
typedef enum {
    BQ25628E_TRICKLE_10MA = 0,
    BQ25628E_TRICKLE_40MA = 1,
} bq25628e_trickle_current_t;

/** TOPOFF_TMR, REG0x14[4:3]. Typical values (Table 7.6). */
typedef enum {
    BQ25628E_TOPOFF_DISABLED = 0,
    BQ25628E_TOPOFF_17MIN    = 1,
    BQ25628E_TOPOFF_35MIN    = 2,
    BQ25628E_TOPOFF_52MIN    = 3,
} bq25628e_topoff_timer_t;

/** VRECHG, REG0x14[0]: recharge threshold below VREG. */
typedef enum {
    BQ25628E_RECHG_100MV = 0,
    BQ25628E_RECHG_200MV = 1,
} bq25628e_recharge_offset_t;

/** PRECHG_TMR, REG0x15[1]. */
typedef enum {
    BQ25628E_PRECHG_TMR_2H30  = 0, /**< 2.5 h  */
    BQ25628E_PRECHG_TMR_0H37  = 1, /**< 0.62 h */
} bq25628e_precharge_timer_t;

/** CHG_TMR, REG0x15[0]. */
typedef enum {
    BQ25628E_FASTCHG_TMR_14H30 = 0, /**< 14.5 h */
    BQ25628E_FASTCHG_TMR_28H   = 1, /**< 28 h   */
} bq25628e_fastcharge_timer_t;

/** WATCHDOG, REG0x16[1:0]. */
typedef enum {
    BQ25628E_WATCHDOG_DISABLED = 0,
    BQ25628E_WATCHDOG_50S      = 1, /**< POR default */
    BQ25628E_WATCHDOG_100S     = 2,
    BQ25628E_WATCHDOG_200S     = 3,
} bq25628e_watchdog_t;

/** TREG, REG0x17[6]: junction-temperature regulation threshold. */
typedef enum {
    BQ25628E_TREG_60C  = 0,
    BQ25628E_TREG_120C = 1,
} bq25628e_treg_t;

/** SET_CONV_FREQ, REG0x17[5:4]. Code 3 is reserved and rejected. */
typedef enum {
    BQ25628E_CONV_FREQ_1500KHZ = 0,
    BQ25628E_CONV_FREQ_1350KHZ = 1,
    BQ25628E_CONV_FREQ_1650KHZ = 2,
} bq25628e_conv_freq_t;

/** SET_CONV_STRN, REG0x17[3:2]. Code 2 is reserved and rejected. */
typedef enum {
    BQ25628E_CONV_STRENGTH_WEAK   = 0,
    BQ25628E_CONV_STRENGTH_NORMAL = 1,
    BQ25628E_CONV_STRENGTH_STRONG = 3,
} bq25628e_conv_strength_t;

/** VBUS_OVP, REG0x17[0]. */
typedef enum {
    BQ25628E_VBUS_OVP_6V3  = 0, /**< Register text: 6.3 V; EC table: 6.4 V typ rising */
    BQ25628E_VBUS_OVP_18V5 = 1, /**< 18.5 V typ rising (POR default) */
} bq25628e_vbus_ovp_t;

/** BATFET_CTRL, REG0x18[1:0]. */
typedef enum {
    BQ25628E_BATFET_NORMAL       = 0,
    BQ25628E_BATFET_SHUTDOWN     = 1,
    BQ25628E_BATFET_SHIP         = 2,
    BQ25628E_BATFET_SYSTEM_RESET = 3,
} bq25628e_batfet_mode_t;

/** BATFET_DLY, REG0x18[2]: delay before a BATFET_CTRL action is taken. */
typedef enum {
    BQ25628E_BATFET_DLY_25MS  = 0,
    BQ25628E_BATFET_DLY_12S5  = 1, /**< 12.5 s, POR default */
} bq25628e_batfet_delay_t;

/** IBAT_PK, REG0x19[7:6]. Codes 0 and 1 are reserved and rejected. */
typedef enum {
    BQ25628E_IBAT_PK_6A  = 2,
    BQ25628E_IBAT_PK_12A = 3, /**< POR default */
} bq25628e_ibat_pk_t;

/** VBAT_UVLO, REG0x19[5]. */
typedef enum {
    BQ25628E_VBAT_UVLO_2V2 = 0, /**< VBAT_UVLO 2.2 V, VBAT_SHORT 2.05 V (default) */
    BQ25628E_VBAT_UVLO_1V8 = 1, /**< VBAT_UVLO 1.8 V, VBAT_SHORT 1.85 V */
} bq25628e_vbat_uvlo_t;

/** CHG_RATE, REG0x19[1:0]: battery C-rate used to scale JEITA fold-back. */
typedef enum {
    BQ25628E_CHG_RATE_1C = 0,
    BQ25628E_CHG_RATE_2C = 1,
    BQ25628E_CHG_RATE_4C = 2,
    BQ25628E_CHG_RATE_6C = 3,
} bq25628e_chg_rate_t;

/** TS_ISET_x: charge current in a temperature zone (Table 8-2). */
typedef enum {
    BQ25628E_TS_ISET_SUSPEND   = 0, /**< Charging suspended */
    BQ25628E_TS_ISET_20PCT     = 1, /**< 20 % of ICHG (divided by CHG_RATE) */
    BQ25628E_TS_ISET_40PCT     = 2, /**< 40 % of ICHG (divided by CHG_RATE) */
    BQ25628E_TS_ISET_UNCHANGED = 3, /**< 100 % of ICHG */
} bq25628e_ts_iset_t;

/** TS_VSET_x: charge voltage in a temperature zone. */
typedef enum {
    BQ25628E_TS_VSET_MINUS_300MV = 0,
    BQ25628E_TS_VSET_MINUS_200MV = 1,
    BQ25628E_TS_VSET_MINUS_100MV = 2,
    BQ25628E_TS_VSET_UNCHANGED   = 3,
} bq25628e_ts_vset_t;

/**
 * TS_TH1_TH2_TH3, REG0x1B[7:5]. Names give the nominal TH1/TH2/TH3
 * temperatures for a 103AT NTC with the datasheet RT1/RT2 network.
 * The comparators really work on TS voltage as a percentage of the bias
 * reference; use bq25628e_get_ts_thresholds() for the percentages.
 */
typedef enum {
    BQ25628E_TS_TH123_0C_5C_15C   = 0,
    BQ25628E_TS_TH123_0C_10C_15C  = 1, /**< POR default */
    BQ25628E_TS_TH123_0C_15C_20C  = 2,
    BQ25628E_TS_TH123_0C_20C_20C  = 3,
    BQ25628E_TS_TH123_M5C_5C_15C  = 4,
    BQ25628E_TS_TH123_M5C_10C_15C = 5,
    BQ25628E_TS_TH123_M5C_10C_20C = 6,
    BQ25628E_TS_TH123_0C_10C_20C  = 7,
} bq25628e_ts_th123_t;

/** TS_TH4_TH5_TH6, REG0x1B[4:2]. Same naming convention as above. */
typedef enum {
    BQ25628E_TS_TH456_35C_40C_60C = 0,
    BQ25628E_TS_TH456_35C_45C_60C = 1, /**< POR default */
    BQ25628E_TS_TH456_35C_50C_60C = 2,
    BQ25628E_TS_TH456_40C_55C_60C = 3,
    BQ25628E_TS_TH456_35C_40C_50C = 4,
    BQ25628E_TS_TH456_35C_45C_50C = 5,
    BQ25628E_TS_TH456_40C_45C_60C = 6,
    BQ25628E_TS_TH456_40C_50C_60C = 7,
} bq25628e_ts_th456_t;

/** ADC_RATE, REG0x26[6]. */
typedef enum {
    BQ25628E_ADC_MODE_CONTINUOUS = 0,
    BQ25628E_ADC_MODE_ONE_SHOT   = 1,
} bq25628e_adc_mode_t;

/** ADC_SAMPLE, REG0x26[5:4]: effective resolution / conversion time. */
typedef enum {
    BQ25628E_ADC_RES_12BIT = 0, /**< 30 ms per measurement   */
    BQ25628E_ADC_RES_11BIT = 1, /**< 15 ms per measurement   */
    BQ25628E_ADC_RES_10BIT = 2, /**< 7.5 ms per measurement  */
    BQ25628E_ADC_RES_9BIT  = 3, /**< 3.75 ms, POR default    */
} bq25628e_adc_resolution_t;

/**
 * ADC_AVG_INIT, REG0x26[2]. Datasheet: plain R/W. Observed on PN=4 REV=2:
 * a written 1 reads back as 0, so it behaves as a trigger bit. The driver
 * does not verify it, and bq25628e_get_adc_config() may report EXISTING
 * even after NEW was written.
 */
typedef enum {
    BQ25628E_ADC_AVG_INIT_EXISTING = 0, /**< start average from register value */
    BQ25628E_ADC_AVG_INIT_NEW      = 1, /**< start average from a new conversion */
} bq25628e_adc_avg_init_t;

/**
 * ADC channels. Values equal the bit positions of REG0x27 (where a 1
 * DISABLES the channel); the driver inverts them, so in this API a set
 * bit always means "channel enabled / requested".
 */
typedef enum {
    BQ25628E_ADC_CH_VPMID = 1u << 0,
    BQ25628E_ADC_CH_TDIE  = 1u << 1,
    BQ25628E_ADC_CH_TS    = 1u << 2,
    BQ25628E_ADC_CH_VSYS  = 1u << 3,
    BQ25628E_ADC_CH_VBAT  = 1u << 4,
    BQ25628E_ADC_CH_VBUS  = 1u << 5,
    BQ25628E_ADC_CH_IBAT  = 1u << 6,
    BQ25628E_ADC_CH_IBUS  = 1u << 7,
} bq25628e_adc_channel_t;
#define BQ25628E_ADC_CH_ALL   0xFFu
#define BQ25628E_ADC_CH_COUNT 8u

/**
 * Interrupt / flag events. Bit n of byte k corresponds to bit n of
 * REG(0x20+k) (flags) and REG(0x23+k) (masks).
 */
typedef enum {
    BQ25628E_EVT_WD          = 1u << 0,  /**< Watchdog expired                 */
    BQ25628E_EVT_SAFETY_TMR  = 1u << 1,  /**< Safety timer expired              */
    BQ25628E_EVT_VINDPM      = 1u << 2,  /**< Entered VINDPM regulation         */
    BQ25628E_EVT_IINDPM      = 1u << 3,  /**< Entered IINDPM/ILIM regulation    */
    BQ25628E_EVT_VSYS        = 1u << 4,  /**< Entered/exited VSYSMIN regulation */
    BQ25628E_EVT_TREG        = 1u << 5,  /**< Entered thermal regulation        */
    BQ25628E_EVT_ADC_DONE    = 1u << 6,  /**< One-shot ADC conversion complete  */
    BQ25628E_EVT_VBUS        = 1u << 8,  /**< VBUS status changed               */
    BQ25628E_EVT_CHG         = 1u << 11, /**< Charge status changed             */
    BQ25628E_EVT_TS          = 1u << 16, /**< TS zone changed                   */
    BQ25628E_EVT_TSHUT       = 1u << 19, /**< Thermal shutdown                  */
    BQ25628E_EVT_SYS_FAULT   = 1u << 21, /**< SYS OVP or SYS short              */
    BQ25628E_EVT_BAT_FAULT   = 1u << 22, /**< Battery OCP or battery OVP        */
    BQ25628E_EVT_VBUS_FAULT  = 1u << 23, /**< VBUS OVP or sleep comparator      */
} bq25628e_event_t;
#define BQ25628E_EVT_ALL                                                       \
    ((uint32_t)BQ25628E_FLAG0_VALID_BITS | ((uint32_t)BQ25628E_FLAG1_VALID_BITS << 8) | \
     ((uint32_t)BQ25628E_FAULT_FLAG0_VALID_BITS << 16))

/* ========================================================================== */
/* 5. Configuration structures                                                */
/* ========================================================================== */

/** Driver / transport configuration for bq25628e_init(). */
typedef struct {
    /** Existing device handle created by the application (preferred). If
     *  NULL, the driver attaches a device to i2c_bus itself. */
    i2c_master_dev_handle_t i2c_dev;
    /** Bus used when i2c_dev is NULL. The driver never creates/owns a bus. */
    i2c_master_bus_handle_t i2c_bus;
    /** 7-bit address; 0 selects BQ25628E_I2C_ADDRESS. Used only for attach. */
    uint8_t i2c_address;
    /** SCL speed. Used for attach and for the timing warning. 0 = 100 kHz. */
    uint32_t scl_speed_hz;
    /** Per-transaction timeout in ms; 0 = BQ25628E_I2C_DEFAULT_TIMEOUT_MS. */
    int xfer_timeout_ms;
    /** Minimum idle time between transactions in us; 0 = default (100 us). */
    uint32_t min_xfer_gap_us;
    /** Rounding policy for engineering values. */
    bq25628e_quantization_t quantization;
    /** Read back each configuration write and compare (recommended). */
    bool verify_writes;
    /** Skip the part-number check in bq25628e_init() (not recommended). */
    bool skip_id_check;
} bq25628e_config_t;

/** Default driver configuration: attach to a bus at 0x6A, 100 kHz. */
#define BQ25628E_CONFIG_DEFAULT() {                       \
    .i2c_dev = NULL,                                      \
    .i2c_bus = NULL,                                      \
    .i2c_address = BQ25628E_I2C_ADDRESS,                  \
    .scl_speed_hz = BQ25628E_I2C_SCL_HZ_RECOMMENDED,      \
    .xfer_timeout_ms = BQ25628E_I2C_DEFAULT_TIMEOUT_MS,   \
    .min_xfer_gap_us = BQ25628E_I2C_DEFAULT_GAP_US,       \
    .quantization = BQ25628E_QUANT_ROUND_DOWN,            \
    .verify_writes = true,                                \
    .skip_id_check = false,                               \
}

/**
 * Battery temperature (TS / JEITA-style) profile.
 * Zone ordering, cold to hot:
 *   COLD | TH1 | COOL | TH2 | PRECOOL | TH3 | NORMAL | TH4 | PREWARM | TH5 | WARM | TH6 | HOT
 * COLD and HOT always suspend charging.
 */
typedef struct {
    bool ts_ignore;                    /**< TS_IGNORE: treat TS as always good */
    bq25628e_ts_th123_t th123;         /**< TH1/TH2/TH3 thresholds  */
    bq25628e_ts_th456_t th456;         /**< TH4/TH5/TH6 thresholds  */
    bq25628e_ts_iset_t iset_cool;      /**< TS_ISET_COOL     (TH1..TH2) */
    bq25628e_ts_iset_t iset_precool;   /**< TS_ISET_PRECOOL  (TH2..TH3) */
    bq25628e_ts_iset_t iset_prewarm;   /**< TS_ISET_PREWARM  (TH4..TH5) */
    bq25628e_ts_iset_t iset_warm;      /**< TS_ISET_WARM     (TH5..TH6) */
    bq25628e_ts_vset_t vset_prewarm;   /**< TS_VSET_PREWARM  */
    bq25628e_ts_vset_t vset_warm;      /**< TS_VSET_WARM     */
    /** TS_VSET_SYM: if true, PRECOOL uses vset_prewarm and COOL uses vset_warm;
     *  if false, VREG is unchanged in PRECOOL/COOL. */
    bool vset_symmetric;
    bq25628e_chg_rate_t chg_rate;      /**< CHG_RATE fold-back scaling */
} bq25628e_ts_config_t;

/** POR-default TS profile (REG0x1A=0Dh, 0x1B=25h, 0x1C=3Fh, CHG_RATE=1C). */
#define BQ25628E_TS_CONFIG_DEFAULT() {                      \
    .ts_ignore = false,                                     \
    .th123 = BQ25628E_TS_TH123_0C_10C_15C,                  \
    .th456 = BQ25628E_TS_TH456_35C_45C_60C,                 \
    .iset_cool = BQ25628E_TS_ISET_20PCT,                    \
    .iset_precool = BQ25628E_TS_ISET_UNCHANGED,             \
    .iset_prewarm = BQ25628E_TS_ISET_UNCHANGED,             \
    .iset_warm = BQ25628E_TS_ISET_UNCHANGED,                \
    .vset_prewarm = BQ25628E_TS_VSET_UNCHANGED,             \
    .vset_warm = BQ25628E_TS_VSET_MINUS_200MV,              \
    .vset_symmetric = false,                                \
    .chg_rate = BQ25628E_CHG_RATE_1C,                       \
}

/** Complete charging configuration for bq25628e_configure_charging(). */
typedef struct {
    uint16_t charge_voltage_mv;        /**< VREG 3500..4800 mV, 10 mV step  */
    uint16_t charge_current_ma;        /**< ICHG 40..2000 mA, 40 mA step    */
    uint16_t precharge_current_ma;     /**< IPRECHG 10..310 mA, 10 mA step  */
    uint16_t termination_current_ma;   /**< ITERM 5..310 mA, 5 mA step      */
    bq25628e_trickle_current_t trickle_current;
    bq25628e_recharge_offset_t recharge_offset;
    bool termination_enable;           /**< EN_TERM */
    bq25628e_topoff_timer_t topoff_timer;
    bool safety_timers_enable;         /**< EN_SAFETY_TMRS (trickle, pre, fast) */
    bq25628e_precharge_timer_t precharge_timer;
    bq25628e_fastcharge_timer_t fastcharge_timer;
    bool timer_half_rate_in_dpm;       /**< TMR2X_EN: slow timers 2x in DPM/TREG */
    bool apply_ts_config;              /**< write .ts as part of this call */
    bq25628e_ts_config_t ts;           /**< temperature-dependent settings */
    /** Final EN_CHG state. Charging is never enabled unless this is true.
     *  Charging is also gated by the CE pin (must be LOW). */
    bool enable_charging;
} bq25628e_charge_config_t;

/** Input source and power-path configuration. */
typedef struct {
    uint16_t input_current_limit_ma;   /**< IINDPM 100..3200 mA, 20 mA step */
    uint16_t input_voltage_limit_mv;   /**< VINDPM 3800..16800 mV, 40 mV step */
    bool vindpm_bat_track;             /**< VINDPM = max(VINDPM, VBAT+400 mV) */
    bool ext_ilim_enable;              /**< EN_EXTILIM: honour ILIM resistor */
    bq25628e_vbus_ovp_t vbus_ovp;      /**< Input OVP threshold */
    uint16_t min_system_voltage_mv;    /**< VSYSMIN 2560..3840 mV, 80 mV step */
    bool q1_full_on;                   /**< Q1_FULLON: RBFET always 26 mOhm */
} bq25628e_input_config_t;

/** Battery / IC protection configuration. */
typedef struct {
    bq25628e_ibat_pk_t ibat_peak_limit;     /**< IBAT_PK discharge OCP */
    bq25628e_vbat_uvlo_t vbat_uvlo;         /**< VBAT_UVLO / VBAT_SHORT */
    bool auto_bat_discharge_on_ovp;         /**< EN_AUTO_IBATDIS */
    bq25628e_treg_t thermal_regulation;     /**< TREG */
} bq25628e_protection_config_t;

/** ADC configuration. */
typedef struct {
    bool enable;                            /**< ADC_EN (one-shot: starts a conversion) */
    bq25628e_adc_mode_t mode;               /**< ADC_RATE */
    bq25628e_adc_resolution_t resolution;   /**< ADC_SAMPLE */
    bool averaging;                         /**< ADC_AVG: running average */
    bq25628e_adc_avg_init_t avg_init;       /**< ADC_AVG_INIT */
    uint8_t channels;                       /**< bq25628e_adc_channel_t mask of ENABLED channels */
} bq25628e_adc_config_t;

/* ========================================================================== */
/* 6. Telemetry structures                                                    */
/* ========================================================================== */

/** Decoded ADC telemetry. Only channels set in valid_channels are meaningful. */
typedef struct {
    int32_t  input_current_ma;      /**< IBUS, +: VBUS -> PMID, 2 mA LSB      */
    int32_t  battery_current_ma;    /**< IBAT, +: charging, -: discharging, 4 mA LSB */
    uint32_t input_voltage_mv;      /**< VBUS, 3.97 mV LSB                    */
    uint32_t pmid_voltage_mv;       /**< VPMID, 3.97 mV LSB                   */
    uint32_t battery_voltage_mv;    /**< VBAT, 1.99 mV LSB                    */
    uint32_t system_voltage_mv;     /**< VSYS, 1.99 mV LSB                    */
    uint32_t ts_percent_x100;       /**< TS as % of bias reference x100 (0.0961 % LSB) */
    int32_t  die_temp_c_x10;        /**< TDIE in 0.1 degC (0.5 degC LSB)      */
    uint8_t  requested_channels;    /**< channels the caller asked for        */
    uint8_t  valid_channels;        /**< requested, enabled in REG0x27, and not aborted */
    bool     adc_enabled;           /**< ADC_EN when the snapshot was taken   */
    bool     adc_one_shot;          /**< ADC_RATE when the snapshot was taken */
    bool     ibat_aborted;          /**< IBAT reported 0x8000 (polarity change) */
} bq25628e_telemetry_t;

/** VBUS/IBUS snapshot for application-level input-power (e.g. solar) control. */
typedef struct {
    uint32_t vbus_mv;
    int32_t  ibus_ma;
    int32_t  power_mw;              /**< vbus_mv * ibus_ma / 1000 */
    bool     valid;                 /**< both channels enabled */
} bq25628e_input_power_t;

/** Typical TS comparator thresholds (percent of bias reference x10). */
typedef struct {
    uint16_t cold_pct_x10,    cold_exit_pct_x10;    /**< TH1 rising / falling   */
    uint16_t cool_pct_x10,    cool_exit_pct_x10;    /**< TH2 rising / falling   */
    uint16_t precool_pct_x10, precool_exit_pct_x10; /**< TH3 rising / falling   */
    uint16_t prewarm_pct_x10, prewarm_exit_pct_x10; /**< TH4 falling / rising   */
    uint16_t warm_pct_x10,    warm_exit_pct_x10;    /**< TH5 falling / rising   */
    uint16_t hot_pct_x10,     hot_exit_pct_x10;     /**< TH6 falling / rising   */
    int8_t th1_c, th2_c, th3_c, th4_c, th5_c, th6_c; /**< nominal 103AT temps   */
} bq25628e_ts_thresholds_t;

/* ========================================================================== */
/* 7. Status and fault structures                                             */
/* ========================================================================== */

/** Decoded REG0x1F FAULT_Status_0 (real-time, not latched). */
typedef struct {
    bool vbus_fault;              /**< VBUS OVP or sleep comparator          */
    bool bat_fault;               /**< battery OCP or battery OVP            */
    bool sys_fault;               /**< SYS short or SYS OVP                  */
    bool thermal_shutdown;        /**< TSHUT                                 */
    bq25628e_ts_zone_t ts_zone;   /**< TS_STAT                               */
    bool any;                     /**< any of the above, or TS COLD/HOT/bias fault */
} bq25628e_faults_t;

/** Decoded REG0x1D..0x1F status (real-time; reading does not clear flags). */
typedef struct {
    bq25628e_charge_state_t charge_state;
    uint8_t vbus_status;          /**< raw VBUS_STAT, compare with bq25628e_vbus_status_t */
    bool vbus_present;            /**< VBUS_STAT != 000 (device powered from VBUS) */
    bool adc_done;                /**< one-shot only */
    bool thermal_regulation;
    bool vsysmin_regulation;
    bool iindpm_regulation;       /**< IINDPM or ILIM loop active */
    bool vindpm_regulation;
    bool safety_timer_expired;
    bool watchdog_expired;        /**< WD_STAT: device is in default mode */
    bq25628e_faults_t faults;
    uint8_t raw[3];               /**< REG0x1D, 0x1E, 0x1F */
} bq25628e_status_t;

/** Result of bq25628e_service_interrupt(). */
typedef struct {
    uint32_t events;              /**< bq25628e_event_t mask latched since last call */
    bq25628e_status_t status;     /**< status read in the same transaction */
} bq25628e_irq_info_t;

/** Full decoded configuration snapshot (bq25628e_read_device_config()). */
typedef struct {
    bq25628e_charge_config_t charge;          /**< .apply_ts_config set true, .ts filled */
    bq25628e_input_config_t input;
    bq25628e_protection_config_t protection;
    bq25628e_adc_config_t adc;
    bq25628e_watchdog_t watchdog;
    bool hiz_enabled;
    bool q4_full_on;
    bool force_bat_discharge;
    bool force_pmid_discharge;
    bool pfm_disabled;
    bool stat_pin_disabled;
    bq25628e_conv_freq_t conv_freq;           /**< raw value 3 would be reserved */
    uint8_t conv_strength;                    /**< raw SET_CONV_STRN */
    bq25628e_batfet_mode_t batfet_mode;
    bq25628e_batfet_delay_t batfet_delay;
    bool batfet_ctrl_with_vbus;
    uint32_t interrupt_mask;                  /**< masked events */
    uint8_t part_number;
    uint8_t device_revision;
} bq25628e_device_config_t;

/* ========================================================================== */
/* 8. Device context                                                          */
/* ========================================================================== */

/**
 * Device context. Allocate it statically (or on a long-lived stack frame)
 * and pass it to every call. Treat all members as private.
 */
typedef struct {
    i2c_master_dev_handle_t i2c_dev;
    uint8_t  i2c_address;
    bool     owns_i2c_dev;           /**< driver attached the device itself */
    bool     initialized;
    bool     verify_writes;
    bq25628e_quantization_t quantization;
    uint32_t scl_speed_hz;
    int      xfer_timeout_ms;
    uint32_t min_xfer_gap_us;
    int64_t  last_xfer_end_us;       /**< esp_timer time of last bus activity */
    uint8_t  flag_cache[3];          /**< latched flags not yet given to the app */
    uint8_t  part_number;
    uint8_t  device_revision;
    SemaphoreHandle_t lock;
    StaticSemaphore_t lock_storage;
} bq25628e_t;

/* ========================================================================== */
/* 9. Low-level API (Layer A)                                                 */
/* ========================================================================== */

/**
 * @brief Initialise a driver instance. Performs no register WRITES, so the
 *        device stays in default mode and the watchdog is not started.
 * @param dev  Caller-provided storage, must outlive the driver instance.
 * @param cfg  Configuration; either cfg->i2c_dev or cfg->i2c_bus must be set.
 * @return ESP_OK; ESP_ERR_INVALID_ARG; ESP_ERR_NOT_FOUND if the part number
 *         is not BQ25628E; I2C error codes.
 */
esp_err_t bq25628e_init(bq25628e_t *dev, const bq25628e_config_t *cfg);

/**
 * @brief Release the driver instance. Removes the I2C device only if the
 *        driver attached it. Does not change any charger register.
 */
esp_err_t bq25628e_deinit(bq25628e_t *dev);

/**
 * @brief Read one 8-bit register, or one byte of a 16-bit register.
 * @param reg Documented address 0x02..0x38. Reading a flag register clears it
 *            in hardware; the value is also latched into the driver's flag copy.
 */
esp_err_t bq25628e_read_reg(bq25628e_t *dev, uint8_t reg, uint8_t *value);

/**
 * @brief Write an 8-bit R/W register. Bits outside the writable mask must be
 *        0 in @p value; reserved bits are preserved from the device.
 * @return ESP_ERR_INVALID_ARG for read-only/undocumented registers, for
 *         addresses belonging to a 16-bit register, or for reserved bits set.
 */
esp_err_t bq25628e_write_reg(bq25628e_t *dev, uint8_t reg, uint8_t value);

/**
 * @brief Read a 16-bit register (little-endian, LSB at @p reg, single burst).
 * @param reg Even base address of a 16-bit register.
 */
esp_err_t bq25628e_read_reg16(bq25628e_t *dev, uint8_t reg, uint16_t *value);

/**
 * @brief Write a 16-bit R/W register in one 2-byte transaction (8.6.1).
 *        Same reserved-bit rules as bq25628e_write_reg().
 */
esp_err_t bq25628e_write_reg16(bq25628e_t *dev, uint8_t reg, uint16_t value);

/**
 * @brief Read-modify-write the bits in @p mask of an 8-bit R/W register.
 * @param mask Must be a subset of the register's writable bits.
 */
esp_err_t bq25628e_update_bits(bq25628e_t *dev, uint8_t reg, uint8_t mask, uint8_t value);

/** @brief 16-bit variant of bq25628e_update_bits(). */
esp_err_t bq25628e_update_bits16(bq25628e_t *dev, uint8_t reg, uint16_t mask, uint16_t value);

/**
 * @brief Burst-read consecutive registers. @p start..@p start+len-1 must lie
 *        within 0x02..0x38. Flags read this way are latched into the driver.
 */
esp_err_t bq25628e_read_regs(bq25628e_t *dev, uint8_t start, uint8_t *buf, size_t len);

/**
 * @brief Read every documented register into @p map indexed by address.
 *        Undocumented addresses are left at 0. Flag values are latched.
 */
esp_err_t bq25628e_dump_registers(bq25628e_t *dev, uint8_t map[BQ25628E_REG_MAP_SIZE]);

/* ========================================================================== */
/* 10. High-level configuration API (Layer B)                                 */
/* ========================================================================== */
/*
 * All setters take engineering units. Values outside the documented range
 * are rejected with ESP_ERR_INVALID_ARG. Values inside the range that are not
 * a multiple of the step are rounded down or rejected, per cfg.quantization.
 */

/* ---- Charging ------------------------------------------------------------ */

/**
 * @brief Apply a complete charging configuration in a safe order:
 *        validate everything -> EN_CHG=0 -> timers -> VREG -> ICHG -> IPRECHG
 *        -> ITERM -> charge-control bits -> TS profile -> EN_CHG as requested.
 *        Stops at the first failed write and returns its error (charging then
 *        stays disabled). Toggling EN_CHG restarts the charge cycle/timers.
 */
esp_err_t bq25628e_configure_charging(bq25628e_t *dev, const bq25628e_charge_config_t *cfg);
/** @brief Read back the charging configuration (TS profile included). */
esp_err_t bq25628e_get_charging_config(bq25628e_t *dev, bq25628e_charge_config_t *cfg);
/** @brief Fill @p cfg with the datasheet POR defaults (no I2C access). */
void bq25628e_get_default_charge_config(bq25628e_charge_config_t *cfg);

/** @brief VREG, 3500..4800 mV, 10 mV step. */
esp_err_t bq25628e_set_charge_voltage(bq25628e_t *dev, uint16_t mv);
esp_err_t bq25628e_get_charge_voltage(bq25628e_t *dev, uint16_t *mv);
/**
 * @brief ICHG, 40..2000 mA, 40 mA step (>= 80 mA while Q4_FULLON = 1).
 *        Note: watchdog expiry halves ICHG (rounded down).
 */
esp_err_t bq25628e_set_charge_current(bq25628e_t *dev, uint16_t ma);
esp_err_t bq25628e_get_charge_current(bq25628e_t *dev, uint16_t *ma);
/** @brief IPRECHG, 10..310 mA, 10 mA step (>= 80 mA while Q4_FULLON = 1). */
esp_err_t bq25628e_set_precharge_current(bq25628e_t *dev, uint16_t ma);
esp_err_t bq25628e_get_precharge_current(bq25628e_t *dev, uint16_t *ma);
/** @brief ITERM, 5..310 mA, 5 mA step (>= 60 mA while Q4_FULLON = 1). */
esp_err_t bq25628e_set_termination_current(bq25628e_t *dev, uint16_t ma);
esp_err_t bq25628e_get_termination_current(bq25628e_t *dev, uint16_t *ma);
/** @brief ITRICKLE (10 or 40 mA) used while VBAT < VBAT_SHORTZ. */
esp_err_t bq25628e_set_trickle_current(bq25628e_t *dev, bq25628e_trickle_current_t sel);
/** @brief VRECHG offset below VREG (100 or 200 mV). */
esp_err_t bq25628e_set_recharge_offset(bq25628e_t *dev, bq25628e_recharge_offset_t sel);
/** @brief EN_TERM. Must be written before termination occurs to take effect. */
esp_err_t bq25628e_set_termination_enable(bq25628e_t *dev, bool enable);
/** @brief TOPOFF_TMR. Latched when termination is detected (8.3.5.3). */
esp_err_t bq25628e_set_topoff_timer(bq25628e_t *dev, bq25628e_topoff_timer_t sel);
/** @brief EN_SAFETY_TMRS (trickle 1 h fixed, pre-charge, fast charge). */
esp_err_t bq25628e_set_safety_timers_enable(bq25628e_t *dev, bool enable);
/** @brief PRECHG_TMR (2.5 h / 0.62 h). */
esp_err_t bq25628e_set_precharge_timer(bq25628e_t *dev, bq25628e_precharge_timer_t sel);
/** @brief CHG_TMR (14.5 h / 28 h). */
esp_err_t bq25628e_set_fastcharge_timer(bq25628e_t *dev, bq25628e_fastcharge_timer_t sel);
/** @brief TMR2X_EN: timers count at half rate during DPM/thermal regulation. */
esp_err_t bq25628e_set_timer_half_rate(bq25628e_t *dev, bool enable);
/**
 * @brief EN_CHG. Charging also requires CE pin LOW, a valid input, no TS fault
 *        and no safety-timer fault. Disabling charging keeps the converter
 *        powering SYS from VBUS; it is NOT HIZ, shutdown or ship mode.
 */
esp_err_t bq25628e_set_charge_enable(bq25628e_t *dev, bool enable);
esp_err_t bq25628e_get_charge_enable(bq25628e_t *dev, bool *enable);
/** @brief Convenience wrappers for bq25628e_set_charge_enable(). */
esp_err_t bq25628e_enable_charging(bq25628e_t *dev);
esp_err_t bq25628e_disable_charging(bq25628e_t *dev);

/* ---- Input source / power path ------------------------------------------ */

/**
 * @brief Apply input configuration: VBUS_OVP -> VINDPM -> IINDPM -> EN_EXTILIM
 *        -> VINDPM_BAT_TRACK -> VSYSMIN -> Q1_FULLON.
 *        IINDPM is reset to 3.2 A by the IC on adapter removal and EN_HIZ is
 *        cleared on adapter plug-in: re-apply after a VBUS event if needed.
 */
esp_err_t bq25628e_configure_input(bq25628e_t *dev, const bq25628e_input_config_t *cfg);
esp_err_t bq25628e_get_input_config(bq25628e_t *dev, bq25628e_input_config_t *cfg);

/**
 * @brief IINDPM, 100..3200 mA, 20 mA step. The effective limit is the lower
 *        of IINDPM and KILIM/RILIM while EN_EXTILIM = 1.
 */
esp_err_t bq25628e_set_input_current_limit(bq25628e_t *dev, uint16_t ma);
esp_err_t bq25628e_get_input_current_limit(bq25628e_t *dev, uint16_t *ma);
/**
 * @brief Change IINDPM by @p delta_ma, CLAMPED to 100..3200 mA and quantised
 *        down to 20 mA. Intended for application-level input-power control.
 * @param applied_ma Optional: resulting limit.
 */
esp_err_t bq25628e_step_input_current_limit(bq25628e_t *dev, int32_t delta_ma, uint16_t *applied_ma);
/** @brief VINDPM (absolute), 3800..16800 mV, 40 mV step. */
esp_err_t bq25628e_set_input_voltage_limit(bq25628e_t *dev, uint16_t mv);
esp_err_t bq25628e_get_input_voltage_limit(bq25628e_t *dev, uint16_t *mv);
/** @brief Change VINDPM by @p delta_mv, CLAMPED to 3800..16800 mV. */
esp_err_t bq25628e_step_input_voltage_limit(bq25628e_t *dev, int32_t delta_mv, uint16_t *applied_mv);
/** @brief VINDPM_BAT_TRACK: VINDPM = max(register, VBAT + 400 mV typ). */
esp_err_t bq25628e_set_vindpm_bat_track(bq25628e_t *dev, bool enable);
/** @brief EN_EXTILIM: enable the ILIM-pin current clamp. Reset to 1 by WD. */
esp_err_t bq25628e_set_ext_ilim_enable(bq25628e_t *dev, bool enable);
/** @brief VBUS_OVP threshold selection. */
esp_err_t bq25628e_set_vbus_ovp(bq25628e_t *dev, bq25628e_vbus_ovp_t sel);
/** @brief VSYSMIN, 2560..3840 mV, 80 mV step. */
esp_err_t bq25628e_set_min_system_voltage(bq25628e_t *dev, uint16_t mv);
esp_err_t bq25628e_get_min_system_voltage(bq25628e_t *dev, uint16_t *mv);
/**
 * @brief EN_HIZ. HIZ turns off Q1/Q2/Q3 (VBUS high impedance); the battery
 *        powers SYS through the BATFET; REGN and the ADC are suspended.
 *        Cleared by the IC on adapter plug-in and on watchdog expiry.
 */
esp_err_t bq25628e_set_hiz(bq25628e_t *dev, bool enable);
esp_err_t bq25628e_enable_hiz(bq25628e_t *dev);
esp_err_t bq25628e_disable_hiz(bq25628e_t *dev);
/** @brief Q1_FULLON: force RBFET to its 26 mOhm low-resistance state. */
esp_err_t bq25628e_set_rbfet_full_on(bq25628e_t *dev, bool enable);
/**
 * @brief Q4_FULLON: force BATFET to its 15 mOhm state (only when VBAT >
 *        VSYSMIN). While set the IC raises ICHG/IPRECHG/ITERM minimums to
 *        80/80/60 mA; a warning is logged if current settings are below.
 */
esp_err_t bq25628e_set_batfet_full_on(bq25628e_t *dev, bool enable);

/**
 * @brief Typical input-current clamp set by an ILIM resistor:
 *        IINREG = KILIM / RILIM (KILIM 2250..2750 A*Ohm, 2500 typ).
 * @return Limit in mA (typical), 0 if @p rilim_ohm is 0. Pure computation.
 */
uint32_t bq25628e_ilim_resistor_to_ma(uint32_t rilim_ohm);

/* ---- Protection / converter ------------------------------------------- */

esp_err_t bq25628e_configure_protection(bq25628e_t *dev, const bq25628e_protection_config_t *cfg);
esp_err_t bq25628e_get_protection_config(bq25628e_t *dev, bq25628e_protection_config_t *cfg);
/** @brief IBAT_PK battery discharge peak-current protection (6 A / 12 A). */
esp_err_t bq25628e_set_ibat_peak_limit(bq25628e_t *dev, bq25628e_ibat_pk_t sel);
/** @brief VBAT_UVLO (also selects VBAT_SHORT). */
esp_err_t bq25628e_set_vbat_uvlo(bq25628e_t *dev, bq25628e_vbat_uvlo_t sel);
/** @brief EN_AUTO_IBATDIS: apply ~30 mA BAT discharge during battery OVP. */
esp_err_t bq25628e_set_auto_bat_discharge(bq25628e_t *dev, bool enable);
/** @brief FORCE_IBATDIS: force ~30 mA discharge current on BAT. Reset by WD. */
esp_err_t bq25628e_set_force_bat_discharge(bq25628e_t *dev, bool enable);
/** @brief FORCE_PMID_DIS: force ~30 mA discharge current on PMID. Reset by WD. */
esp_err_t bq25628e_set_force_pmid_discharge(bq25628e_t *dev, bool enable);
/** @brief TREG junction thermal-regulation threshold (60/120 degC). */
esp_err_t bq25628e_set_thermal_regulation(bq25628e_t *dev, bq25628e_treg_t sel);
/** @brief SET_CONV_FREQ switching-frequency trim. */
esp_err_t bq25628e_set_converter_frequency(bq25628e_t *dev, bq25628e_conv_freq_t sel);
/** @brief SET_CONV_STRN gate-drive strength (efficiency vs EMI). */
esp_err_t bq25628e_set_converter_drive_strength(bq25628e_t *dev, bq25628e_conv_strength_t sel);
/** @brief PFM_FWD_DIS: disable PFM at light load in buck mode. */
esp_err_t bq25628e_set_pfm_disable(bq25628e_t *dev, bool disable);
/** @brief DIS_STAT: disable the STAT pin (pin then stays high/off). */
esp_err_t bq25628e_set_stat_pin_disable(bq25628e_t *dev, bool disable);

/* ---- Watchdog and device management ------------------------------------ */

/** @brief WATCHDOG timer period (or disable). */
esp_err_t bq25628e_set_watchdog(bq25628e_t *dev, bq25628e_watchdog_t sel);
esp_err_t bq25628e_get_watchdog(bq25628e_t *dev, bq25628e_watchdog_t *sel);
/** @brief Write WD_RST = 1 (self-clearing) to restart the watchdog. */
esp_err_t bq25628e_kick_watchdog(bq25628e_t *dev);
/**
 * @brief REG_RST: reset all fields marked "Reset by REG_RESET" and the timers,
 *        then wait (bounded, <= 50 ms) for REG_RST to self-clear.
 *        Fields with no REG_RESET note (VINDPM, Q1_FULLON, Q4_FULLON,
 *        BATFET_CTRL_WVBUS) are not documented as affected.
 */
esp_err_t bq25628e_register_reset(bq25628e_t *dev);
/**
 * @brief Read REG0x38 and check PN == 4h (BQ25628E). A successful ACK alone is
 *        not taken as proof of identity.
 * @param part_number,revision Optional outputs.
 * @return ESP_OK, ESP_ERR_NOT_FOUND on mismatch, or I2C error.
 */
esp_err_t bq25628e_check_device_id(bq25628e_t *dev, uint8_t *part_number, uint8_t *revision);
/** @brief Read and decode the complete configuration. */
esp_err_t bq25628e_read_device_config(bq25628e_t *dev, bq25628e_device_config_t *cfg);

/* ========================================================================== */
/* 11. ADC API                                                                */
/* ========================================================================== */

/**
 * @brief Configure the ADC. Writes REG0x27 (channels) first, then REG0x26.
 *        In continuous mode with enable=true, ADC_EN is read back: the IC
 *        refuses to enable the ADC unless VBUS > VPOORSRC or
 *        VBAT > VBAT_LOWV (ESP_ERR_INVALID_STATE). When TS_IGNORE = 1 the IC
 *        forces the TS channel off. ADC_EN and ADC_AVG_INIT are excluded
 *        from write verification because the IC changes them itself.
 */
esp_err_t bq25628e_configure_adc(bq25628e_t *dev, const bq25628e_adc_config_t *cfg);
esp_err_t bq25628e_get_adc_config(bq25628e_t *dev, bq25628e_adc_config_t *cfg);
/** @brief Set ADC_EN only (other ADC settings untouched). Reset by WD. */
esp_err_t bq25628e_set_adc_enable(bq25628e_t *dev, bool enable);
/** @brief Set the enabled-channel mask (bq25628e_adc_channel_t bits). */
esp_err_t bq25628e_set_adc_channels(bq25628e_t *dev, uint8_t enabled_channels);
/**
 * @brief Run one one-shot conversion of all enabled channels and wait for it.
 *        Selects one-shot mode, sets ADC_EN, then polls (bounded) the
 *        ADC_DONE flag. Other flags read while polling are latched for the app.
 * @param timeout_ms 0 = automatic (2 x channels x conversion time + 20 ms).
 * @return ESP_OK, ESP_ERR_TIMEOUT, ESP_ERR_INVALID_STATE if the IC refused
 *         to start the ADC, or I2C error.
 */
esp_err_t bq25628e_adc_oneshot(bq25628e_t *dev, uint32_t timeout_ms);
/** @brief Conversion time per measurement in microseconds (typical). */
uint32_t bq25628e_adc_conversion_time_us(bq25628e_adc_resolution_t res);

/**
 * @brief Read all ADC channels plus ADC control state in ONE burst
 *        (REG0x26..0x37). Does not start a conversion.
 */
esp_err_t bq25628e_read_telemetry(bq25628e_t *dev, bq25628e_telemetry_t *tel);
/**
 * @brief Read only the requested channels (single burst spanning them).
 * @param channels bq25628e_adc_channel_t mask.
 */
esp_err_t bq25628e_read_adc_channels(bq25628e_t *dev, uint8_t channels, bq25628e_telemetry_t *tel);
/** @brief Read VBUS and IBUS together and compute input power. */
esp_err_t bq25628e_read_input_power(bq25628e_t *dev, bq25628e_input_power_t *p);

/** @brief Single-channel readers. Return the last stored result. */
esp_err_t bq25628e_read_ibus_ma(bq25628e_t *dev, int32_t *ma);
/** @return ESP_ERR_INVALID_RESPONSE if the conversion was aborted (0x8000). */
esp_err_t bq25628e_read_ibat_ma(bq25628e_t *dev, int32_t *ma);
esp_err_t bq25628e_read_vbus_mv(bq25628e_t *dev, uint32_t *mv);
esp_err_t bq25628e_read_vpmid_mv(bq25628e_t *dev, uint32_t *mv);
esp_err_t bq25628e_read_vbat_mv(bq25628e_t *dev, uint32_t *mv);
esp_err_t bq25628e_read_vsys_mv(bq25628e_t *dev, uint32_t *mv);
esp_err_t bq25628e_read_ts_percent_x100(bq25628e_t *dev, uint32_t *pct_x100);
esp_err_t bq25628e_read_die_temp_c_x10(bq25628e_t *dev, int32_t *c_x10);

/* ---- Thermistor helpers ------------------------------------------------ */

/**
 * @brief Apply a TS profile (REG0x1A, 0x1B, 0x1C and CHG_RATE in 0x19).
 */
esp_err_t bq25628e_configure_ts(bq25628e_t *dev, const bq25628e_ts_config_t *cfg);
esp_err_t bq25628e_get_ts_config(bq25628e_t *dev, bq25628e_ts_config_t *cfg);
/** @brief TS_IGNORE only. Reset by WD. */
esp_err_t bq25628e_set_ts_ignore(bq25628e_t *dev, bool ignore);
/**
 * @brief Typical comparator thresholds (EC table 7.5) for a threshold
 *        selection, as % of the TS bias reference. Pure lookup, no I2C.
 *        Use them with your thermistor's R-T table and divider to find the
 *        real temperatures for a thermistor other than the 103AT.
 */
esp_err_t bq25628e_get_ts_thresholds(bq25628e_ts_th123_t th123, bq25628e_ts_th456_t th456,
                                     bq25628e_ts_thresholds_t *out);
/**
 * @brief Convert a TS reading into thermistor resistance for the Figure 8-3
 *        network: TS_BIAS -RT1- TS -(RT2 || RNTC)- GND. Pure computation.
 * @param ts_percent_x100 TS voltage as % of bias x100 (e.g. from telemetry).
 * @param rt1_ohm,rt2_ohm Divider resistors (rt2_ohm = 0 means RT2 absent).
 * @param ntc_ohm Output resistance.
 * @return ESP_ERR_INVALID_ARG if the reading is outside the solvable range.
 */
esp_err_t bq25628e_ts_percent_to_ntc_ohm(uint32_t ts_percent_x100, uint32_t rt1_ohm,
                                         uint32_t rt2_ohm, uint32_t *ntc_ohm);

/* ========================================================================== */
/* 12. Status and fault API                                                   */
/* ========================================================================== */

/** @brief Read REG0x1D..0x1F (does not touch the flag registers). */
esp_err_t bq25628e_read_status(bq25628e_t *dev, bq25628e_status_t *status);
/** @brief Read REG0x1F only. */
esp_err_t bq25628e_read_faults(bq25628e_t *dev, bq25628e_faults_t *faults);
/**
 * @brief Read REG0x20..0x22 (clear-on-read), merge with events the driver has
 *        already latched, return them and clear the driver copy.
 * @param events bq25628e_event_t mask.
 */
esp_err_t bq25628e_read_flags(bq25628e_t *dev, uint32_t *events);
/** @brief Discard all pending events (hardware and driver copy). */
esp_err_t bq25628e_clear_flags(bq25628e_t *dev);
/**
 * @brief Interrupt service helper for task context: reads status and flags
 *        in one burst (REG0x1D..0x22) and returns latched events + status.
 */
esp_err_t bq25628e_service_interrupt(bq25628e_t *dev, bq25628e_irq_info_t *info);
/**
 * @brief Write all three mask registers.
 * @param masked_events Events that must NOT generate an INT pulse. Flags are
 *        still latched for masked events. The POR interrupt is not maskable.
 */
esp_err_t bq25628e_set_interrupt_mask(bq25628e_t *dev, uint32_t masked_events);
esp_err_t bq25628e_get_interrupt_mask(bq25628e_t *dev, uint32_t *masked_events);

/** @brief Human-readable names (static strings, never NULL). */
const char *bq25628e_charge_state_str(bq25628e_charge_state_t s);
const char *bq25628e_ts_zone_str(bq25628e_ts_zone_t z);
const char *bq25628e_vbus_status_str(uint8_t vbus_stat);
const char *bq25628e_event_str(bq25628e_event_t e);

/* ========================================================================== */
/* 13. Power management API                                                   */
/* ========================================================================== */

/** @brief BATFET_DLY: delay before ship/shutdown/system-reset actions. */
esp_err_t bq25628e_set_batfet_delay(bq25628e_t *dev, bq25628e_batfet_delay_t sel);
/** @brief BATFET_CTRL_WVBUS: allow BATFET off / system reset with VBUS present. */
esp_err_t bq25628e_set_batfet_ctrl_with_vbus(bq25628e_t *dev, bool allow);
/** @brief Read BATFET_CTRL. */
esp_err_t bq25628e_get_batfet_mode(bq25628e_t *dev, bq25628e_batfet_mode_t *mode);
/**
 * @brief Request ship mode (BATFET_CTRL = 10). After BATFET_DLY the BATFET
 *        opens and I2C is disabled; with an adapter present, entry waits for
 *        adapter removal (see Table 8-4). Exit: QON low for tSM_EXIT
 *        (0.55..0.93 s) or adapter plug-in; registers return to POR values.
 *        WARNING: SYS (and an MCU powered from it) loses battery power.
 */
esp_err_t bq25628e_enter_ship_mode(bq25628e_t *dev);
/**
 * @brief Write BATFET_CTRL = 00. This can only ABORT a pending ship-mode
 *        request (before BATFET_DLY elapses or before the adapter is
 *        removed). Once the IC is in ship mode its I2C is off; exit requires
 *        QON or adapter plug-in, which this driver cannot perform.
 */
esp_err_t bq25628e_exit_ship_mode(bq25628e_t *dev);
/**
 * @brief Request shutdown mode (BATFET_CTRL = 01): lowest leakage, I2C off,
 *        QON ignored, wake only by adapter plug-in (registers at POR).
 *        Only accepted with VBUS < VBUS_UVLO; otherwise the IC writes the
 *        field back to 00 and this function returns ESP_ERR_INVALID_STATE.
 */
esp_err_t bq25628e_enter_shutdown_mode(bq25628e_t *dev);
/**
 * @brief Request a system power reset (BATFET_CTRL = 11): BATFET off for
 *        tBATFET_RST (~430 ms) after BATFET_DLY. Ignored by the IC with an
 *        adapter present unless BATFET_CTRL_WVBUS = 1 (ESP_ERR_INVALID_STATE).
 *        WARNING: power-cycles SYS.
 */
esp_err_t bq25628e_system_power_reset(bq25628e_t *dev);

#ifdef __cplusplus
}
#endif
