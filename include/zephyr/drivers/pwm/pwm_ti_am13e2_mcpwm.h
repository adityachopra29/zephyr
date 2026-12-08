/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Texas Instruments
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_PWM_PWM_TI_AM13E2_MCPWM_H_
#define ZEPHYR_INCLUDE_DRIVERS_PWM_PWM_TI_AM13E2_MCPWM_H_

#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

/** TZCBCOSTFLAG / TZCBCOSTCLR: CBC TZ1-TZ8 in bits 0-7, OST TZ1-TZ8 in 16-23 */
#define TI_MCPWM_TZ_FLAG_CBC(n) BIT((n))
#define TI_MCPWM_TZ_FLAG_OST(n) BIT(16 + (n))
#define TI_MCPWM_TZ_FLAG_CBC_ALL GENMASK(7, 0)
#define TI_MCPWM_TZ_FLAG_OST_ALL GENMASK(23, 16)
#define TI_MCPWM_TZ_FLAG_ALL     (TI_MCPWM_TZ_FLAG_CBC_ALL | TI_MCPWM_TZ_FLAG_OST_ALL)

/**
 * @brief Read sticky trip-zone source flags (TZCBCOSTFLAG).
 *
 * @param dev MCPWM device
 * @return Flag bitmask, or 0 if @p dev is not a TI MCPWM instance
 */
uint32_t ti_mcpwm_tz_flag_get(const struct device *dev);

/**
 * @brief Clear selected trip-zone source flags (TZCBCOSTCLR).
 *
 * @param dev   MCPWM device
 * @param flags Bitmask of TI_MCPWM_TZ_FLAG_* values to clear
 * @return 0 on success, -EINVAL if @p dev is invalid
 */
int ti_mcpwm_tz_flag_clear(const struct device *dev, uint32_t flags);

/**
 * @brief Release a latched one-shot trip.
 *
 * Clears INTCLR[OST] and all OST bits in TZCBCOSTCLR. Call only after the
 * trip source is inactive (TRM).
 *
 * @param dev MCPWM device
 * @return 0 on success, -EINVAL if @p dev is invalid
 */
int ti_mcpwm_tz_ost_clear(const struct device *dev);

/**
 * @brief Clear cycle-by-cycle interrupt flag (INTCLR[CBC]).
 *
 * Does not by itself clear the CBC output latch; that follows CBCPULSE
 * when the fault is gone.
 *
 * @param dev MCPWM device
 * @return 0 on success, -EINVAL if @p dev is invalid
 */
int ti_mcpwm_tz_cbc_int_clear(const struct device *dev);

/**
 * @brief Enable/disable TZ1-TZ8 as OST/CBC sources (TZSEL only).
 *
 * Use to park trip sources (masks 0) while reprogramming PWMXBAR/INPUTXBAR,
 * then restore masks. Actions and CBC clear mode stay as programmed at init.
 *
 * @param dev      MCPWM device
 * @param ost_mask Bit0 = TZ1 … bit7 = TZ8 as OST
 * @param cbc_mask Bit0 = TZ1 … bit7 = TZ8 as CBC
 * @return 0 on success, -EINVAL if @p dev is invalid
 */
int ti_mcpwm_tz_sources_set(const struct device *dev, uint8_t ost_mask, uint8_t cbc_mask);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_PWM_PWM_TI_AM13E2_MCPWM_H_ */
