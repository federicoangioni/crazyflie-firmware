/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2026 Bitcraze AB
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 *
 * motors_ppm_throttle.h - Reproduce the PWM (PPM) throttle curve of an ESC over DSHOT
 */
#ifndef __MOTORS_PPM_THROTTLE_H__
#define __MOTORS_PPM_THROTTLE_H__

#include <stdint.h>

/**
 * With standard PWM the motor driver outputs a 1000-2000 us pulse, linear in the motor ratio,
 * and the ESC maps [minThrottleUs, maxThrottleUs] of that pulse to 0-100% power (BLHeli_S
 * "PPM Min/Max Throttle"). DSHOT bypasses those ESC settings and maps the ratio linearly to the
 * full throttle range. This returns the DSHOT ratio that gives the power the ESC would have
 * produced for the same ratio over PWM.
 *
 * Requires 1000 <= minThrottleUs < maxThrottleUs <= 2000.
 */
static inline uint16_t motorsPpmThrottleRemap(uint16_t ratio, uint32_t minThrottleUs, uint32_t maxThrottleUs)
{
  // (pulse - min) / (max - min) * 0xFFFF, with pulse = 1000 + 1000 * ratio / 0xFFFF
  const int32_t scaled = ((int32_t)ratio * 1000 - ((int32_t)minThrottleUs - 1000) * UINT16_MAX)
                         / (int32_t)(maxThrottleUs - minThrottleUs);

  if (scaled < 0) {
    return 0;
  }
  if (scaled > UINT16_MAX) {
    return UINT16_MAX;
  }
  return (uint16_t)scaled;
}

#endif /* __MOTORS_PPM_THROTTLE_H__ */
