// File under test motors_ppm_throttle.h
#include "motors_ppm_throttle.h"

#include "unity.h"

// BLHeli_S default PPM throttle range, the values set on the Flapper ESCs
#define MIN_US 1148
#define MAX_US 1832

// Motor ratio for which the PWM driver outputs the given pulse width (1000-2000 us)
static uint16_t ratioForPulseUs(uint32_t pulseUs) {
  return (uint16_t)(((pulseUs - 1000) * 0xFFFF + 500) / 1000);
}

void testThatZeroRatioGivesZeroThrottle() {
  // Fixture
  uint16_t expected = 0;

  // Test
  uint16_t actual = motorsPpmThrottleRemap(0, MIN_US, MAX_US);

  // Assert
  TEST_ASSERT_EQUAL_UINT16(expected, actual);
}

void testThatPulsesBelowMinThrottleGiveZeroThrottle() {
  // Fixture
  uint16_t ratio = ratioForPulseUs(MIN_US - 1);
  uint16_t expected = 0;

  // Test
  uint16_t actual = motorsPpmThrottleRemap(ratio, MIN_US, MAX_US);

  // Assert
  TEST_ASSERT_EQUAL_UINT16(expected, actual);
}

void testThatPulseHalfwayBetweenMinAndMaxGivesHalfThrottle() {
  // Fixture
  uint16_t ratio = ratioForPulseUs((MIN_US + MAX_US) / 2);
  uint16_t expected = 0xFFFF / 2;

  // Test
  uint16_t actual = motorsPpmThrottleRemap(ratio, MIN_US, MAX_US);

  // Assert
  TEST_ASSERT_UINT16_WITHIN(0xFFFF / 500, expected, actual);
}

void testThatPulseAtMaxThrottleGivesFullThrottle() {
  // Fixture
  uint16_t ratio = ratioForPulseUs(MAX_US);
  uint16_t expected = 0xFFFF;

  // Test
  uint16_t actual = motorsPpmThrottleRemap(ratio, MIN_US, MAX_US);

  // Assert
  TEST_ASSERT_UINT16_WITHIN(0xFFFF / 500, expected, actual);
}

void testThatFullRatioSaturatesAtFullThrottle() {
  // Fixture
  uint16_t expected = 0xFFFF;

  // Test
  uint16_t actual = motorsPpmThrottleRemap(0xFFFF, MIN_US, MAX_US);

  // Assert
  TEST_ASSERT_EQUAL_UINT16(expected, actual);
}

void testThatFullPpmRangeLeavesRatioUnchanged() {
  // Fixture
  uint16_t ratio = 12345;
  uint16_t expected = ratio;

  // Test
  uint16_t actual = motorsPpmThrottleRemap(ratio, 1000, 2000);

  // Assert
  TEST_ASSERT_EQUAL_UINT16(expected, actual);
}
