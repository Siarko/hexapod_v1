#include <unity.h>

#include "../../src/hardware/batteryMath.h"

using namespace Battery;

void setUp(void){}
void tearDown(void){}

/** Pin millivolts for a battery voltage with the nominal calibration */
static float pinFor(float batteryV){
    return (batteryV - NOMINAL.offsetV) / NOMINAL.scale * 1000.0f;
}

void test_nominal_calibration_matches_the_schematic(void){
    // full 2S: (8.4 - 6.8) * 9.53 / 40.43 = 0.377 V on the pin
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 377.1f, pinFor(8.4f));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 8.4f, volts(pinFor(8.4f), NOMINAL));
}

void test_two_point_calibration(void){
    Calibration c;
    // a zener at 6.9 V and a slightly different divider
    TEST_ASSERT_TRUE(calibrate(100, 6.9f + 0.1f * 4.3f, 300, 6.9f + 0.3f * 4.3f, c));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 6.9f, c.offsetV);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 4.3f, c.scale);
    TEST_ASSERT_FALSE(calibrate(100, 7.0f, 105, 8.0f, c));
}

void test_average_follows_and_min_catches_a_short_sag(void){
    Monitor m(NOMINAL, 2);
    uint32_t t = 0;
    for(; t < 3000; t += 20){
        m.update(pinFor(8.0f), 100, t);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 8.0f, m.getVolts());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 8.0f, m.getMinVolts());
    // 100 ms sag to 7.2 V
    for(int k = 0; k < 5; k++, t += 20){
        m.update(pinFor(7.2f), 100, t);
    }
    for(; t < 4100; t += 20){
        m.update(pinFor(8.0f), 100, t);
    }
    TEST_ASSERT_TRUE(m.getVolts() > 7.9f);          // barely visible in the average
    TEST_ASSERT_TRUE(m.getMinVolts() < 7.4f);       // but caught by the minimum
    // and forgotten two seconds later
    for(; t < 6200; t += 20){
        m.update(pinFor(8.0f), 100, t);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 8.0f, m.getMinVolts());
}

void test_low_and_below_range(void){
    Monitor m(NOMINAL, 2);
    m.update(pinFor(7.6f), 100, 0);
    TEST_ASSERT_FALSE(m.isLow());
    Monitor low(NOMINAL, 2);
    low.update(pinFor(6.95f), 50, 0);
    TEST_ASSERT_TRUE(low.isLow());               // under 2 x 3.5 V
    Monitor none(NOMINAL, 2);
    none.update(75, 0, 0);   // what analogReadMilliVolts returns at raw 0
    TEST_ASSERT_TRUE(none.isBelowRange());
    TEST_ASSERT_TRUE(none.isLow());
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_nominal_calibration_matches_the_schematic);
    RUN_TEST(test_two_point_calibration);
    RUN_TEST(test_average_follows_and_min_catches_a_short_sag);
    RUN_TEST(test_low_and_below_range);
    return UNITY_END();
}
