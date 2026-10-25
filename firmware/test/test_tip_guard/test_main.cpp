#include <unity.h>
#include <math.h>
#include "../../src/control/tipGuard.h"

void setUp(void){}
void tearDown(void){}

static const float DEG = 3.14159265f / 180.0f;

/** The up vector of a body pitched by `deg` (front up) */
static void pitched(float deg, float* up){
    up[0] = 0;
    up[1] = sinf(deg * DEG);
    up[2] = cosf(deg * DEG);
}

/** Tipped beyond 45 deg for 0.3 s: trips once; a shorter bump does not */
void test_tipped_over(){
    Control::TipGuard g;
    float up[3];
    pitched(50, up);
    TEST_ASSERT_FALSE(g.update(true, true, up, 0, 0, 1000));
    TEST_ASSERT_FALSE(g.update(true, true, up, 0, 0, 1200));
    pitched(10, up);   // back within: the bump is forgotten
    TEST_ASSERT_FALSE(g.update(true, true, up, 0, 0, 1250));
    pitched(50, up);
    TEST_ASSERT_FALSE(g.update(true, true, up, 0, 0, 1300));
    TEST_ASSERT_FALSE(g.update(true, true, up, 0, 0, 1590));
    TEST_ASSERT_TRUE(g.update(true, true, up, 0, 0, 1600));
    TEST_ASSERT_EQUAL(Control::TipGuard::TIPPED, g.reason);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 50, g.angle / DEG);
    TEST_ASSERT_FALSE(g.update(true, true, up, 0, 0, 1700));   // once
    // the servos off -> the menu: not driving re-arms it
    TEST_ASSERT_FALSE(g.update(false, false, up, 0, 0, 1800));
    TEST_ASSERT_FALSE(g.update(true, true, up, 0, 0, 2000));
    TEST_ASSERT_TRUE(g.update(true, true, up, 0, 0, 2300));
}

/** Walking: 30 deg from the commanded tilt counts; a commanded tilt is no deviation; manual: only the 45 deg */
void test_tilt_not_held(){
    Control::TipGuard g;
    float up[3];
    pitched(20, up);   // the body commanded 20 deg front up, measured the same
    TEST_ASSERT_FALSE(g.update(true, true, up, 0, 20 * DEG, 0));
    TEST_ASSERT_FALSE(g.update(true, true, up, 0, 20 * DEG, 1000));
    // commanded 20 front up, the body 15 front down: 35 deg off
    pitched(-15, up);
    TEST_ASSERT_FALSE(g.update(true, true, up, 0, 20 * DEG, 2000));
    TEST_ASSERT_TRUE(g.update(true, true, up, 0, 20 * DEG, 2300));
    TEST_ASSERT_EQUAL(Control::TipGuard::DEVIATION, g.reason);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 35, g.angle / DEG);
    // manual mode (not walking): 35 deg from level is not tipped
    Control::TipGuard m;
    pitched(35, up);
    TEST_ASSERT_FALSE(m.update(true, false, up, 0, 0, 0));
    TEST_ASSERT_FALSE(m.update(true, false, up, 0, 0, 5000));
}

/** No IMU reading / not driving: never */
void test_no_reading(){
    Control::TipGuard g;
    float up[3];
    pitched(170, up);
    TEST_ASSERT_FALSE(g.update(true, true, nullptr, 0, 0, 0));
    TEST_ASSERT_FALSE(g.update(true, true, nullptr, 0, 0, 1000));
    TEST_ASSERT_FALSE(g.update(false, false, up, 0, 0, 2000));
    TEST_ASSERT_FALSE(g.update(false, false, up, 0, 0, 3000));
    TEST_ASSERT_EQUAL(Control::TipGuard::NONE, g.reason);
}

int main(int, char**){
    UNITY_BEGIN();
    RUN_TEST(test_tipped_over);
    RUN_TEST(test_tilt_not_held);
    RUN_TEST(test_no_reading);
    return UNITY_END();
}
