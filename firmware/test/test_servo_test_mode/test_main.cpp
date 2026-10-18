#include <unity.h>
#include <math.h>

#include "../../src/diagnostics/servoTestLogic.h"

using namespace ServoTest;

static const int IDS[LEG_COUNT][3] = {
    {15, 13, 14}, {11, 9, 10}, {8, 7, 6}, {5, 4, 3}, {2, 1, 0}, {17, 12, 16},
};

static int ids[3];
static float angles[3];

void setUp(void){}
void tearDown(void){}

void test_nothing_is_driven_after_boot(void){
    Logic logic(IDS);
    TEST_ASSERT_EQUAL(0, logic.commands(0, ids, angles));
    TEST_ASSERT_EQUAL(0, logic.commands(5000, ids, angles));
    TEST_ASSERT_TRUE(isnan(logic.getLastAngle()));
}

void test_press_starts_and_stops_the_selected_servo(void){
    Logic logic(IDS);
    logic.onButton(PRESS, 1000);
    TEST_ASSERT_TRUE(logic.isRunning());
    TEST_ASSERT_EQUAL(1, logic.commands(1000, ids, angles));
    TEST_ASSERT_EQUAL(15, ids[0]);   // leg 1 coxa
    logic.onButton(PRESS, 2000);
    TEST_ASSERT_FALSE(logic.isRunning());
    TEST_ASSERT_EQUAL(0, logic.commands(2100, ids, angles));
}

void test_sweep_starts_at_centre_and_stays_within_amplitude(void){
    Logic logic(IDS);
    logic.onButton(PRESS, 500);
    logic.commands(500, ids, angles);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, CENTER_DEG, angles[0]);
    float lo = 1000, hi = -1000;
    for(uint32_t t = 500; t < 500 + 2 * PERIOD_MS; t += 20){
        logic.commands(t, ids, angles);
        lo = fminf(lo, angles[0]);
        hi = fmaxf(hi, angles[0]);
        TEST_ASSERT_TRUE(ServoMath::isInRange(angles[0]));
    }
    TEST_ASSERT_FLOAT_WITHIN(0.1f, CENTER_DEG - AMPLITUDE_DEG, lo);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, CENTER_DEG + AMPLITUDE_DEG, hi);
}

void test_left_right_select_leg_with_wrap(void){
    Logic logic(IDS);
    logic.onButton(LEFT, 0);
    TEST_ASSERT_EQUAL(5, logic.getLeg());
    logic.onButton(RIGHT, 0);
    logic.onButton(RIGHT, 0);
    TEST_ASSERT_EQUAL(1, logic.getLeg());
    TEST_ASSERT_EQUAL(11, logic.selectedServo());
}

void test_up_down_select_joint_including_whole_leg(void){
    Logic logic(IDS);
    logic.onButton(DOWN, 0);
    TEST_ASSERT_EQUAL(FEMUR, logic.getJoint());
    TEST_ASSERT_EQUAL(13, logic.selectedServo());
    logic.onButton(UP, 0);
    logic.onButton(UP, 0);
    TEST_ASSERT_EQUAL(WHOLE_LEG, logic.getJoint());
    TEST_ASSERT_EQUAL(-1, logic.selectedServo());
    logic.onButton(PRESS, 0);
    TEST_ASSERT_EQUAL(3, logic.commands(100, ids, angles));
    TEST_ASSERT_EQUAL(15, ids[0]);
    TEST_ASSERT_EQUAL(13, ids[1]);
    TEST_ASSERT_EQUAL(14, ids[2]);
}

void test_changing_selection_stops_the_sweep(void){
    Logic logic(IDS);
    logic.onButton(PRESS, 0);
    logic.onButton(RIGHT, 100);
    TEST_ASSERT_FALSE(logic.isRunning());
    TEST_ASSERT_EQUAL(0, logic.commands(200, ids, angles));
    logic.onButton(PRESS, 300);
    logic.onButton(DOWN, 400);
    TEST_ASSERT_FALSE(logic.isRunning());
}

int main(int argc, char **argv){
    UNITY_BEGIN();
    RUN_TEST(test_nothing_is_driven_after_boot);
    RUN_TEST(test_press_starts_and_stops_the_selected_servo);
    RUN_TEST(test_sweep_starts_at_centre_and_stays_within_amplitude);
    RUN_TEST(test_left_right_select_leg_with_wrap);
    RUN_TEST(test_up_down_select_joint_including_whole_leg);
    RUN_TEST(test_changing_selection_stops_the_sweep);
    return UNITY_END();
}
