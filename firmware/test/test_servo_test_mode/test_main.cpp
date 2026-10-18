#include <unity.h>
#include <math.h>

#include "../../src/diagnostics/servoTestLogic.h"

using namespace ServoTest;

static const int IDS[LEG_COUNT][3] = {
    {15, 13, 14}, {11, 9, 10}, {8, 7, 6}, {5, 4, 3}, {2, 1, 0}, {17, 12, 16},
};

static const float DEG = 0.0174532925f;
// coxa inverted on every leg, like the real robot
static LegMath::Calibration CAL[LEG_COUNT] = {
    {73 * DEG, 85 * DEG, 25 * DEG, true, false, false},
    {73 * DEG, 88 * DEG, 22 * DEG, true, false, false},
    {73 * DEG, 82 * DEG, 18 * DEG, true, false, false},
    {73 * DEG, 80 * DEG, 15 * DEG, true, false, false},
    {69 * DEG, 82 * DEG, 14 * DEG, true, false, false},
    {79 * DEG, 86 * DEG, 18 * DEG, true, false, false},
};

static int ids[MAX_COMMANDS];
static float angles[MAX_COMMANDS];

void setUp(void){}
void tearDown(void){}

void test_nothing_is_driven_after_boot(void){
    Logic logic(IDS, CAL);
    TEST_ASSERT_EQUAL(0, logic.commands(0, ids, angles));
    TEST_ASSERT_EQUAL(0, logic.commands(5000, ids, angles));
    TEST_ASSERT_TRUE(isnan(logic.getLastAngle()));
}

void test_press_starts_and_stops_the_selected_servo(void){
    Logic logic(IDS, CAL);
    logic.onButton(PRESS, 1000);
    TEST_ASSERT_TRUE(logic.isRunning());
    TEST_ASSERT_EQUAL(1, logic.commands(1000, ids, angles));
    TEST_ASSERT_EQUAL(15, ids[0]);   // leg 1 coxa
    logic.onButton(PRESS, 2000);
    TEST_ASSERT_FALSE(logic.isRunning());
    TEST_ASSERT_EQUAL(0, logic.commands(2100, ids, angles));
}

void test_sweep_starts_at_centre_and_stays_within_amplitude(void){
    Logic logic(IDS, CAL);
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
    Logic logic(IDS, CAL);
    logic.onButton(LEFT, 0);
    TEST_ASSERT_EQUAL(5, logic.getLeg());
    logic.onButton(RIGHT, 0);
    logic.onButton(RIGHT, 0);
    TEST_ASSERT_EQUAL(1, logic.getLeg());
    TEST_ASSERT_EQUAL(11, logic.selectedServo());
}

void test_up_down_select_joint_including_whole_leg(void){
    Logic logic(IDS, CAL);
    logic.onButton(DOWN, 0);
    TEST_ASSERT_EQUAL(FEMUR, logic.getJoint());
    TEST_ASSERT_EQUAL(13, logic.selectedServo());
    logic.onButton(UP, 0);
    logic.onButton(UP, 0);   // wraps to the last option, CAL POSE
    TEST_ASSERT_EQUAL(CAL_POSE, logic.getJoint());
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
    Logic logic(IDS, CAL);
    logic.onButton(PRESS, 0);
    logic.onButton(RIGHT, 100);
    TEST_ASSERT_FALSE(logic.isRunning());
    TEST_ASSERT_EQUAL(0, logic.commands(200, ids, angles));
    logic.onButton(PRESS, 300);
    logic.onButton(DOWN, 400);
    TEST_ASSERT_FALSE(logic.isRunning());
}

static Logic calPoseLogic(){
    Logic logic(IDS, CAL);
    logic.onButton(UP, 0);   // COXA -> wraps to CAL POSE
    return logic;
}

void test_cal_pose_is_the_last_joint_option(void){
    Logic logic = calPoseLogic();
    TEST_ASSERT_EQUAL(CAL_POSE, logic.getJoint());
    TEST_ASSERT_EQUAL(-1, logic.selectedServo());
    TEST_ASSERT_EQUAL(0, logic.commands(0, ids, angles));
}

void test_cal_pose_poses_legs_one_after_another(void){
    Logic logic = calPoseLogic();
    logic.onButton(PRESS, 1000);
    TEST_ASSERT_EQUAL(3, logic.commands(1000, ids, angles));
    TEST_ASSERT_EQUAL(1, logic.getPosedLegs());
    TEST_ASSERT_EQUAL(6, logic.commands(1000 + CAL_STAGGER_MS, ids, angles));
    TEST_ASSERT_EQUAL(18, logic.commands(1000 + 10 * CAL_STAGGER_MS, ids, angles));
    TEST_ASSERT_EQUAL(6, logic.getPosedLegs());
}

void test_cal_pose_uses_calibration(void){
    Logic logic = calPoseLogic();
    logic.onButton(PRESS, 0);
    logic.commands(10 * CAL_STAGGER_MS, ids, angles);
    // leg 1: coxa at its offset (0 deg, inversion changes nothing), femur level = offset, tibia offset + 90
    TEST_ASSERT_EQUAL(15, ids[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 73, angles[0]);
    TEST_ASSERT_EQUAL(13, ids[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 85, angles[1]);
    TEST_ASSERT_EQUAL(14, ids[2]);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 115, angles[2]);
    // leg 6 (servo 17 is on the ESP32 pins)
    TEST_ASSERT_EQUAL(17, ids[15]);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 79, angles[15]);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 108, angles[17]);
    for(int i = 0; i < 18; i++){
        TEST_ASSERT_TRUE(ServoMath::isInRange(angles[i]));
    }
    TEST_ASSERT_EQUAL(0, logic.getInvalidLegs());
}

void test_cal_pose_skips_and_reports_a_leg_out_of_travel(void){
    LegMath::Calibration broken[LEG_COUNT];
    for(int i = 0; i < LEG_COUNT; i++){ broken[i] = CAL[i]; }
    broken[2].tibiaInverted = true;   // 18 - 90 < 0
    Logic logic(IDS, broken);
    logic.onButton(UP, 0);
    logic.onButton(PRESS, 0);
    TEST_ASSERT_EQUAL(15, logic.commands(10 * CAL_STAGGER_MS, ids, angles));
    TEST_ASSERT_EQUAL(1 << 2, logic.getInvalidLegs());
    for(int i = 0; i < 15; i++){
        TEST_ASSERT_NOT_EQUAL(8, ids[i]);   // leg 3 servos untouched
        TEST_ASSERT_NOT_EQUAL(7, ids[i]);
        TEST_ASSERT_NOT_EQUAL(6, ids[i]);
    }
}

void test_cal_pose_stops_on_press(void){
    Logic logic = calPoseLogic();
    logic.onButton(PRESS, 0);
    logic.onButton(PRESS, 100);
    TEST_ASSERT_EQUAL(0, logic.commands(200, ids, angles));
}

int main(int argc, char **argv){
    UNITY_BEGIN();
    RUN_TEST(test_nothing_is_driven_after_boot);
    RUN_TEST(test_press_starts_and_stops_the_selected_servo);
    RUN_TEST(test_sweep_starts_at_centre_and_stays_within_amplitude);
    RUN_TEST(test_left_right_select_leg_with_wrap);
    RUN_TEST(test_up_down_select_joint_including_whole_leg);
    RUN_TEST(test_changing_selection_stops_the_sweep);
    RUN_TEST(test_cal_pose_is_the_last_joint_option);
    RUN_TEST(test_cal_pose_poses_legs_one_after_another);
    RUN_TEST(test_cal_pose_uses_calibration);
    RUN_TEST(test_cal_pose_skips_and_reports_a_leg_out_of_travel);
    RUN_TEST(test_cal_pose_stops_on_press);
    return UNITY_END();
}
