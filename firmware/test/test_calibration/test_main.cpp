#include <unity.h>
#include <math.h>

#include "../../src/diagnostics/calibrationLogic.h"

using namespace ServoCal;

static const int IDS[LEG_COUNT][3] = {
    {15, 13, 14}, {11, 9, 10}, {8, 7, 6}, {5, 4, 3}, {2, 1, 0}, {17, 12, 16},
};

static const float DEG = 0.0174532925f;
// coxa inverted on every leg, like the real robot
static const LegMath::Calibration DEFAULTS[LEG_COUNT] = {
    {73 * DEG, 85 * DEG, 25 * DEG, true, false, false},
    {73 * DEG, 88 * DEG, 22 * DEG, true, false, false},
    {73 * DEG, 82 * DEG, 18 * DEG, true, false, false},
    {73 * DEG, 80 * DEG, 15 * DEG, true, false, false},
    {69 * DEG, 82 * DEG, 14 * DEG, true, false, false},
    {79 * DEG, 86 * DEG, 18 * DEG, true, false, false},
};
static LegMath::Calibration cal[LEG_COUNT];

static int ids[MAX_COMMANDS];
static float angles[MAX_COMMANDS];

/** Commanded angle of a servo channel in the last commands() output, NAN if not driven */
static float commandOf(int count, int servo){
    for(int i = 0; i < count; i++){
        if(ids[i] == servo){
            return angles[i];
        }
    }
    return NAN;
}

void setUp(void){
    for(int l = 0; l < LEG_COUNT; l++){
        cal[l] = DEFAULTS[l];
    }
}
void tearDown(void){}

void test_legs_are_posed_one_after_another(void){
    Logic logic(IDS, cal);
    logic.start(1000);
    TEST_ASSERT_EQUAL(3, logic.commands(1000, ids, angles));
    TEST_ASSERT_EQUAL(6, logic.commands(1000 + STAGGER_MS, ids, angles));
    TEST_ASSERT_EQUAL(MAX_COMMANDS, logic.commands(1000 + 10 * STAGGER_MS, ids, angles));
}

void test_reference_pose_uses_the_calibration(void){
    Logic logic(IDS, cal);
    logic.start(0);
    int n = logic.commands(10000, ids, angles);
    // leg 1: coxa at its offset, femur level = offset, tibia vertical = offset + 90
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 73, commandOf(n, 15));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 85, commandOf(n, 13));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 115, commandOf(n, 14));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 73, logic.getCommandDeg());   // coxa of leg 1 selected
}

void test_left_right_walk_through_all_joints_with_wrap(void){
    Logic logic(IDS, cal);
    logic.onButton(Buttons::RIGHT, 0);
    TEST_ASSERT_EQUAL(0, logic.getLeg());
    TEST_ASSERT_EQUAL(1, logic.getJoint());
    TEST_ASSERT_EQUAL(13, logic.getServo());
    logic.onButton(Buttons::RIGHT, 0);
    logic.onButton(Buttons::RIGHT, 0);
    TEST_ASSERT_EQUAL(1, logic.getLeg());
    TEST_ASSERT_EQUAL(0, logic.getJoint());
    for(int i = 0; i < 4; i++){
        logic.onButton(Buttons::LEFT, 0);
    }
    TEST_ASSERT_EQUAL(5, logic.getLeg());
    TEST_ASSERT_EQUAL(2, logic.getJoint());
    TEST_ASSERT_EQUAL(JOINT_COUNT - 1, logic.getIndex());
}

void test_up_moves_the_joint_in_its_geometric_direction(void){
    Logic logic(IDS, cal);
    // coxa is inverted: geometric +0.5 deg = servo command -0.5
    TEST_ASSERT_TRUE(logic.onButton(Buttons::UP, 0));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 72.5f, logic.getOffsetDeg());
    TEST_ASSERT_TRUE(logic.isDirty());
    // femur: direction -1, UP lifts it = servo command -0.5
    logic.onButton(Buttons::RIGHT, 0);
    logic.onButton(Buttons::UP, 0);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 84.5f, logic.getOffsetDeg());
    // tibia: direction +1
    logic.onButton(Buttons::RIGHT, 0);
    logic.onButton(Buttons::UP, 0);
    logic.onButton(Buttons::UP, 0);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 26, logic.getOffsetDeg());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 26 * DEG, cal[0].tibiaOffset);   // edits the array in place
    logic.markSaved();
    TEST_ASSERT_FALSE(logic.isDirty());
}

void test_step_beyond_the_servo_travel_is_refused(void){
    cal[0].tibiaOffset = 54.6f * DEG;   // vertical tibia = 144.6, 0.4 below the end
    Logic logic(IDS, cal);
    logic.onButton(Buttons::RIGHT, 0);
    logic.onButton(Buttons::RIGHT, 0);
    TEST_ASSERT_FALSE(logic.onButton(Buttons::UP, 0));
    TEST_ASSERT_TRUE(logic.isAtLimit());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 54.6f, logic.getOffsetDeg());
    TEST_ASSERT_FALSE(logic.isDirty());
    TEST_ASSERT_TRUE(logic.onButton(Buttons::DOWN, 0));
    TEST_ASSERT_FALSE(logic.isAtLimit());
}

void test_selected_joint_twitches_once(void){
    Logic logic(IDS, cal);
    logic.start(0);
    logic.onButton(Buttons::RIGHT, 10000);   // leg 1 femur
    int n = logic.commands(10000 + NUDGE_MS / 2, ids, angles);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 85 - NUDGE_DEG, commandOf(n, 13));   // femur up = command down
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 73, commandOf(n, 15));               // others still
    n = logic.commands(10000 + NUDGE_MS, ids, angles);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 85, commandOf(n, 13));
}

void test_twitch_is_skipped_next_to_the_end_stop(void){
    cal[0].femurOffset = 3 * DEG;   // femur up would go below 0
    Logic logic(IDS, cal);
    logic.start(0);
    logic.onButton(Buttons::RIGHT, 10000);
    int n = logic.commands(10000 + NUDGE_MS / 2, ids, angles);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 3, commandOf(n, 13));
    TEST_ASSERT_EQUAL(0, logic.getInvalidLegs());
}

void test_leg_out_of_travel_is_not_driven(void){
    cal[2].tibiaOffset = 60 * DEG;   // vertical tibia = 150, beyond 145
    Logic logic(IDS, cal);
    logic.start(0);
    int n = logic.commands(10000, ids, angles);
    TEST_ASSERT_EQUAL(MAX_COMMANDS - 3, n);
    TEST_ASSERT_EQUAL(1 << 2, logic.getInvalidLegs());
    TEST_ASSERT_TRUE(isnan(commandOf(n, 8)));
    for(int i = 0; i < n; i++){
        TEST_ASSERT_TRUE(ServoMath::isInRange(angles[i]));
    }
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_legs_are_posed_one_after_another);
    RUN_TEST(test_reference_pose_uses_the_calibration);
    RUN_TEST(test_left_right_walk_through_all_joints_with_wrap);
    RUN_TEST(test_up_moves_the_joint_in_its_geometric_direction);
    RUN_TEST(test_step_beyond_the_servo_travel_is_refused);
    RUN_TEST(test_selected_joint_twitches_once);
    RUN_TEST(test_twitch_is_skipped_next_to_the_end_stop);
    RUN_TEST(test_leg_out_of_travel_is_not_driven);
    return UNITY_END();
}
