#include <unity.h>
#include <math.h>

#include "../../src/control/manualDriver.h"

using namespace Manual;

static const int IDS[LEG_COUNT][3] = {
    {15, 13, 14}, {11, 9, 10}, {8, 7, 6}, {5, 4, 3}, {2, 1, 0}, {17, 12, 16},
};
static const float DEG = 0.0174532925f;
// the robot's calibration (hardware.h, 2026-10-18)
static const LegMath::Calibration CAL[LEG_COUNT] = {
    {73 * DEG, 85 * DEG, 14 * DEG, true, false, false},
    {73 * DEG, 88 * DEG, 19 * DEG, true, false, false},
    {78 * DEG, 82 * DEG, 11.5f * DEG, true, false, false},
    {73 * DEG, 80 * DEG, 19 * DEG, true, false, false},
    {69 * DEG, 82 * DEG, 8 * DEG, true, false, false},
    {79 * DEG, 86 * DEG, 9 * DEG, true, false, false},
};
static const int IDENTITY[LEG_COUNT] = {0, 1, 2, 3, 4, 5};
static const float DT = 0.02f;

static Gait::LegKinematics kinematics(Gait::RobotGeometry::COXA_LENGTH, Gait::RobotGeometry::FEMUR_LENGTH,
                                      Gait::RobotGeometry::TIBIA_LENGTH);
static int ids[MAX_COMMANDS];
static float angles[MAX_COMMANDS];
static Gait::JointAngles start[LEG_COUNT];

static float footZ;

void setUp(void){
    // the pose the robot really stands in: the gait with the robot's calibration, stood up (rest -> 50 mm)
    static GaitDriver::Driver* gait = nullptr;
    if(gait == nullptr){
        gait = new GaitDriver::Driver(IDS, CAL, IDENTITY, 20, 50);
        gait->begin(0);
        uint32_t now = 0;
        for(int k = 0; k < 600; k++){
            now += 20;
            gait->tick(Control::fromPacket(0, 0, 0, 0, now, 0, true), true, DT, now, ids, angles);
        }
        TEST_ASSERT_EQUAL(Gait::GaitPlanner::STANDING, gait->getPlanner().getPosture());
    }
    for(int i = 0; i < LEG_COUNT; i++){
        start[i] = gait->getJoints(i);
    }
    float foot[3];
    kinematics.forward(start[0], foot);
    footZ = foot[2];
}
void tearDown(void){}

static Pose poseOf(const Gait::JointAngles* legs){
    Pose pose;
    for(int i = 0; i < LEG_COUNT; i++){
        pose.joints[i * 3] = legs[i].coxa;
        pose.joints[i * 3 + 1] = legs[i].femur;
        pose.joints[i * 3 + 2] = legs[i].tibia;
    }
    return pose;
}

void test_holds_the_pose_it_started_in(void){
    Driver driver(IDS, CAL, IDENTITY, kinematics);
    driver.begin(start);
    TEST_ASSERT_EQUAL(MAX_COMMANDS, driver.tick(nullptr, false, DT, ids, angles));
    for(int i = 0; i < LEG_COUNT; i++){
        TEST_ASSERT_EQUAL_FLOAT(start[i].femur, driver.getJoints(i).femur);
    }
}

void test_joints_turn_towards_the_pose_no_faster_than_the_limit(void){
    Driver driver(IDS, CAL, IDENTITY, kinematics);
    driver.begin(start);
    Gait::JointAngles wanted[LEG_COUNT];
    for(int i = 0; i < LEG_COUNT; i++){
        wanted[i] = start[i];
    }
    wanted[2].femur -= 15 * DEG;   // lift leg 2
    Pose pose = poseOf(wanted);
    driver.tick(&pose, true, DT, ids, angles);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, start[2].femur - JOINT_SPEED * DT, driver.getJoints(2).femur);
    TEST_ASSERT_EQUAL_FLOAT(start[1].femur, driver.getJoints(1).femur);
    for(int k = 0; k < 20; k++){
        driver.tick(&pose, true, DT, ids, angles);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, wanted[2].femur, driver.getJoints(2).femur);
}

void test_the_joints_of_a_leg_arrive_together(void){
    // reaching further: the femur turns a little, the tibia a lot - both must finish at the same tick
    Driver driver(IDS, CAL, IDENTITY, kinematics);
    driver.begin(start);
    Gait::JointAngles wanted[LEG_COUNT];
    for(int i = 0; i < LEG_COUNT; i++){
        wanted[i] = start[i];
    }
    wanted[4].femur += 10 * DEG;
    wanted[4].tibia -= 30 * DEG;
    Pose pose = poseOf(wanted);
    driver.tick(&pose, true, DT, ids, angles);
    // the tibia (the longest way) at full speed, the femur a third of it
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, start[4].tibia - JOINT_SPEED * DT, driver.getJoints(4).tibia);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, start[4].femur + JOINT_SPEED * DT / 3, driver.getJoints(4).femur);
    int ticks = 1;
    while(driver.getJoints(4).tibia != wanted[4].tibia && ticks < 100){
        driver.tick(&pose, true, DT, ids, angles);
        ticks++;
        if(driver.getJoints(4).tibia != wanted[4].tibia){
            TEST_ASSERT_TRUE(driver.getJoints(4).femur != wanted[4].femur);   // not there before the tibia
        }
    }
    TEST_ASSERT_EQUAL_FLOAT(wanted[4].femur, driver.getJoints(4).femur);
    TEST_ASSERT_INT_WITHIN(1, (int)ceilf(30 * DEG / (JOINT_SPEED * DT)), ticks);
}

void test_a_stale_pose_holds_and_an_unreachable_leg_does_not_move(void){
    Driver driver(IDS, CAL, IDENTITY, kinematics);
    driver.begin(start);
    Gait::JointAngles wanted[LEG_COUNT];
    for(int i = 0; i < LEG_COUNT; i++){
        wanted[i] = start[i];
    }
    wanted[0].femur += 10 * DEG;
    wanted[1].tibia = 170 * DEG;   // beyond the servo travel
    Pose pose = poseOf(wanted);
    driver.tick(&pose, true, DT, ids, angles);
    float moved = driver.getJoints(0).femur;
    TEST_ASSERT_TRUE(moved > start[0].femur);
    TEST_ASSERT_EQUAL_FLOAT(start[1].tibia, driver.getJoints(1).tibia);
    // the remote went quiet: everything stays
    for(int k = 0; k < 10; k++){
        TEST_ASSERT_EQUAL(MAX_COMMANDS, driver.tick(&pose, false, DT, ids, angles));
    }
    TEST_ASSERT_EQUAL_FLOAT(moved, driver.getJoints(0).femur);
}

void test_steps_back_one_leg_at_a_time_with_the_foot_lifted(void){
    Driver driver(IDS, CAL, IDENTITY, kinematics);
    driver.begin(start);
    Gait::JointAngles moved[LEG_COUNT];
    for(int i = 0; i < LEG_COUNT; i++){
        moved[i] = start[i];
        moved[i].coxa += 10 * DEG;
    }
    Pose pose = poseOf(moved);
    for(int k = 0; k < 50; k++){
        driver.tick(&pose, true, DT, ids, angles);
    }
    driver.startReturn(start);
    float foot[3], startFoot[3];
    kinematics.forward(start[0], startFoot);
    float highest = -1000;
    int ticks = 0;
    while(driver.isReturning() && ticks < 1000){
        driver.tick(&pose, true, DT, ids, angles);   // the remote is ignored meanwhile
        int inAir = 0;
        for(int i = 0; i < LEG_COUNT; i++){
            kinematics.forward(driver.getJoints(i), foot);
            if(foot[2] > footZ + 0.5f){
                inAir++;
            }
        }
        TEST_ASSERT_TRUE(inAir <= 1);
        kinematics.forward(driver.getJoints(0), foot);
        highest = fmaxf(highest, foot[2]);
        ticks++;
    }
    TEST_ASSERT_TRUE(driver.isReturned());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, footZ + RETURN_LIFT, highest);
    TEST_ASSERT_INT_WITHIN(LEG_COUNT, (int)(LEG_COUNT * RETURN_STEP_TIME / DT), ticks);
    for(int i = 0; i < LEG_COUNT; i++){
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, start[i].coxa, driver.getJoints(i).coxa);
    }
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_holds_the_pose_it_started_in);
    RUN_TEST(test_joints_turn_towards_the_pose_no_faster_than_the_limit);
    RUN_TEST(test_the_joints_of_a_leg_arrive_together);
    RUN_TEST(test_a_stale_pose_holds_and_an_unreachable_leg_does_not_move);
    RUN_TEST(test_steps_back_one_leg_at_a_time_with_the_foot_lifted);
    return UNITY_END();
}
