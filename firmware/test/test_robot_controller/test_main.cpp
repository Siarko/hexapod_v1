#include <unity.h>
#include <string.h>

#include "../../src/control/robotController.h"

using Control::RobotController;

static const int LEG_COUNT = GaitDriver::LEG_COUNT;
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
static const uint32_t TICK_MS = 20;

/** A robot: the two drivers and the controller, its clock and the last tick's output */
struct Rig{
    GaitDriver::Driver gait{IDS, CAL, IDENTITY, 20, 50};
    Manual::Driver manual{IDS, CAL, IDENTITY, gait.getKinematics()};
    RobotController controller{gait, manual, TICK_MS / 1000.0f};
    RobotController::Output out;
    uint32_t now = 1000;
    bool legMapValid = true;

    /** One tick; command nullptr = nothing fresh from the remote */
    void tick(BoardMode::Mode mode, const Control::Command* command, const Manual::Pose* pose = nullptr){
        RobotController::Input in;
        in.mode = mode;
        in.command = Control::effective(command, now);
        in.fresh = command != nullptr && Control::isFresh(*command, now);
        in.pose = pose;
        in.nowMs = now;
        in.legMapValid = legMapValid;
        controller.tick(in, out);
        now += TICK_MS;
    }

    /** A remote that keeps sending ON / OFF */
    void remote(BoardMode::Mode mode, bool active, int ticks){
        for(int k = 0; k < ticks; k++){
            Control::Command c = Control::fromPacket(0, 0, 0, 0, now, 0, active);
            tick(mode, &c);
        }
    }

    /** Nothing from the remote for that many ticks */
    void silent(BoardMode::Mode mode, int ticks){
        for(int k = 0; k < ticks; k++){
            tick(mode, nullptr);
        }
    }

    bool logged(Blackbox::EventCode code, int32_t a) const {
        for(int i = 0; i < out.eventCount; i++){
            if(out.events[i].blackbox == code && out.events[i].a == a){
                return true;
            }
        }
        return false;
    }

    bool printed(const char* text) const {
        for(int i = 0; i < out.eventCount; i++){
            if(out.events[i].text != nullptr && strstr(out.events[i].text, text) != nullptr){
                return true;
            }
        }
        return false;
    }
};

void setUp(void){}
void tearDown(void){}

void test_menu_drives_nothing(){
    Rig r;
    r.tick(BoardMode::MENU, nullptr);
    TEST_ASSERT_EQUAL(0, r.out.count);
    TEST_ASSERT_EQUAL(0, r.out.eventCount);
    TEST_ASSERT_TRUE(r.controller.startsGait(BoardMode::WALK));
    TEST_ASSERT_FALSE(r.controller.startsGait(BoardMode::MENU));
}

void test_walk_starts_the_gait_all_legs_at_once(){
    Rig r;
    r.tick(BoardMode::WALK, nullptr);
    TEST_ASSERT_TRUE(r.logged(Blackbox::EV_GAIT_START, 1));
    TEST_ASSERT_TRUE(r.printed("rest pose"));
    TEST_ASSERT_EQUAL(LEG_COUNT * 3, r.out.count);   // all legs to the start pose at once (B27)
    TEST_ASSERT_EQUAL(BoardMode::WALK, r.out.request);
    TEST_ASSERT_FALSE(r.controller.startsGait(BoardMode::WALK));
    r.silent(BoardMode::WALK, 100);
    TEST_ASSERT_EQUAL(LEG_COUNT * 3, r.out.count);
    r.tick(BoardMode::MENU, nullptr);
    TEST_ASSERT_TRUE(r.printed("stopped"));
    TEST_ASSERT_EQUAL(0, r.out.count);
}

void test_without_the_leg_map_nothing_moves(){
    Rig r;
    r.legMapValid = false;
    r.tick(BoardMode::WALK, nullptr);
    TEST_ASSERT_TRUE(r.printed("LEG_AT"));
    TEST_ASSERT_FALSE(r.logged(Blackbox::EV_GAIT_START, 1));
    TEST_ASSERT_EQUAL(0, r.out.count);
}

void test_manual_poses_the_legs_then_holds_the_simulators_pose(){
    Rig r;
    r.silent(BoardMode::MANUAL, 1);
    TEST_ASSERT_FALSE(r.out.poseFresh);
    TEST_ASSERT_FALSE(r.controller.isManualActive());   // the gait poses the legs first
    r.silent(BoardMode::MANUAL, 100);
    TEST_ASSERT_TRUE(r.controller.isManualHolding());
    Manual::Pose pose;
    for(int i = 0; i < LEG_COUNT; i++){
        const Gait::JointAngles& j = r.gait.getJoints(i);
        pose.joints[i * 3] = j.coxa;
        pose.joints[i * 3 + 1] = j.femur;
        pose.joints[i * 3 + 2] = j.tibia;
    }
    pose.joints[0] += 0.2f;   // the first leg's coxa swung away
    for(int k = 0; k < 50; k++){
        pose.receivedMs = r.now;
        r.tick(BoardMode::MANUAL, nullptr, &pose);
    }
    TEST_ASSERT_TRUE(r.out.poseFresh);
    TEST_ASSERT_EQUAL(LEG_COUNT * 3, r.out.count);
    // walk again: the legs step back to the gait, then it goes on
    r.tick(BoardMode::WALK, nullptr);
    TEST_ASSERT_TRUE(r.logged(Blackbox::EV_MANUAL_RETURN, 0));
    TEST_ASSERT_TRUE(r.controller.isManualReturning());
    bool goesOn = false;
    for(int k = 0; k < 500 && !goesOn; k++){
        r.tick(BoardMode::WALK, nullptr);
        goesOn = r.printed("the gait goes on");
    }
    TEST_ASSERT_TRUE(goesOn);
    TEST_ASSERT_FALSE(r.controller.isManualActive());
}

void test_a_robot_nobody_took_over_stays(){
    Rig r;
    r.silent(BoardMode::WALK, Control::CONTROLLER_LOST_MS / TICK_MS * 3);
    TEST_ASSERT_FALSE(r.controller.isControllerLost());
    TEST_ASSERT_EQUAL(BoardMode::WALK, r.out.request);
}

void test_a_lost_controller_lies_the_robot_down_then_the_menu(){
    Rig r;
    r.remote(BoardMode::WALK, true, 400);   // stood up
    TEST_ASSERT_EQUAL(Gait::GaitPlanner::STANDING, r.gait.getPlanner().getPosture());
    int ticks = 0;
    bool lostLogged = false;
    while(r.out.request == BoardMode::WALK && ticks < 2000){
        r.tick(BoardMode::WALK, nullptr);
        if(r.logged(Blackbox::EV_CONTROLLER_LOST, 1)){
            lostLogged = true;
            TEST_ASSERT_TRUE(r.out.freeToken);   // once, with the lost event
        }else{
            TEST_ASSERT_FALSE(r.out.freeToken);
        }
        ticks++;
    }
    TEST_ASSERT_TRUE(lostLogged);
    TEST_ASSERT_TRUE(r.logged(Blackbox::EV_CONTROLLER_LOST, 2));
    TEST_ASSERT_EQUAL(BoardMode::MENU, r.out.request);
    TEST_ASSERT_EQUAL(Gait::GaitPlanner::RESTING, r.gait.getPlanner().getPosture());
    TEST_ASSERT_TRUE(ticks * TICK_MS > Control::CONTROLLER_LOST_MS);
    TEST_ASSERT_TRUE(ticks * TICK_MS < Control::CONTROLLER_LOST_MS + Control::LOST_LIE_DOWN_TIMEOUT_MS);
    // the remote back while it lies down would not stand it up: latched until walk is picked again
    TEST_ASSERT_TRUE(r.controller.isControllerLost());
    r.tick(BoardMode::MENU, nullptr);
    r.tick(BoardMode::WALK, nullptr);
    TEST_ASSERT_FALSE(r.controller.isControllerLost());
}

void test_lost_in_manual_steps_back_to_walk(){
    Rig r;
    r.remote(BoardMode::WALK, true, 400);
    Manual::Pose pose;
    for(int i = 0; i < LEG_COUNT; i++){
        const Gait::JointAngles& j = r.gait.getJoints(i);
        pose.joints[i * 3] = j.coxa;
        pose.joints[i * 3 + 1] = j.femur;
        pose.joints[i * 3 + 2] = j.tibia;
    }
    for(int k = 0; k < 10; k++){
        pose.receivedMs = r.now;
        r.tick(BoardMode::MANUAL, nullptr, &pose);
    }
    TEST_ASSERT_TRUE(r.out.poseFresh);
    int ticks = 0;
    while(!r.controller.isControllerLost() && ticks < 1000){
        r.tick(BoardMode::MANUAL, nullptr, &pose);   // the same old pose: stale
        ticks++;
    }
    TEST_ASSERT_TRUE(r.controller.isControllerLost());
    r.tick(BoardMode::MANUAL, nullptr, &pose);
    TEST_ASSERT_EQUAL(BoardMode::WALK, r.out.mode);
    TEST_ASSERT_EQUAL(BoardMode::WALK, r.out.request);
    TEST_ASSERT_TRUE(r.logged(Blackbox::EV_MANUAL_RETURN, 0));
}

void test_lost_without_a_gait_goes_to_the_menu_at_once(){
    Rig r;
    r.legMapValid = false;
    r.remote(BoardMode::WALK, true, 1);
    r.silent(BoardMode::WALK, Control::CONTROLLER_LOST_MS / TICK_MS);
    TEST_ASSERT_TRUE(r.controller.isControllerLost());
    TEST_ASSERT_TRUE(r.logged(Blackbox::EV_CONTROLLER_LOST, 3));
    TEST_ASSERT_EQUAL(BoardMode::MENU, r.out.request);
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_menu_drives_nothing);
    RUN_TEST(test_walk_starts_the_gait_all_legs_at_once);
    RUN_TEST(test_without_the_leg_map_nothing_moves);
    RUN_TEST(test_manual_poses_the_legs_then_holds_the_simulators_pose);
    RUN_TEST(test_a_robot_nobody_took_over_stays);
    RUN_TEST(test_a_lost_controller_lies_the_robot_down_then_the_menu);
    RUN_TEST(test_lost_in_manual_steps_back_to_walk);
    RUN_TEST(test_lost_without_a_gait_goes_to_the_menu_at_once);
    return UNITY_END();
}
