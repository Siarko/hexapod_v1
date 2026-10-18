#include <unity.h>

#include <string.h>
#include "../../src/control/command.h"
#include "../../src/control/robotState.h"

using namespace Control;

void setUp(void){}
void tearDown(void){}

void test_packet_axes_are_clamped(void){
    Command command = fromPacket(250, -101, 100, -100, 1234);
    TEST_ASSERT_EQUAL(AXIS_MAX, command.leftX);
    TEST_ASSERT_EQUAL(-AXIS_MAX, command.leftY);
    TEST_ASSERT_EQUAL(100, command.rightX);
    TEST_ASSERT_EQUAL(-100, command.rightY);
    TEST_ASSERT_EQUAL(1234, command.receivedMs);
}

void test_fresh_command_is_in_effect(void){
    Command latest = fromPacket(10, 20, 30, 40, 1000);
    Command command = effective(&latest, 1000 + TIMEOUT_MS - 1);
    TEST_ASSERT_EQUAL(10, command.leftX);
    TEST_ASSERT_EQUAL(40, command.rightY);
}

void test_stale_command_falls_back_to_neutral(void){
    Command latest = fromPacket(10, 20, 30, 40, 1000);
    TEST_ASSERT_FALSE(isFresh(latest, 1000 + TIMEOUT_MS));
    Command command = effective(&latest, 1000 + TIMEOUT_MS);
    TEST_ASSERT_EQUAL(0, command.leftX);
    TEST_ASSERT_EQUAL(0, command.leftY);
    TEST_ASSERT_EQUAL(0, command.rightX);
    TEST_ASSERT_EQUAL(0, command.rightY);
}

void test_no_command_yet_is_neutral(void){
    Command command = effective(nullptr, 5000);
    TEST_ASSERT_EQUAL(0, command.leftX);
    TEST_ASSERT_EQUAL(0, command.rightY);
}

void test_freshness_survives_millis_wrap(void){
    Command latest = fromPacket(1, 1, 1, 1, 0xFFFFFF00u);
    TEST_ASSERT_TRUE(isFresh(latest, 0x00000010u));
}

void test_remote_is_accepted_only_when_walking(){
    Control::RobotState state;
    state.gaitStarted = true;
    const BoardMode::Mode others[] = {BoardMode::MENU, BoardMode::WALK_STARTING, BoardMode::CALIBRATION,
                                      BoardMode::SERVO_TEST};
    for(BoardMode::Mode mode : others){
        state.mode = mode;
        TEST_ASSERT_FALSE(Control::acceptsRemote(state));
    }
    state.mode = BoardMode::WALK;
    TEST_ASSERT_TRUE(Control::acceptsRemote(state));
    // walk mode, but no start pose found - the legs are not driven
    state.gaitStarted = false;
    TEST_ASSERT_FALSE(Control::acceptsRemote(state));
}

void test_state_names_match_the_web_app(){
    // sdcard/assets/js/main.js compares these strings
    TEST_ASSERT_EQUAL_STRING("menu", Control::modeName(BoardMode::MENU));
    TEST_ASSERT_EQUAL_STRING("walkStarting", Control::modeName(BoardMode::WALK_STARTING));
    TEST_ASSERT_EQUAL_STRING("walk", Control::modeName(BoardMode::WALK));
    TEST_ASSERT_EQUAL_STRING("calibration", Control::modeName(BoardMode::CALIBRATION));
    TEST_ASSERT_EQUAL_STRING("servoTest", Control::modeName(BoardMode::SERVO_TEST));
    TEST_ASSERT_EQUAL_STRING("resting", Control::postureName(Gait::GaitPlanner::RESTING));
    TEST_ASSERT_EQUAL_STRING("standingUp", Control::postureName(Gait::GaitPlanner::STANDING_UP));
    TEST_ASSERT_EQUAL_STRING("standing", Control::postureName(Gait::GaitPlanner::STANDING));
    TEST_ASSERT_EQUAL_STRING("lyingDown", Control::postureName(Gait::GaitPlanner::LYING_DOWN));
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_packet_axes_are_clamped);
    RUN_TEST(test_fresh_command_is_in_effect);
    RUN_TEST(test_stale_command_falls_back_to_neutral);
    RUN_TEST(test_no_command_yet_is_neutral);
    RUN_TEST(test_freshness_survives_millis_wrap);
    RUN_TEST(test_remote_is_accepted_only_when_walking);
    RUN_TEST(test_state_names_match_the_web_app);
    return UNITY_END();
}
