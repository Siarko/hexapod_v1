#include <unity.h>

#include <string.h>
#include "../../src/control/command.h"
#include "../../src/control/robotState.h"
#include "../../src/control/telemetry.h"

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

void test_a_command_newer_than_the_tick_is_fresh(void){
    // the loop reads millis() at the start of the tick, the mailbox later: a command can arrive in between
    Command latest = fromPacket(10, 20, 30, 40, 1003);
    TEST_ASSERT_TRUE(isFresh(latest, 1000));
    TEST_ASSERT_EQUAL(10, effective(&latest, 1000).leftX);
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

void test_telemetry_format(){
    TelemetrySample samples[2];
    samples[0].ms = 1000;
    samples[0].swinging = 5;
    samples[0].driven = 63;
    samples[0].pose[0] = 12.34f;
    samples[0].pose[1] = -0.06f;
    samples[0].pose[2] = 50;
    samples[0].pose[3] = -0.5f;
    samples[0].pose[4] = 0.1f;
    samples[0].pose[5] = -0.05f;
    samples[0].joints[0] = (float)(M_PI / 4);
    samples[0].joints[17] = -0.1f;
    samples[1].ms = 1020;
    char text[1024];
    int n = formatTelemetry(text, sizeof(text), samples, 2, 7);
    TEST_ASSERT_EQUAL((int)strlen(text), n);
    TEST_ASSERT_EQUAL_STRING("{\"type\":\"telemetry\",\"data\":{\"dropped\":7,\"samples\":["
        "[1000,5,63,123,-1,500,-500,450,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,-57,100,-50],"
        "[1020,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]]}}", text);
}

void test_telemetry_that_does_not_fit_is_not_sent(){
    TelemetrySample samples[Control::TELEMETRY_QUEUE];
    char text[150];
    TEST_ASSERT_EQUAL(0, formatTelemetry(text, sizeof(text), samples, 3, 0));
    // the largest batch fits the web task's buffer
    static char big[4096];
    for(int k = 0; k < Control::TELEMETRY_QUEUE; k++){
        samples[k].ms = 4000000000u;
        for(int j = 0; j < Control::TELEMETRY_LEGS * 3; j++){
            samples[k].joints[j] = -3.0f;
        }
        for(int j = 0; j < 6; j++){
            samples[k].pose[j] = -99999;
        }
    }
    TEST_ASSERT_TRUE(formatTelemetry(big, sizeof(big), samples, 16, 4000000000u) > 0);
}

void test_servo_limits_format(void){
    const float DEG = (float)(M_PI / 180);
    float center[2][3] = {{45 * DEG, -7.5f * DEG, 63 * DEG}, {0, 0.04f * DEG, 0}};
    float half[2][3] = {{72.5f * DEG, 72.5f * DEG, 60 * DEG}, {72.5f * DEG, 72.5f * DEG, 72.5f * DEG}};
    char text[256];
    int n = formatServoLimits(text, sizeof(text), center, half, 2);
    TEST_ASSERT_EQUAL_STRING("{\"type\":\"servoLimits\",\"data\":{\"legs\":[[450,-75,630,725,725,600],[0,0,0,725,725,725]]}}", text);
    TEST_ASSERT_EQUAL((int)strlen(text), n);
    char small[40];
    TEST_ASSERT_EQUAL(0, formatServoLimits(small, sizeof(small), center, half, 2));
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_packet_axes_are_clamped);
    RUN_TEST(test_fresh_command_is_in_effect);
    RUN_TEST(test_stale_command_falls_back_to_neutral);
    RUN_TEST(test_a_command_newer_than_the_tick_is_fresh);
    RUN_TEST(test_no_command_yet_is_neutral);
    RUN_TEST(test_freshness_survives_millis_wrap);
    RUN_TEST(test_remote_is_accepted_only_when_walking);
    RUN_TEST(test_state_names_match_the_web_app);
    RUN_TEST(test_telemetry_format);
    RUN_TEST(test_telemetry_that_does_not_fit_is_not_sent);
    RUN_TEST(test_servo_limits_format);
    return UNITY_END();
}
