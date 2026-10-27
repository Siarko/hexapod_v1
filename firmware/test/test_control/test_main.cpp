#include <unity.h>

#include <string.h>
#include "../../src/control/command.h"
#include "../../src/control/controllerWatchdog.h"
#include "../../src/control/stateSnapshot.h"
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
    TEST_ASSERT_EQUAL_STRING("settings", Control::modeName(BoardMode::SETTINGS));
    TEST_ASSERT_EQUAL_STRING("resting", Control::postureName(Gait::GaitPlanner::RESTING));
    TEST_ASSERT_EQUAL_STRING("standingUp", Control::postureName(Gait::GaitPlanner::STANDING_UP));
    TEST_ASSERT_EQUAL_STRING("standing", Control::postureName(Gait::GaitPlanner::STANDING));
    TEST_ASSERT_EQUAL_STRING("lyingDown", Control::postureName(Gait::GaitPlanner::LYING_DOWN));
}

/**
 * The black box stores modes / postures as numbers: number i is name i here, in tools/blackbox.py and the simulator's
 * BlackboxFile (EnumParityTest checks those against these headers) - a value never changes
 */
void test_wire_values_are_fixed(){
    static const char* MODES[] = {"menu", "walkStarting", "walk", "manualStarting", "manual", "calibration", "servoTest"};
    static const char* POSTURES[] = {"resting", "standingUp", "standing", "lyingDown", "raisingLegs", "loweringLegs"};
    for(int i = 0; i < 7; i++){
        TEST_ASSERT_EQUAL_STRING(MODES[i], Control::modeName((BoardMode::Mode)i));
    }
    for(int i = 0; i < 6; i++){
        TEST_ASSERT_EQUAL_STRING(POSTURES[i], Control::postureName((Gait::GaitPlanner::Posture)i));
    }
    TEST_ASSERT_EQUAL(6, BoardMode::SERVO_TEST);
    TEST_ASSERT_EQUAL(5, Gait::GaitPlanner::LOWERING_LEGS);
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
    samples[1].imuValid = true;   // the IMU's up vector after the planner's tilt
    samples[1].imuUp[0] = 0.0123f;
    samples[1].imuUp[1] = -0.2f;
    samples[1].imuUp[2] = 0.97994f;
    char text[1024];
    int n = formatTelemetry(text, sizeof(text), samples, 2, 7);
    TEST_ASSERT_EQUAL((int)strlen(text), n);
    TEST_ASSERT_EQUAL_STRING("{\"type\":\"telemetry\",\"data\":{\"dropped\":7,\"samples\":["
        "[1000,5,63,123,-1,500,-500,450,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,-57,100,-50],"
        "[1020,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,123,-2000,9799]]}}", text);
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
        samples[k].imuValid = true;
        samples[k].imuUp[0] = samples[k].imuUp[1] = samples[k].imuUp[2] = -1;
    }
    TEST_ASSERT_TRUE(formatTelemetry(big, sizeof(big), samples, 16, 4000000000u) > 0);
}

/** The IMU on its own (the servos not driven): the up vector x 10000; the whole queue fits */
void test_imu_format(){
    ImuSample samples[IMU_QUEUE];
    samples[0].ms = 5000;
    samples[0].up[0] = 0.0123f;
    samples[0].up[1] = -0.5f;
    samples[0].up[2] = -0.866f;
    samples[1].ms = 5020;
    char text[256];
    int n = formatImu(text, sizeof(text), samples, 2);
    TEST_ASSERT_EQUAL((int)strlen(text), n);
    TEST_ASSERT_EQUAL_STRING("{\"type\":\"imu\",\"data\":{\"samples\":[[5000,123,-5000,-8660],[5020,0,0,10000]]}}", text);
    TEST_ASSERT_EQUAL(0, formatImu(text, 40, samples, 2));   // too small: nothing
    static char big[4096];
    for(int k = 0; k < IMU_QUEUE; k++){
        samples[k].ms = 4000000000u;
        samples[k].up[0] = samples[k].up[1] = samples[k].up[2] = -1;
    }
    TEST_ASSERT_TRUE(formatImu(big, sizeof(big), samples, IMU_QUEUE) > 0);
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

void test_watchdog_waits_for_a_controller(){
    Control::ControllerWatchdog dog;
    dog.begin();
    TEST_ASSERT_FALSE(dog.update(false, 1000));
    TEST_ASSERT_FALSE(dog.update(false, 1000 + 60000));   // nobody took over: stays as it is
    TEST_ASSERT_EQUAL(Control::ControllerWatchdog::IDLE, dog.getState());
}

void test_watchdog_lost_after_ten_seconds_once(){
    Control::ControllerWatchdog dog;
    dog.begin();
    dog.update(true, 5000);
    TEST_ASSERT_FALSE(dog.update(false, 5000 + Control::CONTROLLER_LOST_MS - 1));
    TEST_ASSERT_FALSE(dog.isLost());
    TEST_ASSERT_TRUE(dog.update(false, 5000 + Control::CONTROLLER_LOST_MS));
    TEST_ASSERT_TRUE(dog.isLost());
    // latched: the controller back does not cancel it, no second "lost"
    TEST_ASSERT_FALSE(dog.update(true, 16000));
    TEST_ASSERT_TRUE(dog.isLost());
    dog.begin();
    TEST_ASSERT_FALSE(dog.isLost());
}

void test_watchdog_a_reconnect_in_time_keeps_it(){
    Control::ControllerWatchdog dog;
    dog.begin();
    dog.update(true, 0);
    dog.update(false, 9000);
    dog.update(true, 9500);                                // back within 10 s
    TEST_ASSERT_FALSE(dog.update(false, 18000));
    TEST_ASSERT_TRUE(dog.update(false, 19500));
}

void test_watchdog_lying_down_times_out(){
    Control::ControllerWatchdog dog;
    dog.begin();
    dog.update(true, 0xFFFFF000u);                         // across the millis() wrap
    uint32_t lost = 0xFFFFF000u + Control::CONTROLLER_LOST_MS;
    TEST_ASSERT_TRUE(dog.update(false, lost));
    TEST_ASSERT_FALSE(dog.lyingDownTimedOut(lost + Control::LOST_LIE_DOWN_TIMEOUT_MS - 1));
    TEST_ASSERT_TRUE(dog.lyingDownTimedOut(lost + Control::LOST_LIE_DOWN_TIMEOUT_MS));
    Control::Command command = Control::ControllerWatchdog::lieDownCommand(lost);
    TEST_ASSERT_FALSE(command.active);
    TEST_ASSERT_FALSE(command.quadruped);
    TEST_ASSERT_EQUAL(0, command.leftY);
}


void test_state_snapshot_of_the_gait_and_the_battery(){
    static const int IDS[6][3] = {{15, 13, 14}, {11, 9, 10}, {8, 7, 6}, {5, 4, 3}, {2, 1, 0}, {17, 12, 16}};
    static const float DEG = 0.0174532925f;
    static const LegMath::Calibration CAL[6] = {
        {73 * DEG, 85 * DEG, 14 * DEG, true, false, false}, {73 * DEG, 88 * DEG, 19 * DEG, true, false, false},
        {78 * DEG, 82 * DEG, 11.5f * DEG, true, false, false}, {73 * DEG, 80 * DEG, 19 * DEG, true, false, false},
        {69 * DEG, 82 * DEG, 8 * DEG, true, false, false}, {79 * DEG, 86 * DEG, 9 * DEG, true, false, false},
    };
    static const int IDENTITY[6] = {0, 1, 2, 3, 4, 5};
    GaitDriver::Driver gait(IDS, CAL, IDENTITY, 20, 50);
    Control::RobotState state;
    Control::fillGaitState(state, gait, true, false);
    TEST_ASSERT_FALSE(state.gaitStarted);
    TEST_ASSERT_TRUE(state.controlFresh);
    TEST_ASSERT_TRUE(gait.begin());
    Control::fillGaitState(state, gait, false, true);
    TEST_ASSERT_TRUE(state.gaitStarted);
    TEST_ASSERT_EQUAL(Gait::GaitPlanner::RESTING, state.posture);
    TEST_ASSERT_EQUAL_FLOAT(gait.getPlanner().getPose().z, state.bodyHeight);
    TEST_ASSERT_FALSE(state.quadruped);
    TEST_ASSERT_TRUE(state.manualHolding);
    TEST_ASSERT_FALSE(state.controlFresh);
    TEST_ASSERT_EQUAL_FLOAT(gait.getPlanner().getConfig().stepHeight, state.stepHeight);

    Battery::Monitor battery({0, 4.24f}, 2);
    Control::fillBatteryState(state, battery);
    TEST_ASSERT_FALSE(state.batteryValid);   // no reading yet
    battery.update(1900, 100, 0);            // 1.9 V on the pin = ~8.06 V
    Control::fillBatteryState(state, battery);
    TEST_ASSERT_TRUE(state.batteryValid);
    TEST_ASSERT_FALSE(state.batteryLow);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.9f * 4.24f, state.batteryVolts);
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
    RUN_TEST(test_wire_values_are_fixed);
    RUN_TEST(test_telemetry_format);
    RUN_TEST(test_telemetry_that_does_not_fit_is_not_sent);
    RUN_TEST(test_imu_format);
    RUN_TEST(test_servo_limits_format);
    RUN_TEST(test_watchdog_waits_for_a_controller);
    RUN_TEST(test_watchdog_lost_after_ten_seconds_once);
    RUN_TEST(test_watchdog_a_reconnect_in_time_keeps_it);
    RUN_TEST(test_watchdog_lying_down_times_out);
    RUN_TEST(test_state_snapshot_of_the_gait_and_the_battery);
    return UNITY_END();
}
