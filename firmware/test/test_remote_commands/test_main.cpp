#include <unity.h>
#include <math.h>
#include <ArduinoJson.h>

#include "../../src/web/remoteCommands.h"

void setUp(void){}
void tearDown(void){}

static StaticJsonDocument<2048> doc;

static JsonObjectConst data(const char* json){
    TEST_ASSERT_FALSE(deserializeJson(doc, json));
    return doc.as<JsonObjectConst>();
}

/** The web app's / the simulator's message (docs/firmware.md Protocol) */
void test_control_update_full(){
    int64_t time = 0;
    Control::Command c = Remote::parseControlUpdate(data(
        "{\"joyLeft\":{\"x\":-150,\"y\":50},\"joyRight\":{\"x\":20,\"y\":-100},\"maxSpeed\":120,\"stepHeight\":25,"
        "\"active\":true,\"tilt\":true,\"quadruped\":true,\"dance\":true,\"tempo\":90,\"time\":1792800000123}"), 777, time);
    TEST_ASSERT_EQUAL(-100, c.leftX);   // clamped
    TEST_ASSERT_EQUAL(50, c.leftY);
    TEST_ASSERT_EQUAL(20, c.rightX);
    TEST_ASSERT_EQUAL(-100, c.rightY);
    TEST_ASSERT_EQUAL(120, c.maxSpeed);
    TEST_ASSERT_EQUAL(25, c.stepHeight);
    TEST_ASSERT_TRUE(c.active);
    TEST_ASSERT_TRUE(c.tilt);
    TEST_ASSERT_TRUE(c.quadruped);
    TEST_ASSERT_TRUE(c.dance);
    TEST_ASSERT_EQUAL(90, c.tempo);
    TEST_ASSERT_EQUAL(777, c.receivedMs);
    TEST_ASSERT_TRUE(time == 1792800000123LL);
}

/** An old remote sends only the sticks: the rest 0 / off - OFF = lie down */
void test_control_update_missing_fields(){
    int64_t time = 5;
    Control::Command c = Remote::parseControlUpdate(data("{\"joyLeft\":{\"x\":10,\"y\":20}}"), 1, time);
    TEST_ASSERT_EQUAL(10, c.leftX);
    TEST_ASSERT_EQUAL(0, c.rightX);
    TEST_ASSERT_EQUAL(0, c.maxSpeed);
    TEST_ASSERT_FALSE(c.active);
    TEST_ASSERT_FALSE(c.quadruped);
    TEST_ASSERT_TRUE(time == 0);
}

void test_set_mode(){
    BoardMode::Mode mode = BoardMode::CALIBRATION;
    TEST_ASSERT_TRUE(Remote::parseSetMode(data("{\"mode\":\"walk\"}"), mode));
    TEST_ASSERT_EQUAL(BoardMode::WALK, mode);
    TEST_ASSERT_TRUE(Remote::parseSetMode(data("{\"mode\":\"manual\"}"), mode));
    TEST_ASSERT_EQUAL(BoardMode::MANUAL, mode);
    TEST_ASSERT_TRUE(Remote::parseSetMode(data("{\"mode\":\"menu\"}"), mode));
    TEST_ASSERT_EQUAL(BoardMode::MENU, mode);
    TEST_ASSERT_FALSE(Remote::parseSetMode(data("{\"mode\":\"calibration\"}"), mode));
    TEST_ASSERT_FALSE(Remote::parseSetMode(data("{}"), mode));
    TEST_ASSERT_EQUAL(BoardMode::MENU, mode);   // unchanged by a refused one
}

void test_manual_pose(){
    Manual::Pose pose;
    TEST_ASSERT_TRUE(Remote::parseManualPose(data(
        "{\"joints\":[450,-75,630,0,0,0,0,0,0,0,0,0,0,0,0,0,0,-57]}"), 123, pose));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, (float)(M_PI / 4), pose.joints[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -7.5f * (float)(M_PI / 180), pose.joints[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -5.7f * (float)(M_PI / 180), pose.joints[17]);
    TEST_ASSERT_EQUAL(123, pose.receivedMs);
    // not all 18: ignored, the pose untouched
    TEST_ASSERT_FALSE(Remote::parseManualPose(data("{\"joints\":[1,2,3]}"), 456, pose));
    TEST_ASSERT_FALSE(Remote::parseManualPose(data("{}"), 456, pose));
    TEST_ASSERT_EQUAL(123, pose.receivedMs);
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_control_update_full);
    RUN_TEST(test_control_update_missing_fields);
    RUN_TEST(test_set_mode);
    RUN_TEST(test_manual_pose);
    return UNITY_END();
}
