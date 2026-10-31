#include <unity.h>
#include <math.h>
#include <ArduinoJson.h>

#include "../../src/web/remoteCommands.h"
#include "../../src/web/remoteMessages.h"
#include "../../src/web/configFile.h"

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
    TEST_ASSERT_FALSE(c.level);   // not sent: off (older remotes)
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

void test_button(){
    Buttons::Button button = Buttons::NONE;
    TEST_ASSERT_TRUE(Remote::parseButton(data("{\"button\":\"up\"}"), button));
    TEST_ASSERT_EQUAL(Buttons::UP, button);
    TEST_ASSERT_TRUE(Remote::parseButton(data("{\"button\":\"press\"}"), button));
    TEST_ASSERT_EQUAL(Buttons::PRESS, button);
    TEST_ASSERT_TRUE(Remote::parseButton(data("{\"button\":\"right\"}"), button));
    TEST_ASSERT_EQUAL(Buttons::RIGHT, button);
    TEST_ASSERT_TRUE(Remote::parseButton(data("{\"button\":\"longPress\"}"), button));
    TEST_ASSERT_EQUAL(Buttons::LONG_PRESS, button);
    TEST_ASSERT_FALSE(Remote::parseButton(data("{\"button\":\"jump\"}"), button));
    TEST_ASSERT_FALSE(Remote::parseButton(data("{}"), button));
    TEST_ASSERT_EQUAL(Buttons::LONG_PRESS, button);
}

void test_settings_set(){
    Settings::Values v;
    const char* key;
    const char* error;
    TEST_ASSERT_TRUE(Remote::parseSettingsSet(data(
        "{\"values\":{\"wifiMode\":\"wifi\",\"netName\":\"Dom 5G\",\"netPass\":\"haslo1234\",\"sleepMin\":5,"
        "\"lowCellMv\":3650}}"), v, key, error));
    TEST_ASSERT_EQUAL(Settings::WIFI_NETWORK, v.wifiMode);
    TEST_ASSERT_EQUAL_STRING("Dom 5G", v.networkName);
    TEST_ASSERT_EQUAL_STRING("haslo1234", v.networkPassword);
    TEST_ASSERT_EQUAL(5, v.sleepMinutes);
    TEST_ASSERT_EQUAL(3650, v.lowCellMv);
    TEST_ASSERT_EQUAL_STRING("H2S_HEX", v.hotspotName);   // not in the message: kept
    // all or nothing: one bad value and nothing changes
    Settings::Values before = v;
    TEST_ASSERT_FALSE(Remote::parseSettingsSet(data("{\"values\":{\"brightness\":0,\"apPass\":\"short\"}}"), v, key, error));
    TEST_ASSERT_EQUAL_STRING("apPass", key);
    TEST_ASSERT_EQUAL_STRING("8-63 printable characters", error);
    TEST_ASSERT_EQUAL(before.brightness, v.brightness);
    TEST_ASSERT_FALSE(Remote::parseSettingsSet(data("{\"values\":{\"colour\":1}}"), v, key, error));
    TEST_ASSERT_EQUAL_STRING("colour", key);
    TEST_ASSERT_EQUAL_STRING("unknown setting", error);
    TEST_ASSERT_FALSE(Remote::parseSettingsSet(data("{\"values\":{\"cells\":\"3\"}}"), v, key, error));   // a string
    TEST_ASSERT_EQUAL_STRING("cells", key);
    TEST_ASSERT_FALSE(Remote::parseSettingsSet(data("{\"values\":{\"apChannel\":300}}"), v, key, error));
    TEST_ASSERT_FALSE(Remote::parseSettingsSet(data("{\"values\":{\"hostname\":\"hexa pod\"}}"), v, key, error));
    TEST_ASSERT_FALSE(Remote::parseSettingsSet(data("{\"values\":{\"wifiMode\":\"cable\"}}"), v, key, error));
    TEST_ASSERT_FALSE(Remote::parseSettingsSet(data("{\"values\":{\"apName\":\"123456789012345678901234567890123\"}}"), v, key, error));
    // disabled: no Wi-Fi at all
    Settings::Values off;
    TEST_ASSERT_TRUE(Remote::parseSettingsSet(data("{\"values\":{\"wifiMode\":\"disabled\"}}"), off, key, error));
    TEST_ASSERT_EQUAL(Settings::WIFI_DISABLED, off.wifiMode);
    // wifi mode without a network: refused
    Settings::Values fresh;
    TEST_ASSERT_FALSE(Remote::parseSettingsSet(data("{\"values\":{\"wifiMode\":\"wifi\"}}"), fresh, key, error));
    TEST_ASSERT_EQUAL_STRING("netName", key);
    TEST_ASSERT_FALSE(Remote::parseSettingsSet(data("{}"), v, key, error));
    TEST_ASSERT_EQUAL_STRING("no values", error);
    for(int f = 0; f < Settings::FIELD_COUNT; f++){
        TEST_ASSERT_TRUE(Settings::same(before, v, (Settings::Field)f));
    }
}

void test_settings_message(){
    static char text[2048];
    Settings::Values v;
    strcpy(v.networkPassword, "tajne123");
    Link::Status link;
    link.state = Link::CONNECTED;
    strcpy(link.ip, "192.168.1.47");
    strcpy(link.host, "hexapod.local");
    TEST_ASSERT_TRUE(Remote::settingsMessage(v, false, "the robot is walking", link, text, sizeof(text)) > 0);
    StaticJsonDocument<2048> m;
    TEST_ASSERT_FALSE(deserializeJson(m, text));
    TEST_ASSERT_EQUAL_STRING("settings", m["type"]);
    JsonObject values = m["data"]["values"];
    TEST_ASSERT_EQUAL_STRING("hotspot", values["wifiMode"]);
    TEST_ASSERT_EQUAL_STRING("H2S_HEX", values["apName"]);
    TEST_ASSERT_EQUAL(1, values["apChannel"].as<int>());
    TEST_ASSERT_EQUAL(3500, values["lowCellMv"].as<int>());
    TEST_ASSERT_FALSE(values.containsKey("apPass"));   // no secrets without the token
    TEST_ASSERT_FALSE(values.containsKey("netPass"));
    TEST_ASSERT_EQUAL(Settings::FIELD_COUNT - 2, (int)values.size());
    TEST_ASSERT_FALSE(m["data"]["secrets"].as<bool>());
    TEST_ASSERT_FALSE(m["data"]["editable"].as<bool>());
    TEST_ASSERT_EQUAL_STRING("the robot is walking", m["data"]["reason"]);
    TEST_ASSERT_EQUAL_STRING("connected", m["data"]["link"]["state"]);
    TEST_ASSERT_EQUAL_STRING("hexapod.local", m["data"]["link"]["host"]);
    // with the token: the passwords too; what it sends back parses into the same values
    TEST_ASSERT_TRUE(Remote::settingsMessage(v, true, nullptr, link, text, sizeof(text)) > 0);
    TEST_ASSERT_FALSE(deserializeJson(m, text));
    TEST_ASSERT_EQUAL_STRING("tajne123", m["data"]["values"]["netPass"]);
    TEST_ASSERT_TRUE(m["data"]["editable"].as<bool>());
    Settings::Values back;
    const char* key;
    const char* error;
    strcpy(back.networkName, "x");   // the default network name is empty: valid either way
    TEST_ASSERT_TRUE(Remote::parseSettingsSet(m["data"].as<JsonObjectConst>(), back, key, error));
    for(int f = 0; f < Settings::FIELD_COUNT; f++){
        TEST_ASSERT_TRUE_MESSAGE(Settings::same(v, back, (Settings::Field)f), Settings::spec((Settings::Field)f).key);
    }
}

void test_wifi_scan_message(){
    static char text[2048];
    Link::ScanResults r;
    r.state = Link::SCAN_DONE;
    r.count = 2;
    r.networks[0] = {"Dom 5G", -55, true};
    r.networks[1] = {"Kawiarnia", -80, false};
    TEST_ASSERT_TRUE(Remote::wifiScanMessage(r, text, sizeof(text)) > 0);
    TEST_ASSERT_EQUAL_STRING("{\"type\":\"wifiScan\",\"data\":{\"state\":\"done\",\"networks\":[{\"name\":\"Dom 5G\","
                             "\"rssi\":-55,\"secured\":true},{\"name\":\"Kawiarnia\",\"rssi\":-80,\"secured\":false}]}}", text);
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

void test_screen_shot(){
    static uint8_t buffer[Remote::SCREEN_BYTES];
    static char text[Remote::SCREEN_TEXT];
    buffer[0] = 0x01;   // the top left pixel
    size_t n = Remote::screenShot(buffer, text, sizeof(text));
    TEST_ASSERT_EQUAL(strlen(text), n);
    StaticJsonDocument<256> doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, text));
    TEST_ASSERT_EQUAL_STRING("screen", doc["type"]);
    TEST_ASSERT_EQUAL(128, doc["data"]["w"].as<int>());
    TEST_ASSERT_EQUAL(64, doc["data"]["h"].as<int>());
    const char* bits = doc["data"]["bits"];
    TEST_ASSERT_EQUAL(4 * ((Remote::SCREEN_BYTES + 2) / 3), strlen(bits));
    TEST_ASSERT_EQUAL_STRING_LEN("AQAA", bits, 4);
    TEST_ASSERT_EQUAL(0, Remote::screenShot(buffer, text, 100));   // too small: nothing
}

void test_token_info(){
    char text[48];
    size_t n = Remote::tokenInfo(-1, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("{\"type\":\"tokenInfo\",\"data\":{\"token\":-1}}", text);
    TEST_ASSERT_EQUAL(strlen(text), n);
    TEST_ASSERT_EQUAL(0, Remote::tokenInfo(1, text, 10));   // does not fit
}

/** The ranges for the remotes (docs/firmware.md Protocol limits) */
void test_limits(){
    char text[512];
    size_t n = Remote::limits(text, sizeof(text));
    TEST_ASSERT_TRUE(n > 0);
    StaticJsonDocument<1024> doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, text));
    TEST_ASSERT_EQUAL_STRING("limits", doc["type"]);
    JsonObject data = doc["data"];
    TEST_ASSERT_EQUAL(100, data["axis"].as<int>());
    TEST_ASSERT_EQUAL(5, data["deadzone"].as<int>());
    TEST_ASSERT_EQUAL_FLOAT(20, data["speed"][0].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(160, data["speed"][1].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(10, data["stepHeight"][0].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(40, data["stepHeight"][1].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(60, data["tempo"][0].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(160, data["tempo"][1].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(120, data["tempo"][2].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(0.6f, data["yawRate"].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(20, data["heightRate"].as<float>());
    TEST_ASSERT_EQUAL(20, data["tilt"].as<int>());
    TEST_ASSERT_EQUAL_FLOAT(120, data["height"][1].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(40, data["quadHeight"][0].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(75, data["quadHeight"][1].as<float>());
    TEST_ASSERT_EQUAL(5, data["quadTilt"].as<int>());
    TEST_ASSERT_EQUAL(Remote::PROTOCOL_VERSION, data["protocol"].as<int>());
}

/** The shape the web app and the simulator read (docs/firmware.md Protocol robotState) */
void test_robot_state_walking(){
    Control::RobotState s;
    s.mode = BoardMode::WALK;
    s.gaitStarted = true;
    s.posture = Gait::GaitPlanner::STANDING;
    s.bodyHeight = 80.04f;
    s.speedScale = 0.555f;
    s.governorScale = 1;
    s.roll = (float)(M_PI / 18);   // 10 deg
    s.stepHeight = 15;
    s.maxStepHeight = 38.6f;
    s.controlFresh = true;
    s.batteryValid = true;
    s.batteryVolts = 7.6f;
    s.batteryMinVolts = 7.512f;
    s.loopMaxMs = 9.25f;
    s.overruns = 3;
    s.partsUs[2] = 4100;
    s.blackboxState = Blackbox::RECORDING;
    s.blackboxSession = 33;
    s.blackboxBytes = 4096;
    s.freeHeap = 90 * 1024;
    s.heapLargest = 40 * 1024 + 500;
    s.idle[0] = 750;
    s.idle[1] = 384;
    s.imuValid = true;
    s.imuUp[0] = 0.2694f;
    s.imuUp[1] = 0.3297f;
    s.imuUp[2] = 0.9048f;
    s.imuTilt = (float)(25.2 * M_PI / 180);
    s.imuUsable = true;
    s.imuRoll = (float)(-16.5 * M_PI / 180);
    s.imuPitch = (float)(19.25 * M_PI / 180);
    s.imuYawRate = (float)(-7 * M_PI / 180);
    s.imuLevel = true;
    s.heap8 = 30 * 1024;
    s.heapMin = 12 * 1024 + 100;
    s.heapFails = 2;
    s.heapFailMax = 1600;
    s.uptimeS = 75;
    s.serialDropped = 1;
    char text[1536];
    size_t n = Remote::robotState(s, "simulator", text, sizeof(text));
    TEST_ASSERT_TRUE(n > 0);
    TEST_ASSERT_NOT_NULL_MESSAGE(strstr(text, "\"height\":80.0,"), text);   // short numbers, not 80.04000092
    // (deserializeJson below parses the buffer in place)
    StaticJsonDocument<3072> back;
    TEST_ASSERT_FALSE(deserializeJson(back, text));
    TEST_ASSERT_EQUAL_STRING("robotState", back["type"]);
    JsonObject d = back["data"];
    TEST_ASSERT_EQUAL_STRING("walk", d["mode"]);
    TEST_ASSERT_TRUE(d["accepts"]);
    TEST_ASSERT_EQUAL_STRING("simulator", d["controller"]);
    TEST_ASSERT_EQUAL_STRING("standing", d["posture"]);
    TEST_ASSERT_EQUAL_FLOAT(80.0f, d["height"].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(0.56f, d["speedScale"].as<float>());   // 2 decimals
    TEST_ASSERT_EQUAL_FLOAT(10.0f, d["roll"].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(39.0f, d["maxStepHeight"].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(7.6f, d["battery"].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(7.51f, d["batteryMin"].as<float>());
    TEST_ASSERT_EQUAL(3, d["overruns"].as<int>());
    TEST_ASSERT_EQUAL(4100, d["partsUs"][2].as<int>());
    TEST_ASSERT_EQUAL_STRING("recording", d["blackbox"]["state"]);
    TEST_ASSERT_EQUAL(4, d["blackbox"]["kb"].as<int>());
    TEST_ASSERT_EQUAL(90, d["heapKb"].as<int>());
    TEST_ASSERT_EQUAL(40, d["heapLargestKb"].as<int>());
    TEST_ASSERT_EQUAL(30, d["heap8Kb"].as<int>());
    TEST_ASSERT_EQUAL(12, d["heapMinKb"].as<int>());
    TEST_ASSERT_EQUAL(2, d["heapFails"].as<int>());
    TEST_ASSERT_EQUAL(1600, d["heapFailMax"].as<int>());
    TEST_ASSERT_EQUAL(75, d["uptimeS"].as<int>());
    TEST_ASSERT_EQUAL(1, d["serialDropped"].as<int>());
    TEST_ASSERT_EQUAL(5, d["stackFreeB"].size());
    TEST_ASSERT_EQUAL(-1, d["stackFreeB"][0].as<int>());   // not measured: no such task
    TEST_ASSERT_EQUAL(25, d["cpu"][0].as<int>());   // idle 750 / 1000
    TEST_ASSERT_EQUAL(62, d["cpu"][1].as<int>());   // idle 384: 100 - 38
    TEST_ASSERT_EQUAL_FLOAT(-16.5f, d["imu"]["roll"].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(19.25f, d["imu"]["pitch"].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(-7.0f, d["imu"]["yawRate"].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(0.3297f, d["imu"]["up"][1].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(25.2f, d["imu"]["tilt"].as<float>());
    TEST_ASSERT_EQUAL_STRING("upright", d["imu"]["state"]);
    TEST_ASSERT_TRUE(d["imu"]["level"]);
    TEST_ASSERT_FALSE(d.containsKey("imuCalibration"));   // never asked
    TEST_ASSERT_EQUAL(7, d["partsUs"].size());   // the IMU read since 2026-10-25
}

/** Picked up past vertical: the up vector and the tilt, no roll / pitch (Euler angles flip there); a refused calibration */
void test_robot_state_imu_upside_down(){
    Control::RobotState s;
    s.imuValid = true;
    s.imuUp[0] = 0;
    s.imuUp[1] = 0.9397f;
    s.imuUp[2] = -0.342f;
    s.imuTilt = (float)(110 * M_PI / 180);
    s.imuState = ImuFrame::UPSIDE_DOWN;
    s.imuUsable = false;
    s.imuCalState = ImuLevel::FAILED;
    s.imuCalReason = ImuLevel::NOT_LYING;
    s.imuCalAuto = true;
    s.imuLevel = true;
    s.imuLevelAuto = true;
    char text[1536];
    TEST_ASSERT_TRUE(Remote::robotState(s, "simulator", text, sizeof(text)) > 0);
    StaticJsonDocument<3072> back;
    TEST_ASSERT_FALSE(deserializeJson(back, text));
    JsonObject imu = back["data"]["imu"];
    TEST_ASSERT_EQUAL_STRING("upsideDown", imu["state"]);
    TEST_ASSERT_EQUAL_FLOAT(110.0f, imu["tilt"].as<float>());
    TEST_ASSERT_FALSE(imu.containsKey("roll"));
    TEST_ASSERT_FALSE(imu.containsKey("pitch"));
    TEST_ASSERT_EQUAL_STRING("failed", back["data"]["imuCalibration"]["state"]);
    TEST_ASSERT_EQUAL_STRING("notLying", back["data"]["imuCalibration"]["reason"]);
    TEST_ASSERT_TRUE(back["data"]["imuCalibration"]["auto"]);
    TEST_ASSERT_TRUE(imu["levelAuto"]);
    TEST_ASSERT_FALSE(back["data"].containsKey("servosOff"));
    TEST_ASSERT_FALSE(back["data"].containsKey("problems"));
    s.servosOff = Control::TipGuard::TIPPED;
    s.servosOffAngle = (float)(110 * M_PI / 180);
    s.problems = (1u << Health::PROBLEM_COUNT) - 1;   // everything at once still fits
    TEST_ASSERT_TRUE(Remote::robotState(s, "simulator", text, sizeof(text)) > 0);
    TEST_ASSERT_FALSE(deserializeJson(back, text));
    TEST_ASSERT_EQUAL(Health::PROBLEM_COUNT, back["data"]["problems"].size());
    TEST_ASSERT_EQUAL_STRING("lowMemory", back["data"]["problems"][0]);
    TEST_ASSERT_EQUAL_STRING("restarted", back["data"]["problems"][Health::PROBLEM_COUNT - 1]);
    TEST_ASSERT_EQUAL_STRING("tipped", back["data"]["servosOff"]["reason"]);
    TEST_ASSERT_EQUAL(110, back["data"]["servosOff"]["angle"].as<int>());
}

/** controlUpdate's level; robotState's levelling while LEVEL is on */
/** event: a black box event to the remotes' live log, as the black box has it (a text with quotes escaped) */
void test_event(){
    Blackbox::Event e;
    e.code = Blackbox::EV_CONTROLLER_LOST;
    e.ms = 123456;
    e.a = 1;
    e.b = -2;
    snprintf(e.text, sizeof(e.text), "nothing for \"10 s\"");
    char text[256];
    StaticJsonDocument<512> back;
    TEST_ASSERT_TRUE(Remote::event(e, text, sizeof(text)) > 0);
    TEST_ASSERT_FALSE(deserializeJson(back, text));
    TEST_ASSERT_EQUAL_STRING("event", back["type"]);
    TEST_ASSERT_EQUAL(123456, back["data"]["ms"].as<long>());
    TEST_ASSERT_EQUAL(10, back["data"]["code"].as<int>());
    TEST_ASSERT_EQUAL(1, back["data"]["a"].as<int>());
    TEST_ASSERT_EQUAL(-2, back["data"]["b"].as<int>());
    TEST_ASSERT_EQUAL_STRING("nothing for \"10 s\"", back["data"]["text"]);
}

void test_level(){
    int64_t time = 0;
    TEST_ASSERT_TRUE(Remote::parseControlUpdate(data("{\"active\":true,\"level\":true}"), 1, time).level);
    Control::RobotState s;
    char text[1536];
    StaticJsonDocument<2048> back;
    TEST_ASSERT_TRUE(Remote::robotState(s, "none", text, sizeof(text)) > 0);
    TEST_ASSERT_FALSE(deserializeJson(back, text));
    TEST_ASSERT_FALSE(back["data"].containsKey("levelling"));
    s.levelOn = true;
    s.levelRoll = (float)(-10.04 * M_PI / 180);
    s.levelPitch = (float)(6 * M_PI / 180);
    s.levelLimited = true;
    TEST_ASSERT_TRUE(Remote::robotState(s, "none", text, sizeof(text)) > 0);
    TEST_ASSERT_FALSE(deserializeJson(back, text));
    TEST_ASSERT_EQUAL_FLOAT(-10.0f, back["data"]["levelling"]["roll"].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(6.0f, back["data"]["levelling"]["pitch"].as<float>());
    TEST_ASSERT_TRUE(back["data"]["levelling"]["limited"]);
    TEST_ASSERT_FALSE(back["data"]["levelling"]["frozen"]);
    TEST_ASSERT_TRUE(back["data"]["levelling"]["slopeRoll"].is<float>());
}

void test_robot_state_menu_without_battery(){
    Control::RobotState s;   // the menu
    char text[1536];
    TEST_ASSERT_TRUE(Remote::robotState(s, "none", text, sizeof(text)) > 0);
    StaticJsonDocument<2048> back;
    TEST_ASSERT_FALSE(deserializeJson(back, text));
    JsonObject d = back["data"];
    TEST_ASSERT_EQUAL_STRING("menu", d["mode"]);
    TEST_ASSERT_TRUE(d["imu"].isNull());   // no reading
    TEST_ASSERT_FALSE(d.containsKey("posture"));   // walk only
    TEST_ASSERT_TRUE(d["battery"].isNull());
    TEST_ASSERT_FALSE(d.containsKey("batteryMin"));
}


/** Everything robotState can say at once still fits its document (a field that doesn't fit is silently left out) */
void test_robot_state_everything_fits(void){
    Control::RobotState s;
    s.mode = BoardMode::WALK;
    s.batteryValid = true;
    s.imuValid = true;
    s.imuUsable = true;
    s.imuLevelAuto = true;
    s.imuLevel = true;
    s.levelOn = true;
    s.servosOff = 1;
    s.imuCalState = 3;
    s.imuCalReason = 2;
    s.problems = 0xFFFFFFFFu >> (32 - Health::PROBLEM_COUNT);
    s.heapFails = 3;
    char text[1536];
    TEST_ASSERT_TRUE(Remote::robotState(s, "simulator", text, sizeof(text)) > 0);
    StaticJsonDocument<4096> back;
    TEST_ASSERT_FALSE(deserializeJson(back, text));
    JsonObject d = back["data"];
    TEST_ASSERT_EQUAL(Health::PROBLEM_COUNT, d["problems"].size());
    TEST_ASSERT_TRUE(d.containsKey("heapFailMax"));
    TEST_ASSERT_TRUE(d["levelling"].containsKey("slopePitch"));
    TEST_ASSERT_TRUE(d["servosOff"].containsKey("angle"));
    TEST_ASSERT_TRUE(d["imuCalibration"].containsKey("reason"));   // the last one written
}

void test_ui_state_message(void){
    Ui::Description d;
    d.kind = "list";
    d.setTitle("Gamepad>Buttons");
    d.selected = 1;
    d.add("Walk", "LY");
    d.add("Stand / lie", "-", true);
    snprintf(d.toast, sizeof(d.toast), "Bound");
    d.asleep = true;
    char text[1536];
    size_t n = Remote::uiState(d, "settings", text, sizeof(text));
    TEST_ASSERT_TRUE(n > 0);
    StaticJsonDocument<2048> back;
    TEST_ASSERT_FALSE(deserializeJson(back, text));
    JsonObject data = back["data"];
    TEST_ASSERT_EQUAL_STRING("ui", back["type"]);
    TEST_ASSERT_EQUAL_STRING("settings", data["mode"]);
    TEST_ASSERT_EQUAL_STRING("Gamepad>Buttons", data["title"]);
    TEST_ASSERT_EQUAL(1, data["selected"].as<int>());
    TEST_ASSERT_EQUAL_STRING("Bound", data["toast"]);
    TEST_ASSERT_TRUE(data["asleep"]);
    TEST_ASSERT_EQUAL_STRING("LY", data["rows"][0]["value"]);
    TEST_ASSERT_TRUE(data["rows"][1]["greyed"]);
    TEST_ASSERT_FALSE(data["rows"][0].containsKey("greyed"));
    // a full description in the buffer the web task uses (the screenshot's): the last rows left out
    Ui::Description full;
    for(int i = 0; i < Ui::Description::ROWS; i++){
        full.add("a label of 23 chars....", "a value of 23 chars....", true);
    }
    TEST_ASSERT_TRUE(Remote::uiState(full, "settings", text, Remote::SCREEN_TEXT) > 0);
    StaticJsonDocument<4096> big;   // the strings copied
    TEST_ASSERT_FALSE(deserializeJson(big, text));
    TEST_ASSERT_TRUE(big["data"]["truncated"]);
    TEST_ASSERT_TRUE(big["data"]["rows"].size() >= 12);
}

/** c -> pretty JSON text (as on the SD card) */
static void exportText(const Remote::Config& c, char* text, size_t size){
    DynamicJsonDocument doc(Remote::CONFIG_DOC_BYTES);
    TEST_ASSERT_TRUE(Remote::configToJson(c, doc));
    size_t n = serializeJsonPretty(doc, text, size);
    TEST_ASSERT_TRUE(n > 0 && n < size);
}

/** configFromJson of a literal (parsed in place: a copy) */
static bool importText(const char* json, Remote::Config& c, const char*& key, const char*& error){
    static char copy[2048];
    snprintf(copy, sizeof(copy), "%s", json);
    return Remote::configFromJson(copy, c, key, error);
}

void test_config_export_import(void){
    Remote::Config c;
    strcpy(c.settings.networkName, "Home net");
    strcpy(c.settings.networkPassword, "secret pw");
    c.settings.wifiMode = Settings::WIFI_NETWORK;
    c.settings.sleepMinutes = 5;
    for(int l = 0; l < Remote::Config::LEGS; l++){
        for(int j = 0; j < 3; j++){
            c.offsetsDeg[l][j] = l * 10 + j + 0.5f;
        }
    }
    c.offsetsDeg[2][1] = -12.3f;
    c.padCount = 2;
    strcpy(c.pads[0].name, "Xbox Wireless Controller");
    c.pads[0].bindings = Pad::defaultBindings();
    Pad::bind(c.pads[0].bindings, Pad::SLOT_STAND, Pad::buttonSource(1));   // B: taken from 4 / 6 legs
    strcpy(c.pads[1].name, "Steam Controller");
    c.pads[1].bindings = Pad::defaultBindings();
    static char text[8192];
    exportText(c, text, sizeof(text));
    TEST_ASSERT_NOT_NULL(strstr(text, "\"format\": \"hexapod-config\""));
    TEST_ASSERT_NOT_NULL(strstr(text, "secret pw"));          // an export keeps the passwords
    TEST_ASSERT_NOT_NULL(strstr(text, "-12.3,"));              // not -12.30000019
    TEST_ASSERT_NOT_NULL(strstr(text, "\"stand\": \"B\""));
    TEST_ASSERT_NOT_NULL(strstr(text, "\"quad\": \"-\""));
    TEST_ASSERT_TRUE(strlen(text) < Remote::CONFIG_MAX_BYTES / 2);
    Remote::Config back;
    const char* key;
    const char* error;
    TEST_ASSERT_TRUE_MESSAGE(Remote::configFromJson(text, back, key, error), error);
    TEST_ASSERT_EQUAL_STRING("Home net", back.settings.networkName);
    TEST_ASSERT_EQUAL_STRING("secret pw", back.settings.networkPassword);
    TEST_ASSERT_EQUAL(Settings::WIFI_NETWORK, back.settings.wifiMode);
    TEST_ASSERT_EQUAL(5, back.settings.sleepMinutes);
    TEST_ASSERT_TRUE(back.hasSettings && back.hasOffsets);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -12.3f, back.offsetsDeg[2][1]);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 52.5f, back.offsetsDeg[5][2]);
    TEST_ASSERT_EQUAL(2, back.padCount);
    TEST_ASSERT_EQUAL_STRING("Xbox Wireless Controller", back.pads[0].name);
    TEST_ASSERT_EQUAL_MEMORY(c.pads[0].bindings.slot, back.pads[0].bindings.slot, Pad::SLOT_COUNT);
    TEST_ASSERT_EQUAL_MEMORY(c.pads[1].bindings.slot, back.pads[1].bindings.slot, Pad::SLOT_COUNT);

    // a version 1 file / a part of the settings: the rest stays as it was, no offsets / pads
    Remote::Config part = c;
    part.padCount = 0;
    TEST_ASSERT_TRUE(importText("{\"format\":\"hexapod-config\",\"version\":1,\"settings\":{\"sleepMin\":10}}",
                                part, key, error));
    TEST_ASSERT_EQUAL(10, part.settings.sleepMinutes);
    TEST_ASSERT_EQUAL_STRING("Home net", part.settings.networkName);
    TEST_ASSERT_FALSE(part.hasOffsets);
    TEST_ASSERT_EQUAL(0, part.padCount);
    // a pad's missing buttons: its defaults; one named onto another action is taken from its default
    Remote::Config pads;
    TEST_ASSERT_TRUE_MESSAGE(importText("{\"format\":\"hexapod-config\",\"version\":2,\"pads\":[{\"name\":\"P\","
                                        "\"buttons\":{\"tilt\":\"A\",\"stand\":\"RT\",\"dance\":\"-\"}}]}",
                                        pads, key, error), error);
    TEST_ASSERT_FALSE(pads.hasSettings);
    TEST_ASSERT_EQUAL(1, pads.padCount);
    TEST_ASSERT_EQUAL(Pad::buttonSource(0), pads.pads[0].bindings.slot[Pad::SLOT_TILT]);
    TEST_ASSERT_EQUAL(Pad::SRC_RT, pads.pads[0].bindings.slot[Pad::SLOT_STAND]);
    TEST_ASSERT_EQUAL(Pad::SRC_NONE, pads.pads[0].bindings.slot[Pad::SLOT_DANCE]);
    TEST_ASSERT_EQUAL(Pad::SRC_LY_POS, pads.pads[0].bindings.slot[Pad::SLOT_WALK_FORWARD]);
    TEST_ASSERT_EQUAL(-1, Pad::slotOfSource(pads.pads[0].bindings, Pad::buttonSource(3)));   // Y: tilt's default, freed

    // refused, nothing changed
    Remote::Config same = c;
    TEST_ASSERT_FALSE(importText("{\"format\":\"other\",\"version\":1,\"settings\":{}}", same, key, error));
    TEST_ASSERT_EQUAL_STRING("not a hexapod configuration", error);
    TEST_ASSERT_FALSE(importText("{\"format\":\"hexapod-config\",\"version\":9,\"settings\":{}}", same, key, error));
    TEST_ASSERT_FALSE(importText("not json", same, key, error));
    TEST_ASSERT_FALSE(importText("{\"format\":\"hexapod-config\",\"version\":1,\"settings\":{\"sleepMin\":10,\"cells\":9}}",
                                 same, key, error));
    TEST_ASSERT_EQUAL_STRING("cells", key);
    const char* bad[] = {
        "{\"format\":\"hexapod-config\",\"version\":2,\"settings\":{\"sleepMin\":10},\"servoOffsetsDeg\":[[1,2,3]]}",
        "{\"format\":\"hexapod-config\",\"version\":2,\"settings\":{\"sleepMin\":10},"
        "\"servoOffsetsDeg\":[[1,2,3],[1,2,3],[1,2,3],[1,2,3],[1,2,3],[1,2,\"x\"]]}",
        "{\"format\":\"hexapod-config\",\"version\":2,\"settings\":{\"sleepMin\":10},"
        "\"servoOffsetsDeg\":[[1,2,3],[1,2,3],[1,2,3],[1,2,3],[1,2,3],[1,2,400]]}",
        "{\"format\":\"hexapod-config\",\"version\":2,\"settings\":{\"sleepMin\":10},\"pads\":[{\"name\":\"\"}]}",
        "{\"format\":\"hexapod-config\",\"version\":2,\"settings\":{\"sleepMin\":10},\"pads\":[{\"name\":\"P\","
        "\"buttons\":{\"jump\":\"A\"}}]}",
        "{\"format\":\"hexapod-config\",\"version\":2,\"settings\":{\"sleepMin\":10},\"pads\":[{\"name\":\"P\","
        "\"buttons\":{\"stand\":\"Q\"}}]}",
        "{\"format\":\"hexapod-config\",\"version\":2,\"settings\":{\"sleepMin\":10},\"pads\":[{\"name\":\"P\","
        "\"buttons\":{\"stand\":\"A\",\"tilt\":\"A\"}}]}",
    };
    for(const char* json : bad){
        TEST_ASSERT_FALSE_MESSAGE(importText(json, same, key, error), json);
        TEST_ASSERT_EQUAL(5, same.settings.sleepMinutes);       // all or nothing
        TEST_ASSERT_FLOAT_WITHIN(0.001f, -12.3f, same.offsetsDeg[2][1]);
        TEST_ASSERT_EQUAL(2, same.padCount);
    }
    // names
    TEST_ASSERT_TRUE(Remote::validConfigName("memtest-backup_1"));
    TEST_ASSERT_FALSE(Remote::validConfigName(""));
    TEST_ASSERT_FALSE(Remote::validConfigName("../x"));
    TEST_ASSERT_FALSE(Remote::validConfigName("a name"));
    TEST_ASSERT_FALSE(Remote::validConfigName("abcdefghijklmnopqrstuvwxy"));   // 25
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_config_export_import);
    RUN_TEST(test_ui_state_message);
    RUN_TEST(test_robot_state_everything_fits);
    RUN_TEST(test_control_update_full);
    RUN_TEST(test_control_update_missing_fields);
    RUN_TEST(test_set_mode);
    RUN_TEST(test_button);
    RUN_TEST(test_settings_set);
    RUN_TEST(test_settings_message);
    RUN_TEST(test_wifi_scan_message);
    RUN_TEST(test_manual_pose);
    RUN_TEST(test_screen_shot);
    RUN_TEST(test_token_info);
    RUN_TEST(test_limits);
    RUN_TEST(test_robot_state_walking);
    RUN_TEST(test_robot_state_imu_upside_down);
    RUN_TEST(test_level);
    RUN_TEST(test_event);
    RUN_TEST(test_robot_state_menu_without_battery);
    return UNITY_END();
}
