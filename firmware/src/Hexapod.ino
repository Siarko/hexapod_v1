#include <stdlib.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include "hardware/hardware.h"
#include <SPI.h>
#include <Wire.h>
#include <SD.h>
#include <string.h>

#include "U8g2lib.h"

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#include "util/Config.h"
#include "hardware/servo.h"
#include "hardware/joystick.h"
#include "hardware/imu/imu.h"
#include "web/websocket.h"
#include "web/fileApi.h"
#include "web/dataPacketTypes/ControllUpdatePacket.h"
#include "web/dataPacketTypes/RobotStatePacket.h"
#include "web/dataPacketTypes/ModeRequestPacket.h"
#include "web/dataPacketTypes/ManualPosePacket.h"
#include "hardware/legConfig.h"
#include "diagnostics/boardUi.h"
#include "diagnostics/gaitBench.h"
#include "control/command.h"
#include "control/commandMailbox.h"
#include "control/robotState.h"
#include "control/telemetry.h"
#include "control/fifo.h"
#include "control/controlLoop.h"
#include "control/gaitDriver.h"
#include "control/manualDriver.h"
#include "hardware/displayPager.h"
#include "hardware/battery.h"

#define RXD2 16
#define TXD2 17

#define SERVO_FREQ 50

//SCREEN
#define SCREEN_WIDTH 128 // OLED display width, in pixels
#define SCREEN_HEIGHT 64 // OLED display height, in pixels

//LED PINS
#define LED_RED 2
#define LED_GREEN_1 4
#define LED_GREEN_2 16
#define LED_YELLOW 17

AsyncWebServer server(80);

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

U8G2_SH1106_128X64_NONAME_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);
Imu imu;
Config configManager;

Joystick joystick;
BoardUi boardUi;
/** FreeRTOS priority of loop() - above the network tasks (AsyncTCP 10 is pinned to core 0 anyway) */
const UBaseType_t CONTROL_LOOP_PRIORITY = 12;
CommandMailbox commandMailbox;
/** Control loop -> web task: what the robot is doing, sent to the remotes (robotState) */
Mailbox<Control::RobotState> stateMailbox;
RobotStatePacket statePacket;
/** Control loop -> web task: what each tick commanded, only while a client asked for it (telemetry) */
Fifo<Control::TelemetrySample> telemetryFifo;
/** Set by the web task: some client wants the telemetry */
volatile bool telemetryWanted = false;
/** Samples the control loop could not queue (the web task was too slow), since boot */
volatile uint32_t telemetryDropped = 0;
ControlLoop controlLoop;
DisplayPager displayPager;

GaitDriver::Driver gaitDriver(LegConfig::SERVO_IDS, LegConfig::calibration, LegConfig::PLANNER_TO_FIRMWARE_LEG,
                              BODY_REST_HEIGHT, BODY_STAND_HEIGHT);
/** Manual mode: the legs where the simulator sets them; the gait's planner is frozen meanwhile */
Manual::Driver manualDriver(LegConfig::SERVO_IDS, LegConfig::calibration, LegConfig::PLANNER_TO_FIRMWARE_LEG,
                            gaitDriver.getKinematics());
/** WebSocket -> control loop: the simulator's leg pose (manualPose) */
Mailbox<Manual::Pose> manualPoseMailbox;
/** WebSocket -> control loop: walk / manual (setMode); seq tells a new request from the one already done */
struct ModeRequest{
  bool manual;
  uint32_t seq;
};
Mailbox<ModeRequest> modeMailbox;

TaskHandle_t WebTask;

/** Client mode gives up and starts the hotspot after this */
const uint32_t WIFI_CONNECT_TIMEOUT_MS = 20000;
/** For now the robot always starts its own access point, the client mode config on the SD card is ignored */
const bool ALWAYS_HOTSPOT = true;

char joystickValue = 'N';

size_t split(const std::string &txt, std::vector<std::string> &strs, char ch)
{
    size_t pos = txt.find( ch );
    size_t initialPos = 0;
    strs.clear();

    // Decompose statement
    while( pos != std::string::npos ) {
        strs.push_back( txt.substr( initialPos, pos - initialPos ) );
        initialPos = pos + 1;

        pos = txt.find( ch, initialPos );
    }

    // Add the last one
    strs.push_back( txt.substr( initialPos, std::min( pos, txt.size() ) - initialPos + 1 ) );

    return strs.size();
}


/** Gait from the start pose; it uses the current calibration (hardware.h defaults or saved in NVS) */
void startGait(){
  if(!LegConfig::isLegMapValid()){
    Serial.println("GAIT -> leg positions (LEG_* in hardware.h) not set - legs are not driven");
    return;
  }
  Serial.println(gaitDriver.begin(millis()) ? "GAIT -> rest pose (remote ON stands up)" : "GAIT -> rest pose not reachable - legs are not driven");
}

// the setup function runs once when you press reset or power the board
void setup() {
  // a log line is copied into the buffer instead of waiting for the UART (~9 ms per line at 115200 Bd,
  // which stalled the control loop - e.g. the battery log every 5 s)
  Serial.setTxBufferSize(2048);
  Serial.begin(115200);
  // initialize digital pin LED_BUILTIN as an output.
  display.begin();
  Serial.println("==== HEX INIT ====");
  
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN_1, OUTPUT);
  pinMode(LED_GREEN_2, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);

  joystick.init();

  digitalWrite(LED_RED, HIGH);

  Serial.print("SD card -> ");
  if(SD.begin()){
    configManager.setStorageAvailable(true);
    configManager.load();
    digitalWrite(LED_GREEN_1, HIGH);
    Serial.println("OK");
  }else{
    configManager.setStorageAvailable(false);
    digitalWrite(LED_GREEN_1, LOW);
    Serial.println("Error");
  }

  Serial.print("[IMU]...");
  if(imu.begin()){
    Serial.println("OK");
  }else{
    Serial.println("ERR");
  }

 
  Serial.println("WEB -> Registering web thread");

  commandMailbox.begin();   // before the web task can post
  stateMailbox.begin();
  manualPoseMailbox.begin();
  modeMailbox.begin();
  telemetryFifo.begin(Control::TELEMETRY_QUEUE);
  xTaskCreatePinnedToCore(webTaskCode, "WebThread", 10000, NULL, 6, &WebTask, 0);
  digitalWrite(LED_GREEN_2, HIGH);



  BatterySense::begin();

  Serial.print("Servo calibration -> ");
  Serial.println(LegConfig::loadCalibration() ? "saved (NVS)" : "defaults (hardware.h)");

  pwm.begin();
  pwm.setPWMFreq(SERVO_FREQ);
  Servo::setPCA(&pwm);
  Servo::setInternalPWMFreq(SERVO_FREQ);
  Servo::addInternalPwm(16, 25);
  Servo::addInternalPwm(17, 26);

  boardUi.begin();   // start menu - no servo is driven until a mode is picked

#ifdef GAIT_BENCH
  GaitBench::run();
#endif

  Serial.println("==== MAIN SETUP COMPLETE ====");

  digitalWrite(LED_YELLOW, HIGH);

  // the control loop before anything else on core 1 (Arduino starts it at priority 1); it blocks in
  // ControlLoop::waitForNextTick for the rest of every 20 ms period
  vTaskPrioritySet(NULL, CONTROL_LOOP_PRIORITY);
}

/** Longest time of each Control::LoopPart: in the current display frame, and in the last complete one */
uint32_t partUs[Control::PART_COUNT];
uint32_t lastFramePartUs[Control::PART_COUNT];

/** Time since `since` counts towards `part`; since = now */
void lap(Control::LoopPart part, uint32_t& since){
  uint32_t now = micros();
  if(now - since > partUs[part]){
    partUs[part] = now - since;
  }
  since = now;
}

/** WebSocket (AsyncTCP task) -> control loop */
void updateControls(AbstractDataPacket* p){
    ControllUpdatePacket* packet = (ControllUpdatePacket*)p;
    commandMailbox.post(Control::fromPacket(packet->getLeftX(), packet->getLeftY(),
                                            packet->getRightX(), packet->getRightY(), millis(),
                                            packet->getMaxSpeed(), packet->isActive(), packet->getStepHeight()));
}

/** WebSocket (AsyncTCP task) -> control loop */
void requestMode(AbstractDataPacket* p){
  ModeRequestPacket* packet = (ModeRequestPacket*)p;
  static uint32_t seq = 0;
  if(packet->isKnown()){
    modeMailbox.post({packet->isManual(), ++seq});
  }
}

/** WebSocket (AsyncTCP task) -> control loop */
void updateManualPose(AbstractDataPacket* p){
  ManualPosePacket* packet = (ManualPosePacket*)p;
  if(packet->isComplete()){
    Manual::Pose pose;
    packet->copyTo(pose);
    pose.receivedMs = millis();
    manualPoseMailbox.post(pose);
  }
}

/**
 * Normal operation: the gait planner walks as the remote commands (GaitDriver). A stale command
 * counts as centred joysticks (Control::effective) - the robot stops.
 */
void controlTick(const Control::Command& command, bool fresh, uint32_t now){
  int ids[GaitDriver::MAX_COMMANDS];
  float angles[GaitDriver::MAX_COMMANDS];
  uint32_t since = micros();
  int count = gaitDriver.tick(command, fresh, ControlLoop::PERIOD_MS / 1000.0f, now, ids, angles);
  lap(Control::PART_GAIT, since);
  Servo::setAngles(ids, angles, count);
  lap(Control::PART_SERVOS, since);
}

void drawStatus(U8G2& display, const Control::Command& command, bool fresh){
  char line[32];
  display.clearBuffer();
  display.setFont(u8g2_font_6x10_tf);
  display.drawStr(0, 9, "WALK");
  // battery now and its lowest value in the last second - sags under load show there
  BatterySense::describe(line, sizeof(line));
  int n = strlen(line);
  if(BatterySense::monitor().hasReading() && !BatterySense::monitor().isBelowRange()){
    snprintf(line + n, sizeof(line) - n, " m%.2f", BatterySense::monitor().getMinVolts());
  }
  display.drawStr(display.getDisplayWidth() - display.getStrWidth(line), 9, line);

  if(WiFi.getMode() & WIFI_MODE_AP){
    snprintf(line, sizeof(line), "AP %s", WiFi.softAPIP().toString().c_str());
  }else if(WiFi.status() == WL_CONNECTED){
    snprintf(line, sizeof(line), "WiFi %s", WiFi.localIP().toString().c_str());
  }else{
    snprintf(line, sizeof(line), "WiFi connecting...");
  }
  display.drawStr(0, 20, line);

  if(fresh){
    snprintf(line, sizeof(line), "L %4d %4d R %4d %4d", command.leftX, command.leftY, command.rightX, command.rightY);
  }else{
    snprintf(line, sizeof(line), "no control - neutral");
  }
  display.drawStr(0, 31, line);

  const Gait::GaitPlanner& planner = gaitDriver.getPlanner();
  if(!gaitDriver.isStarted()){
    snprintf(line, sizeof(line), LegConfig::isLegMapValid() ? "GAIT: no start pose" : "GAIT: set LEG_* map");
  }else{
    // legs in the planner's order around the body, '^' = in the air
    char legs[GaitDriver::LEG_COUNT + 1];
    for(int i = 0; i < GaitDriver::LEG_COUNT; i++){
      legs[i] = planner.getPhase(i) == Gait::GaitPlanner::SWING ? '^' : '_';
    }
    legs[GaitDriver::LEG_COUNT] = 0;
    static const char* POSTURES[] = {"REST", "UP..", "WALK", "DOWN"};
    snprintf(line, sizeof(line), "%s h%2.0f %s %3.0f%%%s", POSTURES[planner.getPosture()], planner.getPose().z, legs,
             planner.getSpeedScale() * 100, gaitDriver.getInvalidLegs() ? "!" : "");
  }
  display.drawStr(0, 42, line);

  snprintf(line, sizeof(line), "loop %4.1fms over %u", controlLoop.getMaxWorkUs() / 1000.0f,
           (unsigned)controlLoop.getOverruns());
  display.drawStr(0, 53, line);
  display.drawStr(0, 63, "hold P: menu");
}

bool walking = false;

/** Servo commands of the manual driver (the simulator's pose, or the steps back to the gait) */
void manualDriverTick(const Manual::Pose* pose, bool fresh){
  int ids[Manual::MAX_COMMANDS];
  float angles[Manual::MAX_COMMANDS];
  uint32_t since = micros();
  int count = manualDriver.tick(pose, fresh, ControlLoop::PERIOD_MS / 1000.0f, ids, angles);
  lap(Control::PART_GAIT, since);
  Servo::setAngles(ids, angles, count);
  lap(Control::PART_SERVOS, since);
}

/** The gait's last joint angles (its planner is frozen in manual mode) */
void gaitJoints(Gait::JointAngles* out){
  for(int i = 0; i < GaitDriver::LEG_COUNT; i++){
    out[i] = gaitDriver.getJoints(i);
  }
}

/**
 * MANUAL: the legs as the simulator sets them, starting from where they are. Coming from the menu the gait
 * first poses the legs (rest pose, one by one) as for walking.
 * @return the remote's pose is fresh
 */
bool manualTick(uint32_t now){
  if(!manualDriver.isActive()){
    if(!gaitDriver.isRunning()){
      controlTick(Control::Command(), false, now);   // posing the legs - nothing else happens
      return false;
    }
    Gait::JointAngles start[GaitDriver::LEG_COUNT];
    gaitJoints(start);
    manualDriver.begin(start);
    Serial.println("MANUAL -> holding the pose, the simulator sets the legs");
  }else if(manualDriver.isReturning() || manualDriver.isReturned()){
    // back to manual while stepping back to the gait: hold where the legs are now
    Gait::JointAngles here[GaitDriver::LEG_COUNT];
    for(int i = 0; i < GaitDriver::LEG_COUNT; i++){
      here[i] = manualDriver.getJoints(i);
    }
    manualDriver.begin(here);
  }
  Manual::Pose pose;
  bool received = manualPoseMailbox.read(pose);
  bool fresh = received && now - pose.receivedMs < Manual::TIMEOUT_MS;
  manualDriverTick(received ? &pose : nullptr, fresh);
  return fresh;
}

/** WALK after MANUAL: the legs step back to where the frozen gait had them, then the gait goes on */
void returnFromManualTick(const Control::Command& command, bool fresh, uint32_t now){
  if(!manualDriver.isReturning() && !manualDriver.isReturned()){
    Gait::JointAngles to[GaitDriver::LEG_COUNT];
    gaitJoints(to);
    manualDriver.startReturn(to);
    Serial.println("WALK -> legs step back to the gait's pose");
  }
  if(manualDriver.isReturned()){
    manualDriver.stop();
    Serial.println("WALK -> the gait goes on");
    controlTick(command, fresh, now);
    return;
  }
  manualDriverTick(nullptr, false);
}

void drawManual(U8G2& display, bool fresh){
  char line[32];
  display.clearBuffer();
  display.setFont(u8g2_font_6x10_tf);
  display.drawStr(0, 9, manualDriver.isReturning() ? "WALK (stepping back)" : "MANUAL");
  BatterySense::describe(line, sizeof(line));
  display.drawStr(display.getDisplayWidth() - display.getStrWidth(line), 9, line);
  display.drawStr(0, 20, !manualDriver.isActive() ? "posing the legs..." : fresh ? "pose from the simulator" : "holding (no simulator)");
  snprintf(line, sizeof(line), "loop %4.1fms over %u", controlLoop.getMaxWorkUs() / 1000.0f,
           (unsigned)controlLoop.getOverruns());
  display.drawStr(0, 53, line);
  display.drawStr(0, 63, "hold P: menu");
}

/** Snapshot for the remotes - a plain copy every tick, the web task turns it into JSON */
void postState(BoardMode::Mode mode, bool fresh, uint32_t now){
  Control::RobotState state;
  state.mode = mode;
  state.walkStartsInMs = boardUi.walkStartsInMs(now);
  state.gaitStarted = gaitDriver.isStarted();
  const Gait::GaitPlanner& planner = gaitDriver.getPlanner();
  state.posture = planner.getPosture();
  state.bodyHeight = planner.getPose().z;
  state.speedScale = planner.getSpeedScale();
  state.stepHeight = planner.getStepHeight();
  state.maxStepHeight = gaitDriver.getMaxStepHeight();
  state.controlFresh = fresh;
  state.manualHolding = manualDriver.isActive() && !manualDriver.isReturning() && !manualDriver.isReturned();
  const Battery::Monitor& battery = BatterySense::monitor();
  state.batteryValid = battery.hasReading() && !battery.isBelowRange();
  state.batteryLow = battery.isLow();
  state.batteryVolts = battery.getVolts();
  state.batteryMinVolts = battery.getMinVolts();
  state.loopMaxMs = controlLoop.getMaxWorkUs() / 1000.0f;
  state.overruns = controlLoop.getOverruns();
  memcpy(state.partsUs, lastFramePartUs, sizeof(state.partsUs));
  stateMailbox.post(state);
}

/** Fixed 50 Hz: input -> servos, then one row of the display */
void loop() {
#ifdef GAIT_BENCH
  // benchmark build: never drive the servos
  delay(1000);
  return;
#endif
  controlLoop.waitForNextTick();
  uint32_t now = millis();
  uint32_t since = micros();
  BatterySense::update(now);
  lap(Control::PART_BATTERY, since);

  Control::Command latest;
  bool received = commandMailbox.read(latest);
  Control::Command command = Control::effective(received ? &latest : nullptr, now);
  bool fresh = received && Control::isFresh(latest, now);

  // menu, calibration, servo test: the board UI drives the servos (or nothing) - only WALK sends leg poses
  // walk / manual from the remote (setMode), each request once
  static uint32_t lastModeSeq = 0;
  ModeRequest request;
  if(modeMailbox.read(request) && request.seq != lastModeSeq){
    lastModeSeq = request.seq;
    if(!boardUi.requestMode(request.manual ? BoardMode::MANUAL : BoardMode::WALK, now)){
      Serial.println("REMOTE -> mode change refused (calibration or servo test running)");
    }
  }
  BoardMode::Mode mode = boardUi.update(now);
  lap(Control::PART_UI, since);
  bool poseFresh = false;
  if(mode == BoardMode::WALK || mode == BoardMode::MANUAL){
    if(!walking){
      // from wherever the legs are, with the calibration as it is now
      startGait();
      walking = true;
    }
    if(mode == BoardMode::MANUAL){
      poseFresh = manualTick(now);
    }else if(manualDriver.isActive()){
      returnFromManualTick(command, fresh, now);
    }else{
      controlTick(command, fresh, now);
    }
    if(telemetryWanted && gaitDriver.isStarted()){
      Control::TelemetrySample sample;
      if(manualDriver.isActive()){
        manualDriver.fillTelemetry(sample, now, gaitDriver.getPlanner().getPose());
      }else{
        gaitDriver.fillTelemetry(sample, now);
      }
      if(!telemetryFifo.push(sample)){
        telemetryDropped++;
      }
    }
  }else if(walking){
    walking = false;
    manualDriver.stop();
    Serial.println("WALK -> stopped, servos hold their position");
  }

  postState(mode, mode == BoardMode::MANUAL ? poseFresh : fresh, now);

  if(displayPager.startsFrame()){
    memcpy(lastFramePartUs, partUs, sizeof(partUs));
    memset(partUs, 0, sizeof(partUs));
    since = micros();
    if(mode == BoardMode::MANUAL || (mode == BoardMode::WALK && manualDriver.isActive())){
      drawManual(display, poseFresh);
    }else if(mode == BoardMode::WALK){
      drawStatus(display, command, fresh);
    }else{
      boardUi.draw(now, display);
    }
    // the longest tick over the last frame
    controlLoop.resetMaxWork();
    lap(Control::PART_DRAW, since);
  }
  since = micros();
  displayPager.sendPiece(display);
  lap(Control::PART_DISPLAY_SEND, since);
}

void webTaskCode(void * pvParameters){
  Serial.print("WEB -> thread running on core ");
  Serial.println(xPortGetCoreID());
  webSetup();
  for(;;){
    webLoop();
    vTaskDelay(11);
  }
}

/** Access point with the hotspot config. @return true if it started */
bool startHotspot(){
  if(WiFi.softAP(configManager.hotspotSSID.c_str(), configManager.hotspotPassword.c_str())){
    Serial.print("WEB -> AcessPoint => active, ip: ");
    Serial.println(WiFi.softAPIP());
    return true;
  }
  Serial.println("WEB -> AcessPoint => ERROR");
  return false;
}

/** Client mode with the wifi config, gives up after WIFI_CONNECT_TIMEOUT_MS. @return true if connected */
bool connectToWifi(){
  WiFi.begin(configManager.wifiSSID.c_str(), configManager.wifiPassword.c_str());
  wl_status_t lastStatus = WiFi.status();
  Serial.printf("WEB -> WiFi => Connecting to %s p:[%s]...\n", configManager.wifiSSID.c_str(), configManager.wifiPassword.c_str());
  uint32_t startMs = millis();
  while(millis() - startMs < WIFI_CONNECT_TIMEOUT_MS){
    if(WiFi.status() == WL_CONNECTED){
      Serial.printf("WEB -> WiFi => Connected, ip:%s\n", WiFi.localIP().toString().c_str());
      return true;
    }else if(WiFi.status() == WL_CONNECT_FAILED){
      Serial.println("WEB -> WiFi => Connection failed");
      return false;
    }else if(lastStatus != WiFi.status()){
      Serial.printf("WEB -> WiFi => %d\n", WiFi.status());
    }
    lastStatus = WiFi.status();
    vTaskDelay(11);
  }
  Serial.println("WEB -> WiFi => Timeout");
  return false;
}

void webSetup(){
  bool success = false;
  // the Wi-Fi settings come from the code/SD card at every boot - don't let the Wi-Fi stack rewrite them
  // in NVS each time (it filled the partition and the servo calibration stored there got lost)
  WiFi.persistent(false);
  if(ALWAYS_HOTSPOT || configManager.createHotspot){
    success = startHotspot();
  }else{
    success = connectToWifi();
    if(!success){
      // the configured network is out of reach - make the robot reachable anyway
      Serial.println("WEB -> WiFi => falling back to the hotspot");
      WiFi.disconnect(true);
      success = startHotspot();
    }
  }

  if(success){
    Websocket::addPacketHandler(ControllUpdatePacket::ID, updateControls);
    Websocket::addPacket(new ModeRequestPacket());
    Websocket::addPacketHandler(ModeRequestPacket::ID, requestMode);
    Websocket::addPacket(new ManualPosePacket());
    Websocket::addPacketHandler(ManualPosePacket::ID, updateManualPose);
    server.addHandler(Websocket::init());

    FileApi::registerHandlers(server);   // before the catch-all below

    server.on("/*", HTTP_GET, [](AsyncWebServerRequest *request){
      AsyncWebServerResponse *response;
      String msg = "";
      if(configManager.isStorageAvailable()){
        String url = request->url();
        url = url.endsWith("/") ? url+"index.html":url;
        if(SD.exists(url)){
          // empty content type = derived from the file extension
          response = request->beginResponse(SD, url, String());
          msg = "OK (200)";
        }else{
          response = request->beginResponse(404, "text/html", "Requested file was not found");
          msg = "Not found (404)";
        }
      }else{
        msg = "NO SD (500)";
        response = request->beginResponse(500, "text/html", "SD card not avilable");
      }
      request->send(response);
      Serial.printf("REQUEST[GET]: %s -> %s\n", request->url().c_str(), msg.c_str());
    });

    server.begin();
  }

  Serial.println("WEB -> Initialization complete");
}

/** Web task: the queued telemetry samples to the clients that asked, a few ticks per message */
void sendTelemetry(){
  static Control::TelemetrySample batch[Control::TELEMETRY_QUEUE / 2];
  static char text[4096];
  telemetryWanted = Websocket::hasTelemetryClients();
  // drained even with nobody listening - no stale samples for the next client
  int count;
  do{
    count = 0;
    while(count < Control::TELEMETRY_QUEUE / 2 && telemetryFifo.pop(batch[count])){
      count++;
    }
    int length = count > 0 ? Control::formatTelemetry(text, sizeof(text), batch, count, telemetryDropped) : 0;
    if(length > 0 && telemetryWanted){
      Websocket::sendTelemetry(text, length);
    }
  }while(count == Control::TELEMETRY_QUEUE / 2);
}

/** Web task: the robot state to every remote, every Control::STATE_PERIOD_MS; the telemetry */
void webLoop(){
  static uint32_t lastStateMs = 0, lastTelemetryMs = 0;
  uint32_t now = millis();
  AsyncWebSocket* ws = Websocket::getServer();
  if(ws == nullptr){
    return;
  }
  if(now - lastTelemetryMs >= Control::TELEMETRY_PERIOD_MS){
    lastTelemetryMs = now;
    sendTelemetry();
  }
  if(now - lastStateMs < Control::STATE_PERIOD_MS){
    return;
  }
  lastStateMs = now;
  ws->cleanupClients();
  Control::RobotState state;
  if(ws->count() > 0 && stateMailbox.read(state)){
    statePacket.set(state);
    Websocket::send(&statePacket);
  }
}

