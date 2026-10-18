#include <stdlib.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include "hardware/hardware.h"
#include "math/kinematics/IK.h"
#include <SPI.h>
#include <Wire.h>
#include <SD.h>
#include <string.h>

#include "U8g2lib.h"

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#include "util/Config.h"
#include "math/vector2F.h"
#include "leg/leg.h"
#include "hardware/servo.h"
#include "hardware/joystick.h"
#include "hardware/imu/imu.h"
#include "web/websocket.h"
#include "web/fileApi.h"
#include "web/dataPacketTypes/ControllUpdatePacket.h"
#include "hardware/legConfig.h"
#include "diagnostics/boardUi.h"
#include "diagnostics/gaitBench.h"
#include "control/command.h"
#include "control/commandMailbox.h"
#include "control/controlLoop.h"
#include "hardware/displayPager.h"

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
CommandMailbox commandMailbox;
ControlLoop controlLoop;
DisplayPager displayPager;

IK ik;

//MAESTRO
Leg leg1 = Leg(COXA_1, FEMUR_1, TIBIA_1);
Leg leg2 = Leg(COXA_2, FEMUR_2, TIBIA_2);
Leg leg3 = Leg(COXA_3, FEMUR_3, TIBIA_3);
Leg leg4 = Leg(COXA_4, FEMUR_4, TIBIA_4);
Leg leg5 = Leg(COXA_5, FEMUR_5, TIBIA_5);
Leg leg6 = Leg(COXA_6, FEMUR_6, TIBIA_6);

Leg *legs[6] = {&leg1, &leg2, &leg3, &leg4, &leg5, &leg6};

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


/** Leg offsets/directions from LegConfig (hardware.h defaults or the calibration saved in NVS) */
void applyCalibration(){
  for(int i = 0; i < 6; i++){
    legs[i]->setCalibration(LegConfig::calibration[i]);
  }
}

// the setup function runs once when you press reset or power the board
void setup() {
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
  xTaskCreatePinnedToCore(webTaskCode, "WebThread", 10000, NULL, 6, &WebTask, 0);
  digitalWrite(LED_GREEN_2, HIGH);



  Serial.print("Servo calibration -> ");
  Serial.println(LegConfig::loadCalibration() ? "saved (NVS)" : "defaults (hardware.h)");
  applyCalibration();

  pwm.begin();
  pwm.setPWMFreq(SERVO_FREQ);
  Servo::setPCA(&pwm);
  Servo::setInternalPWMFreq(SERVO_FREQ);
  Servo::addInternalPwm(16, 25);
  Servo::addInternalPwm(17, 26);

  boardUi.begin();

#ifdef GAIT_BENCH
  GaitBench::run();
#endif

  Serial.println("==== MAIN SETUP COMPLETE ====");

  digitalWrite(LED_YELLOW, HIGH);
}

/** Foot target of every leg (leg frame, 0.1 mm) with the joystick centred */
const Vector3F NEUTRAL_TARGET(1350, 0, -450);
/** Foot target before the first command since boot (as in the original firmware) */
const Vector3F BOOT_TARGET(1350, 0, 0);

/** WebSocket (AsyncTCP task) -> control loop */
void updateControls(AbstractDataPacket* p){
    ControllUpdatePacket* packet = (ControllUpdatePacket*)p;
    commandMailbox.post(Control::fromPacket(packet->getLeftX(), packet->getLeftY(),
                                            packet->getRightX(), packet->getRightY(), millis()));
}

/**
 * Normal operation: every leg follows the left joystick around the neutral target. A stale command
 * counts as a centred joystick (Control::effective).
 */
void controlTick(const Control::Command& command, bool everReceived){
  if(!everReceived){
    for(int i = 0; i < 6; i++){
      legs[i]->move(BOOT_TARGET);
    }
    return;
  }
  Vector3F target = NEUTRAL_TARGET;
  target.x += command.leftX;
  target.z -= command.leftY;
  for(int i = 0; i < 6; i++){
    legs[i]->move(target);
  }
}

void drawStatus(U8G2& display, const Control::Command& command, bool fresh){
  char line[32];
  display.clearBuffer();
  display.setFont(u8g2_font_6x10_tf);
  display.drawStr(0, 9, "HEXAPOD");

  if(WiFi.getMode() & WIFI_MODE_AP){
    snprintf(line, sizeof(line), "AP %s", WiFi.softAPIP().toString().c_str());
  }else if(WiFi.status() == WL_CONNECTED){
    snprintf(line, sizeof(line), "WiFi %s", WiFi.localIP().toString().c_str());
  }else{
    snprintf(line, sizeof(line), "WiFi connecting...");
  }
  display.drawStr(0, 21, line);

  if(fresh){
    snprintf(line, sizeof(line), "L %4d %4d R %4d %4d", command.leftX, command.leftY, command.rightX, command.rightY);
  }else{
    snprintf(line, sizeof(line), "no control - neutral");
  }
  display.drawStr(0, 33, line);

  snprintf(line, sizeof(line), "loop %4.1fms over %u", controlLoop.getMaxWorkUs() / 1000.0f,
           (unsigned)controlLoop.getOverruns());
  display.drawStr(0, 45, line);
  display.drawStr(0, 57, "hold P: calibration");
}

bool diagnosticsActive = false;

/** Fixed 50 Hz: input -> servos, then one row of the display */
void loop() {
#ifdef GAIT_BENCH
  // benchmark build: never drive the servos
  delay(1000);
  return;
#endif
  controlLoop.waitForNextTick();
  uint32_t now = millis();

  Control::Command latest;
  bool received = commandMailbox.read(latest);
  Control::Command command = Control::effective(received ? &latest : nullptr, now);
  bool fresh = received && Control::isFresh(latest, now);

  bool diagnostics = boardUi.update(now);
  if(diagnostics){
    // servo test / calibration drives the servos itself - never send the leg poses
    diagnosticsActive = true;
  }else{
    if(diagnosticsActive){
      // the calibration may have changed
      applyCalibration();
      diagnosticsActive = false;
    }
    controlTick(command, received);
  }

  if(displayPager.startsFrame()){
    if(diagnostics){
      boardUi.draw(now, display);
    }else{
      drawStatus(display, command, fresh);
    }
    // the longest tick over the last frame
    controlLoop.resetMaxWork();
  }
  displayPager.sendRow(display);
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

void webLoop(){}

