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
#include "web/dataPacketTypes/ControllUpdatePacket.h"
#ifdef SERVO_TEST_MODE
#include "diagnostics/servoTest.h"
ServoTestMode servoTest;
#endif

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

  xTaskCreatePinnedToCore(webTaskCode, "WebThread", 10000, NULL, 6, &WebTask, 0);
  digitalWrite(LED_GREEN_2, HIGH);



  leg1.setServoOffsets(OFFSET_COXA_1, OFFSET_FEMUR_1, OFFSET_TIBIA_1);
  leg2.setServoOffsets(OFFSET_COXA_2, OFFSET_FEMUR_2, OFFSET_TIBIA_2);
  leg3.setServoOffsets(OFFSET_COXA_3, OFFSET_FEMUR_3, OFFSET_TIBIA_3);
  leg4.setServoOffsets(OFFSET_COXA_4, OFFSET_FEMUR_4, OFFSET_TIBIA_4);
  leg5.setServoOffsets(OFFSET_COXA_5, OFFSET_FEMUR_5, OFFSET_TIBIA_5);
  leg6.setServoOffsets(OFFSET_COXA_6, OFFSET_FEMUR_6, OFFSET_TIBIA_6);

  leg1.setServoDirection(INVERT_COXA_1, INVERT_FEMUR_1, INVERT_TIBIA_1);
  leg2.setServoDirection(INVERT_COXA_2, INVERT_FEMUR_2, INVERT_TIBIA_2);
  leg3.setServoDirection(INVERT_COXA_3, INVERT_FEMUR_3, INVERT_TIBIA_3);
  leg4.setServoDirection(INVERT_COXA_4, INVERT_FEMUR_4, INVERT_TIBIA_4);
  leg5.setServoDirection(INVERT_COXA_5, INVERT_FEMUR_5, INVERT_TIBIA_5);
  leg6.setServoDirection(INVERT_COXA_6, INVERT_FEMUR_6, INVERT_TIBIA_6);
  

  pwm.begin();
  pwm.setPWMFreq(SERVO_FREQ);
  Servo::setPCA(&pwm);
  Servo::setInternalPWMFreq(SERVO_FREQ);
  Servo::addInternalPwm(16, 25);
  Servo::addInternalPwm(17, 26);

#ifdef SERVO_TEST_MODE
  servoTest.begin();
#endif

  Serial.println("==== MAIN SETUP COMPLETE ====");

  digitalWrite(LED_YELLOW, HIGH);
}

int max_v = 1585, min_v = 1310;
float i = min_v, incr = 2;
bool dir = true;
bool active = false;

int servonum = 0;
int joyX = 0;
int joyY = 0;


Vector3F target(1350,0,0);
void updateControls(AbstractDataPacket* p){
    ControllUpdatePacket* packet = (ControllUpdatePacket*)p;
    joyX = map(packet->getLeftX(), -100, 100, 0, SCREEN_HEIGHT);
    joyY = map(-packet->getLeftY(), -100, 100, 0, SCREEN_HEIGHT);
    target.x = 1350 + packet->getLeftX();
    target.z = -450-packet->getLeftY();
}

void loop() {

#ifdef SERVO_TEST_MODE
  // test mode drives the servos itself - never send the leg poses below
  servoTest.update(display);
  return;
#endif

  //delay(20);

  
  for(int i = 0; i < 6; i++){
    legs[i]->move(target);
  }

  display.clearBuffer();
  display.setFont(u8g2_font_ncenB08_tr);

  if(imu.isAvailable()){
    //Vector3F angle = imu.getAngle();

    //display.drawLine(0, row, 127, row);
    //display.drawLine(column, 0, column, 63);

    /*
    int w = display.drawStr(0, 15, "Roll:");
    display.drawStr(w+2, 15, String(angle.y).c_str());
    w = display.drawStr(0, 30, "Pitch:");
    display.drawStr(w+2, 30, String(angle.x).c_str());
    w = display.drawStr(0, 45, "HEAP:");
    display.drawStr(w+2, 45, String(freeHeap).c_str());
    if(Joystick::getState() != 0){
      String s;
      if(Joystick::getState() == Joystick::BUTTON_PRESS){s="+";}
      if(Joystick::getState() == Joystick::BUTTON_UP){s="^";}
      if(Joystick::getState() == Joystick::BUTTON_DOWN){s="v";}
      if(Joystick::getState() == Joystick::BUTTON_LEFT){s="<";}
      if(Joystick::getState() == Joystick::BUTTON_RIGHT){s=">";}
      display.drawStr(100, 15, s.c_str());
    }else{
      display.drawStr(100, 15, "  ");
    }
    display.drawStr(0, 60, WiFi.localIP().toString().c_str());
  }else{
    display.drawStr(1, 15, "IMU INIT ERROR");
  }

  */

  }

  display.drawPixel(joyX, joyY);
  display.sendBuffer();
  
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

void webSetup(){
  bool success = false;
  if(configManager.createHotspot){
    if(WiFi.softAP(configManager.hotspotSSID.c_str(), configManager.hotspotPassword.c_str())){
      Serial.print("WEB -> AcessPoint => active, ip: ");
      Serial.println(WiFi.softAPIP());
      success = true;
    }else{
      Serial.println("WEB -> AcessPoint => ERROR");
    }
  }else{
    WiFi.begin(configManager.wifiSSID.c_str(), configManager.wifiPassword.c_str());
    wl_status_t lastStatus = WiFi.status();
    Serial.printf("WEB -> WiFi => Connecting to %s p:[%s]...\n", configManager.wifiSSID.c_str(), configManager.wifiPassword.c_str());
    while(true){
      if(WiFi.status() == WL_CONNECTED){
        Serial.printf("WEB -> WiFi => Connected, ip:%s\n", WiFi.localIP().toString().c_str());
        success = true;
        break;
      }else if(WiFi.status() == WL_CONNECT_FAILED){
        Serial.println("WEB -> WiFi => Connection failed");
        break;
      }else if(lastStatus != WiFi.status()){
        Serial.printf("WEB -> WiFi => %d\n", WiFi.status());
      }
      lastStatus = WiFi.status();
      vTaskDelay(11);
    }
  }

  if(success){
    Websocket::addPacketHandler(ControllUpdatePacket::ID, updateControls);
    server.addHandler(Websocket::init());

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

