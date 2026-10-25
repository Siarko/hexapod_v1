#include <stdlib.h>
#include "hardware/boardConfig.h"
#include <Wire.h>
#include <string.h>

#include "U8g2lib.h"

#include <Adafruit_PWMServoDriver.h>

#include "util/Config.h"
#include "hardware/servo.h"
#include "hardware/imu/imu.h"
#include "web/websocket.h"
#include "web/serialLink.h"
#include "web/network.h"
#include "control/channels.h"
#include <driver/uart.h>
#include "hardware/legConfig.h"
#include "diagnostics/boardUi.h"
#include "diagnostics/walkScreens.h"
#include "diagnostics/gaitBench.h"
#include "diagnostics/cpuProfile.h"
#include "control/robotController.h"
#include "control/stateSnapshot.h"
#include "control/controlLoop.h"
#include "control/gaitDriver.h"
#include "control/manualDriver.h"
#include "blackbox/blackbox.h"
#include "blackbox/tickBuilder.h"
#include "diagnostics/systemStats.h"
#include "hardware/displayPager.h"
#include "hardware/battery.h"
#include "hardware/sdCard.h"
#include "gait/gaitProfile.h"



Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(Board::PCA_ADDRESS);

U8G2_SH1106_128X64_NONAME_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);
Imu imu;
Config configManager;

BoardUi boardUi;
/** FreeRTOS priority of loop() - above the network tasks (AsyncTCP 10 is pinned to core 0 anyway) */
const UBaseType_t CONTROL_LOOP_PRIORITY = 12;
/** Control loop <-> the web side (web/network.cpp) */
Control::Channels channels;
ControlLoop controlLoop;
DisplayPager displayPager;

GaitDriver::Driver gaitDriver(LegConfig::SERVO_IDS, LegConfig::calibration, LegConfig::PLANNER_TO_FIRMWARE_LEG,
                              Board::BODY_REST_HEIGHT, Board::BODY_STAND_HEIGHT);
/** Manual mode: the legs where the simulator sets them; the gait's planner is frozen meanwhile */
Manual::Driver manualDriver(LegConfig::SERVO_IDS, LegConfig::calibration, LegConfig::PLANNER_TO_FIRMWARE_LEG,
                            gaitDriver.getKinematics());
/** Walk / manual: the gait, the simulator's pose, the steps back, the controller lost */
Control::RobotController robotController(gaitDriver, manualDriver, ControlLoop::PERIOD_MS / 1000.0f);


// the setup function runs once when you press reset or power the board
void setup() {
  // a log line is copied into the buffer instead of waiting for the UART (~9 ms per line at 115200 Bd,
  // which stalled the control loop - e.g. the battery log every 5 s)
  Serial.setTxBufferSize(SerialLink::TX_BUFFER);
  Serial.setRxBufferSize(SerialLink::RX_BUFFER);
  Serial.begin(SerialLink::BAUD);   // the remote protocol over USB too (web/serialLink.h)
  uart_set_rx_full_threshold(UART_NUM_0, SerialLink::RX_FIFO_THRESHOLD);
  // initialize digital pin LED_BUILTIN as an output.
  display.begin();
  Serial.print("==== HEX INIT ====\n");
  
  pinMode(Board::LED_RED, OUTPUT);
  pinMode(Board::LED_GREEN_1, OUTPUT);
  pinMode(Board::LED_GREEN_2, OUTPUT);
  pinMode(Board::LED_YELLOW, OUTPUT);


  digitalWrite(Board::LED_RED, HIGH);

  if(SdCard::begin(Blackbox::SD_SPI_HZ)){
    configManager.setStorageAvailable(true);
    configManager.load();
    digitalWrite(Board::LED_GREEN_1, HIGH);
    Serial.print("SD card -> OK\n");
  }else{
    configManager.setStorageAvailable(false);
    digitalWrite(Board::LED_GREEN_1, LOW);
    Serial.print("SD card -> Error\n");
  }

  Serial.print(imu.begin() ? "[IMU]...OK\n" : "[IMU]...ERR\n");

 
  Serial.print("WEB -> Registering web thread\n");

  Blackbox::begin(configManager.isStorageAvailable());
  SystemStats::begin();
  Network::start(configManager, channels);
  digitalWrite(Board::LED_GREEN_2, HIGH);



  BatterySense::begin();

  Serial.printf("Servo calibration -> %s\n", LegConfig::loadCalibration() ? "saved (NVS)" : "defaults (boardConfig.h)");

  pwm.begin();
  pwm.setPWMFreq(Board::SERVO_FREQUENCY_HZ);
  Servo::setPCA(&pwm);
  Servo::setInternalPWMFreq(Board::SERVO_FREQUENCY_HZ);
  for(int i = 0; i < Board::INTERNAL_PWM_COUNT; i++){
    Servo::addInternalPwm(Board::INTERNAL_PWM[i].servo, Board::INTERNAL_PWM[i].pin);
  }

  boardUi.begin();   // start menu - no servo is driven until a mode is picked

#ifdef GAIT_BENCH
  GaitBench::run();
#endif
#ifdef CPU_PROFILE
  CpuProfile::begin();
#endif

  Serial.print("==== MAIN SETUP COMPLETE ====\n");

  digitalWrite(Board::LED_YELLOW, HIGH);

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

/** The black box starts recording (its file is created) with the calibration as it is now */
void startBlackbox(){
  if(Blackbox::isStarted()){
    return;
  }
  Blackbox::Header header;
  strncpy(header.build, __DATE__ " " __TIME__, sizeof(header.build) - 1);
  for(int i = 0; i < GaitDriver::LEG_COUNT; i++){
    int leg = LegConfig::PLANNER_TO_FIRMWARE_LEG[i];
    const LegMath::Calibration& c = LegConfig::calibration[leg];
    header.offsetDeg[i * 3] = c.coxaOffset * RAD_TO_DEG;
    header.offsetDeg[i * 3 + 1] = c.femurOffset * RAD_TO_DEG;
    header.offsetDeg[i * 3 + 2] = c.tibiaOffset * RAD_TO_DEG;
    header.inverted[i * 3] = c.coxaInverted;
    header.inverted[i * 3 + 1] = c.femurInverted;
    header.inverted[i * 3 + 2] = c.tibiaInverted;
    header.firmwareLeg[i] = leg;
  }
  Blackbox::start(header);
}

/**
 * One black box tick: every control tick in walk / manual (their start delay too) - the session; leaving them
 * logs the tick of the mode it went to and ends the file (Blackbox::stop). A copy into a queue, never waits.
 */
void logBlackbox(BoardMode::Mode mode, const Control::Command& command, bool fresh, uint32_t now,
                 const Control::TelemetrySample* sample){
  bool driving = Control::RobotController::isPicked(mode);
  if(driving){
    startBlackbox();
  }
  if(!Blackbox::isStarted()){
    return;
  }
  Blackbox::TickSource source;
  source.mode = mode;
  source.ms = now;
  source.sample = sample;
  source.command = command;
  source.fresh = fresh;
  source.dancing = gaitDriver.isDancing();
  source.manualDriver = robotController.isManualActive();
  source.gaitStarted = gaitDriver.isStarted();
  const Battery::Monitor& battery = BatterySense::monitor();
  source.batteryValid = battery.isValid();
  source.batteryLow = battery.isLow();
  source.batteryVolts = battery.getVolts();
  source.workUs = controlLoop.getElapsedUs();
  source.dropped = Blackbox::status().dropped;
  Blackbox::Tick t;
  Blackbox::buildTick(gaitDriver.getPlanner(), source, t);
  Blackbox::log(&t);

  // legs the servos can't drive: when that changes
  static int lastInvalid = 0;
  int invalid = robotController.getInvalidLegs();
  if(invalid != lastInvalid){
    lastInvalid = invalid;
    Blackbox::logEvent(Blackbox::EV_INVALID_LEGS, now, invalid);
  }
  if(!driving){
    Blackbox::stop();   // the queue full: again next tick (this tick logged again - harmless)
  }
}


/** Snapshot for the remotes - a plain copy every tick, the web task turns it into JSON */
void postState(BoardMode::Mode mode, bool fresh, uint32_t now){
  Control::RobotState state;
  state.mode = mode;
  state.walkStartsInMs = boardUi.walkStartsInMs(now);
  Control::fillGaitState(state, gaitDriver, fresh, robotController.isManualHolding());
  Control::fillBatteryState(state, BatterySense::monitor());
  state.loopMaxMs = controlLoop.getMaxWorkUs() / 1000.0f;
  state.overruns = controlLoop.getOverruns();
  memcpy(state.partsUs, lastFramePartUs, sizeof(state.partsUs));
  Blackbox::Status blackbox = Blackbox::status();
  state.blackboxState = blackbox.state;
  state.blackboxSession = blackbox.session;
  state.blackboxBytes = blackbox.bytes;
  state.blackboxDropped = blackbox.dropped;
  state.blackboxMarks = blackbox.marks;
  state.blackboxErrors = blackbox.errors;
  state.freeHeap = ESP.getFreeHeap();
  channels.states.post(state);
}

/** Fixed 50 Hz: input -> servos, then one row of the display */
#ifdef IMU_PROBE
/** env imu-probe: the IMU's data on the serial port, 5 lines a second (min / max over the 200 ms) */
extern uint32_t probeCountUs, probeBytesUs, probeBytes, probeFifo, probeDiscardUs, probeConvertUs;
void imuProbe(){
  static Imu::Sample s;
  static uint32_t lastMs = 0, packets = 0, readMaxUs = 0;
  static float rollMin = 1e9, rollMax = -1e9, pitchMin = 1e9, pitchMax = -1e9, gyroMax = 0, accMin = 1e9, accMax = 0;
  static uint32_t gotUs = 0, gotN = 0, noneUs = 0, noneN = 0, gotMax = 0, noneMax = 0;
  uint32_t began = micros();
  bool got = imu.read(s);
  uint32_t us = micros() - began;
  readMaxUs = us > readMaxUs ? us : readMaxUs;
  if(got){ gotUs += us; gotN++; gotMax = us > gotMax ? us : gotMax; }
  else{ noneUs += us; noneN++; noneMax = us > noneMax ? us : noneMax; }
  if(got){
    packets++;
    float r = s.roll * RAD_TO_DEG, p = s.pitch * RAD_TO_DEG;
    rollMin = fminf(rollMin, r); rollMax = fmaxf(rollMax, r);
    pitchMin = fminf(pitchMin, p); pitchMax = fmaxf(pitchMax, p);
    gyroMax = fmaxf(gyroMax, sqrtf(s.gyro[0] * s.gyro[0] + s.gyro[1] * s.gyro[1] + s.gyro[2] * s.gyro[2]));
    float a = sqrtf(s.accel[0] * s.accel[0] + s.accel[1] * s.accel[1] + s.accel[2] * s.accel[2]);
    accMin = fminf(accMin, a); accMax = fmaxf(accMax, a);
  }
  if(millis() - lastMs < 200){
    return;
  }
  lastMs = millis();
  Serial.printf("I2C %u Hz | IMU roll %.2f..%.2f pitch %.2f..%.2f yaw %.2f deg | gravity %.3f %.3f %.3f | acc %.3f %.3f %.3f "
                "|a| %.3f..%.3f g | gyro %.1f %.1f %.1f max %.1f deg/s | %u packets, read max %u us (count %u us, %u B %u us)\n",
                (unsigned)Wire.getClock(), rollMin, rollMax, pitchMin, pitchMax, s.yaw * RAD_TO_DEG, s.gravity[0], s.gravity[1], s.gravity[2],
                s.accel[0], s.accel[1], s.accel[2], accMin, accMax, s.gyro[0], s.gyro[1], s.gyro[2], gyroMax,
                (unsigned)packets, (unsigned)readMaxUs, (unsigned)probeCountUs, (unsigned)probeBytes, (unsigned)probeBytesUs);
  Serial.printf("IMU last: fifo %u B, count %u us, discard %u us, packet %u us, convert %u us\n", (unsigned)probeFifo,
                (unsigned)probeCountUs, (unsigned)probeDiscardUs, (unsigned)probeBytesUs, (unsigned)probeConvertUs);
  Serial.printf("IMU timing: with a packet mean %u max %u us (%u), without mean %u max %u us (%u)\n",
                (unsigned)(gotN ? gotUs / gotN : 0), (unsigned)gotMax, (unsigned)gotN,
                (unsigned)(noneN ? noneUs / noneN : 0), (unsigned)noneMax, (unsigned)noneN);
  gotUs = gotN = noneUs = noneN = gotMax = noneMax = 0;
  packets = readMaxUs = 0;
  rollMin = pitchMin = accMin = 1e9; rollMax = pitchMax = -1e9; gyroMax = accMax = 0;
}
#endif

#ifdef GAIT_PROFILE
/**
 * env gait-profile: every 10 s with planner ticks the report is made (text only) and the sums start again; its lines
 * go out one per tick (a whole report at once would stall the loop on the UART)
 */
void gaitProfileReport(){
  static char lines[Gait::Profile::COUNT + 2][200];
  static int count = 0, sent = 0;
  static uint32_t lastMs = 0;
  if(sent < count){
    Serial.print(lines[sent++]);
    return;
  }
  if(millis() - lastMs < 10000){
    return;
  }
  lastMs = millis();
  if(Gait::Profile::state().all.ticks == 0){
    return;
  }
  count = sent = 0;
  Gait::Profile::report([](const char* line, void*){
    if(count < Gait::Profile::COUNT + 2){
      strncpy(lines[count++], line, sizeof(lines[0]) - 1);
    }
  }, nullptr);
  Gait::Profile::clear();
}
#endif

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
  bool received = channels.commands.read(latest);
  Control::Command command = Control::effective(received ? &latest : nullptr, now);
  bool fresh = received && Control::isFresh(latest, now);

  // menu, calibration, servo test: the board UI drives the servos (or nothing) - only WALK sends leg poses
  // walk / manual / menu from the remote (setMode), each request once
  static uint32_t lastModeSeq = 0;
  Control::ModeRequest request;
  if(channels.modes.read(request) && request.seq != lastModeSeq){
    lastModeSeq = request.seq;
    BoardMode::Mode wanted = request.target;
    bool accepted = boardUi.requestMode(wanted, now);
    if(!accepted){
      Serial.print("REMOTE -> mode change refused (calibration or servo test running)\n");
    }else if(wanted != BoardMode::MENU){
      startBlackbox();
    }
    Blackbox::logEvent(Blackbox::EV_MODE_REQUEST, now, wanted, accepted);
  }
  BoardMode::Mode mode = boardUi.update(now);
  lap(Control::PART_UI, since);
  Websocket::setTestResetAllowed(mode == BoardMode::MENU);
  // walk / manual: the black box file before the gait's first event
  if(robotController.startsGait(mode) && LegConfig::isLegMapValid()){
    startBlackbox();
  }
  Control::RobotController::Input input;
  input.mode = mode;
  input.command = command;
  input.fresh = fresh;
  Manual::Pose pose;
  input.pose = mode == BoardMode::MANUAL && channels.manualPoses.read(pose) ? &pose : nullptr;
  input.nowMs = now;
  input.legMapValid = LegConfig::isLegMapValid();
  static Control::RobotController::Output out;
  since = micros();
  robotController.tick(input, out);
  mode = out.mode;
  bool poseFresh = out.poseFresh;
  if(Control::RobotController::isDriving(mode)){
    lap(Control::PART_GAIT, since);
    Servo::setAngles(out.ids, out.angles, out.count);
    lap(Control::PART_SERVOS, since);
  }
  // what the servos were told this tick - the telemetry and the black box
  Control::TelemetrySample tickSample;
  const Control::TelemetrySample* sample = nullptr;
  if(gaitDriver.isStarted()){
    robotController.fillTelemetry(tickSample, now);
    sample = &tickSample;
  }
  if(Control::RobotController::isDriving(mode)){
    if(channels.telemetryWanted && sample != nullptr){
      if(!channels.telemetry.push(*sample)){
        channels.telemetryDropped++;
      }
    }
  }
  for(int i = 0; i < out.eventCount; i++){
    const Control::RobotController::Event& e = out.events[i];
    Serial.print(e.text);
    if(e.blackbox != 0){
      Blackbox::logEvent(e.blackbox, e.ms, e.a);
    }
  }
  if(out.freeToken){
    Websocket::freeTokenOfLostController();
  }
  if(out.request != mode){
    boardUi.requestMode(out.request, now);
  }

  // fresh from the remote: its pose in manual, its command otherwise
  bool remoteFresh = mode == BoardMode::MANUAL ? poseFresh : fresh;
  postState(mode, remoteFresh, now);
  logBlackbox(mode, command, remoteFresh, now, sample);

  if(displayPager.startsFrame()){
    memcpy(lastFramePartUs, partUs, sizeof(partUs));
    memset(partUs, 0, sizeof(partUs));
    since = micros();
    if(mode == BoardMode::MANUAL || (mode == BoardMode::WALK && robotController.isManualActive())){
      WalkScreens::drawManual(display, poseFresh, robotController, controlLoop);
    }else if(mode == BoardMode::WALK){
      WalkScreens::drawWalk(display, command, fresh, gaitDriver, robotController, controlLoop);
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
  SystemStats::noteTick(controlLoop.getElapsedUs(), controlLoop.getOverruns());
#ifdef GAIT_PROFILE
  gaitProfileReport();
#endif
#ifdef IMU_PROBE
  imuProbe();
#endif
}
