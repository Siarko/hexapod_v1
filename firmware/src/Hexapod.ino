#include <stdlib.h>
#include "hardware/boardConfig.h"
#include <Wire.h>
#include <string.h>

#include "U8g2lib.h"

#include <Adafruit_PWMServoDriver.h>

#include "settings/settingsStore.h"
#include "web/link.h"
#include "hardware/servo.h"
#include "hardware/imu/imu.h"
#include "hardware/imu/imuTask.h"
#include "hardware/imu/imuFrame.h"
#include "hardware/imu/imuLevel.h"
#include "hardware/imu/imuLevelStore.h"
#include "control/tipGuard.h"
#include "web/websocket.h"
#include "web/serialLink.h"
#include "web/network.h"
#include "control/channels.h"
#include <driver/uart.h>
#include "hardware/legConfig.h"
#include "diagnostics/boardUi.h"
#include "diagnostics/statusLeds.h"
#include "web/screenShot.h"
#include "web/remoteSettings.h"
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
#include "diagnostics/health.h"
#include "diagnostics/restartNote.h"
#include "gamepad/bluetoothPad.h"
#include "gamepad/padMapping.h"
#include "gamepad/padProfiles.h"
#include "diagnostics/memReport.h"
#include <WiFi.h>
#include "hardware/displayPager.h"
#include "hardware/battery.h"
#include "hardware/sdCard.h"
#include "gait/gaitProfile.h"



Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(Board::PCA_ADDRESS);

U8G2_SH1106_128X64_NONAME_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);
Imu imu;
/** The IMU's newest reading in the planner's terms (read every tick; not valid when older than IMU_STALE_MS) */
ImuFrame::Body imuBody;
Imu::Sample imuSample;
/** The level reference (NVS) and its calibration (an imuLevel request) */
ImuFrame::Level imuLevel;
ImuLevel::Calibration imuCalibration;
/** The reference in use came from this power on's automatic calibration (not stored) */
bool imuLevelAuto = false;
/** The servos cut when the robot tips over (control/tipGuard.h); why / the angle - robotState until walk / manual again */
Control::TipGuard tipGuard;
uint8_t servosOff = 0;
float servosOffAngle = 0;
const uint32_t IMU_STALE_MS = 200;
/** The OLED's work only when the tick's work so far is below these (20 ms tick: the drawing ~6 ms, a piece ~2.5) */
const uint32_t DISPLAY_DRAW_BEFORE_US = 12000;
const uint32_t DISPLAY_SEND_BEFORE_US = 16000;
/** ... but after this many ticks waiting it goes anyway (1 s: the screen never freezes under a steady load) */
const uint8_t DISPLAY_MAX_WAIT_TICKS = 50;
/**
 * The display's pace (hardware/displayPager.h): walking / manual a frame per 17 ticks (340 ms) and a piece a tick, as
 * before; the menu's screens (nothing else on the bus) a frame per 2 ticks and 4 pieces a tick - the keyboard keeps up
 */
const uint8_t DISPLAY_FRAME_TICKS_DRIVING = 17;
const uint8_t DISPLAY_FRAME_TICKS_MENU = 2;
const uint8_t DISPLAY_PIECES_PER_TICK_MENU = 4;
/** robotState partsUs / the screen's "loop" max: per this many ticks (a display frame's 17 when nothing waits) */
const uint8_t STATS_FRAME_TICKS = 17;
/** The SD card answered at boot: the web app, the black box */
bool sdAvailable = false;
/** PRESS was held at power on: the Wi-Fi settings went back to the defaults (a toast says so) */
bool wifiRecovered = false;
/** What is wrong now: the OLED's popup, robotState problems, the black box (diagnostics/health.h) */
Health::Monitor health;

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


/** The board's LEDs: the boot's stages, then the live status (diagnostics/statusLeds.h, docs/firmware.md Status LEDs) */
StatusLeds::Logic statusLeds;

/** The I2C devices answer at their addresses (logged). @return all of them did */
bool probeI2c(){
  struct Device { const char* name; uint8_t address; };
  const Device DEVICES[] = {{"OLED", 0x3C}, {"PCA9685", Board::PCA_ADDRESS}, {"IMU", 0x68}};
  bool all = true;
  char line[96];
  int n = snprintf(line, sizeof(line), "I2C ->");
  for(const Device& d : DEVICES){
    Wire.beginTransmission(d.address);
    bool found = Wire.endTransmission() == 0;
    all &= found;
    n += snprintf(line + n, sizeof(line) - n, " %s %s", d.name, found ? "ok" : "MISSING");
  }
  Serial.printf("%s\n", line);
  return all;
}

/** The LEDs once per tick - only the changed ones written */
/**
 * Bluetooth mode: the gamepad (gamepad/padMapping.h) like a remote - its command goes into the mailbox controlUpdate
 * uses while it holds the token, Menu held = a mode request (the remote's path: the tipped check, the black box). Nothing
 * while it is not connected: the commands time out (Control::TIMEOUT_MS), the controller-lost handling takes over.
 * @param mode the last tick's
 */
void gamepadTick(BoardMode::Mode mode, uint32_t now){
  static Pad::Mapper mapper;
  static uint32_t lastConnection = 0;
  static bool connected = false;
  static uint32_t modeSeq = 0x80000000u;   // apart from the web side's numbers
  static uint32_t bindingsRevision = 0;
  if(!BluetoothPad::isRunning()){
    return;
  }
  // the paired pad's buttons (its profile; rebound on the OLED's Gamepad > Buttons)
  PadProfiles::use(BluetoothPad::status().name);
  if(bindingsRevision != PadProfiles::revision()){
    bindingsRevision = PadProfiles::revision();
    mapper.setBindings(PadProfiles::bindings());
  }
  Pad::State pad;
  uint32_t connection;
  if(!BluetoothPad::read(pad, connection)){
    if(connected){
      connected = false;
      Websocket::gamepadFreesToken();
    }
    return;
  }
  if(!connected || connection != lastConnection){
    mapper.connected();   // buttons held while connecting count only after a release
    lastConnection = connection;
    connected = true;
  }
  Pad::Robot robot;
  robot.mode = mode;
  if(gaitDriver.isStarted()){
    Gait::GaitPlanner::Posture posture = gaitDriver.getPlanner().getPosture();
    robot.up = posture == Gait::GaitPlanner::STANDING || posture == Gait::GaitPlanner::STANDING_UP
        || posture == Gait::GaitPlanner::RAISING_LEGS || posture == Gait::GaitPlanner::LOWERING_LEGS;
    robot.quadruped = gaitDriver.getPlanner().isQuadruped();
  }
  Pad::Output out = mapper.update(pad, robot, now);
  if(out.modeWanted && Websocket::gamepadTakesToken()){
    channels.modes.post({out.mode, ++modeSeq});
  }
  if(out.send && Websocket::gamepadTakesToken()){
    channels.commands.post(out.command);
  }
}

void updateStatusLeds(BoardMode::Mode mode, bool remoteFresh, uint32_t now){
  static const uint8_t PINS[StatusLeds::COUNT] = {Board::LED_RED, Board::LED_GREEN_1, Board::LED_GREEN_2, Board::LED_YELLOW};
  static bool shown[StatusLeds::COUNT] = {true, true, true, true};
  StatusLeds::Inputs in;
  in.servosDriven = mode == BoardMode::WALK || mode == BoardMode::MANUAL || mode == BoardMode::CALIBRATION
      || mode == BoardMode::SERVO_TEST;
  in.link = Link::status().state;
  if(BluetoothPad::isRunning()){
    // bluetooth mode: green 1 is the pad - on = connected, 2 Hz = waiting for it / connecting, off = none paired
    PadLink::State pad = BluetoothPad::status().state;
    in.link = pad == PadLink::CONNECTED ? Link::CONNECTED
        : pad == PadLink::SEARCHING || pad == PadLink::CONNECTING ? Link::CONNECTING : Link::OFF;
  }
  in.controllerHolds = strcmp(Websocket::controllerName(), "none") != 0;
  in.controllerFresh = remoteFresh;
  in.anyProblem = health.count() > 0;
  in.criticalProblem = health.isActive(Health::BATTERY_LOW) || health.isActive(Health::SERVOS_OFF)
      || health.isActive(Health::CONTROLLER_LOST) || health.isActive(Health::WIFI_STARVED);
  bool out[StatusLeds::COUNT];
  statusLeds.update(in, now, out);
  for(int i = 0; i < StatusLeds::COUNT; i++){
    if(out[i] != shown[i]){
      shown[i] = out[i];
      digitalWrite(PINS[i], out[i] ? HIGH : LOW);
    }
  }
}

// the setup function runs once when you press reset or power the board
void setup() {
  // a log line is copied into the buffer instead of waiting for the UART (~9 ms per line at 115200 Bd,
  // which stalled the control loop - e.g. the battery log every 5 s)
  Serial.setTxBufferSize(SerialLink::TX_BUFFER);
  Serial.setRxBufferSize(SerialLink::RX_BUFFER);
  SystemStats::watchAllocations();   // from the very start: Wi-Fi / Bluetooth set-up failures count too
  MemReport::mark("start");
  Serial.begin(SerialLink::BAUD);   // the remote protocol over USB too (web/serialLink.h)
  uart_set_rx_full_threshold(UART_NUM_0, SerialLink::RX_FIFO_THRESHOLD);
  // the status LEDs first (diagnostics/statusLeds.h): red = setup() started - before the display, whose I2C bus is the
  // likeliest place to hang
  const uint8_t LED_PINS[StatusLeds::COUNT] = {Board::LED_RED, Board::LED_GREEN_1, Board::LED_GREEN_2, Board::LED_YELLOW};
  for(int i = 0; i < StatusLeds::COUNT; i++){
    pinMode(LED_PINS[i], OUTPUT);
    digitalWrite(LED_PINS[i], LOW);
  }
  StatusLeds::Stage stages[StatusLeds::COUNT] = {StatusLeds::OK, StatusLeds::PENDING, StatusLeds::PENDING, StatusLeds::PENDING};
  digitalWrite(Board::LED_RED, HIGH);
  Serial.print("==== HEX INIT ====\n");
  MemReport::mark("serial");

  // green 1: the I2C bus - the display, the IMU, the PCA9685 started, each answering at its address
  display.begin();
  Serial.print(imu.begin() ? "[IMU]...OK\n" : "[IMU]...ERR\n");
  pwm.begin();
  pwm.setPWMFreq(Board::SERVO_FREQUENCY_HZ);
  MemReport::mark("i2c devices");
  stages[StatusLeds::GREEN_1] = probeI2c() ? StatusLeds::OK : StatusLeds::FAILED;
  digitalWrite(Board::LED_GREEN_1, HIGH);
#ifndef IMU_PROBE
  // from now on the task reads it (the probe build reads the raw registers in the loop too) - after the probes: the bus
  // is not shared yet
  if(imu.isAvailable() && !ImuTask::begin(imu)){
    Serial.print("[IMU] read task not started (no memory) - read in the loop\n");
  }
#endif

  // green 2: storage - the settings, the calibrations (NVS), the SD card, the black box
  MemReport::mark("imu task");
  SettingsStore::begin();
  MemReport::mark("settings");
  pinMode(Board::JOY_PRESS, INPUT);   // pulled down on the board
  if(digitalRead(Board::JOY_PRESS) == HIGH){
    // PRESS held at power on: the Wi-Fi back to the robot's own hotspot (a network that locked us out)
    Settings::Values values = SettingsStore::get();
    Settings::resetWifi(values);
    SettingsStore::set(values);
    wifiRecovered = true;
    Serial.print("Settings -> PRESS held at power on: the Wi-Fi settings back to the defaults\n");
  }
  bool bluetooth = SettingsStore::get().wifiMode == Settings::WIFI_BLUETOOTH;
  if(!bluetooth){
    BluetoothPad::releaseMemory();
  }
  MemReport::mark("bt released");
  sdAvailable = SdCard::begin(Blackbox::SD_SPI_HZ);
  MemReport::mark("sd card");
  Serial.print(sdAvailable ? "SD card -> OK\n" : "SD card -> Error\n");
  imuLevel = ImuLevelStore::load();
  Serial.printf("[IMU] level reference: %s\n", imuLevel.valid ? "saved (NVS)" : "none - imuLevel calibrates it");
  Serial.printf("Servo calibration -> %s\n", LegConfig::loadCalibration() ? "saved (NVS)" : "defaults (boardConfig.h)");
  MemReport::mark("nvs data");
  Blackbox::begin(sdAvailable);
  MemReport::mark("blackbox");
  stages[StatusLeds::GREEN_2] = sdAvailable ? StatusLeds::OK : StatusLeds::FAILED;
  digitalWrite(Board::LED_GREEN_2, HIGH);

  // yellow: the rest - the web task, the battery, the servos, the menu
  Serial.print("WEB -> Registering web thread\n");
  SystemStats::begin();
  MemReport::mark("system stats");
  Network::start(sdAvailable, channels);
  MemReport::mark("web task");

  Settings::Values settings = SettingsStore::get();
  if(bluetooth){
    BluetoothPad::begin();
    MemReport::mark("bluetooth");
  }
  BatterySense::begin(settings.batteryCells, settings.lowCellMv / 1000.0f);

  Servo::setPCA(&pwm);
  Servo::setInternalPWMFreq(Board::SERVO_FREQUENCY_HZ);
  for(int i = 0; i < Board::INTERNAL_PWM_COUNT; i++){
    Servo::addInternalPwm(Board::INTERNAL_PWM[i].servo, Board::INTERNAL_PWM[i].pin);
  }

  MemReport::mark("servos");
  boardUi.begin(sdAvailable);   // start menu - no servo is driven until a mode is picked
  if(wifiRecovered){
    boardUi.toast("Wi-Fi: hotspot again", millis());
  }

#ifdef GAIT_BENCH
  GaitBench::run();
#endif
#ifdef CPU_PROFILE
  CpuProfile::begin();
#endif

  health.begin(RestartNote::take());
  MemReport::mark("setup end");
  Serial.print("==== MAIN SETUP COMPLETE ====\n");

  stages[StatusLeds::YELLOW] = StatusLeds::OK;
  digitalWrite(Board::LED_YELLOW, HIGH);
  statusLeds.bootDone(stages, millis());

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
  source.imu = &imuBody;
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


/** Once a second: the health monitor's inputs; its problems' changes into the black box (and the remotes' log) */
void healthCheck(BoardMode::Mode mode, uint32_t now){
  static uint32_t lastMs = 0;
  if(now - lastMs < 1000){
    return;
  }
  lastMs = now;
  Health::Inputs in;
  uint32_t largest = SystemStats::heapLargestNow();
  if(largest != 0){   // 0: not measured yet (the first second)
    in.heapFree = SystemStats::heapFreeNow();
    in.heapLargest = largest;
  }
  in.apRunning = Link::status().state != Link::OFF;   // the hotspot or the network (joining counts)
  in.sdAvailable = sdAvailable;
  Blackbox::Status blackbox = Blackbox::status();
  in.sdErrors = blackbox.errors;
  in.blackboxDropped = blackbox.dropped;
  in.imuFound = imu.isAvailable();
  in.imuLevelled = imuLevel.valid;
  in.imuCalFailed = imuCalibration.state == ImuLevel::FAILED;
  const Battery::Monitor& battery = BatterySense::monitor();   // below range = no battery (USB only): no problem
  in.batteryLow = battery.isValid() && battery.isLow();
  in.batteryVolts = battery.isValid() ? battery.getVolts() : 0;
  in.overruns = controlLoop.getOverruns();
  in.controllerLost = Control::RobotController::isDriving(mode) && robotController.isControllerLost();
  in.servosOff = servosOff != 0;
  in.menu = mode == BoardMode::MENU || mode == BoardMode::SETTINGS;   // no servo driven: the self-repair may run
  Health::Repair repair = health.update(in);
  if(repair != Health::REPAIR_NONE){
    channels.repair = repair;   // the web task owns the Wi-Fi (web/network.cpp)
  }
  uint32_t changed = health.appearedNow() | health.clearedNow();
  for(int p = 0; p < Health::PROBLEM_COUNT; p++){
    if(changed & (1u << p)){
      char line[32];
      health.describe((Health::Problem)p, line, sizeof(line));
      bool appeared = health.appearedNow() & (1u << p);
      Blackbox::logEvent(Blackbox::EV_HEALTH, now, p, appeared ? 1 : 0, line);
      Serial.printf("HEALTH -> %s %s\n", appeared ? "problem:" : "cleared:", line);
    }
  }
}

/** A failed allocation on the serial log - at most once a second (they come in bursts) */
void logAllocFailures(uint32_t now){
  static uint32_t logged = 0, lastMs = 0;
  SystemStats::AllocFailures fails = SystemStats::allocFailures();
  if(fails.count != logged && now - lastMs >= 1000){
    Serial.printf("HEAP -> %u failed allocations (+%u), the last %u B caps 0x%x, the biggest %u B; free %u B, block %u B\n",
                  (unsigned)fails.count, (unsigned)(fails.count - logged), (unsigned)fails.lastSize,
                  (unsigned)fails.lastCaps, (unsigned)fails.biggest, (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
                  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    logged = fails.count;
    lastMs = now;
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
  state.heapLargest = SystemStats::heapLargestNow();
  state.heap8 = heap_caps_get_free_size(MALLOC_CAP_8BIT);
  state.heapMin = heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT);
  SystemStats::AllocFailures fails = SystemStats::allocFailures();
  state.heapFails = fails.count;
  state.heapFailMax = fails.biggest;
  state.uptimeS = now / 1000;
  state.serialDropped = SerialLink::dropped();
  for(int i = 0; i < SystemStats::STACK_TASKS; i++){
    state.stackFree[i] = SystemStats::stackFreeNow(i);
  }
  state.problems = health.active();
  state.idle[0] = SystemStats::idleNow(0);
  state.idle[1] = SystemStats::idleNow(1);
  state.imuValid = imuBody.valid;
  memcpy(state.imuUp, imuBody.up, sizeof(state.imuUp));
  state.imuTilt = imuBody.tilt;
  state.imuState = imuBody.state;
  state.imuUsable = imuBody.usable;
  state.imuRoll = imuBody.roll;
  state.imuPitch = imuBody.pitch;
  state.imuYawRate = imuBody.yawRate;
  state.imuLevel = imuLevel.valid;
  state.imuLevelAuto = imuLevel.valid && imuLevelAuto;
  state.imuCalAuto = imuCalibration.automatic;
  state.servosOff = servosOff;
  state.servosOffAngle = servosOffAngle;
  const Control::BodyLevel& level = gaitDriver.getLevel();
  state.levelOn = gaitDriver.isLevelOn();
  state.levelRoll = level.correctionRoll;
  state.levelPitch = level.correctionPitch;
  state.levelLimited = level.limited;
  state.levelFrozen = level.frozen;
  state.levelSlopeRoll = level.slopeRoll;
  state.levelSlopePitch = level.slopePitch;
  state.imuCalState = imuCalibration.state;
  state.imuCalReason = imuCalibration.reason;
  channels.states.post(state);
}

/** Fixed 50 Hz: input -> servos, then one row of the display */
#ifdef IMU_PROBE
/** env imu-probe: the IMU's reading (the loop's, in the planner's terms) on the serial port, 5 lines a second */
void imuProbe(){
  static uint32_t lastMs = 0, lastImuMs = 0;
  static float rollMin = 1e9, rollMax = -1e9, pitchMin = 1e9, pitchMax = -1e9;
  // the DMP's timing checked: its yaw against the raw gyro's integral (a turn by hand - they must agree)
  static float gyroYaw = 0, dmpYaw0 = 0;
  static bool started = false;
  if(imuBody.valid && imuBody.ms != lastImuMs){
    if(!started){
      started = true;
      dmpYaw0 = imuSample.yaw;
    }else{
      gyroYaw += imuBody.yawRate * (imuBody.ms - lastImuMs) / 1000.0f;
    }
    lastImuMs = imuBody.ms;
  }
  if(imuBody.valid){
    rollMin = fminf(rollMin, imuBody.roll); rollMax = fmaxf(rollMax, imuBody.roll);
    pitchMin = fminf(pitchMin, imuBody.pitch); pitchMax = fmaxf(pitchMax, imuBody.pitch);
    // (roll / pitch: Euler angles - meaningful up to 60 deg of tilt; the up vector and the tilt in any orientation)
  }
  if(millis() - lastMs < 200){
    return;
  }
  lastMs = millis();
  Serial.printf("IMU %s %s tilt %.1f up %.3f %.3f %.3f | roll %.2f..%.2f pitch %.2f..%.2f deg | rates roll %.1f pitch %.1f yaw %.1f deg/s | sensor "
                "yaw %.2f deg, up %.3f %.3f %.3f | read max %u us | turned: DMP %.1f, gyro %.1f deg\n",
                imuBody.valid ? "ok" : "--", ImuFrame::stateName(imuBody.state), imuBody.tilt * RAD_TO_DEG, imuBody.up[0],
                imuBody.up[1], imuBody.up[2], rollMin * RAD_TO_DEG, rollMax * RAD_TO_DEG, pitchMin * RAD_TO_DEG, pitchMax * RAD_TO_DEG,
                imuBody.rollRate * RAD_TO_DEG, imuBody.pitchRate * RAD_TO_DEG, imuBody.yawRate * RAD_TO_DEG,
                imuSample.yaw * RAD_TO_DEG, imuSample.gravity[0], imuSample.gravity[1], imuSample.gravity[2],
                (unsigned)partUs[Control::PART_IMU], -(imuSample.yaw - dmpYaw0) * RAD_TO_DEG, gyroYaw * RAD_TO_DEG);
  partUs[Control::PART_IMU] = 0;
  rollMin = pitchMin = 1e9; rollMax = pitchMax = -1e9;
  int16_t raw[3], offsets[3];
  imu.rawAccel(raw, offsets);
  Serial.printf("IMU raw accel %d %d %d (offsets %d %d %d) ACCEL_CONFIG fs %u\n", raw[0], raw[1], raw[2], offsets[0],
                offsets[1], offsets[2], (unsigned)imu.accelRange());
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

/** The robot tipped over: no servo gets a pulse (loose, as after power on), the menu, the black box */
void cutServos(uint32_t now){
  Servo::release();
  boardUi.requestMode(BoardMode::MENU, now);
  servosOff = tipGuard.reason;
  servosOffAngle = tipGuard.angle;
  Blackbox::logEvent(Blackbox::EV_SERVOS_OFF, now, tipGuard.reason, lroundf(tipGuard.angle * RAD_TO_DEG * 10));
  Serial.printf("SAFETY -> servos off: %s (%.0f deg) - pick walk / manual again when it stands\n",
                Control::TipGuard::reasonName(tipGuard.reason), tipGuard.angle * RAD_TO_DEG);
}

/** After the last motion the robot still counts as moving this long, ms (the crawl's shifts: all feet down a moment) */
const uint32_t MOTION_HOLD_MS = 2000;

/**
 * The robot moves (the screen saver blanks the display then, the logo otherwise): starting, the simulator's poses in
 * manual, walking - a leg in the air, standing up / lying down / raising the legs - within the last MOTION_HOLD_MS
 */
bool robotMoving(BoardMode::Mode mode, bool poseFresh, uint32_t now){
  static uint32_t lastMotionMs = 0;
  bool motion = mode == BoardMode::WALK_STARTING || mode == BoardMode::MANUAL_STARTING
      || (mode == BoardMode::MANUAL && poseFresh)
      || (mode == BoardMode::WALK && robotController.isManualActive());
  if(mode == BoardMode::WALK && gaitDriver.isStarted()){
    const Gait::GaitPlanner& planner = gaitDriver.getPlanner();
    Gait::GaitPlanner::Posture posture = planner.getPosture();
    motion |= posture != Gait::GaitPlanner::RESTING && posture != Gait::GaitPlanner::STANDING;
    for(int i = 0; i < LegConfig::LEG_COUNT; i++){
      motion |= planner.getPhase(i) != Gait::GaitPlanner::STANCE;
    }
  }
  if(motion){
    lastMotionMs = now;
  }
  return now - lastMotionMs < MOTION_HOLD_MS;
}

/** The display's contrast per Settings brightness level */
const uint8_t DISPLAY_CONTRAST[Settings::BRIGHTNESS_LEVELS] = {8, 64, 255};

/** The settings changed (the OLED's settings screens, SettingsStore): the battery, the display take them (at boot too) */
void applySettings(){
  static uint32_t seen = 0;
  uint32_t version = SettingsStore::version();
  if(version == seen){
    return;
  }
  seen = version;
  Settings::Values v = SettingsStore::get();
  BatterySense::configure(v.batteryCells, v.lowCellMv / 1000.0f);
  display.setContrast(DISPLAY_CONTRAST[v.brightness]);
  boardUi.setSleepMinutes(v.sleepMinutes);
}

/** The automatic level calibration and STAND UP's wait for it (hardware/imu/imuLevel.h, host tested) */
ImuLevel::AutoLevel autoLevel;

/**
 * The IMU's state changes into the black box; the level calibration: a request (imuLevel, the controlling client)
 * starts it if the robot lies (the menu, or walk mode lying), it measures 1 s, the result goes to NVS and is used at
 * once. Automatic (ImuLevel::AUTO_MAX_TILT): the first time the robot lies still in walk mode after power on - used,
 * not stored; a manual one makes it unnecessary
 */
void imuEvents(BoardMode::Mode mode, const ImuFrame::Body* raw, uint32_t now){
  static uint8_t lastState = ImuFrame::UPRIGHT;
  if(imuBody.valid && imuBody.state != lastState){
    lastState = imuBody.state;
    Blackbox::logEvent(Blackbox::EV_IMU_STATE, now, imuBody.state, lroundf(imuBody.tilt * RAD_TO_DEG * 10));
  }
  bool walkLying = mode == BoardMode::WALK && gaitDriver.isStarted()
      && gaitDriver.getPlanner().getPosture() == Gait::GaitPlanner::RESTING;
  bool lying = mode == BoardMode::MENU || mode == BoardMode::SETTINGS || walkLying;
  if(autoLevel.shouldStart(walkLying, imu.isAvailable(), imuCalibration.state == ImuLevel::MEASURING, now)){
    imuCalibration.start(now, true);
  }
  static uint32_t lastRequest = 0;
  uint32_t request;
  if(channels.imuLevelRequests.read(request) && request != lastRequest){
    lastRequest = request;
    if(!imu.isAvailable()){
      imuCalibration.fail(ImuLevel::NO_IMU);
    }else if(!lying){
      imuCalibration.fail(ImuLevel::NOT_LYING);
    }else{
      imuCalibration.start(now);
      autoLevel.done = true;   // the user's level wins
      Serial.print("IMU -> level calibration: measuring 1 s, keep the robot still\n");
    }
    if(imuCalibration.state == ImuLevel::FAILED){
      Blackbox::logEvent(Blackbox::EV_IMU_LEVEL, now, 0, imuCalibration.reason);
    }
  }
  if(imuCalibration.state == ImuLevel::MEASURING && !lying){
    imuCalibration.fail(ImuLevel::NOT_LYING);
    Blackbox::logEvent(Blackbox::EV_IMU_LEVEL, now, 0, imuCalibration.reason);
    return;
  }
  if(imuCalibration.feed(raw, now)){
    const ImuFrame::Level& r = imuCalibration.result;
    if(imuCalibration.state == ImuLevel::DONE && imuCalibration.automatic){
      imuLevel = r;   // this power on only - no flash write each start
      imuLevelAuto = true;
      autoLevel.done = true;
    }else if(imuCalibration.state == ImuLevel::DONE){
      // NVS: a flash write in the control loop - one long tick, only lying still
      if(ImuLevelStore::save(r)){
        imuLevel = r;
        imuLevelAuto = false;
      }else{
        imuCalibration.fail(ImuLevel::NOT_SAVED);
      }
    }
    char text[64];
    snprintf(text, sizeof(text), "%sup %.4f %.4f %.4f", imuCalibration.automatic ? "auto " : "", r.up[0], r.up[1], r.up[2]);
    Blackbox::logEvent(Blackbox::EV_IMU_LEVEL, now, imuCalibration.state == ImuLevel::DONE, imuCalibration.reason, text);
    Serial.printf("IMU -> level calibration %s %s (%s, %.2f deg from vertical)\n",
                  ImuLevel::stateName(imuCalibration.state), ImuLevel::reasonName(imuCalibration.reason), text,
                  acosf(fminf(1.0f, r.up[2])) * RAD_TO_DEG);
  }
}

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
  // the IMU: two DMP packets a tick (~2.1 ms on the I2C bus), in the planner's body frame, levelled by the reference -
  // read on core 0 during the planner (ImuTask): the one asked for in the last tick
  static ImuFrame::Body imuRaw;   // without the reference: the calibration measures it
  uint32_t imuReadUs = 0;
  bool imuFresh;
  if(ImuTask::isRunning()){
    imuFresh = ImuTask::take(imuSample, imuReadUs);
    ImuTask::request();
  }else{
    imuFresh = imu.read(imuSample);
  }
  if(imuFresh){
    imuRaw = ImuFrame::toBody(Board::IMU_TO_BODY, imuSample.gravity, imuSample.gyro, now);
    imuBody = ImuFrame::toBody(Board::IMU_TO_BODY, imuSample.gravity, imuSample.gyro, now, &imuLevel);
  }else if(imuBody.valid && now - imuBody.ms > IMU_STALE_MS){
    imuBody.valid = false;
  }
  lap(Control::PART_IMU, since);
  partUs[Control::PART_IMU] = max(partUs[Control::PART_IMU], imuReadUs);   // the task's read (core 0), not the loop's

  static BoardMode::Mode lastLoopMode = BoardMode::MENU;
  gamepadTick(lastLoopMode, now);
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
    // not the servos on while the robot lies tipped over / upside down (a remote reconnecting after a cut)
    bool tipped = Board::TIP_CUT_ENABLED && wanted != BoardMode::MENU && imuBody.valid && imuBody.state != ImuFrame::UPRIGHT;
    bool accepted = !tipped && boardUi.requestMode(wanted, now);
    if(tipped){
      Serial.print("REMOTE -> mode change refused: the robot is tipped over (IMU)\n");
    }else if(!accepted){
      Serial.print("REMOTE -> mode change refused (calibration or servo test running)\n");
    }else if(wanted != BoardMode::MENU){
      startBlackbox();
    }
    Blackbox::logEvent(Blackbox::EV_MODE_REQUEST, now, wanted, accepted);
  }
  uint8_t remoteButton;
  if(channels.buttons.pop(remoteButton)){
    Serial.printf("REMOTE -> button %d\n", remoteButton);
    boardUi.inject((Buttons::Button)remoteButton);
  }
  BoardMode::Mode mode = boardUi.update(now);
  RemoteSettings::applyImport(mode == BoardMode::MENU);   // a configuration import's servo offsets / pads' buttons
  imuEvents(mode, imuFresh ? &imuRaw : nullptr, now);
  lap(Control::PART_UI, since);
  Websocket::setTestResetAllowed(mode == BoardMode::MENU);
  // walk / manual: the black box file before the gait's first event
  if(robotController.startsGait(mode) && LegConfig::isLegMapValid()){
    startBlackbox();
  }
  Control::RobotController::Input input;
  input.mode = mode;
  input.command = command;
  // the automatic level calibration first
  bool walkLying = mode == BoardMode::WALK && gaitDriver.isStarted()
      && gaitDriver.getPlanner().getPosture() == Gait::GaitPlanner::RESTING;
  if(autoLevel.holdStandUp(command.active, walkLying, imu.isAvailable(), now)){
    input.command.active = false;   // lying anyway: "lie down" changes nothing; the remote's next STAND UP stands
    if(autoLevel.startedHolding()){
      Blackbox::logEvent(Blackbox::EV_TEXT, now, 0, 0, "STAND UP waits for the IMU's level calibration");
      Serial.print("IMU -> STAND UP waits for the level calibration\n");
    }
  }
  input.fresh = fresh;
  Manual::Pose pose;
  input.pose = mode == BoardMode::MANUAL && channels.manualPoses.read(pose) ? &pose : nullptr;
  input.nowMs = now;
  input.legMapValid = LegConfig::isLegMapValid();
  static Control::RobotController::Output out;
  gaitDriver.setImu(imuBody.valid && imuBody.usable, imuBody.roll, imuBody.pitch);   // the levelling's measurement
  since = micros();
  robotController.tick(input, out);
  mode = out.mode;
  bool poseFresh = out.poseFresh;
  // tipped over: the servos cut before this tick's commands go out (walking: also a tilt the gait does not hold)
  bool walking = mode == BoardMode::WALK;
  const Gait::BodyPose& commanded = gaitDriver.getPlanner().getPose();
  bool cut = Board::TIP_CUT_ENABLED
      && tipGuard.update(Control::RobotController::isDriving(mode), walking, imuBody.valid ? imuBody.up : nullptr,
                         walking ? commanded.roll : 0, walking ? commanded.pitch : 0, now);
  if(cut){
    cutServos(now);
  }else if(Control::RobotController::isDriving(mode)){
    lap(Control::PART_GAIT, since);
    Servo::setAngles(out.ids, out.angles, out.count);
    lap(Control::PART_SERVOS, since);
  }
  if(!cut && Control::RobotController::isPicked(mode)){
    servosOff = 0;   // walk / manual picked again
  }
  // what the servos were told this tick - the telemetry and the black box
  Control::TelemetrySample tickSample;
  const Control::TelemetrySample* sample = nullptr;
  if(gaitDriver.isStarted()){
    robotController.fillTelemetry(tickSample, now);
    tickSample.imuValid = imuBody.valid;
    memcpy(tickSample.imuUp, imuBody.up, sizeof(tickSample.imuUp));
    sample = &tickSample;
  }
  if(!Control::RobotController::isDriving(mode) && channels.telemetryWanted && imuBody.valid){
    Control::ImuSample imuSampleOut;   // no telemetry now: the IMU on its own (the simulator's tilt outline)
    imuSampleOut.ms = now;
    memcpy(imuSampleOut.up, imuBody.up, sizeof(imuSampleOut.up));
    channels.imuSamples.push(imuSampleOut);   // full: dropped (nobody reads - a client gone)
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
  healthCheck(mode, now);
  logAllocFailures(now);
  boardUi.problems().update(health, now);
  updateStatusLeds(mode, remoteFresh, now);
  postState(mode, remoteFresh, now);
  logBlackbox(mode, command, remoteFresh, now, sample);
  lastLoopMode = mode;

  // the OLED only with time left in the tick (a frame's drawing up to ~6 ms, a piece's I2C send ~2.5): walking fast /
  // tilted the planner takes up to ~18 ms - the display then refreshes later instead of the tick overrunning
  applySettings();
  // the screen saver (Settings sleepMinutes): the bouncing logo while the robot stands still, the display off while
  // it moves (BoardUi)
  boardUi.setMoving(robotMoving(mode, poseFresh, now));
  static bool displayOff = false;
  if(boardUi.isDisplayOff() != displayOff){
    displayOff = boardUi.isDisplayOff();
    display.setPowerSave(displayOff);
  }

  uint32_t elapsedUs = controlLoop.getElapsedUs();
  static uint8_t displayWaited = 0;
  bool displayForced = displayWaited >= DISPLAY_MAX_WAIT_TICKS;
  // the saver's logo moves smoothly at the menu's pace - the robot stands still then
  bool driving = (mode == BoardMode::WALK || mode == BoardMode::MANUAL) && !boardUi.showsSaver();
  displayPager.setPace(driving ? DISPLAY_FRAME_TICKS_DRIVING : DISPLAY_FRAME_TICKS_MENU,
                       driving ? 1 : DISPLAY_PIECES_PER_TICK_MENU);
  displayPager.tick();
  if(displayOff){
    // nothing to draw or send
  }else if(displayPager.startsFrame() && (elapsedUs < DISPLAY_DRAW_BEFORE_US || displayForced)){
    displayWaited = 0;
    since = micros();
    if(boardUi.showsSaver()){
      boardUi.drawSaver(display);
    }else if(boardUi.problems().isOpen()){
      boardUi.problems().draw(display, health);
    }else if(mode == BoardMode::MANUAL || (mode == BoardMode::WALK && robotController.isManualActive())){
      WalkScreens::drawManual(display, poseFresh, robotController, controlLoop);
    }else if(mode == BoardMode::WALK){
      WalkScreens::drawWalk(display, command, fresh, gaitDriver, robotController, controlLoop);
    }else{
      boardUi.draw(now, display);
    }
    if(!boardUi.problems().isOpen() && !boardUi.showsSaver()){
      ProblemScreen::drawMarker(display, health, now);
    }
    displayPager.drawn(display);   // the changed pieces from the next tick on
    ScreenShot::capture(display.getBufferPtr());
    if(ScreenShot::uiWanted()){
      // allocated only for the request (not kept in RAM)
      Ui::Description* description = new (std::nothrow) Ui::Description();
      if(description != nullptr){
        boardUi.describe(*description);
        ScreenShot::captureUi(description, Control::modeName(mode));
      }
    }
    lap(Control::PART_DRAW, since);
  }else if(displayPager.hasPending() && (elapsedUs < DISPLAY_SEND_BEFORE_US || displayForced)){
    displayWaited = 0;
    since = micros();
    displayPager.sendPieces(display);
    lap(Control::PART_DISPLAY_SEND, since);
  }else if((displayPager.startsFrame() || displayPager.hasPending()) && displayWaited < 255){
    displayWaited++;
  }
  // the part times and the longest tick per STATS_FRAME_TICKS - whether the display drew or waited (after
  // the drawing: the screen shows the window that ends here)
  static uint8_t statsTicks = 0;
  if(++statsTicks >= STATS_FRAME_TICKS){
    statsTicks = 0;
    memcpy(lastFramePartUs, partUs, sizeof(partUs));
    memset(partUs, 0, sizeof(partUs));
    controlLoop.resetMaxWork();
  }
  SystemStats::noteTick(controlLoop.getElapsedUs(), controlLoop.getOverruns());
#ifdef GAIT_PROFILE
  gaitProfileReport();
#endif
#ifdef IMU_PROBE
  imuProbe();
#endif
}
