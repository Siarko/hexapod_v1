#include <unity.h>
#include <initializer_list>
#include <math.h>
#include <stdio.h>

#include "../../src/control/gaitDriver.h"

using namespace GaitDriver;

static const int IDS[LEG_COUNT][3] = {
    {15, 13, 14}, {11, 9, 10}, {8, 7, 6}, {5, 4, 3}, {2, 1, 0}, {17, 12, 16},
};
static const float DEG = 0.0174532925f;
// the robot's calibration (hardware.h, 2026-10-18)
static const LegMath::Calibration CAL[LEG_COUNT] = {
    {73 * DEG, 85 * DEG, 14 * DEG, true, false, false},
    {73 * DEG, 88 * DEG, 19 * DEG, true, false, false},
    {78 * DEG, 82 * DEG, 11.5f * DEG, true, false, false},
    {73 * DEG, 80 * DEG, 19 * DEG, true, false, false},
    {69 * DEG, 82 * DEG, 8 * DEG, true, false, false},
    {79 * DEG, 86 * DEG, 9 * DEG, true, false, false},
};
static const int IDENTITY[LEG_COUNT] = {0, 1, 2, 3, 4, 5};
/** The robot (hardware.h LEG_*): legs 1-6 clockwise from the right front; planner order LF, LM, LB, RB, RM, RF */
static const int ROBOT_MAP[LEG_COUNT] = {5, 4, 3, 2, 1, 0};
static const float DT = 0.02f;

static int ids[MAX_COMMANDS];
static float angles[MAX_COMMANDS];

void setUp(void){}
void tearDown(void){}

static Control::Command command(int lx, int ly, int rx, int ry){
    return Control::fromPacket(lx, ly, rx, ry, 0);
}

// the stick mapping lives in Gait::StickCommand (shared with the simulator) - these tests drive it as GaitDriver does
using Velocity = Gait::StickCommand;
static const float MAX_SPEED = Gait::StickCommand::MAX_SPEED;
static const float MIN_SPEED_LIMIT = Gait::StickCommand::MIN_SPEED_LIMIT;
static const float MAX_YAW_RATE = Gait::StickCommand::MAX_YAW_RATE;
static const float MAX_HEIGHT_RATE = Gait::StickCommand::MAX_HEIGHT_RATE;
static const int DEADZONE = Gait::StickCommand::DEADZONE;

static Gait::StickCommand fromCommand(const Control::Command& c){
    Gait::StickCommand v;
    v.set(c.leftX, c.leftY, c.rightX, c.rightY, c.maxSpeed, false, false);
    return v;
}

/** The same cases as the simulator's StickCommandTest */
void test_stick_command_cases(void){
    const float T = Gait::StickCommand::MAX_TILT;
    struct Case{
        int lx, ly, rx, ry, maxSpeed;
        bool tilt, dance;
        float vx, vy, vz, yawRate, roll, pitch;
    };
    const Case cases[] = {
        {0, 100, 0, 0, 0, false, false, 0, 160, 0, 0, 0, 0},
        {0, 100, 100, 0, 80, false, false, 56.568542f, 56.568542f, 0, 0, 0, 0},
        {4, -4, 3, -3, 0, false, false, 0, 0, 0, 0, 0, 0},
        {50, 0, 0, -50, 10, false, false, 0, 0, -10, -0.3f, 0, 0},
        {0, 100, 0, 100, 0, false, false, 0, 160, 20, 0, 0, 0},     // B10: the height rate takes no speed away
        {-50, 60, 40, -100, 200, true, false, 0, 96, 0, 0.3f, 0.4f * T, T},
        {30, 60, 0, 50, 0, false, true, 0, 0, 0, 0, 0, -0.5f * T},
    };
    for(const Case& k : cases){
        Gait::StickCommand c;
        c.set(k.lx, k.ly, k.rx, k.ry, k.maxSpeed, k.tilt, k.dance);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, k.vx, c.vx);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, k.vy, c.vy);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, k.vz, c.vz);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, k.yawRate, c.yawRate);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, k.roll, c.roll);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, k.pitch, c.pitch);
    }
}

void test_joysticks_map_to_velocities(void){
    // left: y forward, x turn; right: x sideways, y height
    Velocity v = fromCommand(command(100, 0, 100, 100));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, MAX_SPEED, v.vx);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0, v.vy);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -MAX_SPEED / 2, fromCommand(command(0, -50, 0, 0)).vy);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -MAX_YAW_RATE, v.yawRate);   // right = clockwise
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, MAX_HEIGHT_RATE, v.vz);
}

void test_diagonal_is_not_faster_than_straight(void){
    Velocity v = fromCommand(command(0, 100, 100, 0));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, MAX_SPEED, sqrtf(v.vx * v.vx + v.vy * v.vy));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, v.vx, v.vy);
    // within the circle nothing changes
    v = fromCommand(command(0, -60, 60, 0));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.6f * MAX_SPEED, v.vx);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -0.6f * MAX_SPEED, v.vy);
}

void test_speed_slider_scales_full_stick(void){
    Control::Command c = Control::fromPacket(0, 100, 0, 0, 0, 60);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 60, fromCommand(c).vy);
    c = Control::fromPacket(0, 100, 100, 0, 0, 60);
    Velocity v = fromCommand(c);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 60, sqrtf(v.vx * v.vx + v.vy * v.vy));
    // out of range values from the network are clamped, missing = the maximum
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, MAX_SPEED, fromCommand(Control::fromPacket(0, 100, 0, 0, 0, 5000)).vy);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, MIN_SPEED_LIMIT, fromCommand(Control::fromPacket(0, 100, 0, 0, 0, 3)).vy);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, MAX_SPEED, fromCommand(Control::fromPacket(0, 100, 0, 0, 0, -40)).vy);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, MAX_SPEED, fromCommand(Control::fromPacket(0, 100, 0, 0, 0)).vy);
}

void test_deadzone(void){
    Velocity v = fromCommand(command(DEADZONE - 1, -(DEADZONE - 1), 3, -2));
    TEST_ASSERT_EQUAL_FLOAT(0, v.vx);
    TEST_ASSERT_EQUAL_FLOAT(0, v.vy);
    TEST_ASSERT_EQUAL_FLOAT(0, v.vz);
    TEST_ASSERT_EQUAL_FLOAT(0, v.yawRate);
}

void test_limits_from_calibration_end_at_the_servo_travel(void){
    for(int l = 0; l < LEG_COUNT; l++){
        const Gait::LegMount& mount = Gait::RobotGeometry::LEGS[l];
        Gait::JointLimits limits = Gait::limitsFromCalibration(CAL[l], mount);
        for(int side = -1; side <= 1; side += 2){
            // just inside the limits on every joint at once
            Gait::JointAngles planner;
            planner.set(limits.center[0] + side * (limits.half[0] - 1e-3f),
                        limits.center[1] + side * (limits.half[1] - 1e-3f),
                        limits.center[2] + side * (limits.half[2] - 1e-3f));
            Gait::JointAngles firmware = Gait::toFirmwareAngles(planner, mount);
            ServoAngles servo;
            TEST_ASSERT_TRUE(LegMath::toServoAngles(firmware.coxa, firmware.femur, firmware.tibia, CAL[l], servo));
            // and the ends are the ends of the travel
            const float s[3] = {servo.coxa, servo.femur, servo.tibia};
            for(int j = 0; j < 3; j++){
                TEST_ASSERT_TRUE(s[j] < 0.2f || s[j] > ServoMath::RANGE_DEG - 0.2f);
            }
        }
        // the coxa servo centre is the mount's coxaCenter in the planner
        TEST_ASSERT_FLOAT_WITHIN(1e-3f, mount.coxaCenter + (72.5f - LegMath::offset(CAL[l], 0) / DEG) * DEG * -1.0f, limits.center[0]);
    }
}

static const float REST = 20, STAND = 50;

void test_all_legs_are_posed_on_the_first_tick_before_the_planner_runs(void){
    static Driver driver(IDS, CAL, IDENTITY, REST, STAND);
    TEST_ASSERT_TRUE(driver.begin());
    TEST_ASSERT_FALSE(driver.isRunning());
    TEST_ASSERT_EQUAL(MAX_COMMANDS, driver.tick(command(0, 100, 0, 0), true, DT, 1000, ids, angles));
    TEST_ASSERT_TRUE(driver.isRunning());
    // walking was commanded, but the first tick only poses the legs
    TEST_ASSERT_EQUAL_FLOAT(0, driver.getPlanner().getPose().y);
    TEST_ASSERT_EQUAL(MAX_COMMANDS, driver.tick(Control::Command(), true, DT, 1020, ids, angles));
    // the start pose is the rest pose
    TEST_ASSERT_EQUAL(Gait::GaitPlanner::RESTING, driver.getPlanner().getPosture());
    for(int i = 0; i < MAX_COMMANDS; i++){
        TEST_ASSERT_TRUE(ServoMath::isInRange(angles[i]));
    }
}

void test_telemetry_is_what_was_commanded(void){
    static Driver driver(IDS, CAL, IDENTITY, REST, STAND);
    TEST_ASSERT_TRUE(driver.begin());
    Control::TelemetrySample sample;
    driver.tick(command(0, 0, 0, 0), true, DT, 1000, ids, angles);
    driver.fillTelemetry(sample, 1000);
    TEST_ASSERT_EQUAL(1000, sample.ms);
    TEST_ASSERT_EQUAL(63, sample.driven);  // the start poses all legs at once
    uint32_t now = 1000;
    for(int k = 0; k < 800; k++){            // stand up (~8 s) and walk
        now += 20;
        driver.tick(command(0, 100, 0, 0), true, DT, now, ids, angles);
    }
    driver.fillTelemetry(sample, now);
    TEST_ASSERT_EQUAL(63, sample.driven);
    TEST_ASSERT_TRUE(sample.pose[1] > 50);   // walked
    TEST_ASSERT_FLOAT_WITHIN(0.01f, driver.getPlanner().getPose().z, sample.pose[2]);
    // the joint angles put the feet where the planner wants them
    Gait::LegKinematics kinematics(Gait::RobotGeometry::COXA_LENGTH, Gait::RobotGeometry::FEMUR_LENGTH,
                                   Gait::RobotGeometry::TIBIA_LENGTH);
    int swinging = 0;
    for(int i = 0; i < LEG_COUNT; i++){
        Gait::JointAngles joint = {sample.joints[i * 3], sample.joints[i * 3 + 1], sample.joints[i * 3 + 2]};
        float foot[3];
        kinematics.forward(joint, foot);
        const float* planned = driver.getPlanner().getFootInLegFrame(i);
        for(int a = 0; a < 3; a++){
            TEST_ASSERT_FLOAT_WITHIN(0.01f, planned[a], foot[a]);
        }
        swinging |= (driver.getPlanner().getPhase(i) == Gait::GaitPlanner::SWING) << i;
    }
    TEST_ASSERT_EQUAL(swinging, sample.swinging);
}

void test_tilt_mode_tilts_with_the_right_stick_and_walks_with_the_left(void){
    static Driver driver(IDS, CAL, IDENTITY, REST, STAND);
    uint32_t now = 0;
    driver.begin();
    for(int k = 0; k < 600; k++){            // stand up
        now += 20;
        driver.tick(command(0, 0, 0, 0), true, DT, now, ids, angles);
    }
    TEST_ASSERT_EQUAL(Gait::GaitPlanner::STANDING, driver.getPlanner().getPosture());
    float x = driver.getPlanner().getPose().x, y = driver.getPlanner().getPose().y;
    float z = driver.getPlanner().getPose().z;
    for(int k = 0; k < 150; k++){            // TILT: right stick right and forward, left stick forward
        now += 20;
        driver.tick(Control::fromPacket(0, 100, 100, 100, now, 0, true, 0, true), true, DT, now, ids, angles);
        TEST_ASSERT_EQUAL(0, driver.getInvalidLegs());
    }
    const Gait::BodyPose& pose = driver.getPlanner().getPose();
    TEST_ASSERT_TRUE(pose.roll > 0.05f);       // the right side down
    TEST_ASSERT_TRUE(pose.pitch < -0.05f);     // the front down
    TEST_ASSERT_TRUE(pose.y > y + 20);         // the left stick walks (user 2026-10-20)
    TEST_ASSERT_FLOAT_WITHIN(2, x, pose.x);    // the right stick does not crab...
    TEST_ASSERT_FLOAT_WITHIN(0.01f, z, pose.z); // ... nor change the height
    y = pose.y;
    for(int k = 0; k < 50; k++){             // back to normal sticks: level, walking on
        now += 20;
        driver.tick(command(0, 100, 0, 0), true, DT, now, ids, angles);
        TEST_ASSERT_EQUAL(0, driver.getInvalidLegs());
    }
    TEST_ASSERT_TRUE(driver.getPlanner().getPose().isLevel());
    TEST_ASSERT_TRUE(driver.getPlanner().getPose().y > y + 10);
}

/** Drive the robot for `seconds`, every servo command must be valid every tick */
static void drive(Driver& driver, uint32_t& now, float seconds, const Control::Command& c, bool fresh = true){
    for(int k = 0; k < (int)(seconds / DT); k++){
        now += 20;
        int n = driver.tick(c, fresh, DT, now, ids, angles);
        TEST_ASSERT_EQUAL(0, driver.getInvalidLegs());
        if(driver.isRunning()){
            TEST_ASSERT_EQUAL(MAX_COMMANDS, n);
        }
        for(int i = 0; i < n; i++){
            TEST_ASSERT_TRUE(ServoMath::isInRange(angles[i]));
        }
    }
}

static void walksTurnsAndChangesHeight(const int* map){
    static Driver* driverPtr;
    driverPtr = new Driver(IDS, CAL, map, REST, STAND);
    Driver& driver = *driverPtr;
    uint32_t now = 0;
    driver.begin();
    drive(driver, now, 2, Control::fromPacket(0, 0, 0, 0, 0, 0, false));
    TEST_ASSERT_TRUE(driver.isRunning());
    TEST_ASSERT_EQUAL(Gait::GaitPlanner::RESTING, driver.getPlanner().getPosture());
    drive(driver, now, 8, command(0, 0, 0, 0));             // ON: stands up
    TEST_ASSERT_EQUAL(Gait::GaitPlanner::STANDING, driver.getPlanner().getPosture());
    TEST_ASSERT_FLOAT_WITHIN(0.1f, STAND, driver.getPlanner().getPose().z);
    drive(driver, now, 2, command(0, 0, 0, 100));           // higher
    float height = driver.getPlanner().getPose().z;
    TEST_ASSERT_TRUE(height > STAND + 15);
    drive(driver, now, 10, command(0, 100, 0, 0));          // forward
    // high up the joints turn a lot per mm and the servos limit the speed (91 mm/s at 90 mm, 2026-10-19)
    TEST_ASSERT_TRUE(driver.getPlanner().getPose().y > 0.5f * MAX_SPEED * 10);
    float x = driver.getPlanner().getPose().x;
    drive(driver, now, 5, command(0, 0, 100, 0));           // right (crab)
    // 65-77 mm/s at 90 mm (joint speed limit), incl. ~1 s turning the velocity from full forward
    TEST_ASSERT_TRUE(driver.getPlanner().getPose().x > x + 0.35f * MAX_SPEED * 5);
    drive(driver, now, 5, command(100, 0, 0, 0));           // turn right = clockwise
    TEST_ASSERT_TRUE(driver.getPlanner().getPose().yaw < -0.6f * MAX_YAW_RATE * 5);
    drive(driver, now, 5, command(-50, -70, -70, -100));    // back left, turning, going down
    TEST_ASSERT_TRUE(driver.getPlanner().getPose().z < height);
    // lost connection: stops, stays standing
    drive(driver, now, 3, Control::Command(), false);
    TEST_ASSERT_EQUAL(Gait::GaitPlanner::STANDING, driver.getPlanner().getPosture());
    // OFF: lies down
    drive(driver, now, 10, Control::fromPacket(0, 0, 0, 0, 0, 0, false));
    TEST_ASSERT_EQUAL(Gait::GaitPlanner::RESTING, driver.getPlanner().getPosture());
    delete driverPtr;
}

void test_walks_turns_and_changes_height_with_the_real_calibration(void){
    walksTurnsAndChangesHeight(IDENTITY);
}

/**
 * 4 LEGS with the real calibration and the robot's leg map: the front legs go up (valid servo commands every tick -
 * the raised pose within this calibration's travel), the crawl walks every way, LIE DOWN leaves the mode
 */
void test_four_legs_with_the_real_calibration(void){
    static Driver* driverPtr;
    driverPtr = new Driver(IDS, CAL, ROBOT_MAP, REST, STAND);
    Driver& driver = *driverPtr;
    uint32_t now = 0;
    driver.begin();
    drive(driver, now, 8, Control::fromPacket(0, 0, 0, 0, 0, 40, true));                // stand up
    drive(driver, now, 10, Control::fromPacket(0, 0, 0, 0, 0, 40, true, 0, false, true)); // 4 LEGS
    const Gait::GaitPlanner& planner = driver.getPlanner();
    TEST_ASSERT_TRUE(planner.isQuadruped());
    Control::TelemetrySample sample;
    driver.fillTelemetry(sample, now);
    TEST_ASSERT_EQUAL(0b100001, sample.swinging & 0b100001);   // the front legs count as in the air
    // every 45 deg: left stick forward / back, right stick sideways
    const int sticks[8][2] = {{0, 100}, {70, 70}, {100, 0}, {70, -70}, {0, -100}, {-70, -70}, {-100, 0}, {-70, 70}};
    char message[48];
    for(int k = 0; k < 8; k++){
        Control::Command c = Control::fromPacket(0, sticks[k][1], sticks[k][0], 0, 0, 40, true, 0, false, true);
        drive(driver, now, 3, c);   // the turn to the new direction (a step or two)
        float x = planner.getPose().x, y = planner.getPose().y;
        drive(driver, now, 8, c);
        float moved = sqrtf((planner.getPose().x - x) * (planner.getPose().x - x) + (planner.getPose().y - y) * (planner.getPose().y - y));
        snprintf(message, sizeof(message), "direction %d deg: %.0f mm in 8 s", k * 45, moved);
        // 0.4 until 2026-10-26: the crawl waits for the body before each lift, a 10 mm margin (Java walksEveryWayOnFourLegs)
        TEST_ASSERT_TRUE_MESSAGE(moved > 0.3f * 40 * 8, message);
        TEST_ASSERT_TRUE(planner.isQuadruped());
    }
    // DANCE with the right stick leaning right: valid commands every tick (the claws within this calibration's
    // travel), the body bobs, no foot steps
    drive(driver, now, 5, Control::fromPacket(0, 0, 0, 0, 0, 40, true, 0, false, true));   // the feet settle (one at a time, a shift before each)
    float low = 1e9f, high = -1e9f;
    for(int k = 0; k < 300; k++){
        drive(driver, now, DT, Control::fromPacket(0, 0, 60, 0, 0, 40, true, 0, false, true, true, 140));
        TEST_ASSERT_TRUE(driver.isDancing());
        for(int i = 0; i < LEG_COUNT; i++){
            TEST_ASSERT_NOT_EQUAL(Gait::GaitPlanner::SWING, planner.getPhase(i));
        }
        low = fminf(low, planner.getPose().z);
        high = fmaxf(high, planner.getPose().z);
    }
    // the body bobs - down as far as the feet reach at this height: 6 of Dance::BOB's 8 mm (the same before the
    // periodic crawl; > 6 passed only by where the 300 ticks fell in the beat)
    TEST_ASSERT_TRUE(high - low > 5);
    TEST_ASSERT_TRUE(planner.getPose().roll > 0.1f);
    // DANCE off: back to the plain pose
    drive(driver, now, 2, Control::fromPacket(0, 0, 0, 0, 0, 40, true, 0, false, true));
    TEST_ASSERT_FALSE(driver.isDancing());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, planner.getHeightBob());
    // OFF: the legs come down, then it lies down
    drive(driver, now, 25, Control::fromPacket(0, 0, 0, 0, 0, 40, false, 0, false, true));
    TEST_ASSERT_EQUAL(Gait::GaitPlanner::RESTING, planner.getPosture());
    TEST_ASSERT_FALSE(planner.isQuadruped());
    delete driverPtr;
}

void test_same_with_the_robot_leg_map(void){
    walksTurnsAndChangesHeight(ROBOT_MAP);
    // planner leg 0 (left front) drives firmware leg 6
    static Driver driver(IDS, CAL, ROBOT_MAP, REST, STAND);
    driver.begin();
    TEST_ASSERT_EQUAL(MAX_COMMANDS, driver.tick(Control::Command(), true, DT, 0, ids, angles));
    TEST_ASSERT_EQUAL(17, ids[0]);
    TEST_ASSERT_EQUAL(12, ids[1]);
    TEST_ASSERT_EQUAL(16, ids[2]);
}

/**
 * With the robot's real servo limits (calibration): stand up to every height and lie down after raising the
 * body further with the stick - bugs found here on 2026-10-18 (lying down stuck at ~65 mm, standing up to
 * 70 mm stuck at the last stage). The planner directly, no driver: fast.
 */
void test_postures_with_the_real_calibration_at_every_height(void){
    Gait::LegKinematics kinematics(Gait::RobotGeometry::COXA_LENGTH, Gait::RobotGeometry::FEMUR_LENGTH,
                                   Gait::RobotGeometry::TIBIA_LENGTH);
    Gait::JointLimits limits[LEG_COUNT];
    for(int i = 0; i < LEG_COUNT; i++){
        limits[i] = Gait::limitsFromCalibration(CAL[ROBOT_MAP[i]], Gait::RobotGeometry::LEGS[i]);
    }
    char message[96];
    for(float stand = 30; stand <= 80; stand += 10){
        for(float extra = 0; extra <= 60; extra += 15){
            static Gait::GaitPlanner* planner;
            planner = new Gait::GaitPlanner(kinematics, Gait::RobotGeometry::LEGS, limits, LEG_COUNT);
            planner->getConfig().restHeight = REST;
            TEST_ASSERT_TRUE(planner->resetResting());
            planner->standUp(stand);
            int t = 0;
            while(planner->getPosture() != Gait::GaitPlanner::STANDING && t++ < 1500){
                planner->tick(DT, 0, 0, 0, 0);
            }
            snprintf(message, sizeof(message), "stand up to %.0f mm", stand);
            TEST_ASSERT_EQUAL_MESSAGE(Gait::GaitPlanner::STANDING, planner->getPosture(), message);
            for(int k = 0; k < (int)(extra / 20 / DT) + 25 && extra > 0; k++){
                planner->tick(DT, 0, 0, 20, 0);
            }
            for(int k = 0; k < 50; k++){
                planner->tick(DT, 0, 0, 0, 0);
            }
            float from = planner->getPose().z;
            planner->lieDown();
            t = 0;
            while(planner->getPosture() != Gait::GaitPlanner::RESTING && t++ < 2000){
                planner->tick(DT, 0, 0, 0, 0);
            }
            snprintf(message, sizeof(message), "lie down from %.1f mm (stood up to %.0f)", from, stand);
            TEST_ASSERT_EQUAL_MESSAGE(Gait::GaitPlanner::RESTING, planner->getPosture(), message);
            delete planner;
        }
    }
}

void test_step_height_slider_is_clamped(void){
    TEST_ASSERT_EQUAL_FLOAT(0, stepHeight(command(0, 0, 0, 0)));   // not sent: the planner keeps its own
    TEST_ASSERT_EQUAL_FLOAT(MIN_STEP_HEIGHT, stepHeight(Control::fromPacket(0, 0, 0, 0, 0, 0, true, 3)));
    TEST_ASSERT_EQUAL_FLOAT(25, stepHeight(Control::fromPacket(0, 0, 0, 0, 0, 0, true, 25)));
    TEST_ASSERT_EQUAL_FLOAT(MAX_STEP_HEIGHT, stepHeight(Control::fromPacket(0, 0, 0, 0, 0, 0, true, 90)));
    TEST_ASSERT_EQUAL_FLOAT(0, stepHeight(Control::fromPacket(0, 0, 0, 0, 0, 0, true, -5)));
}

/**
 * The slider's value reaches the planner; the highest possible lift follows the height (with this
 * calibration: least around 50 mm, ~21 mm; more lower and higher - 53 mm at 110)
 */
void test_step_height_reaches_the_planner_and_its_maximum_follows_the_height(void){
    static Driver driver(IDS, CAL, ROBOT_MAP, REST, STAND);
    uint32_t now = 1000;
    TEST_ASSERT_TRUE(driver.begin());
    Control::Command up = Control::fromPacket(0, 0, 0, 0, 0, 0, true, 30);
    drive(driver, now, 15, up);
    TEST_ASSERT_EQUAL(Gait::GaitPlanner::STANDING, driver.getPlanner().getPosture());
    TEST_ASSERT_EQUAL_FLOAT(30, driver.getPlanner().getConfig().stepHeight);
    float atStand = driver.getMaxStepHeight();
    printf("highest step at %.0f mm: %.1f mm\n", driver.getPlanner().getPose().z, atStand);
    TEST_ASSERT_TRUE(atStand >= 15 && atStand <= MAX_STEP_HEIGHT);
    // walking with 30 mm steps: every servo command valid (drive checks)
    drive(driver, now, 4, Control::fromPacket(0, 100, 0, 0, 0, 120, true, 30));
    // body up to the cap: the legs point down, the feet can lift higher
    Control::Command raise = Control::fromPacket(0, 0, 0, 100, 0, 0, true, 30);
    drive(driver, now, 6, raise);
    drive(driver, now, 3, up);
    float high = driver.getMaxStepHeight();
    printf("highest step at %.0f mm: %.1f mm\n", driver.getPlanner().getPose().z, high);
    TEST_ASSERT_TRUE(high > atStand + 10);
}

/**
 * Full speed straight ahead at 70-120 mm with the robot's limits: on 2026-10-19 the robot stalled every few
 * steps at ~80 mm (two neighbours dragged far back, one without a foothold, the other not liftable). Every
 * second the body must get at least 10 % of the commanded distance further.
 */
void test_full_speed_straight_at_every_height_never_stalls(void){
    Gait::LegKinematics k(Gait::RobotGeometry::COXA_LENGTH, Gait::RobotGeometry::FEMUR_LENGTH, Gait::RobotGeometry::TIBIA_LENGTH);
    Gait::JointLimits limits[LEG_COUNT];
    for(int i = 0; i < LEG_COUNT; i++){
        limits[i] = Gait::limitsFromCalibration(CAL[ROBOT_MAP[i]], Gait::RobotGeometry::LEGS[i]);
    }
    for(float height = 70; height <= 120; height += 10){
        for(float direction : {1.0f, -1.0f}){
            Gait::GaitPlanner planner(k, Gait::RobotGeometry::LEGS, limits, LEG_COUNT);
            TEST_ASSERT_TRUE(planner.reset(height));
            float lastY = 0;
            for(int t = 1; t <= 600; t++){
                planner.tick(DT, 0, direction * MAX_SPEED, 0, 0);
                if(t % 50 == 0 && t > 100){
                    float moved = fabsf(planner.getPose().y - lastY);
                    char message[80];
                    snprintf(message, sizeof(message), "%.0f mm, direction %+.0f, second %d: %.0f mm", height, direction, t / 50, moved);
                    TEST_ASSERT_TRUE_MESSAGE(moved > 0.1f * MAX_SPEED, message);
                }
                if(t % 50 == 0){
                    lastY = planner.getPose().y;
                }
            }
        }
    }
}

/**
 * The speed governor (2026-10-19): full speed straight and turning, low / middle / top height, the robot's
 * limits - the body never stalls (each second at least 10 % of the commanded distance) and the planner
 * rarely has to brake on its own (stop-and-go; 19 % of the ticks at 160 mm/s before the governor).
 */
void test_the_governor_keeps_full_speed_smooth_and_moving(void){
    Gait::LegKinematics k(Gait::RobotGeometry::COXA_LENGTH, Gait::RobotGeometry::FEMUR_LENGTH, Gait::RobotGeometry::TIBIA_LENGTH);
    Gait::JointLimits limits[LEG_COUNT];
    for(int i = 0; i < LEG_COUNT; i++){
        limits[i] = Gait::limitsFromCalibration(CAL[ROBOT_MAP[i]], Gait::RobotGeometry::LEGS[i]);
    }
    for(float height : {30.0f, 80.0f, 120.0f}){
        for(float yaw : {0.0f, 0.3f, -0.6f}){
            Gait::GaitPlanner planner(k, Gait::RobotGeometry::LEGS, limits, LEG_COUNT);
            TEST_ASSERT_TRUE(planner.reset(height));
            float lastX = 0, lastY = 0;
            int braking = 0, ticks = 0;
            for(int t = 1; t <= 600; t++){
                planner.tick(DT, 0, MAX_SPEED, 0, yaw);
                if(t > 100){
                    braking += planner.getSpeedScale() < 0.95f;
                    ticks++;
                }
                if(t % 50 == 0 && t > 100){
                    float moved = hypotf(planner.getPose().x - lastX, planner.getPose().y - lastY);
                    char message[80];
                    snprintf(message, sizeof(message), "%.0f mm, yaw %+.1f, second %d: %.0f mm", height, yaw, t / 50, moved);
                    TEST_ASSERT_TRUE_MESSAGE(moved > 0.1f * MAX_SPEED, message);
                }
                if(t % 50 == 0){
                    lastX = planner.getPose().x;
                    lastY = planner.getPose().y;
                }
            }
            char message[80];
            snprintf(message, sizeof(message), "%.0f mm, yaw %+.1f: braking in %d of %d ticks", height, yaw, braking, ticks);
            TEST_ASSERT_TRUE_MESSAGE(braking < ticks / 10, message);
        }
    }
}

/**
 * LEVEL on a slope (the IMU = the planner's tilt + the slope): the body levelled - the planner tilted the other way; a
 * slope the legs can't take at this height (50 mm): levelled as far as they reach, reported, no wind-up; a stale
 * command keeps it; LEVEL off: back parallel to the floor; lying down: the correction gone
 */
void test_level_on_a_slope(void){
    static Driver driver(IDS, CAL, IDENTITY, REST, STAND);
    TEST_ASSERT_TRUE(driver.begin());
    float slopeRoll = 5 * DEG, slopePitch = -3 * DEG;
    Control::Command c = command(0, 0, 0, 0);
    c.level = true;
    uint32_t ms = 1000;
    auto tick = [&](const Control::Command& cmd, bool fresh, int ticks){
        for(int k = 0; k < ticks; k++){
            const Gait::BodyPose& p = driver.getPlanner().getPose();
            driver.setImu(true, p.roll + slopeRoll, p.pitch + slopePitch);
            driver.tick(cmd, fresh, DT, ms += 20, ids, angles);
        }
    };
    tick(c, true, 50 * 8);   // stands up (8 s), then levels
    TEST_ASSERT_EQUAL(Gait::GaitPlanner::STANDING, driver.getPlanner().getPosture());
    tick(c, true, 50 * 4);
    TEST_ASSERT_TRUE(driver.isLevelOn());
    const Gait::BodyPose& p = driver.getPlanner().getPose();
    TEST_ASSERT_FLOAT_WITHIN(0.6f, -5, p.roll / DEG);   // the body relative to the floor: the slope's opposite
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 3, p.pitch / DEG);
    TEST_ASSERT_FALSE(driver.getLevel().limited);
    // stage 2: the floor's slope measured for the planner's stability checks
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 5, driver.getLevel().slopeRoll / DEG);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, -3, driver.getLevel().slopePitch / DEG);
    // 10 / -6 deg: beyond the legs' reach at 50 mm (the planner gets to ~8.6 / 5.6) - as far as it goes, reported
    slopeRoll = 10 * DEG;
    slopePitch = -6 * DEG;
    tick(c, true, 50 * 6);
    TEST_ASSERT_TRUE(driver.getLevel().limited);
    TEST_ASSERT_TRUE(p.roll / DEG < -8);
    TEST_ASSERT_TRUE(driver.getLevel().correctionRoll / DEG > -11.5f);   // not wound up past the reach
    float marginOnSlope = driver.getPlanner().getStabilityMargin();
    // a short gap (stale commands: neutral, LEVEL false) keeps the levelling
    float before = p.roll;
    tick(Control::Command(), false, 25);
    TEST_ASSERT_TRUE(driver.isLevelOn());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, before / DEG, driver.getPlanner().getPose().roll / DEG);
    // LEVEL off: the stick straight through - parallel to the floor again
    c.level = false;
    tick(c, true, 50 * 2);
    TEST_ASSERT_FALSE(driver.isLevelOn());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, driver.getPlanner().getPose().roll / DEG);
    // ... and no slope for the planner: the centre of mass back under the body centre (50 mm on 10 / -6 deg: 10 mm
    // downhill; the closest edge of the wide stance is not across that - 144.0 -> 148.7 mm)
    TEST_ASSERT_TRUE(driver.getPlanner().getStabilityMargin() > marginOnSlope + 3);
    // on again, then lying down: the correction reset
    c.level = true;
    tick(c, true, 50 * 3);
    TEST_ASSERT_TRUE(fabsf(driver.getLevel().correctionRoll) > 7 * DEG);
    c.active = false;
    tick(c, true, 50 * 10);
    TEST_ASSERT_EQUAL(Gait::GaitPlanner::RESTING, driver.getPlanner().getPosture());
    TEST_ASSERT_EQUAL_FLOAT(0, driver.getLevel().correctionRoll);
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_stick_command_cases);
    RUN_TEST(test_joysticks_map_to_velocities);
    RUN_TEST(test_diagonal_is_not_faster_than_straight);
    RUN_TEST(test_speed_slider_scales_full_stick);
    RUN_TEST(test_deadzone);
    RUN_TEST(test_limits_from_calibration_end_at_the_servo_travel);
    RUN_TEST(test_all_legs_are_posed_on_the_first_tick_before_the_planner_runs);
    RUN_TEST(test_telemetry_is_what_was_commanded);
    RUN_TEST(test_four_legs_with_the_real_calibration);
    RUN_TEST(test_tilt_mode_tilts_with_the_right_stick_and_walks_with_the_left);
    RUN_TEST(test_walks_turns_and_changes_height_with_the_real_calibration);
    RUN_TEST(test_same_with_the_robot_leg_map);
    RUN_TEST(test_postures_with_the_real_calibration_at_every_height);
    RUN_TEST(test_step_height_slider_is_clamped);
    RUN_TEST(test_step_height_reaches_the_planner_and_its_maximum_follows_the_height);
    RUN_TEST(test_full_speed_straight_at_every_height_never_stalls);
    RUN_TEST(test_the_governor_keeps_full_speed_smooth_and_moving);
    RUN_TEST(test_level_on_a_slope);
    return UNITY_END();
}
