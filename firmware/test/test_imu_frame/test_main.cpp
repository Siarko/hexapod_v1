#include <unity.h>
#include <math.h>
#include "../../src/hardware/imu/imuFrame.h"
#include "../../src/hardware/imu/imuLevel.h"

void setUp(void){}
void tearDown(void){}

/** Board::IMU_TO_BODY as measured on the robot (2026-10-25) */
static const int8_t MOUNT[3][3] = {{0, 1, 0}, {-1, 0, 0}, {0, 0, 1}};
static const float DEG = 3.14159265f / 180.0f;

/** The values the robot gave in the hand test: front up ~19 deg, right side up ~16.5 deg */
void test_measured_tilts(){
    const float none[3] = {0, 0, 0};
    const float frontUp[3] = {-0.332f, -0.033f, 0.943f};
    ImuFrame::Body b = ImuFrame::toBody(MOUNT, frontUp, none, 0);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 19.4f, b.pitch / DEG);
    TEST_ASSERT_FLOAT_WITHIN(2.5f, 0, b.roll / DEG);
    const float rightUp[3] = {-0.040f, 0.284f, 0.958f};
    b = ImuFrame::toBody(MOUNT, rightUp, none, 0);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, -16.5f, b.roll / DEG);   // roll > 0 = the right side down
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 0, b.pitch / DEG);
}

/** The pose's own convention: the up vector of BodyPose(roll, pitch) gives them back */
void test_round_trip(){
    const float none[3] = {0, 0, 0};
    for(float r = -0.4f; r <= 0.4f; r += 0.2f){
        for(float p = -0.4f; p <= 0.4f; p += 0.2f){
            float body[3] = {-sinf(r) * cosf(p), sinf(p), cosf(r) * cosf(p)};
            // the sensor frame: body = M * sensor, M orthogonal -> sensor = M^T * body
            float sensor[3];
            for(int c = 0; c < 3; c++){
                sensor[c] = MOUNT[0][c] * body[0] + MOUNT[1][c] * body[1] + MOUNT[2][c] * body[2];
            }
            ImuFrame::Body b = ImuFrame::toBody(MOUNT, sensor, none, 0);
            TEST_ASSERT_FLOAT_WITHIN(1e-5f, r, b.roll);
            TEST_ASSERT_FLOAT_WITHIN(1e-5f, p, b.pitch);
        }
    }
}

/** The hand test's rates: the front lifted = gyro y > 0, the right side lifted = gyro x > 0, a left turn = gyro z > 0 */
void test_rates(){
    const float level[3] = {0, 0, 1};
    const float frontLifting[3] = {0, 45, 0};
    ImuFrame::Body b = ImuFrame::toBody(MOUNT, level, frontLifting, 0);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 45 * DEG, b.pitchRate);
    const float rightLifting[3] = {40, 0, 0};
    b = ImuFrame::toBody(MOUNT, level, rightLifting, 0);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -40 * DEG, b.rollRate);   // the right side up = roll decreasing
    const float turningLeft[3] = {0, 0, 7};
    b = ImuFrame::toBody(MOUNT, level, turningLeft, 0);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 7 * DEG, b.yawRate);
}

/** The sensor frame's up vector of a body whose up vector is `body` (sensor = M^T body) */
static void toSensor(const float* body, float* sensor){
    for(int c = 0; c < 3; c++){
        sensor[c] = MOUNT[0][c] * body[0] + MOUNT[1][c] * body[1] + MOUNT[2][c] * body[2];
    }
}

/** The front lifted from level through vertical to upside down: the tilt grows continuously 0..180, no flip */
void test_front_up_through_vertical(){
    const float none[3] = {0, 0, 0};
    float previous = -1;
    for(int deg = 0; deg <= 180; deg += 5){
        float a = deg * DEG;
        float body[3] = {0, sinf(a), cosf(a)}, sensor[3];   // pitched up by a
        toSensor(body, sensor);
        ImuFrame::Body b = ImuFrame::toBody(MOUNT, sensor, none, 0);
        TEST_ASSERT_TRUE(b.valid);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, (float)deg, b.tilt / DEG);
        TEST_ASSERT_TRUE(b.tilt > previous);
        previous = b.tilt;
        TEST_ASSERT_EQUAL(deg > 90 ? ImuFrame::UPSIDE_DOWN : deg > 45 ? ImuFrame::TIPPED : ImuFrame::UPRIGHT, b.state);
        TEST_ASSERT_EQUAL(deg <= 60, b.usable);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, body[1], b.up[1]);
    }
}

/** Every direction of tilt: the total tilt is the angle to vertical, wherever it leans */
void test_tilt_in_any_direction(){
    const float none[3] = {0, 0, 0};
    for(int heading = 0; heading < 360; heading += 30){
        for(int deg = 0; deg <= 175; deg += 25){
            float h = heading * DEG, a = deg * DEG;
            float body[3] = {sinf(a) * cosf(h), sinf(a) * sinf(h), cosf(a)}, sensor[3];
            toSensor(body, sensor);
            ImuFrame::Body b = ImuFrame::toBody(MOUNT, sensor, none, 0);
            TEST_ASSERT_FLOAT_WITHIN(0.01f, (float)deg, b.tilt / DEG);
        }
    }
}

/** The level reference: its own up vector becomes straight up; a tilt from there is the tilt from level */
void test_level_reference(){
    const float none[3] = {0, 0, 0};
    // measured lying on a level floor: 2.3 deg of roll (the board or the table) - the body frame
    float measured[3] = {0.040f, 0.003f, 0.999f}, sensor[3];
    ImuFrame::Level level = ImuFrame::levelFrom(measured);
    TEST_ASSERT_TRUE(level.valid);
    toSensor(measured, sensor);
    ImuFrame::Body b = ImuFrame::toBody(MOUNT, sensor, none, 0, &level);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0, b.up[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0, b.up[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0, b.tilt);
    // the rotation keeps angles: a vector 30 deg from the reference is 30 deg from up
    float axis[3] = {0.6f, -0.8f, 0};
    float n = sqrtf(measured[0] * measured[0] + measured[1] * measured[1] + measured[2] * measured[2]);
    float r[3] = {measured[0] / n, measured[1] / n, measured[2] / n};
    // r turned by 30 deg towards p, the unit vector perpendicular to r in the (r, axis) plane
    float dot = axis[0] * r[0] + axis[1] * r[1] + axis[2] * r[2];
    float p[3] = {axis[0] - r[0] * dot, axis[1] - r[1] * dot, axis[2] - r[2] * dot};
    float pn = sqrtf(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
    float tilted[3];
    for(int i = 0; i < 3; i++){
        tilted[i] = r[i] * cosf(30 * DEG) + p[i] / pn * sinf(30 * DEG);
    }
    toSensor(tilted, sensor);
    b = ImuFrame::toBody(MOUNT, sensor, none, 0, &level);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 30, b.tilt / DEG);
    // edge cases: already straight up = identity, straight down = 180 about X
    const float up[3] = {0, 0, 1}, down[3] = {0, 0, -1};
    ImuFrame::Level same = ImuFrame::levelFrom(up);
    TEST_ASSERT_EQUAL_FLOAT(1, same.m[0][0]);
    TEST_ASSERT_EQUAL_FLOAT(1, same.m[2][2]);
    ImuFrame::Level flipped = ImuFrame::levelFrom(down);
    float back[3];
    ImuFrame::apply(flipped.m, down, back);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1, back[2]);
    const float nothing[3] = {0, 0, 0};
    TEST_ASSERT_FALSE(ImuFrame::levelFrom(nothing).valid);
}

static ImuFrame::Body lying(float rollDeg, float yawRateDeg = 0){
    ImuFrame::Body b;
    b.valid = true;
    float r = rollDeg * DEG;
    b.up[0] = -sinf(r);
    b.up[1] = 0;
    b.up[2] = cosf(r);
    b.yawRate = yawRateDeg * DEG;
    return b;
}

/** 1 s still and nearly level: the reference; moving or tilted: refused with the reason */
void test_level_calibration(){
    ImuLevel::Calibration c;
    c.start(1000);
    ImuFrame::Body b = lying(2.3f);
    uint32_t t = 1000;
    bool changed = false;
    for(; t <= 2000 && !changed; t += 20){
        changed = c.feed(&b, t);
    }
    TEST_ASSERT_TRUE(changed);
    TEST_ASSERT_EQUAL(ImuLevel::DONE, c.state);
    TEST_ASSERT_TRUE(c.result.valid);
    float corrected[3];
    ImuFrame::apply(c.result.m, b.up, corrected);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1, corrected[2]);
    // somebody touches it
    c.start(3000);
    ImuFrame::Body moving = lying(2.3f, 10);
    TEST_ASSERT_FALSE(c.feed(&b, 3020));
    TEST_ASSERT_TRUE(c.feed(&moving, 3040));
    TEST_ASSERT_EQUAL(ImuLevel::FAILED, c.state);
    TEST_ASSERT_EQUAL(ImuLevel::MOVING, c.reason);
    // standing on a slope / not on its belly
    c.start(5000);
    ImuFrame::Body slope = lying(20);
    for(t = 5000; t <= 6000; t += 20){
        c.feed(&slope, t);
    }
    TEST_ASSERT_EQUAL(ImuLevel::NOT_FLAT, c.reason);
    // no readings
    c.start(7000);
    for(t = 7000; t <= 8000; t += 20){
        c.feed(nullptr, t);
    }
    TEST_ASSERT_EQUAL(ImuLevel::NO_IMU, c.reason);
    // the automatic one: only near vertical - 2.3 deg (the board) is taken, 8 deg (a slope) is not
    c.start(9000, true);
    for(t = 9000; t <= 10000; t += 20){
        c.feed(&b, t);
    }
    TEST_ASSERT_EQUAL(ImuLevel::DONE, c.state);
    TEST_ASSERT_TRUE(c.automatic);
    ImuFrame::Body slight = lying(8);
    c.start(11000, true);
    for(t = 11000; t <= 12000; t += 20){
        c.feed(&slight, t);
    }
    TEST_ASSERT_EQUAL(ImuLevel::NOT_FLAT, c.reason);
    c.start(13000);   // by hand 8 deg is fine (a floor the user calls level)
    for(t = 13000; t <= 14000; t += 20){
        c.feed(&slight, t);
    }
    TEST_ASSERT_EQUAL(ImuLevel::DONE, c.state);
    TEST_ASSERT_FALSE(c.automatic);
}

/** STAND UP waits for the automatic calibration: held while it measures, retried fast, never more than 4 s */
void test_stand_up_waits_for_the_auto_level(){
    ImuLevel::AutoLevel a;
    // before the DMP has settled: not started, but STAND UP already waits
    TEST_ASSERT_FALSE(a.shouldStart(true, true, false, 3000));
    TEST_ASSERT_TRUE(a.holdStandUp(true, true, true, 3000));
    TEST_ASSERT_TRUE(a.startedHolding());
    TEST_ASSERT_TRUE(a.holdStandUp(true, true, true, 3020));
    TEST_ASSERT_FALSE(a.startedHolding());   // logged once
    // 5 s: it starts; spoilt (the legs' first pose) - tried again after 0.2 s while STAND UP waits
    TEST_ASSERT_TRUE(a.shouldStart(true, true, false, 5000));
    TEST_ASSERT_FALSE(a.shouldStart(true, true, true, 5020));    // measuring
    TEST_ASSERT_FALSE(a.shouldStart(true, true, false, 5100));   // failed at 5.1 s: not yet
    TEST_ASSERT_TRUE(a.shouldStart(true, true, false, 5200));
    // done: STAND UP goes through at once
    a.done = true;
    TEST_ASSERT_FALSE(a.holdStandUp(true, true, true, 6200));
    TEST_ASSERT_FALSE(a.shouldStart(true, true, false, 9000));

    // never forever: after 4 s of waiting the robot stands with the reference it has
    ImuLevel::AutoLevel b;
    TEST_ASSERT_TRUE(b.holdStandUp(true, true, true, 10000));
    TEST_ASSERT_TRUE(b.holdStandUp(true, true, true, 13990));
    TEST_ASSERT_FALSE(b.holdStandUp(true, true, true, 14000));
    TEST_ASSERT_FALSE(b.holdStandUp(true, true, true, 20000));   // still the same STAND UP: no second wait
    // not lying in walk mode / no IMU / no STAND UP: nothing held
    ImuLevel::AutoLevel c;
    TEST_ASSERT_FALSE(c.holdStandUp(true, false, true, 1000));
    TEST_ASSERT_FALSE(c.holdStandUp(true, true, false, 1000));
    TEST_ASSERT_FALSE(c.holdStandUp(false, true, true, 1000));
    // without the wait it retries every 5 s (lying in walk mode, spoilt)
    TEST_ASSERT_TRUE(c.shouldStart(true, true, false, 6000));
    TEST_ASSERT_FALSE(c.shouldStart(true, true, false, 7000));
    TEST_ASSERT_TRUE(c.shouldStart(true, true, false, 11000));
}

int main(int, char**){
    UNITY_BEGIN();
    RUN_TEST(test_measured_tilts);
    RUN_TEST(test_round_trip);
    RUN_TEST(test_rates);
    RUN_TEST(test_front_up_through_vertical);
    RUN_TEST(test_tilt_in_any_direction);
    RUN_TEST(test_level_reference);
    RUN_TEST(test_level_calibration);
    RUN_TEST(test_stand_up_waits_for_the_auto_level);
    return UNITY_END();
}
