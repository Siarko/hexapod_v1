#include <unity.h>
#include <math.h>
#include "../../src/hardware/imu/imuFrame.h"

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

int main(int, char**){
    UNITY_BEGIN();
    RUN_TEST(test_measured_tilts);
    RUN_TEST(test_round_trip);
    RUN_TEST(test_rates);
    return UNITY_END();
}
