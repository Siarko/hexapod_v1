#include <unity.h>
#include <math.h>

#include "../../src/hardware/servoMath.h"
#include "../../src/leg/legMath.h"
#include "../../src/math/kinematics/IK.h"

void setUp(void){}
void tearDown(void){}

/* --- ServoMath --- */

void test_pulse_spans_servo_range(void){
    TEST_ASSERT_FLOAT_WITHIN(0.01f, SERVO_MIN, ServoMath::pulseUs(0));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, (SERVO_MIN + SERVO_MAX) / 2.0f, ServoMath::pulseUs(SERVO_MOVEMENT_ANGLE / 2.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, SERVO_MAX, ServoMath::pulseUs(SERVO_MOVEMENT_ANGLE));
}

void test_ticks_at_50hz(void){
    // 12-bit timer at 50 Hz: 4096 ticks per 20 ms, 750 us = 153.6, 2250 us = 460.8
    TEST_ASSERT_EQUAL_UINT16(154, ServoMath::ticks(0, 50));
    TEST_ASSERT_EQUAL_UINT16(307, ServoMath::ticks(SERVO_MOVEMENT_ANGLE / 2.0f, 50));
    TEST_ASSERT_EQUAL_UINT16(461, ServoMath::ticks(SERVO_MOVEMENT_ANGLE, 50));
}

void test_fractional_degrees_are_not_truncated(void){
    // the old integer map() lost everything after the decimal point
    TEST_ASSERT_TRUE(ServoMath::pulseUs(10.5f) > ServoMath::pulseUs(10.0f));
}

void test_out_of_range_angles_are_clamped(void){
    TEST_ASSERT_EQUAL_UINT16(ServoMath::ticks(0, 50), ServoMath::ticks(-30, 50));
    TEST_ASSERT_EQUAL_UINT16(ServoMath::ticks(SERVO_MOVEMENT_ANGLE, 50), ServoMath::ticks(400, 50));
}

void test_range_check_rejects_nan_and_infinity(void){
    TEST_ASSERT_TRUE(ServoMath::isInRange(0));
    TEST_ASSERT_TRUE(ServoMath::isInRange(SERVO_MOVEMENT_ANGLE));
    TEST_ASSERT_FALSE(ServoMath::isInRange(-0.1f));
    TEST_ASSERT_FALSE(ServoMath::isInRange(SERVO_MOVEMENT_ANGLE + 0.1f));
    TEST_ASSERT_FALSE(ServoMath::isInRange(NAN));
    TEST_ASSERT_FALSE(ServoMath::isInRange(INFINITY));
}

/* --- LegMath --- */

static const float DEG = 0.0174532925f;

static LegMath::Calibration calibration(float coxa, float femur, float tibia){
    LegMath::Calibration c = {coxa * DEG, femur * DEG, tibia * DEG, false, false, false};
    return c;
}

void test_servo_angles_apply_offsets_and_femur_sign(void){
    ServoAngles out;
    TEST_ASSERT_TRUE(LegMath::toServoAngles(10 * DEG, 20 * DEG, 30 * DEG, calibration(70, 80, 20), out));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 80, out.coxa);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 60, out.femur);   // femur is mirrored
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 50, out.tibia);
}

void test_inverted_servos_turn_the_other_way_around_their_offset(void){
    LegMath::Calibration c = calibration(70, 80, 20);
    c.coxaInverted = c.femurInverted = c.tibiaInverted = true;
    ServoAngles out;
    TEST_ASSERT_TRUE(LegMath::toServoAngles(10 * DEG, 20 * DEG, 10 * DEG, c, out));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 60, out.coxa);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 100, out.femur);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10, out.tibia);
}

void test_zero_angles_give_the_offsets_whatever_the_direction(void){
    LegMath::Calibration c = calibration(73, 85, 25);
    ServoAngles normal, inverted;
    LegMath::toServoAngles(0, 0, 0, c, normal);
    c.coxaInverted = c.femurInverted = c.tibiaInverted = true;
    LegMath::toServoAngles(0, 0, 0, c, inverted);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, normal.coxa, inverted.coxa);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, normal.femur, inverted.femur);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, normal.tibia, inverted.tibia);
}

void test_any_joint_out_of_travel_rejects_whole_move(void){
    ServoAngles out;
    TEST_ASSERT_FALSE(LegMath::toServoAngles(100 * DEG, 0, 0, calibration(70, 80, 20), out));
    TEST_ASSERT_FALSE(LegMath::toServoAngles(0, 0, -30 * DEG, calibration(70, 80, 20), out));
}

void test_nan_rejects_whole_move(void){
    ServoAngles out;
    TEST_ASSERT_FALSE(LegMath::toServoAngles(0, NAN, 0, calibration(70, 80, 20), out));
}

/* --- IK + LegMath: what Leg::move does --- */

static IK legIK(){
    IK ik;
    ik.setCoxaLength(COXA_LENGTH_DMM);
    ik.setFemurLength(FEMUR_LENGTH_DMM);
    ik.setTibiaLength(TIBIA_LENGTH_DMM);
    return ik;
}

void test_unreachable_target_is_rejected(void){
    IK ik = legIK();
    IKResult r = ik.calculate(Vector3F(COXA_LENGTH_DMM + FEMUR_LENGTH_DMM + TIBIA_LENGTH_DMM + 100.0f, 0.0f, 0.0f));
    TEST_ASSERT_TRUE(isnan(r.getAngleTibia()));
    ServoAngles out;
    TEST_ASSERT_FALSE(LegMath::toServoAngles(r.getAngleCoxa(), r.getAngleFemur(), r.getAngleTibia(),
                                             calibration(73, 85, 25), out));
}

void test_default_firmware_pose_is_accepted(void){
    // the target loop() uses with the joystick centred, with leg 1 calibration
    IK ik = legIK();
    IKResult r = ik.calculate(Vector3F(1350.0f, 0.0f, -450.0f));
    ServoAngles out;
    TEST_ASSERT_TRUE(LegMath::toServoAngles(r.getAngleCoxa(), r.getAngleFemur(), r.getAngleTibia(),
                                            calibration(73, 85, 25), out));
}

int main(int argc, char **argv){
    UNITY_BEGIN();
    RUN_TEST(test_pulse_spans_servo_range);
    RUN_TEST(test_ticks_at_50hz);
    RUN_TEST(test_fractional_degrees_are_not_truncated);
    RUN_TEST(test_out_of_range_angles_are_clamped);
    RUN_TEST(test_range_check_rejects_nan_and_infinity);
    RUN_TEST(test_servo_angles_apply_offsets_and_femur_sign);
    RUN_TEST(test_inverted_servos_turn_the_other_way_around_their_offset);
    RUN_TEST(test_zero_angles_give_the_offsets_whatever_the_direction);
    RUN_TEST(test_any_joint_out_of_travel_rejects_whole_move);
    RUN_TEST(test_nan_rejects_whole_move);
    RUN_TEST(test_unreachable_target_is_rejected);
    RUN_TEST(test_default_firmware_pose_is_accepted);
    return UNITY_END();
}
