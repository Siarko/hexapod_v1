#include <unity.h>
#include <math.h>
#include "../../src/control/bodyLevel.h"

void setUp(void){}
void tearDown(void){}

static const float DEG = 3.14159265f / 180.0f;
static const float DT = 0.02f;

/**
 * The robot as the levelling sees it: the planner follows the command at 45 deg/s (and at most `reach`, its legs'
 * limit), the body follows the planner with the servos' lag (0.1 s), stands on a slope and sags under load; the IMU
 * measures the body relative to gravity two ticks late
 */
struct Robot{
    float slopeRoll = 0, slopePitch = 0;
    float sagRoll = 0, sagPitch = 0;
    float reach = 1;   // rad: no limit
    /** The floor turns back by this share of the body's tilt (1: a board held in hands, the body stays put - 00061) */
    float floorTurns = 0;
    float poseRoll = 0, posePitch = 0;
    float bodyRoll = 0, bodyPitch = 0;
    float seenRoll[3] = {}, seenPitch[3] = {};
    Control::BodyLevel level;
    Control::BodyLevel::Input in;

    Robot(){
        in.on = true;
        in.standing = true;
        in.imuUsable = true;
    }

    static float toward(float now, float target, float step){
        return now + fmaxf(-step, fminf(step, target - now));
    }

    /** One tick; the command given to the planner into roll / pitch */
    void tick(float& roll, float& pitch){
        in.measuredRoll = seenRoll[0];
        in.measuredPitch = seenPitch[0];
        in.poseRoll = poseRoll;
        in.posePitch = posePitch;
        level.update(in, roll, pitch);
        poseRoll = fmaxf(-reach, fminf(reach, toward(poseRoll, roll, 45 * DEG * DT)));
        posePitch = fmaxf(-reach, fminf(reach, toward(posePitch, pitch, 45 * DEG * DT)));
        float moveRoll = (poseRoll - bodyRoll) * DT / 0.1f, movePitch = (posePitch - bodyPitch) * DT / 0.1f;
        bodyRoll += moveRoll;
        bodyPitch += movePitch;
        slopeRoll -= floorTurns * moveRoll;
        slopePitch -= floorTurns * movePitch;
        for(int k = 0; k < 2; k++){
            seenRoll[k] = seenRoll[k + 1];
            seenPitch[k] = seenPitch[k + 1];
        }
        seenRoll[2] = bodyRoll + slopeRoll + sagRoll;
        seenPitch[2] = bodyPitch + slopePitch + sagPitch;
    }

    float worldRoll() const { return bodyRoll + slopeRoll + sagRoll; }
    float worldPitch() const { return bodyPitch + slopePitch + sagPitch; }

    /** `seconds` of ticks; the largest |world - wanted| after `after` s (the overshoot, the rest) */
    float run(float seconds, float after = 0){
        float roll, pitch, worst = 0;
        for(int k = 0; k < seconds / DT; k++){
            tick(roll, pitch);
            if(k * DT >= after){
                worst = fmaxf(worst, fmaxf(fabsf(worldRoll() - in.wantRoll), fabsf(worldPitch() - in.wantPitch)));
            }
        }
        return worst;
    }
};

/** Off: the stick straight through, no correction; a slope stays a slope */
void test_off_passes_the_stick(){
    Robot r;
    r.in.on = false;
    r.slopeRoll = 10 * DEG;
    r.in.wantPitch = 5 * DEG;
    float roll, pitch;
    r.tick(roll, pitch);
    TEST_ASSERT_EQUAL_FLOAT(0, roll);
    TEST_ASSERT_EQUAL_FLOAT(5 * DEG, pitch);
    r.run(3);
    TEST_ASSERT_FLOAT_WITHIN(0.01f * DEG, 10, r.worldRoll() / DEG);
}

/** A flat floor: nothing to do - no drift, no rocking */
void test_flat_floor_stays(){
    Robot r;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0, r.run(10));
    TEST_ASSERT_EQUAL_FLOAT(0, r.level.correctionRoll);
}

/** Slopes in roll, pitch and both: level within 2 s, no overshoot past 1 deg, then within the dead band */
void test_slopes_are_levelled(){
    const float slopes[][2] = {{5, 0}, {10, 0}, {15, 0}, {0, 10}, {0, -15}, {7, 7}, {-10, 6}};
    for(const auto& s : slopes){
        Robot r;
        r.slopeRoll = s[0] * DEG;
        r.slopePitch = s[1] * DEG;
        float start = fmaxf(fabsf(s[0]), fabsf(s[1])) * DEG;
        float overshoot = 0;
        float roll, pitch;
        for(int k = 0; k < 2 / DT; k++){
            r.tick(roll, pitch);
            // past level the other way = an overshoot
            if(s[0] != 0 && r.worldRoll() * s[0] < 0) overshoot = fmaxf(overshoot, fabsf(r.worldRoll()));
            if(s[1] != 0 && r.worldPitch() * s[1] < 0) overshoot = fmaxf(overshoot, fabsf(r.worldPitch()));
        }
        TEST_ASSERT_TRUE_MESSAGE(overshoot < 1 * DEG, "overshoot");
        TEST_ASSERT_TRUE_MESSAGE(fabsf(r.worldRoll()) < 0.15f * start + 0.6f * DEG, "roll after 2 s");
        TEST_ASSERT_TRUE_MESSAGE(fabsf(r.worldPitch()) < 0.15f * start + 0.6f * DEG, "pitch after 2 s");
        TEST_ASSERT_TRUE_MESSAGE(r.run(5, 3) < 0.6f * DEG, "settled within the dead band");
        TEST_ASSERT_FALSE(r.level.limited);
    }
}

/** The legs' sag under load comes out the same way */
void test_sag_is_corrected(){
    Robot r;
    r.sagRoll = 2 * DEG;
    r.sagPitch = -1.5f * DEG;
    TEST_ASSERT_TRUE(r.run(6, 4) < 0.6f * DEG);
}

/** The stick with LEVEL on: the tilt relative to gravity, whatever the slope */
void test_stick_relative_to_gravity(){
    Robot r;
    r.slopeRoll = 10 * DEG;
    r.in.wantPitch = 8 * DEG;
    r.run(6);
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 0, r.worldRoll() / DEG);
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 8, r.worldPitch() / DEG);
}

/** A slope beyond the limit: levelled as far as it goes (20 deg), reported, the correction does not wind up */
void test_slope_beyond_range(){
    Robot r;
    r.slopeRoll = 25 * DEG;
    float roll, pitch;
    r.run(6);
    r.tick(roll, pitch);
    TEST_ASSERT_TRUE(r.level.limited);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -20, roll / DEG);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 5, r.worldRoll() / DEG);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -20, r.level.correctionRoll / DEG);
    // back on a level floor: no wound up correction to unwind first - a 20 deg change, the integrator's time constant
    // ~0.7 s (1 / RATE): within 1 deg in 3 s
    r.slopeRoll = 0;
    r.run(3);
    TEST_ASSERT_TRUE(fabsf(r.worldRoll()) < 1 * DEG);
}

/** The planner can't follow (its legs' reach, 8 deg here): the correction stops there instead of winding up */
void test_no_wind_up_where_the_planner_cannot_follow(){
    Robot r;
    r.reach = 8 * DEG;
    r.slopeRoll = 15 * DEG;
    r.run(10);
    TEST_ASSERT_TRUE(fabsf(r.level.correctionRoll) < 9.5f * DEG);
    TEST_ASSERT_TRUE(r.level.limited);   // reported: the slope beyond range at this height
}

/** No usable IMU reading: the correction held; lying down: reset */
void test_frozen_and_reset(){
    Robot r;
    r.slopeRoll = 10 * DEG;
    r.run(4);
    float held = r.level.correctionRoll;
    TEST_ASSERT_TRUE(held < -8 * DEG);
    r.in.imuUsable = false;
    r.slopeRoll = 0;   // even if the floor changed meanwhile: nothing to go by
    r.run(2);
    TEST_ASSERT_TRUE(r.level.frozen);
    TEST_ASSERT_EQUAL_FLOAT(held, r.level.correctionRoll);
    // standing up / lying down (not STANDING): held as well; lying: reset
    r.in.imuUsable = true;
    r.in.standing = false;
    r.run(1);
    TEST_ASSERT_EQUAL_FLOAT(held, r.level.correctionRoll);
    r.in.lying = true;
    float roll, pitch;
    r.tick(roll, pitch);
    TEST_ASSERT_EQUAL_FLOAT(0, r.level.correctionRoll);
    TEST_ASSERT_EQUAL_FLOAT(0, roll);
}

/**
 * The floor turns with the body (00061: a board held in hands - the pose went 0 -> 5 deg pitch, the measured pitch stayed
 * at -0.88): the correction does not creep - the unanswered move is taken back, reported; the floor tilting by itself
 * starts it again
 */
void test_no_creep_when_the_body_does_not_answer(){
    Robot r;
    r.floorTurns = 1;
    r.sagPitch = -0.88f * DEG;
    r.seenPitch[0] = r.seenPitch[1] = r.seenPitch[2] = r.sagPitch;
    float worst = 0, roll, pitch;
    for(int k = 0; k < 30 / DT; k++){
        r.tick(roll, pitch);
        worst = fmaxf(worst, fabsf(r.level.correctionPitch));
    }
    TEST_ASSERT_TRUE_MESSAGE(worst < 3.5f * DEG, "at most one response window");
    TEST_ASSERT_TRUE(fabsf(r.level.correctionPitch) < 0.5f * DEG);
    TEST_ASSERT_TRUE(r.level.noResponse);
    TEST_ASSERT_FALSE(r.level.limited);
    // now a real slope (the board put down tilted): it levels again
    r.floorTurns = 0;
    r.slopePitch = 8 * DEG;
    TEST_ASSERT_TRUE(r.run(8, 5) < 0.6f * DEG);
    TEST_ASSERT_FALSE(r.level.noResponse);
}

/** The response check must not stop a real correction: big and small steps, the servos' and the IMU's lag */
void test_response_check_lets_real_slopes_through(){
    const float slopes[] = {1.2f, 3, 15, -18};
    for(float s : slopes){
        Robot r;
        r.slopeRoll = s * DEG;
        r.slopePitch = -s * 0.5f * DEG;
        bool stopped = false;
        float roll, pitch;
        for(int k = 0; k < 6 / DT; k++){
            r.tick(roll, pitch);
            stopped |= r.level.noResponse;
        }
        TEST_ASSERT_FALSE_MESSAGE(stopped, "stopped");
        TEST_ASSERT_TRUE(fabsf(r.worldRoll()) < 0.6f * DEG && fabsf(r.worldPitch()) < 0.6f * DEG);
    }
}

/** The floor's slope for the planner's stability checks: the measured tilt less the planner's - levelled or not */
void test_slope_estimate(){
    Robot r;
    r.slopeRoll = 10 * DEG;
    r.slopePitch = -6 * DEG;
    r.run(5);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 10, r.level.slopeRoll / DEG);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, -6, r.level.slopePitch / DEG);
    // the stick tilting the body on the same floor: still the floor's slope
    r.in.wantRoll = -8 * DEG;
    r.run(5);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 10, r.level.slopeRoll / DEG);
    // LEVEL off: none (the planner as before)
    r.in.on = false;
    r.run(0.1f);
    TEST_ASSERT_EQUAL_FLOAT(0, r.level.slopeRoll);
    TEST_ASSERT_EQUAL_FLOAT(0, r.level.slopePitch);
}

int main(int, char**){
    UNITY_BEGIN();
    RUN_TEST(test_off_passes_the_stick);
    RUN_TEST(test_flat_floor_stays);
    RUN_TEST(test_slopes_are_levelled);
    RUN_TEST(test_sag_is_corrected);
    RUN_TEST(test_stick_relative_to_gravity);
    RUN_TEST(test_slope_beyond_range);
    RUN_TEST(test_no_wind_up_where_the_planner_cannot_follow);
    RUN_TEST(test_frozen_and_reset);
    RUN_TEST(test_no_creep_when_the_body_does_not_answer);
    RUN_TEST(test_response_check_lets_real_slopes_through);
    RUN_TEST(test_slope_estimate);
    return UNITY_END();
}
