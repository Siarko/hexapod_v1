#ifndef BOARD_CONFIG_H2S_H
#define BOARD_CONFIG_H2S_H

#include <stdint.h>

/*
 * This robot's board and legs in one place (cleanup F-BOARD - it was hardware.h, ~80 #defines token-pasted in
 * legConfig.cpp): pins, the servo channels and default calibration of every leg, where each leg sits on the body.
 * Another hexapod with this firmware changes this file. Plain constants - included by the host tests too.
 */
namespace Board {

    // --- the on-board joystick (diagnostics/boardUi) ---
    const uint8_t JOY_UP = 36, JOY_DOWN = 32, JOY_LEFT = 39, JOY_RIGHT = 35, JOY_PRESS = 34;

    // --- status LEDs (diagnostics/statusLeds.h, docs/firmware.md Status LEDs): the boot's stages (red setup started,
    // green 1 the I2C bus, green 2 storage, yellow the rest; a fault blinks 4 Hz) for 2 s, then the live status (yellow
    // pulse / servos driven, green 1 Wi-Fi, green 2 the controller, red problems) ---
    const uint8_t LED_RED = 2, LED_GREEN_1 = 4, LED_GREEN_2 = 16, LED_YELLOW = 17;

    // --- servos: pulses 750 - 2250 us over 145 deg at 50 Hz (HD-1810MG) ---
    const int SERVO_MIN_US = 750;
    const int SERVO_MAX_US = 2250;
    const int SERVO_RANGE_DEG = 145;
    const int SERVO_FREQUENCY_HZ = 50;
    /** The PCA9685 (servo ids 0..15 = its channels) */
    const uint8_t PCA_ADDRESS = 0x40;
    /** Servo ids beyond the PCA9685, on ESP32 LEDC pins: {servo id, pin} */
    struct InternalPwm{
        uint8_t servo;
        uint8_t pin;
    };
    const InternalPwm INTERNAL_PWM[] = {{16, 25}, {17, 26}};
    const int INTERNAL_PWM_COUNT = sizeof(INTERNAL_PWM) / sizeof(INTERNAL_PWM[0]);

    /**
     * One leg's servos: channels (coxa, femur, tibia); offset = the servo command at geometric angle 0, degrees
     * (on-board calibration 2026-10-18 after re-seating the horns; NVS overrides these if saved); inverted = the servo
     * turns the other way than the kinematics' positive direction (servo test 2026-10-18: all legs behave the same; a
     * growing coxa command turns clockwise seen from above, the kinematics count counter-clockwise -> every coxa
     * inverted). The offsets are double: the calibration multiplies them as before (bit-identical floats).
     */
    struct LegHardware{
        int servo[3];
        double offsetDeg[3];
        bool inverted[3];
    };

    /** Firmware legs 1-6 (index 0-5): clockwise seen from above, starting at the right front (user 2026-10-18) */
    const LegHardware LEGS[6] = {
        {{15, 13, 14}, {73.0, 85.0, 14.0}, {true, false, false}},   // 1 right front
        {{11, 9, 10}, {73.0, 88.0, 19.0}, {true, false, false}},    // 2 right middle
        {{8, 7, 6}, {78.0, 82.0, 11.5}, {true, false, false}},      // 3 right back
        {{5, 4, 3}, {73.0, 80.0, 19.0}, {true, false, false}},      // 4 left back
        {{2, 1, 0}, {69.0, 82.0, 8.0}, {true, false, false}},       // 5 left middle
        {{17, 12, 16}, {79.0, 86.0, 9.0}, {true, false, false}},    // 6 left front
    };

    /**
     * Firmware leg number (1-6) at each place on the body, in the gait planner's order: left front, left middle, left
     * back, right back, right middle, right front. 0 = not known yet -> no walking, the legs are not driven.
     */
    const int LEG_AT[6] = {6, 5, 4, 3, 2, 1};

    // --- battery sense: VBAT -> zener -> divider -> ADC (docs/firmware.md "Board hardware") ---
    const uint8_t BATTERY_SENSE_PIN = 33;
    /** Cells in series: 2S -> 0 dB ADC attenuation (pin < ~0.4 V), 3S -> 11 dB - the Battery settings (Settings::Values) */
    const int BATTERY_CELLS = 2;
    /**
     * VBAT = BATTERY_OFFSET_V + BATTERY_SCALE * V_pin. Calibrated 2026-10-18 against a lab supply, 5 points 7.0-8.4 V,
     * fit error +-0.03 V (the schematic's nominal 6.8 / 4.24 read 0.3-0.4 V high: at ~40 uA the zener conducts from
     * ~6.3 V). Measurable from ~6.7 V (ADC raw 0 below).
     */
    const float BATTERY_OFFSET_V = 6.301f;
    const float BATTERY_SCALE = 4.929f;

    /**
     * Cut the servos when the robot tips over (control/tipGuard.h): off - this board can only stop the servos' signal,
     * and the HD-1810MG hold their position without one (measured 2026-10-25: the PCA9685's outputs at 0 V, the servos
     * stiff). On again once the servos' power can be switched (the UBEC's EN from a GPIO); off, nothing of it acts: no
     * cut, no menu, walk / manual not refused while tipped (the IMU's state still goes to robotState / the black box)
     */
    const bool TIP_CUT_ENABLED = false;

    // --- IMU (MPU6050) ---
    const uint8_t IMU_INTERRUPT_PIN = 27;
    /**
     * The sensor's axes in the body frame (+X right, +Y forward, Z up): body = IMU_TO_BODY * sensor. Measured
     * 2026-10-25 (front up, right side up, a turn to the left by hand): the board is turned 90 deg about Z - its x points
     * backwards, its y to the right
     */
    const int8_t IMU_TO_BODY[3][3] = {
        {0, 1, 0},
        {-1, 0, 0},
        {0, 0, 1},
    };

    // --- body heights (coxa plane above the floor), mm ---
    /** Lying on the belly - measure on the robot; the rest pose lifts the feet 2 mm above the floor from there */
    const float BODY_REST_HEIGHT = 20.0f;
    /** After standing up (50 until 2026-10-19 - user: 80) */
    const float BODY_STAND_HEIGHT = 80.0f;
}

#endif
