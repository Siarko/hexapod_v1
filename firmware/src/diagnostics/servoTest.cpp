#include "servoTest.h"
#include <Arduino.h>
#include "../hardware/hardware.h"
#include "../hardware/servo.h"

const int ServoTestMode::SERVO_IDS[ServoTest::LEG_COUNT][3] = {
    {COXA_1, FEMUR_1, TIBIA_1},
    {COXA_2, FEMUR_2, TIBIA_2},
    {COXA_3, FEMUR_3, TIBIA_3},
    {COXA_4, FEMUR_4, TIBIA_4},
    {COXA_5, FEMUR_5, TIBIA_5},
    {COXA_6, FEMUR_6, TIBIA_6},
};

#define DEG_TO_RAD_F 0.0174532925f
#define LEG_CALIBRATION(n) { \
    OFFSET_COXA_##n * DEG_TO_RAD_F, OFFSET_FEMUR_##n * DEG_TO_RAD_F, OFFSET_TIBIA_##n * DEG_TO_RAD_F, \
    INVERT_COXA_##n, INVERT_FEMUR_##n, INVERT_TIBIA_##n }

const LegMath::Calibration ServoTestMode::CALIBRATIONS[ServoTest::LEG_COUNT] = {
    LEG_CALIBRATION(1), LEG_CALIBRATION(2), LEG_CALIBRATION(3),
    LEG_CALIBRATION(4), LEG_CALIBRATION(5), LEG_CALIBRATION(6),
};

// same order as ServoTest::Button, starting at PRESS
static const uint8_t BUTTON_PINS[] = {JOY_PRESS, JOY_UP, JOY_DOWN, JOY_LEFT, JOY_RIGHT};
static const char BUTTON_LABELS[] = {'P', 'U', 'D', 'L', 'R'};

void ServoTestMode::begin(){
    for(int i = 0; i < BUTTON_COUNT; i++){
        // pressed = HIGH, as in Joystick::init. GPIO 34-39 have no internal pull resistors,
        // the board must provide them - the raw states on the display show if it does
        pinMode(BUTTON_PINS[i], INPUT_PULLDOWN);
    }
    Serial.println("==== SERVO TEST MODE ====");
    Serial.println("L/R: leg, U/D: joint, PRESS: start/stop sweep");
}

/** Debounced press events: a button must stay in the new state for DEBOUNCE_MS */
ServoTest::Button ServoTestMode::pollButtons(uint32_t nowMs){
    ServoTest::Button event = ServoTest::NONE;
    for(int i = 0; i < BUTTON_COUNT; i++){
        bool raw = digitalRead(BUTTON_PINS[i]) == HIGH;
        if(raw != rawState[i]){
            rawState[i] = raw;
            changedAt[i] = nowMs;
        }
        if(raw != stableState[i] && nowMs - changedAt[i] >= DEBOUNCE_MS){
            stableState[i] = raw;
            if(raw && event == ServoTest::NONE){
                event = (ServoTest::Button)(ServoTest::PRESS + i);
            }
        }
    }
    return event;
}

void ServoTestMode::update(U8G2& display){
    uint32_t now = millis();

    ServoTest::Button button = pollButtons(now);
    if(button != ServoTest::NONE){
        logic.onButton(button, now);
        Serial.printf("TEST -> leg %d %s %s\n", logic.getLeg() + 1, ServoTest::jointName(logic.getJoint()),
                      logic.isRunning() ? "RUN" : "STOP");
    }

    if(now - lastServoMs >= SERVO_INTERVAL_MS){
        lastServoMs = now;
        int ids[ServoTest::MAX_COMMANDS];
        float angles[ServoTest::MAX_COMMANDS];
        int count = logic.commands(now, ids, angles);
        for(int i = 0; i < count; i++){
            Servo::setAngle(ids[i], angles[i]);
        }
    }

    if(now - lastDisplayMs >= DISPLAY_INTERVAL_MS){
        lastDisplayMs = now;
        draw(display);
    }
}

void ServoTestMode::draw(U8G2& display){
    char line[32];
    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);

    snprintf(line, sizeof(line), "SERVO TEST    %s", logic.isRunning() ? "[RUN]" : "[STOP]");
    display.drawStr(0, 9, line);

    int servo = logic.selectedServo();
    if(logic.getJoint() == ServoTest::CAL_POSE){
        snprintf(line, sizeof(line), "CAL POSE all legs");
    }else if(servo >= 0){
        snprintf(line, sizeof(line), "Leg %d %-5s srv %d", logic.getLeg() + 1, ServoTest::jointName(logic.getJoint()), servo);
    }else{
        snprintf(line, sizeof(line), "Leg %d WHOLE LEG", logic.getLeg() + 1);
    }
    display.drawStr(0, 21, line);

    if(logic.getJoint() == ServoTest::CAL_POSE){
        if(logic.getInvalidLegs() != 0){
            // a leg whose calibration puts a joint out of the servo travel is skipped
            int n = snprintf(line, sizeof(line), "ERR legs");
            for(int l = 0; l < ServoTest::LEG_COUNT && n < (int)sizeof(line) - 2; l++){
                if(logic.getInvalidLegs() & (1 << l)){
                    n += snprintf(line + n, sizeof(line) - n, " %d", l + 1);
                }
            }
        }else{
            snprintf(line, sizeof(line), "posed %d/6 legs", logic.isRunning() ? logic.getPosedLegs() : 0);
        }
        display.drawStr(0, 33, line);
    }else{
        float angle = logic.getLastAngle();
        if(isnan(angle)){
            snprintf(line, sizeof(line), "angle -");
        }else{
            snprintf(line, sizeof(line), "angle %5.1f %4.0fus", angle, ServoMath::pulseUs(angle));
        }
        display.drawStr(0, 33, line);
    }

    display.drawStr(0, 45, "LR leg UD joint P go");

    int x = display.drawStr(0, 57, "btn ");
    for(int i = 0; i < BUTTON_COUNT; i++){
        line[0] = BUTTON_LABELS[i];
        line[1] = rawState[i] ? '1' : '0';
        line[2] = ' ';
        line[3] = 0;
        x += display.drawStr(x, 57, line);
    }
    display.sendBuffer();
}
