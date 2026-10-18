#include "calibrationMode.h"
#include <Arduino.h>
#include "../hardware/servo.h"

/** What the selected joint should look like in the reference pose */
static const char* GOALS[3] = {"coxa straight out", "femur level", "tibia vertical"};

void CalibrationMode::enter(uint32_t nowMs){
    logic.start(nowMs);
    message = nullptr;
    Serial.println("==== SERVO CALIBRATION ====");
    Serial.println("Reference pose: coxa straight out, femur level, tibia vertical (femur before tibia)");
    Serial.println("L/R: joint, U/D: move 0.5 deg, PRESS: save + print, hold PRESS: exit");
}

void CalibrationMode::leave(){
    if(logic.isDirty()){
        Serial.println("CAL: left with UNSAVED offsets - used until reboot");
    }
}

void CalibrationMode::onButton(Buttons::Button button, uint32_t nowMs){
    if(button == Buttons::PRESS){
        save(nowMs);
        return;
    }
    bool changed = logic.onButton(button, nowMs);
    if(changed || button == Buttons::LEFT || button == Buttons::RIGHT){
        Serial.printf("CAL leg %d %-5s offset %5.1f (servo %d, cmd %5.1f)\n", logic.getLeg() + 1,
                      ServoCal::jointName(logic.getJoint()), logic.getOffsetDeg(), logic.getServo(),
                      logic.getCommandDeg());
    }else if(logic.isAtLimit()){
        Serial.println("CAL: end of the servo travel - re-seat the horn by one tooth");
    }
}

void CalibrationMode::save(uint32_t nowMs){
    if(LegConfig::saveCalibration()){
        logic.markSaved();
        message = "SAVED";
        Serial.println("==== CALIBRATION SAVED (NVS) ====");
    }else{
        message = "SAVE FAILED";
        Serial.println("==== CALIBRATION SAVE FAILED ====");
    }
    messageMs = nowMs;
    LegConfig::printCalibration(Serial);
}

void CalibrationMode::update(uint32_t nowMs, U8G2& display){
    if(nowMs - lastServoMs >= SERVO_INTERVAL_MS){
        lastServoMs = nowMs;
        int ids[ServoCal::MAX_COMMANDS];
        float angles[ServoCal::MAX_COMMANDS];
        int count = logic.commands(nowMs, ids, angles);
        for(int i = 0; i < count; i++){
            Servo::setAngle(ids[i], angles[i]);
        }
    }
    if(nowMs - lastDisplayMs >= DISPLAY_INTERVAL_MS){
        lastDisplayMs = nowMs;
        draw(nowMs, display);
    }
}

void CalibrationMode::draw(uint32_t nowMs, U8G2& display){
    char line[32];
    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);

    if(message != nullptr && nowMs - messageMs < MESSAGE_MS){
        snprintf(line, sizeof(line), "CALIBRATE %s", message);
    }else{
        snprintf(line, sizeof(line), "CALIBRATE %s", logic.isDirty() ? "*unsaved" : "");
    }
    display.drawStr(0, 9, line);

    snprintf(line, sizeof(line), "Leg %d %-5s    %2d/%d", logic.getLeg() + 1, ServoCal::jointName(logic.getJoint()),
             logic.getIndex() + 1, ServoCal::JOINT_COUNT);
    display.drawStr(0, 20, line);

    snprintf(line, sizeof(line), "off %5.1f  cmd %5.1f", logic.getOffsetDeg(), logic.getCommandDeg());
    display.drawStr(0, 31, line);

    if(logic.getInvalidLegs() != 0){
        int n = snprintf(line, sizeof(line), "ERR legs");
        for(int l = 0; l < ServoCal::LEG_COUNT && n < (int)sizeof(line) - 2; l++){
            if(logic.getInvalidLegs() & (1 << l)){
                n += snprintf(line + n, sizeof(line) - n, " %d", l + 1);
            }
        }
    }else if(logic.isAtLimit()){
        snprintf(line, sizeof(line), "LIMIT: re-seat horn");
    }else{
        snprintf(line, sizeof(line), "%s", GOALS[logic.getJoint()]);
    }
    display.drawStr(0, 42, line);

    display.drawStr(0, 53, "UD move LR joint");
    display.drawStr(0, 63, "P save  hold P exit");
    display.sendBuffer();
}
