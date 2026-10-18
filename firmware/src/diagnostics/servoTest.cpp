#include "servoTest.h"
#include <Arduino.h>
#include "../hardware/servo.h"

static const char BUTTON_LABELS[Buttons::COUNT] = {'P', 'U', 'D', 'L', 'R'};

void ServoTestMode::enter(){
    Serial.println("==== SERVO TEST MODE ====");
    Serial.println("L/R: leg, U/D: joint, PRESS: start/stop sweep, hold PRESS: calibration");
}

void ServoTestMode::leave(){
    logic.stop();
}

void ServoTestMode::onButton(Buttons::Button button, uint32_t nowMs){
    logic.onButton(button, nowMs);
    Serial.printf("TEST -> leg %d %s %s\n", logic.getLeg() + 1, ServoTest::jointName(logic.getJoint()),
                  logic.isRunning() ? "RUN" : "STOP");
}

void ServoTestMode::update(uint32_t now, U8G2& display, const Buttons::Poller& buttons){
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
        draw(display, buttons);
    }
}

void ServoTestMode::draw(U8G2& display, const Buttons::Poller& buttons){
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
    for(int i = 0; i < Buttons::COUNT; i++){
        line[0] = BUTTON_LABELS[i];
        line[1] = buttons.isRaw(i) ? '1' : '0';
        line[2] = ' ';
        line[3] = 0;
        x += display.drawStr(x, 57, line);
    }
    display.sendBuffer();
}
