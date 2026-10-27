#include "boardUi.h"
#include <Arduino.h>
#include "../hardware/boardConfig.h"
#include "../hardware/battery.h"

// same order as Buttons::Poller::update
static const uint8_t PINS[Buttons::COUNT] = {Board::JOY_PRESS, Board::JOY_UP, Board::JOY_DOWN, Board::JOY_LEFT, Board::JOY_RIGHT};

void BoardUi::begin(){
    for(int i = 0; i < Buttons::COUNT; i++){
        // pressed = HIGH. GPIO 34-39 have no internal pull resistors, the board must provide them
        pinMode(PINS[i], INPUT_PULLDOWN);
    }
    Serial.print("MENU -> pick a mode with the on-board joystick (servos off until then)\n");
}

BoardMode::Mode BoardUi::update(uint32_t now){
    bool raw[Buttons::COUNT];
    for(int i = 0; i < Buttons::COUNT; i++){
        raw[i] = digitalRead(PINS[i]) == HIGH;
    }
    Buttons::Button button = buttons.update(raw, now);
    if(button == Buttons::NONE){
        button = injected;
    }
    injected = Buttons::NONE;
    if(button == Buttons::PRESS && problemScreen.isOpen()){
        problemScreen.close();   // only that: no menu pick behind the popup
        button = Buttons::NONE;
    }
    // RIGHT, towards the "!n" marker: the problems again - where RIGHT means nothing else
    bool rightFree = modes.getMode() != BoardMode::CALIBRATION && modes.getMode() != BoardMode::SERVO_TEST;
    if(button == Buttons::RIGHT && rightFree && problemScreen.reopen(now)){
        button = Buttons::NONE;
    }
    if(button != Buttons::NONE && !modes.onButton(button, now)){
        // for the active mode
        if(modes.getMode() == BoardMode::CALIBRATION){
            calibration.onButton(button, now);
        }
#ifdef SERVO_TEST_MODE
        else if(modes.getMode() == BoardMode::SERVO_TEST){
            servoTest.onButton(button, now);
        }
#endif
    }
    modes.update(now);

    BoardMode::Mode mode = modes.getMode();
    if(mode != lastMode){
        changeMode(lastMode, mode, now);
        lastMode = mode;
    }

    if(mode == BoardMode::CALIBRATION){
        calibration.update(now);
    }
#ifdef SERVO_TEST_MODE
    else if(mode == BoardMode::SERVO_TEST){
        servoTest.update(now);
    }
#endif
    return mode;
}

void BoardUi::changeMode(BoardMode::Mode from, BoardMode::Mode to, uint32_t now){
    if(from == BoardMode::CALIBRATION){
        calibration.leave();
    }
#ifdef SERVO_TEST_MODE
    if(from == BoardMode::SERVO_TEST){
        servoTest.leave();
    }
#endif
    // U/D repeat while held only where they adjust a value
    buttons.setRepeating(to == BoardMode::CALIBRATION ? Buttons::mask(Buttons::UP) | Buttons::mask(Buttons::DOWN) : 0);
    switch(to){
        case BoardMode::MENU:
            Serial.print("MENU\n");
            break;
        case BoardMode::WALK_STARTING:
            Serial.print("MENU -> walk mode in 1 s\n");
            break;
        case BoardMode::WALK:
            Serial.print("WALK -> hold PRESS for the menu\n");
            break;
        case BoardMode::MANUAL_STARTING:
            Serial.print("MENU -> manual mode in 1 s\n");
            break;
        case BoardMode::MANUAL:
            Serial.print("MANUAL -> the simulator sets the legs, hold PRESS for the menu\n");
            break;
        case BoardMode::CALIBRATION:
            calibration.enter(now);
            break;
        case BoardMode::SERVO_TEST:
#ifdef SERVO_TEST_MODE
            servoTest.enter();
#endif
            break;
    }
}

void BoardUi::draw(uint32_t now, U8G2& display){
    switch(modes.getMode()){
        case BoardMode::CALIBRATION:
            calibration.draw(now, display);
            return;
#ifdef SERVO_TEST_MODE
        case BoardMode::SERVO_TEST:
            servoTest.draw(display, buttons);
            return;
#endif
        case BoardMode::WALK_STARTING:
        case BoardMode::MANUAL_STARTING: {
            char line[32];
            display.clearBuffer();
            display.setFont(u8g2_font_6x10_tf);
            display.drawStr(0, 9, modes.getMode() == BoardMode::WALK_STARTING ? "WALK" : "MANUAL");
            snprintf(line, sizeof(line), "legs move in %.1f s", modes.walkStartsInMs(now) / 1000.0f);
            display.drawStr(0, 33, line);
            display.drawStr(0, 63, "hold P: menu");
            return;
        }
        default:
            drawMenu(display);
            return;
    }
}

void BoardUi::drawMenu(U8G2& display){
    const int ROW = 12;
    const int TOP = 13;
    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);
    display.drawStr(0, 9, "HEXAPOD");
    char battery[16];
    BatterySense::describe(battery, sizeof(battery));
    display.drawStr(display.getDisplayWidth() - display.getStrWidth(battery), 9, battery);
    display.drawHLine(0, 11, display.getDisplayWidth());
    for(int i = 0; i < modes.getItemCount(); i++){
        int top = TOP + i * ROW;
        if(i == modes.getSelected()){
            // selected item: inverted - light box, dark text
            display.setDrawColor(1);
            display.drawBox(0, top, display.getDisplayWidth(), ROW);
            display.setDrawColor(0);
        }
        display.drawStr(2, top + ROW - 3, BoardMode::itemName(i));
        display.setDrawColor(1);
    }
    display.drawStr(0, 63, "U/D select  P ok");
}
