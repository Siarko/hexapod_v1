#include "boardUi.h"
#include <Arduino.h>
#include "../hardware/boardConfig.h"
#include "../hardware/battery.h"

// same order as Buttons::Poller::update
static const uint8_t PINS[Buttons::COUNT] = {Board::JOY_PRESS, Board::JOY_UP, Board::JOY_DOWN, Board::JOY_LEFT, Board::JOY_RIGHT};

void MenuScreen::draw(Ui::Canvas& canvas, uint32_t nowMs){
    select(modes.getSelected());
    ListScreen::draw(canvas, nowMs);
}

void MenuScreen::titleRight(char* out, int size){
    BatterySense::describe(out, size);
}

void MenuScreen::row(int i, Ui::Row& r){
    r.label = BoardMode::itemName(i);
    r.kind = i == BoardMode::ITEM_SETTINGS ? Ui::ROW_SUBMENU : Ui::ROW_ACTION;
    r.value[0] = 0;
}

void BoardUi::begin(bool sdAvailable){
    settingsPlatform.setSdAvailable(sdAvailable);
    settings.begin(&settingsPlatform);
    stack.reset(&menuScreen, millis());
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
    if(button != Buttons::NONE){
        lastButtonMs = now;
        if(asleep){
            asleep = false;   // the press only wakes the display
            button = Buttons::NONE;
        }
    }
    if(button == Buttons::PRESS && problemScreen.isOpen()){
        problemScreen.close();   // only that: no menu pick behind the popup
        button = Buttons::NONE;
    }
    // RIGHT, towards the "!n" marker: the problems again - where RIGHT means nothing else
    bool rightFree = modes.getMode() == BoardMode::SETTINGS ? stack.isRightFree()
        : modes.getMode() == BoardMode::MENU ? modes.getSelected() != BoardMode::ITEM_SETTINGS   // its ">" opens it
        : modes.getMode() != BoardMode::CALIBRATION && modes.getMode() != BoardMode::SERVO_TEST;
    if(button == Buttons::RIGHT && rightFree && problemScreen.reopen(now)){
        button = Buttons::NONE;
    }
    // holding PRESS while a settings field is edited: the field's cancel, not back to the menu
    if(button == Buttons::LONG_PRESS && modes.getMode() == BoardMode::SETTINGS && stack.wantsLongPress()){
        stack.onButton(button, now);
        button = Buttons::NONE;
    }
    if(button != Buttons::NONE && !modes.onButton(button, now)){
        // for the active mode
        if(modes.getMode() == BoardMode::CALIBRATION){
            calibration.onButton(button, now);
        }else if(modes.getMode() == BoardMode::SETTINGS){
            stack.onButton(button, now);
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

    stack.update(now);
    if(mode == BoardMode::SETTINGS && stack.top() == &menuScreen){
        modes.closeSettings();   // LEFT on the first settings screen
        changeMode(mode, modes.getMode(), now);
        lastMode = mode = modes.getMode();
    }
    buttons.setRepeating(repeatMaskFor(mode));
    stack.setHold(mode == BoardMode::SETTINGS ? buttons.pressHeldMs(now) / (float)Buttons::LONG_PRESS_MS : 0);
    // the screen saver: not in the modes run with the joystick and the screen (calibration, servo test)
    bool saverAllowed = mode != BoardMode::CALIBRATION && mode != BoardMode::SERVO_TEST;
    if(stack.keepsAwake()){
        lastButtonMs = now;   // a live view (the pad's input) counts as being used
    }
    if(problemScreen.isOpen() || !saverAllowed){
        asleep = false;   // a new problem
    }else if(!asleep && sleepMinutes > 0 && now - lastButtonMs >= sleepMinutes * 60000u){
        asleep = true;
        saver.reset(now);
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
    if(from == BoardMode::SETTINGS){
        stack.apply(Ui::Result::root(), now);   // held PRESS: unapplied Wi-Fi changes dropped (the draft is reloaded)
    }
    switch(to){
        case BoardMode::MENU:
            Serial.print("MENU\n");
            break;
        case BoardMode::SETTINGS:
            Serial.print("SETTINGS -> LEFT on the first screen or hold PRESS: menu\n");
            stack.apply(Ui::Result::push(settings.root()), now);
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

void BoardUi::drawSaver(U8G2& display){
    Ui::Canvas canvas(display.getU8g2());
    saver.step(canvas.width(), canvas.height());
    saver.draw(canvas);
}

/** U/D repeat while held only where they adjust a value or move a cursor */
int BoardUi::repeatMaskFor(BoardMode::Mode mode) const {
    switch(mode){
        case BoardMode::CALIBRATION: return Buttons::mask(Buttons::UP) | Buttons::mask(Buttons::DOWN);
        case BoardMode::SETTINGS: return stack.repeatMask();
        default: return 0;
    }
}

void BoardUi::describe(Ui::Description& out){
    out.asleep = asleep;
    BoardMode::Mode mode = modes.getMode();
    if(mode == BoardMode::MENU || mode == BoardMode::SETTINGS){
        stack.describe(out);
    }else{
        out.kind = "mode";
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
        default: {
            Ui::Canvas canvas(display.getU8g2());
            stack.draw(canvas, now);
            return;
        }
    }
}
