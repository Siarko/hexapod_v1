#ifndef BOARD_UI_H2S_H
#define BOARD_UI_H2S_H

#include <U8g2lib.h>
#include "buttonEvents.h"
#include "boardMode.h"
#include "calibrationMode.h"
#include "problemScreen.h"
#include "robotSettings.h"
#include "../ui/screenStack.h"
#include "../ui/screenSaver.h"
#include "../settings/settingsScreens.h"
#ifdef SERVO_TEST_MODE
#include "servoTest.h"
#endif

/**
 * The start menu drawn as a list (docs/firmware.md OLED UI): BoardMode::Logic keeps the selection, this only shows it -
 * the root of BoardUi's screen stack; the settings screens open over it.
 */
class MenuScreen : public Ui::ListScreen{
public:
    explicit MenuScreen(BoardMode::Logic& modes) : modes(modes){}
    Ui::Result onButton(Ui::Button button, uint32_t nowMs) override { (void)button; (void)nowMs; return Ui::Result::none(); }
    void draw(Ui::Canvas& canvas, uint32_t nowMs) override;
    void describe(Ui::Description& out) override { select(modes.getSelected()); ListScreen::describe(out); }

protected:
    const char* title() override { return "HEXAPOD"; }
    void titleRight(char* out, int size) override;
    int rowCount() override { return modes.getItemCount(); }
    void row(int i, Ui::Row& r) override;

private:
    BoardMode::Logic& modes;
};

/*
 * On-board joystick + OLED: the start menu (BoardMode), the settings, and the modes that run on the board itself
 * (servo calibration, servo test). Walking is driven by the caller while getMode() == WALK.
 * The joystick pins are polled once per tick (20 ms): GPIO 36/39 give spurious interrupts while Wi-Fi is
 * on (ESP32 erratum).
 */
class BoardUi{
public:
    /** @param sdAvailable for the Info screen */
    void begin(bool sdAvailable);
    /**
     * Call once per control tick: polls the joystick, switches modes, drives the servos in calibration /
     * servo test.
     * @return the mode now - the caller drives the servos only in WALK
     */
    BoardMode::Mode update(uint32_t nowMs);
    /** Draw the active screen into the display buffer (not sent) - everything except WALK */
    void draw(uint32_t nowMs, U8G2& display);
    /** The active screen as text (the remote ui message): the menu / settings screens; a mode's own screen: kind "mode" */
    void describe(Ui::Description& out);
    /** The remote asks for walk or manual (BoardMode::Logic::requestMode). @return false if not allowed now */
    bool requestMode(BoardMode::Mode mode, uint32_t nowMs){ return modes.requestMode(mode, nowMs); }
    /** WALK_STARTING / MANUAL_STARTING: time left before the legs move, ms */
    uint32_t walkStartsInMs(uint32_t nowMs) const { return modes.walkStartsInMs(nowMs); }
    /** A button from the remote (the button command) - taken as this tick's event if the joystick gives none */
    void inject(Buttons::Button button){ injected = button; }
    /** The problems popup: while it is open a short PRESS only closes it */
    ProblemScreen& problems(){ return problemScreen; }
    /** A short message over the menu / settings screens */
    void toast(const char* text, uint32_t nowMs){ stack.toast(text, nowMs); }

    /**
     * The screen saver (Settings sleepMinutes, 0 = never): after that long without a button - not in the calibration /
     * servo test. While the robot stands still the bouncing logo, while it moves a blank display (setMoving). A button
     * only wakes it, a new problem too.
     */
    void setSleepMinutes(uint8_t minutes){ sleepMinutes = minutes; }
    /** The robot moves now (the control loop, every tick) */
    void setMoving(bool moving){ this->moving = moving; }
    /** The saver's time has come */
    bool isSaverOn() const { return asleep; }
    /** The display should be off: the saver while the robot moves */
    bool isDisplayOff() const { return asleep && moving; }
    /** The saver's logo should be drawn instead of the screen */
    bool showsSaver() const { return asleep && !moving; }
    /** The saver's next frame into the buffer */
    void drawSaver(U8G2& display);

private:
    Buttons::Poller buttons;
    Buttons::Button injected = Buttons::NONE;
#ifdef SERVO_TEST_MODE
    BoardMode::Logic modes = BoardMode::Logic(true);
    ServoTestMode servoTest;
#else
    BoardMode::Logic modes = BoardMode::Logic(false);
#endif
    CalibrationMode calibration;
    ProblemScreen problemScreen;
    BoardMode::Mode lastMode = BoardMode::MENU;
    MenuScreen menuScreen = MenuScreen(modes);
    RobotSettings settingsPlatform;
    SettingsUi::Screens settings;
    Ui::ScreenStack stack;
    uint8_t sleepMinutes = 0;
    bool moving = false;
    Ui::ScreenSaver saver;
    uint32_t lastButtonMs = 0;
    bool asleep = false;

    void changeMode(BoardMode::Mode from, BoardMode::Mode to, uint32_t nowMs);
    int repeatMaskFor(BoardMode::Mode mode) const;
};

#endif
