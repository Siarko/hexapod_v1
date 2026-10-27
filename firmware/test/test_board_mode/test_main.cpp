#include <unity.h>

#include "../../src/diagnostics/boardMode.h"

using namespace BoardMode;

void setUp(void){}
void tearDown(void){}

void test_boots_into_the_menu_with_walk_selected(void){
    Logic logic(false);
    TEST_ASSERT_EQUAL(MENU, logic.getMode());
    TEST_ASSERT_EQUAL(ITEM_WALK, logic.getSelected());
    TEST_ASSERT_EQUAL(4, logic.getItemCount());
}

void test_up_down_move_the_selection_with_wrap(void){
    Logic logic(true);
    TEST_ASSERT_EQUAL(5, logic.getItemCount());
    logic.onButton(Buttons::DOWN, 0);
    TEST_ASSERT_EQUAL(ITEM_MANUAL, logic.getSelected());
    logic.onButton(Buttons::DOWN, 0);
    TEST_ASSERT_EQUAL(ITEM_CALIBRATION, logic.getSelected());
    logic.onButton(Buttons::DOWN, 0);
    TEST_ASSERT_EQUAL(ITEM_SETTINGS, logic.getSelected());
    logic.onButton(Buttons::DOWN, 0);
    logic.onButton(Buttons::DOWN, 0);
    TEST_ASSERT_EQUAL(ITEM_WALK, logic.getSelected());
    logic.onButton(Buttons::UP, 0);
    TEST_ASSERT_EQUAL(ITEM_SERVO_TEST, logic.getSelected());
    // left/right do nothing in the menu
    TEST_ASSERT_TRUE(logic.onButton(Buttons::LEFT, 0));
    TEST_ASSERT_EQUAL(MENU, logic.getMode());
}

void test_settings_take_the_buttons_and_the_remote_cannot_leave_them(void){
    Logic logic(false);
    for(int i = 0; i < ITEM_SETTINGS; i++){
        logic.onButton(Buttons::DOWN, 0);
    }
    logic.onButton(Buttons::PRESS, 0);
    TEST_ASSERT_EQUAL(SETTINGS, logic.getMode());
    // the settings screens get the buttons
    TEST_ASSERT_FALSE(logic.onButton(Buttons::UP, 0));
    TEST_ASSERT_FALSE(logic.onButton(Buttons::LEFT, 0));
    TEST_ASSERT_FALSE(logic.onButton(Buttons::PRESS, 0));
    TEST_ASSERT_EQUAL(SETTINGS, logic.getMode());
    TEST_ASSERT_FALSE(logic.requestMode(WALK, 0));
    TEST_ASSERT_FALSE(logic.requestMode(MENU, 0));
    logic.closeSettings();
    TEST_ASSERT_EQUAL(MENU, logic.getMode());
    TEST_ASSERT_EQUAL(ITEM_SETTINGS, logic.getSelected());
    logic.onButton(Buttons::RIGHT, 0);   // the item's ">"
    TEST_ASSERT_EQUAL(SETTINGS, logic.getMode());
    logic.closeSettings();
    logic.onButton(Buttons::UP, 0);
    logic.onButton(Buttons::RIGHT, 0);   // RIGHT never starts a mode
    TEST_ASSERT_EQUAL(MENU, logic.getMode());
    logic.onButton(Buttons::DOWN, 0);
    logic.onButton(Buttons::PRESS, 0);
    TEST_ASSERT_TRUE(logic.onButton(Buttons::LONG_PRESS, 0));
    TEST_ASSERT_EQUAL(MENU, logic.getMode());
}

void test_walk_starts_after_the_delay(void){
    Logic logic(false);
    logic.onButton(Buttons::PRESS, 1000);
    TEST_ASSERT_EQUAL(WALK_STARTING, logic.getMode());
    logic.update(1000 + WALK_DELAY_MS - 1);
    TEST_ASSERT_EQUAL(WALK_STARTING, logic.getMode());
    TEST_ASSERT_EQUAL(1, logic.walkStartsInMs(1000 + WALK_DELAY_MS - 1));
    logic.update(1000 + WALK_DELAY_MS);
    TEST_ASSERT_EQUAL(WALK, logic.getMode());
    // short presses and directions don't leave walking
    logic.onButton(Buttons::PRESS, 5000);
    logic.onButton(Buttons::UP, 5000);
    TEST_ASSERT_EQUAL(WALK, logic.getMode());
}

void test_long_press_returns_to_the_menu_from_every_mode(void){
    Logic logic(true);
    logic.onButton(Buttons::PRESS, 0);
    logic.update(WALK_DELAY_MS);
    logic.onButton(Buttons::LONG_PRESS, 5000);
    TEST_ASSERT_EQUAL(MENU, logic.getMode());
    // also while the walk is still starting - the legs never move then
    logic.onButton(Buttons::PRESS, 6000);
    logic.onButton(Buttons::LONG_PRESS, 6100);
    logic.update(9000);
    TEST_ASSERT_EQUAL(MENU, logic.getMode());

    logic.onButton(Buttons::DOWN, 0);
    logic.onButton(Buttons::DOWN, 0);
    logic.onButton(Buttons::PRESS, 0);
    TEST_ASSERT_EQUAL(CALIBRATION, logic.getMode());
    logic.onButton(Buttons::LONG_PRESS, 0);
    TEST_ASSERT_EQUAL(MENU, logic.getMode());
    TEST_ASSERT_EQUAL(ITEM_CALIBRATION, logic.getSelected());   // selection kept

    logic.onButton(Buttons::DOWN, 0);
    logic.onButton(Buttons::PRESS, 0);
    TEST_ASSERT_EQUAL(SETTINGS, logic.getMode());
    logic.onButton(Buttons::LONG_PRESS, 0);
    TEST_ASSERT_EQUAL(MENU, logic.getMode());

    logic.onButton(Buttons::DOWN, 0);
    logic.onButton(Buttons::PRESS, 0);
    TEST_ASSERT_EQUAL(SERVO_TEST, logic.getMode());
    logic.onButton(Buttons::LONG_PRESS, 0);
    TEST_ASSERT_EQUAL(MENU, logic.getMode());
}

void test_buttons_in_calibration_go_to_the_mode(void){
    Logic logic(false);
    logic.onButton(Buttons::DOWN, 0);
    logic.onButton(Buttons::DOWN, 0);
    logic.onButton(Buttons::PRESS, 0);
    TEST_ASSERT_FALSE(logic.onButton(Buttons::UP, 0));
    TEST_ASSERT_FALSE(logic.onButton(Buttons::PRESS, 0));   // save
    TEST_ASSERT_EQUAL(CALIBRATION, logic.getMode());
}

void test_manual_starts_after_the_delay(void){
    Logic logic(false);
    logic.onButton(Buttons::DOWN, 0);
    logic.onButton(Buttons::PRESS, 1000);
    TEST_ASSERT_EQUAL(MANUAL_STARTING, logic.getMode());
    logic.update(1000 + WALK_DELAY_MS - 1);
    TEST_ASSERT_EQUAL(MANUAL_STARTING, logic.getMode());
    logic.update(1000 + WALK_DELAY_MS);
    TEST_ASSERT_EQUAL(MANUAL, logic.getMode());
    TEST_ASSERT_TRUE(logic.onButton(Buttons::PRESS, 5000));   // the remote's mode
    TEST_ASSERT_EQUAL(MANUAL, logic.getMode());
    logic.onButton(Buttons::LONG_PRESS, 6000);
    TEST_ASSERT_EQUAL(MENU, logic.getMode());
}

void test_the_remote_switches_between_walk_and_manual(void){
    Logic logic(false);
    // from the menu: with the start delay
    TEST_ASSERT_TRUE(logic.requestMode(MANUAL, 1000));
    TEST_ASSERT_EQUAL(MANUAL_STARTING, logic.getMode());
    TEST_ASSERT_EQUAL(ITEM_MANUAL, logic.getSelected());
    // changing the mind while starting keeps the delay
    TEST_ASSERT_TRUE(logic.requestMode(WALK, 1500));
    TEST_ASSERT_EQUAL(WALK_STARTING, logic.getMode());
    logic.update(1000 + WALK_DELAY_MS);
    TEST_ASSERT_EQUAL(WALK, logic.getMode());
    // between the two at once
    TEST_ASSERT_TRUE(logic.requestMode(MANUAL, 3000));
    TEST_ASSERT_EQUAL(MANUAL, logic.getMode());
    TEST_ASSERT_TRUE(logic.requestMode(WALK, 3100));
    TEST_ASSERT_EQUAL(WALK, logic.getMode());
    // never the board's own modes
    TEST_ASSERT_FALSE(logic.requestMode(CALIBRATION, 3200));
    TEST_ASSERT_EQUAL(WALK, logic.getMode());
}

void test_the_remote_cannot_interrupt_the_calibration(void){
    Logic logic(false);
    logic.onButton(Buttons::DOWN, 0);
    logic.onButton(Buttons::DOWN, 0);
    logic.onButton(Buttons::PRESS, 0);
    TEST_ASSERT_EQUAL(CALIBRATION, logic.getMode());
    TEST_ASSERT_FALSE(logic.requestMode(WALK, 100));
    TEST_ASSERT_FALSE(logic.requestMode(MANUAL, 100));
    TEST_ASSERT_EQUAL(CALIBRATION, logic.getMode());
}

void test_the_remote_returns_to_the_menu(void){
    Logic logic(false);
    TEST_ASSERT_TRUE(logic.requestMode(MENU, 0));        // already there
    TEST_ASSERT_EQUAL(MENU, logic.getMode());
    logic.requestMode(WALK, 0);
    TEST_ASSERT_TRUE(logic.requestMode(MENU, 100));      // while starting
    TEST_ASSERT_EQUAL(MENU, logic.getMode());
    logic.requestMode(WALK, 200);
    logic.update(200 + WALK_DELAY_MS);
    TEST_ASSERT_EQUAL(WALK, logic.getMode());
    TEST_ASSERT_TRUE(logic.requestMode(MENU, 2000));
    TEST_ASSERT_EQUAL(MENU, logic.getMode());
    logic.requestMode(MANUAL, 3000);
    logic.update(3000 + WALK_DELAY_MS);
    TEST_ASSERT_EQUAL(MANUAL, logic.getMode());
    TEST_ASSERT_TRUE(logic.requestMode(MENU, 5000));
    TEST_ASSERT_EQUAL(MENU, logic.getMode());
    // and walk again after it, with the delay
    TEST_ASSERT_TRUE(logic.requestMode(WALK, 6000));
    TEST_ASSERT_EQUAL(WALK_STARTING, logic.getMode());
}

void test_the_remote_cannot_leave_the_calibration(void){
    Logic logic(false);
    logic.onButton(Buttons::DOWN, 0);
    logic.onButton(Buttons::DOWN, 0);
    logic.onButton(Buttons::PRESS, 0);
    TEST_ASSERT_EQUAL(CALIBRATION, logic.getMode());
    TEST_ASSERT_FALSE(logic.requestMode(MENU, 100));
    TEST_ASSERT_EQUAL(CALIBRATION, logic.getMode());
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_boots_into_the_menu_with_walk_selected);
    RUN_TEST(test_up_down_move_the_selection_with_wrap);
    RUN_TEST(test_settings_take_the_buttons_and_the_remote_cannot_leave_them);
    RUN_TEST(test_walk_starts_after_the_delay);
    RUN_TEST(test_long_press_returns_to_the_menu_from_every_mode);
    RUN_TEST(test_buttons_in_calibration_go_to_the_mode);
    RUN_TEST(test_manual_starts_after_the_delay);
    RUN_TEST(test_the_remote_switches_between_walk_and_manual);
    RUN_TEST(test_the_remote_cannot_interrupt_the_calibration);
    RUN_TEST(test_the_remote_returns_to_the_menu);
    RUN_TEST(test_the_remote_cannot_leave_the_calibration);
    return UNITY_END();
}
