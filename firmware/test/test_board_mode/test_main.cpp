#include <unity.h>

#include "../../src/diagnostics/boardMode.h"

using namespace BoardMode;

void setUp(void){}
void tearDown(void){}

void test_boots_into_the_menu_with_walk_selected(void){
    Logic logic(false);
    TEST_ASSERT_EQUAL(MENU, logic.getMode());
    TEST_ASSERT_EQUAL(ITEM_WALK, logic.getSelected());
    TEST_ASSERT_EQUAL(2, logic.getItemCount());
}

void test_up_down_move_the_selection_with_wrap(void){
    Logic logic(true);
    TEST_ASSERT_EQUAL(3, logic.getItemCount());
    logic.onButton(Buttons::DOWN, 0);
    TEST_ASSERT_EQUAL(ITEM_CALIBRATION, logic.getSelected());
    logic.onButton(Buttons::DOWN, 0);
    logic.onButton(Buttons::DOWN, 0);
    TEST_ASSERT_EQUAL(ITEM_WALK, logic.getSelected());
    logic.onButton(Buttons::UP, 0);
    TEST_ASSERT_EQUAL(ITEM_SERVO_TEST, logic.getSelected());
    // left/right do nothing in the menu
    TEST_ASSERT_TRUE(logic.onButton(Buttons::LEFT, 0));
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
    logic.onButton(Buttons::PRESS, 0);
    TEST_ASSERT_EQUAL(CALIBRATION, logic.getMode());
    logic.onButton(Buttons::LONG_PRESS, 0);
    TEST_ASSERT_EQUAL(MENU, logic.getMode());
    TEST_ASSERT_EQUAL(ITEM_CALIBRATION, logic.getSelected());   // selection kept

    logic.onButton(Buttons::DOWN, 0);
    logic.onButton(Buttons::PRESS, 0);
    TEST_ASSERT_EQUAL(SERVO_TEST, logic.getMode());
    logic.onButton(Buttons::LONG_PRESS, 0);
    TEST_ASSERT_EQUAL(MENU, logic.getMode());
}

void test_buttons_in_calibration_go_to_the_mode(void){
    Logic logic(false);
    logic.onButton(Buttons::DOWN, 0);
    logic.onButton(Buttons::PRESS, 0);
    TEST_ASSERT_FALSE(logic.onButton(Buttons::UP, 0));
    TEST_ASSERT_FALSE(logic.onButton(Buttons::PRESS, 0));   // save
    TEST_ASSERT_EQUAL(CALIBRATION, logic.getMode());
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_boots_into_the_menu_with_walk_selected);
    RUN_TEST(test_up_down_move_the_selection_with_wrap);
    RUN_TEST(test_walk_starts_after_the_delay);
    RUN_TEST(test_long_press_returns_to_the_menu_from_every_mode);
    RUN_TEST(test_buttons_in_calibration_go_to_the_mode);
    return UNITY_END();
}
