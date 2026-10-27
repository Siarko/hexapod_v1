#include <unity.h>

#include "../../src/diagnostics/buttonEvents.h"

using namespace Buttons;

// raw states in Poller order: PRESS, UP, DOWN, LEFT, RIGHT
static bool raw[COUNT];

static void hold(int index, bool state){
    for(int i = 0; i < COUNT; i++){
        raw[i] = false;
    }
    raw[index] = state;
}

/** Run the poller every 5 ms from..to, return the events of the given kind */
static int count(Poller& poller, uint32_t from, uint32_t to, Button kind, uint32_t* first = nullptr){
    int n = 0;
    for(uint32_t t = from; t < to; t += 5){
        Button event = poller.update(raw, t);
        if(event == kind){
            if(n == 0 && first != nullptr){
                *first = t;
            }
            n++;
        }
    }
    return n;
}

void setUp(void){}
void tearDown(void){}

void test_direction_fires_once_after_debounce(void){
    Poller poller;
    hold(3, true);   // LEFT
    uint32_t at = 0;
    TEST_ASSERT_EQUAL(1, count(poller, 0, 2000, LEFT, &at));
    TEST_ASSERT_EQUAL(DEBOUNCE_MS, at);
}

void test_bounce_shorter_than_debounce_is_ignored(void){
    Poller poller;
    hold(1, true);
    TEST_ASSERT_EQUAL(0, count(poller, 0, 20, UP));
    hold(1, false);
    TEST_ASSERT_EQUAL(0, count(poller, 20, 200, UP));
}

void test_repeat_only_when_enabled(void){
    Poller poller;
    poller.setRepeating(mask(UP));
    hold(1, true);
    // press at 30 ms, repeats from 530 ms every 100 ms: 530 630 730 830 930 -> 1 + 5
    TEST_ASSERT_EQUAL(6, count(poller, 0, 1000, UP));
    hold(2, true);   // DOWN does not repeat
    TEST_ASSERT_EQUAL(1, count(poller, 1000, 3000, DOWN));
}

void test_short_press_fires_on_release(void){
    Poller poller;
    hold(0, true);
    TEST_ASSERT_EQUAL(0, count(poller, 0, 300, PRESS));
    hold(0, false);
    TEST_ASSERT_EQUAL(1, count(poller, 300, 600, PRESS));
}

void test_long_press_fires_once_and_no_short_press(void){
    Poller poller;
    hold(0, true);
    uint32_t at = 0;
    TEST_ASSERT_EQUAL(1, count(poller, 0, 5000, LONG_PRESS, &at));
    TEST_ASSERT_EQUAL(DEBOUNCE_MS + LONG_PRESS_MS, at);
    hold(0, false);
    TEST_ASSERT_EQUAL(0, count(poller, 5000, 6000, PRESS));
    // the next short press works again
    hold(0, true);
    count(poller, 6000, 6200, PRESS);
    hold(0, false);
    TEST_ASSERT_EQUAL(1, count(poller, 6200, 6500, PRESS));
}

void test_press_held_time_until_the_long_press(void){
    Poller poller;
    TEST_ASSERT_EQUAL(0, poller.pressHeldMs(0));
    hold(0, true);
    count(poller, 0, 500, NONE);   // held since DEBOUNCE_MS (the debounced press)
    TEST_ASSERT_EQUAL(500 - DEBOUNCE_MS, poller.pressHeldMs(500));
    count(poller, 500, 3000, NONE);   // the long press fired: no more hold to show
    TEST_ASSERT_EQUAL(0, poller.pressHeldMs(3000));
    hold(0, false);
    count(poller, 3000, 3500, NONE);
    TEST_ASSERT_EQUAL(0, poller.pressHeldMs(3500));
}

void test_raw_state_is_reported(void){
    Poller poller;
    hold(4, true);
    poller.update(raw, 0);
    TEST_ASSERT_TRUE(poller.isRaw(4));
    TEST_ASSERT_FALSE(poller.isRaw(0));
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_direction_fires_once_after_debounce);
    RUN_TEST(test_press_held_time_until_the_long_press);
    RUN_TEST(test_bounce_shorter_than_debounce_is_ignored);
    RUN_TEST(test_repeat_only_when_enabled);
    RUN_TEST(test_short_press_fires_on_release);
    RUN_TEST(test_long_press_fires_once_and_no_short_press);
    RUN_TEST(test_raw_state_is_reported);
    return UNITY_END();
}
