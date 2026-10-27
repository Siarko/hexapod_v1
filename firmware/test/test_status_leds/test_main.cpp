#include <unity.h>
#include "../../src/diagnostics/statusLeds.h"

using namespace StatusLeds;

void setUp(void){}
void tearDown(void){}

static const uint32_t BOOT = 5000;

static Logic booted(Stage green2 = OK){
    Logic l;
    Stage s[COUNT] = {OK, OK, green2, OK};
    l.bootDone(s, BOOT);
    return l;
}

/** How many of the 1000 ms from `from` the LED is on (1 ms steps) */
static int onMs(const Logic& l, const Inputs& in, uint32_t from, Led led){
    int n = 0;
    bool out[COUNT];
    for(uint32_t t = from; t < from + 1000; t++){
        l.update(in, t, out);
        n += out[led];
    }
    return n;
}

void test_boot_result_then_a_gap_then_live(void){
    Logic l = booted(FAILED);
    Inputs in;
    bool out[COUNT];
    l.update(in, BOOT + 10, out);
    TEST_ASSERT_TRUE(out[RED] && out[GREEN_1] && out[YELLOW]);
    TEST_ASSERT_TRUE(out[GREEN_2]);    // the failed stage: blinking, on in the first half of 250 ms
    l.update(in, BOOT + 200, out);
    TEST_ASSERT_FALSE(out[GREEN_2]);
    TEST_ASSERT_EQUAL(4 * 125, onMs(l, in, BOOT, GREEN_2));   // 4 Hz
    l.update(in, BOOT + BOOT_SHOW_MS + 100, out);
    TEST_ASSERT_FALSE(out[RED] || out[GREEN_1] || out[GREEN_2] || out[YELLOW]);   // the gap
    l.update(in, BOOT + BOOT_SHOW_MS + GAP_MS + 1, out);   // live: nothing to show but the pulse
    TEST_ASSERT_FALSE(out[RED] || out[GREEN_1] || out[GREEN_2]);
}

void test_yellow_pulse_and_servos_driven(void){
    Logic l = booted();
    Inputs in;
    TEST_ASSERT_EQUAL(100, onMs(l, in, 20000, YELLOW));
    in.servosDriven = true;
    TEST_ASSERT_EQUAL(900, onMs(l, in, 20000, YELLOW));
}

void test_green1_wifi(void){
    Logic l = booted();
    Inputs in;
    in.link = Link::CONNECTED;
    TEST_ASSERT_EQUAL(1000, onMs(l, in, 20000, GREEN_1));
    in.link = Link::HOTSPOT;
    TEST_ASSERT_EQUAL(1000, onMs(l, in, 20000, GREEN_1));
    in.link = Link::CONNECTING;
    TEST_ASSERT_EQUAL(500, onMs(l, in, 20000, GREEN_1));
    in.link = Link::FALLBACK;
    TEST_ASSERT_EQUAL(200, onMs(l, in, 20000, GREEN_1));   // two 100 ms flashes
    in.link = Link::OFF;
    TEST_ASSERT_EQUAL(0, onMs(l, in, 20000, GREEN_1));
}

void test_green2_controller(void){
    Logic l = booted();
    Inputs in;
    TEST_ASSERT_EQUAL(0, onMs(l, in, 20000, GREEN_2));
    in.controllerHolds = true;
    TEST_ASSERT_EQUAL(500, onMs(l, in, 20000, GREEN_2));
    in.controllerFresh = true;
    TEST_ASSERT_EQUAL(1000, onMs(l, in, 20000, GREEN_2));
}

void test_red_problems(void){
    Logic l = booted();
    Inputs in;
    TEST_ASSERT_EQUAL(0, onMs(l, in, 20000, RED));
    in.anyProblem = true;
    TEST_ASSERT_EQUAL(1000, onMs(l, in, 20000, RED));
    in.criticalProblem = true;
    TEST_ASSERT_EQUAL(500, onMs(l, in, 20000, RED));   // 4 Hz
}

void test_the_time_wrapping_around(void){
    Logic l;
    Stage s[COUNT] = {OK, OK, OK, OK};
    l.bootDone(s, 0xFFFFFF00u);   // millis() wraps after 49 days
    Inputs in;
    bool out[COUNT];
    l.update(in, 0xFFFFFF00u + 500, out);   // past the wrap, still in the boot's 2 s
    TEST_ASSERT_TRUE(out[RED] && out[YELLOW]);
}

int main(int, char**){
    UNITY_BEGIN();
    RUN_TEST(test_boot_result_then_a_gap_then_live);
    RUN_TEST(test_yellow_pulse_and_servos_driven);
    RUN_TEST(test_green1_wifi);
    RUN_TEST(test_green2_controller);
    RUN_TEST(test_red_problems);
    RUN_TEST(test_the_time_wrapping_around);
    return UNITY_END();
}
