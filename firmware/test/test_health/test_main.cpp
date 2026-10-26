#include <unity.h>
#include <string.h>
#include "../../src/diagnostics/health.h"

using namespace Health;

void setUp(void){}
void tearDown(void){}

/** n seconds of the same inputs. @return the last repair asked for that is not NONE */
static Repair run(Monitor& m, const Inputs& in, int n){
    Repair asked = REPAIR_NONE;
    for(int i = 0; i < n; i++){
        Repair r = m.update(in);
        if(r != REPAIR_NONE){
            asked = r;
        }
    }
    return asked;
}

static Monitor fresh(RestartReason reason = RESTART_NONE){
    Monitor m;
    m.begin(reason);
    return m;
}

void test_healthy_robot_has_no_problems(void){
    Monitor m = fresh();
    Inputs in;
    in.heapFree = 30000;
    in.heapLargest = 25000;
    run(m, in, 30);
    TEST_ASSERT_EQUAL_UINT32(0, m.active());
    TEST_ASSERT_FALSE(m.takeAppeared());
}

void test_low_memory_after_its_onset_then_clears(void){
    Monitor m = fresh();
    Inputs in;
    in.heapFree = 10000;
    in.heapLargest = 8000;
    run(m, in, LOW_MEMORY_S);
    TEST_ASSERT_FALSE(m.isActive(LOW_MEMORY));   // a short dip is no problem
    run(m, in, 1);
    TEST_ASSERT_TRUE(m.isActive(LOW_MEMORY));
    TEST_ASSERT_TRUE(m.takeAppeared());
    TEST_ASSERT_FALSE(m.takeAppeared());
    TEST_ASSERT_FALSE(m.isActive(WIFI_STARVED));
    char line[32];
    m.describe(LOW_MEMORY, line, sizeof(line));
    TEST_ASSERT_EQUAL_STRING("MEMORY 9K blk 7K", line);
    in.heapFree = 30000;
    in.heapLargest = 25000;
    run(m, in, CLEAR_S - 1);
    TEST_ASSERT_TRUE(m.isActive(LOW_MEMORY));   // hysteresis
    run(m, in, 1);
    TEST_ASSERT_FALSE(m.isActive(LOW_MEMORY));
    TEST_ASSERT_TRUE(m.clearedNow() & (1u << LOW_MEMORY));
}

void test_starved_wifi_repairs_only_in_the_menu(void){
    Monitor m = fresh();
    Inputs in;
    in.heapFree = 40000;
    in.heapLargest = 1000;   // B32: 58 KB free, the largest block 1-4 KB
    in.menu = false;
    TEST_ASSERT_EQUAL(REPAIR_NONE, run(m, in, 60));   // walking: only the popup
    TEST_ASSERT_TRUE(m.isActive(WIFI_STARVED));
    TEST_ASSERT_TRUE(m.isActive(LOW_MEMORY));
    in.menu = true;
    TEST_ASSERT_EQUAL(REPAIR_WIFI, m.update(in));   // starved long enough already
    TEST_ASSERT_EQUAL(REPAIR_NONE, run(m, in, REPAIR_BOARD_S - 1));
    TEST_ASSERT_EQUAL(REPAIR_BOARD, m.update(in));
    TEST_ASSERT_EQUAL(REPAIR_NONE, run(m, in, 60));   // asked once
}

void test_wifi_restart_that_helped_asks_no_board_restart(void){
    Monitor m = fresh();
    Inputs in;
    in.heapLargest = 1000;
    Repair asked = REPAIR_NONE;
    int seconds = 0;
    while(asked == REPAIR_NONE && seconds < 60){
        asked = m.update(in);
        seconds++;
    }
    TEST_ASSERT_EQUAL(REPAIR_WIFI, asked);
    TEST_ASSERT_EQUAL(REPAIR_WIFI_S, seconds);   // starved this long (the popup showed it for the last few)
    in.heapLargest = 30000;
    TEST_ASSERT_EQUAL(REPAIR_NONE, run(m, in, 60));
    TEST_ASSERT_FALSE(m.isActive(WIFI_STARVED));
}

void test_counts_matter_only_when_they_grow(void){
    Monitor m = fresh();
    Inputs in;
    in.sdErrors = 2;          // before the monitor started: no news
    in.blackboxDropped = 100;
    in.overruns = 1;          // the boot's busy tick
    run(m, in, 5);
    TEST_ASSERT_EQUAL_UINT32(0, m.active());
    in.sdErrors = 3;
    in.blackboxDropped = 120;
    run(m, in, 1);
    TEST_ASSERT_TRUE(m.isActive(SD_ERRORS));
    TEST_ASSERT_TRUE(m.isActive(BLACKBOX_DROPPING));
    run(m, in, RECENT_S + CLEAR_S);
    TEST_ASSERT_FALSE(m.isActive(SD_ERRORS));
    TEST_ASSERT_FALSE(m.isActive(BLACKBOX_DROPPING));
}

void test_overruns_need_a_few_within_the_window(void){
    Monitor m = fresh();
    Inputs in;
    run(m, in, 20);
    in.overruns = 2;
    run(m, in, 5);
    TEST_ASSERT_FALSE(m.isActive(OVERRUNS));   // two in a while: busy ticks
    in.overruns = 4;
    run(m, in, 1);
    TEST_ASSERT_TRUE(m.isActive(OVERRUNS));    // 4 in the last 10 s
    char line[32];
    m.describe(OVERRUNS, line, sizeof(line));
    TEST_ASSERT_EQUAL_STRING("SLOW TICKS 4/10s", line);
    run(m, in, RECENT_S + CLEAR_S);
    TEST_ASSERT_FALSE(m.isActive(OVERRUNS));
}

void test_imu_failed_calibration_only_without_a_level(void){
    Monitor m = fresh();
    Inputs in;
    in.imuCalFailed = true;   // a calibration failed, the stored level still holds
    run(m, in, 30);
    TEST_ASSERT_FALSE(m.isActive(IMU));
    in.imuLevelled = false;
    run(m, in, 30);
    TEST_ASSERT_TRUE(m.isActive(IMU));
    in.imuFound = false;
    run(m, in, 1);
    char line[32];
    m.describe(IMU, line, sizeof(line));
    TEST_ASSERT_EQUAL_STRING("IMU NOT FOUND", line);
}

void test_restart_reason_shows_for_a_while(void){
    Monitor m = fresh(RESTART_NO_MEMORY);
    Inputs in;
    run(m, in, 1);
    TEST_ASSERT_TRUE(m.isActive(RESTARTED));
    TEST_ASSERT_TRUE(m.takeAppeared());
    char line[32];
    m.describe(RESTARTED, line, sizeof(line));
    TEST_ASSERT_EQUAL_STRING("RESTARTED: NO MEMORY", line);
    run(m, in, RESTARTED_S + CLEAR_S);
    TEST_ASSERT_FALSE(m.isActive(RESTARTED));
}

void test_immediate_problems_and_the_lines_fit(void){
    Monitor m = fresh(RESTART_BROWNOUT);
    Inputs in;
    in.heapFree = 1000;
    in.heapLargest = 900;
    in.apRunning = false;
    in.sdAvailable = false;
    in.sdErrors = 0;
    in.imuFound = false;
    in.batteryLow = true;
    in.batteryVolts = 6.61f;
    in.controllerLost = true;
    in.servosOff = true;
    run(m, in, 1);
    TEST_ASSERT_TRUE(m.isActive(SD_MISSING));
    TEST_ASSERT_TRUE(m.isActive(CONTROLLER_LOST));
    TEST_ASSERT_TRUE(m.isActive(SERVOS_OFF));
    for(int i = 0; i < 15; i++){   // the counts keep growing (the longest onset is 10 s)
        in.sdErrors += 9999;
        in.blackboxDropped += 9999;
        in.overruns += 9999;
        m.update(in);
    }
    TEST_ASSERT_EQUAL(PROBLEM_COUNT, m.count());
    for(int p = 0; p < PROBLEM_COUNT; p++){
        char line[64];
        m.describe((Problem)p, line, sizeof(line));
        TEST_ASSERT_TRUE_MESSAGE(strlen(line) <= 21, line);   // the OLED's width in 6 px characters
        TEST_ASSERT_NOT_EQUAL(0, strcmp(code((Problem)p), "?"));
    }
}

int main(int, char**){
    UNITY_BEGIN();
    RUN_TEST(test_healthy_robot_has_no_problems);
    RUN_TEST(test_low_memory_after_its_onset_then_clears);
    RUN_TEST(test_starved_wifi_repairs_only_in_the_menu);
    RUN_TEST(test_wifi_restart_that_helped_asks_no_board_restart);
    RUN_TEST(test_counts_matter_only_when_they_grow);
    RUN_TEST(test_overruns_need_a_few_within_the_window);
    RUN_TEST(test_imu_failed_calibration_only_without_a_level);
    RUN_TEST(test_restart_reason_shows_for_a_while);
    RUN_TEST(test_immediate_problems_and_the_lines_fit);
    return UNITY_END();
}
