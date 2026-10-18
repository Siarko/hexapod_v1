#include <unity.h>

#include "../../src/control/command.h"

using namespace Control;

void setUp(void){}
void tearDown(void){}

void test_packet_axes_are_clamped(void){
    Command command = fromPacket(250, -101, 100, -100, 1234);
    TEST_ASSERT_EQUAL(AXIS_MAX, command.leftX);
    TEST_ASSERT_EQUAL(-AXIS_MAX, command.leftY);
    TEST_ASSERT_EQUAL(100, command.rightX);
    TEST_ASSERT_EQUAL(-100, command.rightY);
    TEST_ASSERT_EQUAL(1234, command.receivedMs);
}

void test_fresh_command_is_in_effect(void){
    Command latest = fromPacket(10, 20, 30, 40, 1000);
    Command command = effective(&latest, 1000 + TIMEOUT_MS - 1);
    TEST_ASSERT_EQUAL(10, command.leftX);
    TEST_ASSERT_EQUAL(40, command.rightY);
}

void test_stale_command_falls_back_to_neutral(void){
    Command latest = fromPacket(10, 20, 30, 40, 1000);
    TEST_ASSERT_FALSE(isFresh(latest, 1000 + TIMEOUT_MS));
    Command command = effective(&latest, 1000 + TIMEOUT_MS);
    TEST_ASSERT_EQUAL(0, command.leftX);
    TEST_ASSERT_EQUAL(0, command.leftY);
    TEST_ASSERT_EQUAL(0, command.rightX);
    TEST_ASSERT_EQUAL(0, command.rightY);
}

void test_no_command_yet_is_neutral(void){
    Command command = effective(nullptr, 5000);
    TEST_ASSERT_EQUAL(0, command.leftX);
    TEST_ASSERT_EQUAL(0, command.rightY);
}

void test_freshness_survives_millis_wrap(void){
    Command latest = fromPacket(1, 1, 1, 1, 0xFFFFFF00u);
    TEST_ASSERT_TRUE(isFresh(latest, 0x00000010u));
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_packet_axes_are_clamped);
    RUN_TEST(test_fresh_command_is_in_effect);
    RUN_TEST(test_stale_command_falls_back_to_neutral);
    RUN_TEST(test_no_command_yet_is_neutral);
    RUN_TEST(test_freshness_survives_millis_wrap);
    return UNITY_END();
}
