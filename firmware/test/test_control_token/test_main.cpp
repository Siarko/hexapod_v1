#include <unity.h>

#include "../../src/web/controlToken.h"

static const uint32_t PHONE = 1, SIMULATOR = 2, SERIAL_CLIENT = 0x80000000u;

void setUp(void){}
void tearDown(void){}

void test_free_at_start(void){
    ControlToken token;
    TEST_ASSERT_EQUAL(-1, token.viewFor(PHONE));
    TEST_ASSERT_FALSE(token.isOwner(PHONE));
    TEST_ASSERT_FALSE(token.isOwner(0));
}

void test_a_command_takes_a_free_token(void){
    ControlToken token;
    TEST_ASSERT_TRUE(token.takeIfFree(PHONE));
    TEST_ASSERT_TRUE(token.isOwner(PHONE));
    TEST_ASSERT_EQUAL(1, token.viewFor(PHONE));
    TEST_ASSERT_EQUAL(0, token.viewFor(SIMULATOR));
    TEST_ASSERT_TRUE(token.takeIfFree(PHONE));   // the holder's next commands
}

void test_a_command_does_not_take_a_held_token(void){
    ControlToken token;
    token.takeIfFree(SERIAL_CLIENT);
    TEST_ASSERT_FALSE(token.takeIfFree(PHONE));
    TEST_ASSERT_TRUE(token.isOwner(SERIAL_CLIENT));
}

void test_take_control_takes_it_from_the_holder(void){
    ControlToken token;
    token.takeIfFree(PHONE);
    token.take(SIMULATOR);
    TEST_ASSERT_TRUE(token.isOwner(SIMULATOR));
    TEST_ASSERT_EQUAL(0, token.viewFor(PHONE));
}

void test_only_the_holder_releases_it(void){
    ControlToken token;
    token.takeIfFree(PHONE);
    TEST_ASSERT_FALSE(token.release(SIMULATOR));   // tokenFree / disconnect of another client
    TEST_ASSERT_TRUE(token.isOwner(PHONE));
    TEST_ASSERT_TRUE(token.release(PHONE));
    TEST_ASSERT_EQUAL(-1, token.viewFor(PHONE));
    TEST_ASSERT_FALSE(token.release(PHONE));       // already free
    TEST_ASSERT_FALSE(token.release(0));
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_free_at_start);
    RUN_TEST(test_a_command_takes_a_free_token);
    RUN_TEST(test_a_command_does_not_take_a_held_token);
    RUN_TEST(test_take_control_takes_it_from_the_holder);
    RUN_TEST(test_only_the_holder_releases_it);
    return UNITY_END();
}
