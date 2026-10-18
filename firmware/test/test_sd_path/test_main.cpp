#include <unity.h>
#include <string>

#include "../../src/web/sdPath.h"

using SdPath::isSafe;

void setUp(void){}
void tearDown(void){}

void test_valid_paths(void){
    TEST_ASSERT_TRUE(isSafe("/"));
    TEST_ASSERT_TRUE(isSafe("/index.html"));
    TEST_ASSERT_TRUE(isSafe("/js/app.min.js"));
    TEST_ASSERT_TRUE(isSafe("/.hidden"));
    TEST_ASSERT_TRUE(isSafe("/a/...b"));
}

void test_relative_or_empty_paths_are_rejected(void){
    TEST_ASSERT_FALSE(isSafe(nullptr));
    TEST_ASSERT_FALSE(isSafe(""));
    TEST_ASSERT_FALSE(isSafe("index.html"));
}

void test_dot_segments_are_rejected(void){
    TEST_ASSERT_FALSE(isSafe("/.."));
    TEST_ASSERT_FALSE(isSafe("/a/../b"));
    TEST_ASSERT_FALSE(isSafe("/a/./b"));
    TEST_ASSERT_FALSE(isSafe("/a/."));
}

void test_malformed_paths_are_rejected(void){
    TEST_ASSERT_FALSE(isSafe("//a"));
    TEST_ASSERT_FALSE(isSafe("/a//b"));
    TEST_ASSERT_FALSE(isSafe("/a/"));
    TEST_ASSERT_FALSE(isSafe("/a\\b"));
    TEST_ASSERT_FALSE(isSafe("/a\nb"));
}

void test_length_limit(void){
    std::string path = "/" + std::string(SdPath::MAX_LENGTH - 1, 'a');
    TEST_ASSERT_TRUE(isSafe(path.c_str()));
    path += "a";
    TEST_ASSERT_FALSE(isSafe(path.c_str()));
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_valid_paths);
    RUN_TEST(test_relative_or_empty_paths_are_rejected);
    RUN_TEST(test_dot_segments_are_rejected);
    RUN_TEST(test_malformed_paths_are_rejected);
    RUN_TEST(test_length_limit);
    return UNITY_END();
}
