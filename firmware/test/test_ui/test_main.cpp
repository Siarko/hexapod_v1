#include <unity.h>
#include "../ui_test_canvas.h"

using namespace Ui;

void setUp(void){}
void tearDown(void){}

void test_canvas_draws_with_the_robots_font(void){
    TestDisplay d;
    d.get().font(FONT_TEXT);
    TEST_ASSERT_EQUAL(12, d.get().text(0, 9, "Hi"));
    TEST_ASSERT_EQUAL_STRING(
        "#...#...#.....\n"
        "#...#.........\n"
        "#...#..##.....\n"
        "#####...#.....\n"
        "#...#...#.....\n"
        "#...#...#.....\n"
        "#...#..###....\n", d.ascii(0, 2, 13, 8).c_str());
}

int main(int, char**){
    UNITY_BEGIN();
    RUN_TEST(test_canvas_draws_with_the_robots_font);
    return UNITY_END();
}
