#include <unity.h>

#include "../../src/gamepad/padReports.h"
#include "../../src/gamepad/padMapping.h"

using namespace Pad;

void setUp(void){}
void tearDown(void){}

static void put16(uint8_t* p, uint16_t v){
    p[0] = v & 0xFF;
    p[1] = v >> 8;
}

/** An Xbox report 1: sticks / triggers raw, the hat, the button bytes 13 / 14 */
static void xbox(uint8_t* d, uint16_t lx, uint16_t ly, uint16_t rx, uint16_t ry, uint16_t lt, uint16_t rt, uint8_t hat,
                 uint8_t main, uint8_t centre){
    memset(d, 0, 16);
    put16(d + 0, lx);
    put16(d + 2, ly);
    put16(d + 4, rx);
    put16(d + 6, ry);
    put16(d + 8, lt);
    put16(d + 10, rt);
    d[12] = hat;
    d[13] = main;
    d[14] = centre;
}

void test_axis_scaling_and_dead_zone(void){
    TEST_ASSERT_EQUAL(0, axis(32768, 0, 65535));
    TEST_ASSERT_EQUAL(0, axis(32768 + 3000, 0, 65535));    // 9 %: inside the dead zone
    TEST_ASSERT_EQUAL(100, axis(65535, 0, 65535));
    TEST_ASSERT_EQUAL(-100, axis(0, 0, 65535));
    TEST_ASSERT_EQUAL(1, axis(32768 + 3277, 0, 65535));    // just out of it: 1, not 10
    TEST_ASSERT_EQUAL(-100, axis(-32768, -32768, 32767));
    TEST_ASSERT_EQUAL(100, axis(32767, -32768, 32767));
    TEST_ASSERT_EQUAL(0, axis(0, -32768, 32767));
    int half = axis(32768 + 16384, 0, 65535);
    TEST_ASSERT_INT_WITHIN(1, 45, half);                   // 50 % deflection, the dead zone taken off
    TEST_ASSERT_EQUAL(100, trigger(1023, 1023));
    TEST_ASSERT_EQUAL(0, trigger(-5, 1023));
}

void test_xbox_report(void){
    uint8_t d[16];
    // left stick full up, right stick full right, LT pressed, d-pad up-right, A + RB, Menu
    xbox(d, 32768, 0, 65535, 32768, 1023, 0, 2, 0x01 | 0x80, 0x08);
    State s;
    TEST_ASSERT_TRUE(parseXbox(d, sizeof(d), s));
    TEST_ASSERT_EQUAL(0, s.lx);
    TEST_ASSERT_EQUAL(100, s.ly);          // up = +
    TEST_ASSERT_EQUAL(100, s.rx);
    TEST_ASSERT_EQUAL(0, s.ry);
    TEST_ASSERT_EQUAL(100, s.lt);
    TEST_ASSERT_EQUAL(0, s.rt);
    TEST_ASSERT_EQUAL_HEX32(BTN_A | BTN_RB | BTN_MENU | BTN_UP | BTN_RIGHT, s.buttons);
    xbox(d, 32768, 65535, 32768, 32768, 0, 0, 7, 0x02 | 0x08 | 0x10 | 0x40, 0x04 | 0x10 | 0x20 | 0x40);
    TEST_ASSERT_TRUE(parseXbox(d, 15, s));   // without the Share byte
    TEST_ASSERT_EQUAL(-100, s.ly);
    TEST_ASSERT_EQUAL_HEX32(BTN_B | BTN_X | BTN_Y | BTN_LB | BTN_VIEW | BTN_HOME | BTN_L3 | BTN_R3 | BTN_LEFT, s.buttons);
    TEST_ASSERT_FALSE(parseXbox(d, 14, s));
}

void test_steam_report(void){
    uint8_t d[46] = {};
    d[0] = 7;   // seq
    uint32_t raw = (1u << 0) | (1u << 6) | (1u << 9) | (1u << 13) | (1u << 14) | (1u << 16) | (1u << 19);
    d[1] = raw & 0xFF; d[2] = (raw >> 8) & 0xFF; d[3] = (raw >> 16) & 0xFF; d[4] = raw >> 24;
    put16(d + 5, 32767);              // left trigger full
    put16(d + 9, (uint16_t)-32768);   // left stick full left
    put16(d + 11, 32767);             // left stick full up (+ = up)
    put16(d + 15, (uint16_t)-32768);  // right stick full down
    State s;
    TEST_ASSERT_TRUE(parseSteam(d, sizeof(d), s));
    TEST_ASSERT_EQUAL(100, s.lt);
    TEST_ASSERT_EQUAL(-100, s.lx);
    TEST_ASSERT_EQUAL(100, s.ly);
    TEST_ASSERT_EQUAL(0, s.rx);
    TEST_ASSERT_EQUAL(-100, s.ry);
    TEST_ASSERT_EQUAL_HEX32(BTN_A | BTN_VIEW | BTN_RB | BTN_UP | BTN_MENU | BTN_HOME | BTN_LB, s.buttons);
    TEST_ASSERT_FALSE(parseSteam(d, 16, s));
}

void test_kinds_and_lizard_off(void){
    TEST_ASSERT_EQUAL(KIND_XBOX, kindOfVendor(0x045E));
    TEST_ASSERT_EQUAL(KIND_STEAM, kindOfVendor(0x28DE));
    TEST_ASSERT_EQUAL(KIND_UNKNOWN, kindOfVendor(0x1234));
    TEST_ASSERT_EQUAL(KIND_XBOX, kindOfName("Xbox Wireless Controller"));
    TEST_ASSERT_EQUAL(KIND_STEAM, kindOfName("Steam Controller"));
    TEST_ASSERT_EQUAL(0x45, reportIdOf(KIND_STEAM));
    TEST_ASSERT_EQUAL(1, reportIdOf(KIND_XBOX));
    uint8_t f[STEAM_FEATURE_BYTES];
    steamLizardOff(f);
    TEST_ASSERT_EQUAL_HEX8(0x87, f[0]);
    TEST_ASSERT_EQUAL(3, f[1]);
    TEST_ASSERT_EQUAL(9, f[2]);
    TEST_ASSERT_EQUAL(0, f[3]);
    TEST_ASSERT_EQUAL(0, f[4]);
}

static Robot walking(bool up = false, bool quadruped = false){
    Robot r;
    r.mode = BoardMode::WALK;
    r.up = up;
    r.quadruped = quadruped;
    return r;
}

static State press(uint32_t buttons){
    State s;
    s.buttons = buttons;
    return s;
}

void test_nothing_sent_outside_walk_mode(void){
    Mapper m;
    m.connected();
    Robot menu;
    State s;
    s.ly = 80;
    Output o = m.update(s, menu, 100);
    TEST_ASSERT_FALSE(o.send);
    TEST_ASSERT_FALSE(o.modeWanted);
}

void test_stand_up_and_walk(void){
    Mapper m;
    m.connected();
    State sticks;
    sticks.ly = 70;
    sticks.lx = -20;
    sticks.rx = 30;
    Output o = m.update(sticks, walking(), 0);
    TEST_ASSERT_TRUE(o.send);
    TEST_ASSERT_FALSE(o.command.active);
    TEST_ASSERT_EQUAL(0, o.command.leftY);    // lying: the sticks send nothing
    m.update(press(BTN_A), walking(), 20);
    o = m.update(sticks, walking(), 40);
    TEST_ASSERT_TRUE(o.command.active);
    TEST_ASSERT_EQUAL(70, o.command.leftY);
    TEST_ASSERT_EQUAL(-20, o.command.leftX);
    TEST_ASSERT_EQUAL(30, o.command.rightX);
    TEST_ASSERT_EQUAL(Mapper::SPEED_DEFAULT, o.command.maxSpeed);
    TEST_ASSERT_EQUAL(Mapper::STEP_DEFAULT, o.command.stepHeight);
    TEST_ASSERT_EQUAL(40u, o.command.receivedMs);
    // held A: one toggle only
    m.update(press(BTN_A), walking(true), 60);
    o = m.update(press(BTN_A), walking(true), 80);
    TEST_ASSERT_FALSE(o.command.active);
}

void test_toggles_and_sliders(void){
    Mapper m;
    m.connected();
    m.update(State(), walking(), 0);
    m.update(press(BTN_Y | BTN_X), walking(), 10);
    m.update(State(), walking(), 20);
    m.update(press(BTN_UP), walking(), 30);
    m.update(State(), walking(), 40);
    m.update(press(BTN_UP), walking(), 50);
    m.update(State(), walking(), 60);
    m.update(press(BTN_LEFT), walking(), 70);
    Output o = m.update(State(), walking(), 80);
    TEST_ASSERT_TRUE(o.command.tilt);
    TEST_ASSERT_TRUE(o.command.level);
    TEST_ASSERT_EQUAL(120, o.command.maxSpeed);
    TEST_ASSERT_EQUAL(10, o.command.stepHeight);
    for(int i = 0; i < 10; i++){
        m.update(press(BTN_UP), walking(), 100 + 20 * i);
        m.update(State(), walking(), 110 + 20 * i);
    }
    TEST_ASSERT_EQUAL(Mapper::SPEED_MAX, m.getSpeed());
}

void test_dance_only_on_four_legs(void){
    Mapper m;
    m.connected();
    m.update(State(), walking(true), 0);
    m.update(press(BTN_VIEW), walking(true), 10);
    TEST_ASSERT_FALSE(m.isDancing());          // on six legs: no dance
    m.update(press(BTN_B), walking(true), 20);
    TEST_ASSERT_TRUE(m.isQuadruped());
    m.update(State(), walking(true, true), 30);
    m.update(press(BTN_VIEW), walking(true, true), 40);
    TEST_ASSERT_TRUE(m.isDancing());
    m.update(press(BTN_RIGHT), walking(true, true), 50);   // dancing: the d-pad's sides are the tempo
    Output o = m.update(State(), walking(true, true), 60);
    TEST_ASSERT_EQUAL(Mapper::TEMPO_DEFAULT + Mapper::TEMPO_STEP, o.command.tempo);
    TEST_ASSERT_EQUAL(Mapper::STEP_DEFAULT, o.command.stepHeight);
    TEST_ASSERT_TRUE(o.command.dance);
    m.update(press(BTN_B), walking(true, true), 70);        // 6 LEGS: the dance stops
    TEST_ASSERT_FALSE(m.isDancing());
}

void test_walk_mode_takes_the_posture_over(void){
    Mapper m;
    m.connected();
    Robot menu;
    m.update(State(), menu, 0);
    Output o = m.update(State(), walking(true, true), 20);   // walk mode started, the robot already up on four
    TEST_ASSERT_TRUE(o.command.active);
    TEST_ASSERT_TRUE(o.command.quadruped);
}

void test_menu_held_switches_the_mode(void){
    Mapper m;
    m.connected();
    Robot menu;
    m.update(State(), menu, 50);
    TEST_ASSERT_FALSE(m.update(press(BTN_MENU), menu, 100).modeWanted);
    TEST_ASSERT_FALSE(m.update(press(BTN_MENU), menu, 100 + Mapper::HOLD_MS - 1).modeWanted);
    Output o = m.update(press(BTN_MENU), menu, 100 + Mapper::HOLD_MS);
    TEST_ASSERT_TRUE(o.modeWanted);
    TEST_ASSERT_EQUAL(BoardMode::WALK, o.mode);
    TEST_ASSERT_FALSE(m.update(press(BTN_MENU), menu, 5000).modeWanted);   // once per hold
    m.update(State(), walking(), 5100);
    m.update(press(BTN_MENU), walking(), 6000);
    o = m.update(press(BTN_MENU), walking(), 7000);
    TEST_ASSERT_TRUE(o.modeWanted);
    TEST_ASSERT_EQUAL(BoardMode::MENU, o.mode);
}

void test_buttons_down_at_connect_wait_for_release(void){
    Mapper m;
    m.connected();
    m.update(press(BTN_A | BTN_MENU), walking(), 0);
    Output o = m.update(press(BTN_A | BTN_MENU), walking(), 2000);
    TEST_ASSERT_FALSE(o.command.active);
    TEST_ASSERT_FALSE(o.modeWanted);
}

void test_source_values(void){
    State s;
    s.lx = -60;
    s.ly = 40;
    s.lt = 70;
    s.buttons = BTN_B;
    TEST_ASSERT_EQUAL(0, sourceValue(s, SRC_LX_POS));
    TEST_ASSERT_EQUAL(60, sourceValue(s, SRC_LX_NEG));
    TEST_ASSERT_EQUAL(40, sourceValue(s, SRC_LY_POS));
    TEST_ASSERT_EQUAL(0, sourceValue(s, SRC_LY_NEG));
    TEST_ASSERT_EQUAL(70, sourceValue(s, SRC_LT));
    TEST_ASSERT_EQUAL(100, sourceValue(s, buttonSource(1)));
    TEST_ASSERT_EQUAL(0, sourceValue(s, buttonSource(0)));
    TEST_ASSERT_EQUAL(0, sourceValue(s, SRC_NONE));
    TEST_ASSERT_EQUAL(SRC_RY_NEG, oppositeHalf(SRC_RY_POS));
    TEST_ASSERT_EQUAL(SRC_LX_POS, oppositeHalf(SRC_LX_NEG));
    TEST_ASSERT_EQUAL(SRC_NONE, oppositeHalf(SRC_LT));
    TEST_ASSERT_EQUAL_STRING("Up", sourceName(buttonSource(10)));
    TEST_ASSERT_EQUAL_STRING("RY-", sourceName(SRC_RY_NEG));
    TEST_ASSERT_EQUAL_STRING("-", sourceName(SRC_NONE));
}

void test_binding_takes_the_source_and_texts(void){
    Bindings b = defaultBindings();
    char text[24];
    bindingText(b, 0, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("LY", text);
    bindingText(b, 4, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("Up/Down", text);
    bindingText(b, 6, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("A", text);
    // A onto Level: taken from Stand / lie
    TEST_ASSERT_EQUAL(SLOT_STAND, bind(b, SLOT_LEVEL, buttonSource(0)));
    TEST_ASSERT_EQUAL(SRC_NONE, b.slot[SLOT_STAND]);
    TEST_ASSERT_EQUAL(6, actionOfSlot(SLOT_STAND));
    bindingText(b, 6, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("-", text);
    // the walk axis the other way round
    bind(b, SLOT_WALK_FORWARD, SRC_LY_NEG);
    bind(b, SLOT_WALK_BACK, SRC_LY_POS);
    bindingText(b, 0, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("LY inv", text);
    TEST_ASSERT_EQUAL(-1, bind(b, SLOT_WALK_BACK, SRC_LY_POS));   // already there: nothing taken
}

void test_walking_on_buttons_and_triggers(void){
    Mapper m;
    Bindings b = defaultBindings();
    bind(b, SLOT_WALK_FORWARD, SRC_RT);
    bind(b, SLOT_WALK_BACK, SRC_LT);
    bind(b, SLOT_TURN_RIGHT, buttonSource(5));   // RB
    bind(b, SLOT_TURN_LEFT, buttonSource(4));    // LB
    m.setBindings(b);
    m.update(State(), walking(true), 0);
    State s;
    s.rt = 80;
    s.lt = 30;
    s.ly = 100;                                  // the stick: no longer walking
    s.buttons = BTN_LB;
    Output o = m.update(s, walking(true), 20);
    TEST_ASSERT_EQUAL(50, o.command.leftY);
    TEST_ASSERT_EQUAL(-100, o.command.leftX);
}

void test_trigger_as_a_press_with_hysteresis(void){
    Mapper m;
    Bindings b = defaultBindings();
    bind(b, SLOT_STAND, SRC_RT);
    m.setBindings(b);
    m.update(State(), walking(), 0);
    State s;
    s.rt = 49;
    TEST_ASSERT_FALSE(m.update(s, walking(), 20).command.active);
    s.rt = 55;
    TEST_ASSERT_TRUE(m.update(s, walking(), 40).command.active);
    s.rt = 40;                                   // not released yet (> 30)
    m.update(s, walking(true), 60);
    s.rt = 60;
    TEST_ASSERT_TRUE(m.update(s, walking(true), 80).command.active);
    s.rt = 10;
    m.update(s, walking(true), 100);
    s.rt = 90;                                   // released and pressed again: lies down
    TEST_ASSERT_FALSE(m.update(s, walking(true), 120).command.active);
    // A is no longer Stand / lie
    m.update(press(BTN_A), walking(), 140);
    TEST_ASSERT_FALSE(m.update(State(), walking(), 160).command.active);
}

int main(int, char**){
    UNITY_BEGIN();
    RUN_TEST(test_axis_scaling_and_dead_zone);
    RUN_TEST(test_xbox_report);
    RUN_TEST(test_steam_report);
    RUN_TEST(test_kinds_and_lizard_off);
    RUN_TEST(test_nothing_sent_outside_walk_mode);
    RUN_TEST(test_stand_up_and_walk);
    RUN_TEST(test_toggles_and_sliders);
    RUN_TEST(test_dance_only_on_four_legs);
    RUN_TEST(test_walk_mode_takes_the_posture_over);
    RUN_TEST(test_menu_held_switches_the_mode);
    RUN_TEST(test_buttons_down_at_connect_wait_for_release);
    RUN_TEST(test_source_values);
    RUN_TEST(test_binding_takes_the_source_and_texts);
    RUN_TEST(test_walking_on_buttons_and_triggers);
    RUN_TEST(test_trigger_as_a_press_with_hysteresis);
    return UNITY_END();
}
