#include <unity.h>
#include <stdio.h>
#include <string.h>
#include <set>
#include "../ui_test_canvas.h"
#include "../../src/ui/screenStack.h"
#include "../../src/ui/listScreen.h"
#include "../../src/ui/textScreen.h"
#include "../../src/ui/dialog.h"
#include "../../src/ui/busyScreen.h"
#include "../../src/ui/keyboard.h"
#include "../../src/ui/framePieces.h"
#include "../../src/ui/screenSaver.h"

using namespace Ui;
using Buttons::UP;
using Buttons::DOWN;
using Buttons::LEFT;
using Buttons::RIGHT;
using Buttons::PRESS;

void setUp(void){}
void tearDown(void){}

/** HEXAPOD_UI_PRINT=1 pio test -e native -f test_ui -v: the screens as ASCII art */
static void show(TestDisplay& d, const char* name){
    if(getenv("HEXAPOD_UI_PRINT") != nullptr){
        printf("--- %s\n%s", name, d.ascii().c_str());
    }
}

/** A screen that only counts what happens to it */
class Probe : public Screen{
public:
    int shown = 0;
    int buttons = 0;
    Result next = Result::none();
    bool overlay = false;
    Result onButton(Button, uint32_t) override { buttons++; Result r = next; next = Result::none(); return r; }
    void draw(Canvas& c, uint32_t) override { if(!overlay){ c.clear(); } c.color(LIGHT); c.box(overlay ? 60 : 0, 0, 4, 4); }
    void onShow(uint32_t) override { shown++; }
    bool isOverlay() const override { return overlay; }
};

/** A list of every row kind with values the test can watch */
class Rows : public ListScreen{
public:
    int count = 6;
    bool on = false;
    int number = 5;
    int kept = 0;
    int activated = -1;
    char name[34] = "H2S_HEX";
    Probe sub;
    const char* title() override { return "Settings>Wi-Fi"; }
    int rowCount() override { return count; }
    void row(int i, Row& r) override {
        static const char* LABELS[] = {"Hotspot", "Enabled", "Channel", "Name", "Password", "Apply", "Info", "Extra"};
        static const RowKind KINDS[] = {ROW_SUBMENU, ROW_CHECKBOX, ROW_NUMBER, ROW_TEXT, ROW_SECRET, ROW_ACTION, ROW_INFO, ROW_INFO};
        r.label = LABELS[i % 8];
        r.kind = KINDS[i % 8];
        r.checked = on;
        if(r.kind == ROW_NUMBER){
            snprintf(r.value, sizeof(r.value), "%d", number);
        }else if(r.kind == ROW_TEXT || r.kind == ROW_SECRET){
            snprintf(r.value, sizeof(r.value), "%s", name);
        }
    }
    Result activate(int i, uint32_t) override { activated = i; return i == 0 ? Result::push(&sub) : Result::none(); }
    void toggle(int) override { on = !on; }
    void adjust(int, int d) override { number += d; }
    void editStarted(int) override { kept = number; }
    void editEnded(int, bool keep) override { if(!keep){ number = kept; } }
};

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

void test_stack_push_back_root_and_the_root_stays(void){
    ScreenStack stack;
    Probe root, a, b;
    stack.reset(&root, 0);
    TEST_ASSERT_EQUAL(1, root.shown);
    root.next = Result::push(&a);
    stack.onButton(PRESS, 0);
    TEST_ASSERT_EQUAL_PTR(&a, stack.top());
    a.next = Result::push(&b);
    stack.onButton(PRESS, 0);
    TEST_ASSERT_EQUAL(3, stack.depth());
    b.next = Result::back();
    stack.onButton(LEFT, 0);
    TEST_ASSERT_EQUAL_PTR(&a, stack.top());
    TEST_ASSERT_EQUAL(2, a.shown);   // pushed, then uncovered
    a.next = Result::root();
    stack.onButton(LEFT, 0);
    TEST_ASSERT_EQUAL_PTR(&root, stack.top());
    root.next = Result::back();
    stack.onButton(LEFT, 0);
    TEST_ASSERT_EQUAL_PTR(&root, stack.top());   // never closed
}

void test_stack_replace_and_overlay_drawing(void){
    ScreenStack stack;
    Probe root, busy, results, dialog;
    dialog.overlay = true;
    stack.reset(&root, 0);
    stack.apply(Result::push(&busy), 0);
    stack.apply(Result::replace(&results), 0);
    TEST_ASSERT_EQUAL(2, stack.depth());
    TEST_ASSERT_EQUAL_PTR(&results, stack.top());
    stack.apply(Result::push(&dialog), 0);
    TestDisplay d;
    stack.draw(d.get(), 0);
    TEST_ASSERT_TRUE(d.lit(0, 0));    // the screen below the dialog
    TEST_ASSERT_TRUE(d.lit(60, 0));   // the dialog
}

void test_toast_shows_then_goes(void){
    ScreenStack stack;
    Probe root;
    stack.reset(&root, 0);
    root.next = Result::none().toast("Saved");
    stack.onButton(PRESS, 100);
    TEST_ASSERT_EQUAL_STRING("Saved", stack.toastShown());
    TestDisplay d;
    stack.draw(d.get(), 200);
    show(d, "toast");
    TEST_ASSERT_TRUE(d.count(40, 38, 90, 51) > 100);
    stack.update(100 + ScreenStack::TOAST_MS);
    TEST_ASSERT_EQUAL_STRING("", stack.toastShown());
}

void test_list_moves_with_wrap_and_scrolls(void){
    Rows list;
    list.count = 8;
    list.onShow(0);
    list.onButton(UP, 0);
    TEST_ASSERT_EQUAL(7, list.selected());
    list.onButton(DOWN, 0);
    TEST_ASSERT_EQUAL(0, list.selected());
    TestDisplay d;
    list.select(5);
    list.draw(d.get(), 0);
    show(d, "list scrolled to row 5");
    // the scrollbar: the track at the right edge, the thumb half of it (4 of 8 rows), half way down (2 of 4)
    TEST_ASSERT_TRUE(d.lit(126, 14));
    TEST_ASSERT_FALSE(d.lit(125, 24));
    TEST_ASSERT_EQUAL(24 * 3, d.count(125, 13, 127, 60) - (48 - 24));
    // row 5 is the last visible one: inverted (lit background)
    TEST_ASSERT_TRUE(d.count(0, 13 + 3 * 12, 120, 13 + 4 * 12 - 1) > 600);
}

void test_list_without_scrollbar_when_it_fits(void){
    Rows list;
    list.count = 3;
    list.onShow(0);
    TestDisplay d;
    list.draw(d.get(), 0);
    TEST_ASSERT_FALSE(d.lit(126, 40));
}

void test_list_row_kinds(void){
    Rows list;
    ScreenStack stack;
    stack.reset(&list, 0);
    // submenu: RIGHT and PRESS open it, LEFT returns
    stack.onButton(RIGHT, 0);
    TEST_ASSERT_EQUAL_PTR(&list.sub, stack.top());
    list.sub.next = Result::back();
    stack.onButton(LEFT, 0);
    TEST_ASSERT_EQUAL_PTR(&list, stack.top());
    TEST_ASSERT_FALSE(list.isRightFree());
    // checkbox
    stack.onButton(DOWN, 0);
    TEST_ASSERT_TRUE(list.isRightFree());
    stack.onButton(PRESS, 0);
    TEST_ASSERT_TRUE(list.on);
    // number: edited inline (UP / RIGHT +1, DOWN / LEFT -1), kept with PRESS, restored by holding PRESS
    stack.onButton(DOWN, 0);
    stack.onButton(PRESS, 0);
    TEST_ASSERT_EQUAL(2, list.editing());
    TEST_ASSERT_FALSE(list.isRightFree());
    stack.onButton(UP, 0);
    stack.onButton(UP, 0);
    TestDisplay d;
    list.draw(d.get(), 0);
    show(d, "list editing a number");
    stack.onButton(PRESS, 0);
    TEST_ASSERT_EQUAL(7, list.number);
    TEST_ASSERT_EQUAL(-1, list.editing());
    stack.onButton(PRESS, 0);
    TEST_ASSERT_EQUAL(Buttons::mask(UP) | Buttons::mask(DOWN) | Buttons::mask(LEFT) | Buttons::mask(RIGHT), list.repeatMask());
    TEST_ASSERT_TRUE(list.wantsLongPress());
    stack.onButton(RIGHT, 0);
    stack.onButton(RIGHT, 0);
    stack.onButton(LEFT, 0);   // changes the value, doesn't leave
    TEST_ASSERT_EQUAL(8, list.number);
    TEST_ASSERT_EQUAL_PTR(&list, stack.top());
    // holding PRESS: the cancel icon fills up left of the value (the row is inverted: dark pixels on light)
    TestDisplay before;
    list.draw(before.get(), 0);
    stack.setHold(0.05f);
    TestDisplay tooShort;
    list.draw(tooShort.get(), 0);
    TEST_ASSERT_EQUAL_STRING(before.ascii().c_str(), tooShort.ascii().c_str());
    stack.setHold(0.5f);
    TestDisplay half;
    list.draw(half.get(), 0);
    stack.setHold(1.0f);
    TestDisplay full;
    list.draw(full.get(), 0);
    show(half, "list, PRESS held half way");
    int rowTop = ListScreen::TOP + 2 * ListScreen::ROW_HEIGHT;
    int darkBefore = 128 * 12 - before.count(0, rowTop, 127, rowTop + 11);
    int darkHalf = 128 * 12 - half.count(0, rowTop, 127, rowTop + 11);
    int darkFull = 128 * 12 - full.count(0, rowTop, 127, rowTop + 11);
    TEST_ASSERT_TRUE(darkHalf > darkBefore + 20);
    TEST_ASSERT_TRUE(darkFull > darkHalf + 10);
    stack.onButton(Buttons::LONG_PRESS, 0);   // cancels the edit
    TEST_ASSERT_EQUAL(7, list.number);
    TEST_ASSERT_EQUAL(-1, list.editing());
    TEST_ASSERT_FALSE(list.wantsLongPress());
    TEST_ASSERT_EQUAL(Buttons::mask(UP) | Buttons::mask(DOWN), list.repeatMask());
    TEST_ASSERT_EQUAL_PTR(&list, stack.top());
    // text / secret / action: activate; info: nothing
    for(int i = 3; i <= 5; i++){
        list.select(i);
        stack.onButton(PRESS, 0);
        TEST_ASSERT_EQUAL(i, list.activated);
    }
    list.activated = -1;
    list.count = 7;
    list.select(6);
    stack.onButton(PRESS, 0);
    TEST_ASSERT_EQUAL(-1, list.activated);
}

void test_list_secret_never_shows_the_text(void){
    Rows list;
    strcpy(list.name, "WWWWWWWW");
    list.select(4);
    TestDisplay withSecret;
    list.draw(withSecret.get(), 0);
    strcpy(list.name, "iiiiiiii");
    TestDisplay other;
    list.draw(other.get(), 0);
    // the password row (the last of the 4 shown) the same whatever the text; the name row above shows its text
    int top = ListScreen::TOP + 3 * ListScreen::ROW_HEIGHT;
    TEST_ASSERT_EQUAL_STRING(withSecret.ascii(0, top, 127, top + 11).c_str(), other.ascii(0, top, 127, top + 11).c_str());
    int nameTop = ListScreen::TOP + 2 * ListScreen::ROW_HEIGHT;
    TEST_ASSERT_TRUE(withSecret.ascii(0, nameTop, 127, nameTop + 11) != other.ascii(0, nameTop, 127, nameTop + 11));
}

void test_fit_text_cuts_with_dots(void){
    TestDisplay d;
    d.get().font(FONT_TEXT);
    char out[40];
    fitText(d.get(), "short", 60, out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("short", out);
    fitText(d.get(), "a very long network name", 60, out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("a very...", out);
}

class Lines : public TextScreen{
public:
    const char* title() override { return "Info"; }
    int lineCount() override { return 8; }
    void line(int i, char* out, int size) override { snprintf(out, size, "line %d", i); }
};

void test_text_screen_scrolls_within_its_lines(void){
    Lines t;
    t.onShow(0);
    TestDisplay d;
    for(int i = 0; i < 10; i++){
        t.onButton(DOWN, 0);
    }
    t.draw(d.get(), 0);
    show(d, "text screen at its end");
    TestDisplay last;
    last.get().font(FONT_TEXT);
    last.get().text(0, 62, "line 7");
    TEST_ASSERT_EQUAL_STRING(last.ascii(0, 53, 60, 63).c_str(), d.ascii(0, 53, 60, 63).c_str());
    TEST_ASSERT_EQUAL(Result::BACK, t.onButton(LEFT, 0).kind);
}

class Answers : public DialogListener{
public:
    int id = 0, choice = -2;
    void onDialog(int i, int c, uint32_t) override { id = i; choice = c; }
};

void test_dialog_answers_and_cancels(void){
    static const char* const OPTIONS[] = {"Discard", "Apply", "Stay"};
    Answers answers;
    Dialog dialog;
    Rows list;
    ScreenStack stack;
    stack.reset(&list, 0);
    dialog.setup(&answers, 4, "Apply Wi-Fi changes?", OPTIONS, 3);
    stack.apply(Result::push(&dialog), 0);
    stack.onButton(UP, 0);
    TestDisplay d;
    stack.draw(d.get(), 0);
    show(d, "dialog over a list");
    stack.onButton(PRESS, 0);
    TEST_ASSERT_EQUAL(4, answers.id);
    TEST_ASSERT_EQUAL(2, answers.choice);   // up from the first wraps to the last
    TEST_ASSERT_EQUAL_PTR(&list, stack.top());
    stack.apply(Result::push(&dialog), 0);
    stack.onButton(LEFT, 0);
    TEST_ASSERT_EQUAL(-1, answers.choice);
    TEST_ASSERT_EQUAL_PTR(&list, stack.top());
}

class Task : public BusyTask{
public:
    bool done = false, cancelled = false;
    Screen* results = nullptr;
    Result busyUpdate(int, uint32_t) override { return done ? Result::replace(results) : Result::none(); }
    void busyCancelled(int) override { cancelled = true; }
};

void test_busy_screen_waits_then_shows_the_results(void){
    Probe root, results;
    Task task;
    task.results = &results;
    BusyScreen busy;
    busy.setup(&task, 1, "Scanning...");
    ScreenStack stack;
    stack.reset(&root, 0);
    stack.apply(Result::push(&busy), 0);
    stack.update(10);
    TEST_ASSERT_EQUAL_PTR(&busy, stack.top());
    TestDisplay d;
    stack.draw(d.get(), 300);
    show(d, "busy");
    task.done = true;
    stack.update(20);
    TEST_ASSERT_EQUAL_PTR(&results, stack.top());
    TEST_ASSERT_EQUAL(2, stack.depth());
    stack.apply(Result::push(&busy), 0);
    stack.onButton(LEFT, 0);
    TEST_ASSERT_TRUE(task.cancelled);
    TEST_ASSERT_EQUAL_PTR(&results, stack.top());
}

class Typed : public TextListener{
public:
    char text[80] = "";
    int id = -1;
    const char* refuse = nullptr;
    void onText(int i, const char* t, uint32_t) override { id = i; strcpy(text, t); }
    const char* check(int, const char*) override { return refuse; }
};

/** Moves the keyboard's cursor to a grid key / function key and presses it */
static void typeKey(ScreenStack& stack, Keyboard& k, int row, int column){
    while(k.cursorRow() != row){
        stack.onButton(DOWN, 0);
    }
    while(k.cursorColumn() != column){
        stack.onButton(RIGHT, 0);
    }
    stack.onButton(PRESS, 0);
}

static void typeChar(ScreenStack& stack, Keyboard& k, char c){
    for(int layer = 0; layer < Keyboard::LAYERS; layer++){
        for(int r = 0; r < Keyboard::GRID_ROWS; r++){
            for(int col = 0; col < Keyboard::COLUMNS; col++){
                if(Keyboard::keyAt(layer, r, col) == c){
                    while(k.layer() != layer){
                        typeKey(stack, k, Keyboard::GRID_ROWS, Keyboard::KEY_LAYER);
                    }
                    typeKey(stack, k, r, col);
                    return;
                }
            }
        }
    }
    TEST_FAIL_MESSAGE("no key");
}

void test_keyboard_has_every_printable_character(void){
    std::set<char> keys = {' '};
    for(int layer = 0; layer < Keyboard::LAYERS; layer++){
        for(int r = 0; r < Keyboard::GRID_ROWS; r++){
            for(int c = 0; c < Keyboard::COLUMNS; c++){
                keys.insert(Keyboard::keyAt(layer, r, c));
            }
        }
    }
    for(char c = 32; c < 127; c++){
        char message[16];
        snprintf(message, sizeof(message), "missing '%c'", c);
        TEST_ASSERT_TRUE_MESSAGE(keys.count(c) == 1, message);
    }
    TEST_ASSERT_EQUAL(95, (int)keys.size());
}

void test_keyboard_navigation_wraps_and_remembers_the_column(void){
    Keyboard k;
    k.setup(nullptr, 0, "Name", "", 32, 0);
    k.onButton(LEFT, 0);
    TEST_ASSERT_EQUAL(9, k.cursorColumn());
    k.onButton(RIGHT, 0);
    TEST_ASSERT_EQUAL(0, k.cursorColumn());
    for(int i = 0; i < 7; i++){
        k.onButton(RIGHT, 0);
    }
    k.onButton(UP, 0);   // row 0 -> the function row
    TEST_ASSERT_EQUAL(Keyboard::GRID_ROWS, k.cursorRow());
    TEST_ASSERT_EQUAL(7 * Keyboard::FUNCTION_KEYS / Keyboard::COLUMNS, k.cursorColumn());
    k.onButton(RIGHT, 0);
    k.onButton(UP, 0);   // back to the bottom grid row, column 7
    TEST_ASSERT_EQUAL(Keyboard::GRID_ROWS - 1, k.cursorRow());
    TEST_ASSERT_EQUAL(7, k.cursorColumn());
    k.onButton(DOWN, 0);
    k.onButton(DOWN, 0);   // the function row -> the top grid row
    TEST_ASSERT_EQUAL(0, k.cursorRow());
    TEST_ASSERT_EQUAL(7, k.cursorColumn());
}

void test_keyboard_types_a_password_and_returns_it(void){
    Typed typed;
    Keyboard k;
    Rows list;
    ScreenStack stack;
    stack.reset(&list, 0);
    k.setup(&typed, 3, "Password", "", 63, 8);
    stack.apply(Result::push(&k), 0);
    const char* password = "Ab3 [x]~\"q";
    for(const char* p = password; *p; p++){
        bool lower = *p >= 'a' && *p <= 'z', upper = *p >= 'A' && *p <= 'Z';
        if(*p == ' '){
            typeKey(stack, k, Keyboard::GRID_ROWS, Keyboard::KEY_SPACE);
        }else if(lower || upper){
            int target = upper ? 1 : 0;
            while(k.layer() != target){
                typeKey(stack, k, Keyboard::GRID_ROWS, k.layer() > 1 ? Keyboard::KEY_LAYER : Keyboard::KEY_SHIFT);
            }
            int at = *p - (upper ? 'A' : 'a');
            typeKey(stack, k, at / Keyboard::COLUMNS, at % Keyboard::COLUMNS);
        }else{
            typeChar(stack, k, *p);
        }
    }
    TEST_ASSERT_EQUAL_STRING(password, k.text());
    TestDisplay d;
    stack.draw(d.get(), 0);
    show(d, "keyboard");
    typeKey(stack, k, Keyboard::GRID_ROWS, Keyboard::KEY_OK);
    TEST_ASSERT_EQUAL(3, typed.id);
    TEST_ASSERT_EQUAL_STRING(password, typed.text);
    TEST_ASSERT_EQUAL_PTR(&list, stack.top());
}

void test_keyboard_limits_and_cancel(void){
    Typed typed;
    Keyboard k;
    Rows list;
    ScreenStack stack;
    stack.reset(&list, 0);
    k.setup(&typed, 1, "Password", "abc", 4, 8);
    stack.apply(Result::push(&k), 0);
    stack.onButton(PRESS, 0);   // 'a'
    stack.onButton(PRESS, 0);   // over the max length
    TEST_ASSERT_EQUAL_STRING("abca", k.text());
    TEST_ASSERT_EQUAL_STRING("max 4 chars", stack.toastShown());
    typeKey(stack, k, Keyboard::GRID_ROWS, Keyboard::KEY_DELETE);
    TEST_ASSERT_EQUAL_STRING("abc", k.text());
    typeKey(stack, k, Keyboard::GRID_ROWS, Keyboard::KEY_OK);   // below the min length: stays
    TEST_ASSERT_EQUAL_STRING("min 8 chars", stack.toastShown());
    TEST_ASSERT_EQUAL_PTR(&k, stack.top());
    k.setup(&typed, 1, "Name", "a b", 32, 0);
    typed.refuse = "no spaces";
    typeKey(stack, k, Keyboard::GRID_ROWS, Keyboard::KEY_OK);   // the listener's check refuses it: stays
    TEST_ASSERT_EQUAL_STRING("no spaces", stack.toastShown());
    TEST_ASSERT_EQUAL_PTR(&k, stack.top());
    typeKey(stack, k, Keyboard::GRID_ROWS, Keyboard::KEY_CANCEL);
    TEST_ASSERT_EQUAL_PTR(&list, stack.top());
    TEST_ASSERT_EQUAL(-1, typed.id);
}

void test_keyboard_preview_shows_the_end_of_a_long_text(void){
    Keyboard k;
    k.setup(nullptr, 0, "Name", "0123456789abcdefghijklmnopqrstuv", 32, 0);
    TestDisplay d;
    k.draw(d.get(), 600);   // the cursor off
    show(d, "keyboard, long text");
    TestDisplay expected;
    expected.get().font(FONT_TEXT);
    // "32/32" in the small font leaves room for 15 characters: "<" and the last 14
    expected.get().text(0, 9, "<");
    expected.get().text(6, 9, "ijklmnopqrstuv");
    TEST_ASSERT_EQUAL_STRING(expected.ascii(0, 0, 80, 10).c_str(), d.ascii(0, 0, 80, 10).c_str());
}

void test_frame_pieces_sends_only_what_changed(void){
    FramePieces pieces;
    uint8_t buffer[1024] = {};
    pieces.compare(buffer);
    TEST_ASSERT_EQUAL(16, pieces.pendingCount());   // the first frame: all of it
    while(pieces.take(buffer) >= 0){}
    pieces.compare(buffer);
    TEST_ASSERT_FALSE(pieces.hasPending());          // nothing changed: nothing to send
    buffer[64 * 3 + 5] = 0xff;                       // piece 3: row 1, the right half
    buffer[64 * 15] = 1;                             // the last piece
    pieces.compare(buffer);
    TEST_ASSERT_EQUAL(2, pieces.pendingCount());
    TEST_ASSERT_EQUAL(3, pieces.take(buffer));
    TEST_ASSERT_EQUAL(15, pieces.take(buffer));
    TEST_ASSERT_EQUAL(-1, pieces.take(buffer));
    pieces.compare(buffer);
    TEST_ASSERT_FALSE(pieces.hasPending());
    pieces.invalidate();
    pieces.compare(buffer);
    TEST_ASSERT_EQUAL(16, pieces.pendingCount());
}

void test_frame_pieces_a_keyboard_move_is_a_few_pieces(void){
    FramePieces pieces;
    TestDisplay d;
    Keyboard k;
    k.setup(nullptr, 0, "Name", "abc", 32, 0);
    k.draw(d.get(), 0);
    pieces.compare(d.buffer());
    while(pieces.take(d.buffer()) >= 0){}
    k.onButton(RIGHT, 0);
    k.draw(d.get(), 0);
    pieces.compare(d.buffer());
    TEST_ASSERT_TRUE(pieces.pendingCount() <= 4);
}

void test_screen_saver_bounces_inside_the_screen(void){
    ScreenSaver saver;
    saver.reset(12345);
    int lastX = saver.getX();
    bool moved = false;
    for(int i = 0; i < 2000; i++){
        saver.step(128, 64);
        TEST_ASSERT_TRUE(saver.getX() >= 0 && saver.getX() + ScreenSaver::WIDTH <= 128);
        TEST_ASSERT_TRUE(saver.getY() >= 0 && saver.getY() + ScreenSaver::HEIGHT <= 64);
        moved |= saver.getX() != lastX;
    }
    TEST_ASSERT_TRUE(moved);
    TEST_ASSERT_TRUE(saver.getBounces() > 20);
    // every bounce toggles outlined / filled
    TEST_ASSERT_EQUAL(saver.getBounces() % 2 == 1, saver.isFilled());
    TestDisplay d;
    saver.draw(d.get());
    show(d, "screen saver");
    int lit = d.count(saver.getX(), saver.getY(), saver.getX() + ScreenSaver::WIDTH - 1, saver.getY() + ScreenSaver::HEIGHT - 1);
    TEST_ASSERT_EQUAL(lit, d.count(0, 0, 127, 63));   // nothing outside the hexagon's square
    // a hexagon of radius R: 2.6 R^2 px filled, its outline ~6 R
    int r = ScreenSaver::RADIUS;
    if(saver.isFilled()){
        TEST_ASSERT_TRUE(lit > 2 * r * r && lit < 3 * r * r);
    }else{
        TEST_ASSERT_TRUE(lit > 5 * r && lit < 8 * r);
    }
    saver.step(128, 64);
    TestDisplay next;
    saver.draw(next.get());
    show(next, "screen saver, the next frame");   // turned a little
}

class LongRows : public ListScreen{
public:
    const char* title() override { return "Gamepads"; }
    int rowCount() override { return 2; }
    void row(int, Row& r) override {
        r.label = "Xbox Wireless Controller Series";
        r.kind = ROW_ACTION;
        snprintf(r.value, sizeof(r.value), "55%%");
    }
};

void test_long_text_scrolls_in_the_selected_row(void){
    LongRows list;
    list.onShow(0);
    TestDisplay start, moving, other;
    list.draw(start.get(), 1000);                    // the selection seen first at 1000: the start, a pause
    list.draw(other.get(), 1900);
    TEST_ASSERT_EQUAL_STRING(start.ascii(0, 13, 127, 24).c_str(), other.ascii(0, 13, 127, 24).c_str());
    list.draw(moving.get(), 3000);                   // 1 s of scrolling
    TEST_ASSERT_TRUE(start.ascii(0, 13, 90, 24) != moving.ascii(0, 13, 90, 24));
    // the value stays where it is, the label never runs into it; the row not selected: cut with "..."
    TEST_ASSERT_EQUAL_STRING(start.ascii(104, 13, 127, 24).c_str(), moving.ascii(104, 13, 127, 24).c_str());
    TEST_ASSERT_EQUAL_STRING(start.ascii(0, 25, 127, 36).c_str(), moving.ascii(0, 25, 127, 36).c_str());
    // a text that fits: drawn as is, its width as the font gives it
    TestDisplay plain;
    plain.get().font(FONT_TEXT);
    int w = scrollText(plain.get(), 2, 30, 20, 12, 40, "short", 0);
    TEST_ASSERT_EQUAL(plain.get().textWidth("short") + 1, w);
}

void test_scroll_text_stays_in_its_window(void){
    TestDisplay d;
    d.get().font(FONT_TEXT);
    for(uint32_t t = 0; t < 8000; t += 250){
        d.get().clear();
        scrollText(d.get(), 20, 30, 20, 12, 50, "A long line that does not fit", t);
        TEST_ASSERT_EQUAL(0, d.count(0, 0, 19, 63));
        TEST_ASSERT_EQUAL(0, d.count(70, 0, 127, 63));
        TEST_ASSERT_TRUE(d.count(20, 20, 69, 31) > 0);
    }
    // drawing outside afterwards is not clipped
    d.get().text(100, 60, "x");
    TEST_ASSERT_TRUE(d.count(100, 50, 127, 63) > 0);
}

void test_screens_describe_themselves(void){
    Rows list;
    list.count = 6;
    list.onShow(0);
    list.select(2);
    list.on = true;
    Description d;
    list.describe(d);
    TEST_ASSERT_EQUAL_STRING("list", d.kind);
    TEST_ASSERT_EQUAL_STRING("Settings>Wi-Fi", d.title);
    TEST_ASSERT_EQUAL(6, d.count);
    TEST_ASSERT_EQUAL(2, d.selected);
    TEST_ASSERT_EQUAL_STRING("Hotspot", d.label[0]);
    TEST_ASSERT_EQUAL_STRING(">", d.value[0]);           // a submenu without a value
    TEST_ASSERT_EQUAL_STRING("on", d.value[1]);          // a checkbox
    TEST_ASSERT_EQUAL_STRING("5", d.value[2]);
    TEST_ASSERT_EQUAL_STRING("********", d.value[4]);    // a secret never shown
    TEST_ASSERT_FALSE(d.editing);
    Lines text;
    Description t;
    text.describe(t);
    TEST_ASSERT_EQUAL_STRING("text", t.kind);
    TEST_ASSERT_EQUAL(8, t.count);
    TEST_ASSERT_EQUAL_STRING("line 7", t.label[7]);
    // a dialog over the list: the dialog; the toast with it
    static const char* const OPTIONS[] = {"No", "Yes"};
    Answers answers;
    Dialog dialog;
    ScreenStack stack;
    stack.reset(&list, 0);
    dialog.setup(&answers, 1, "Reset?", OPTIONS, 2);
    stack.apply(Result::push(&dialog), 0);
    stack.onButton(DOWN, 0);
    stack.toast("Saved", 0);
    Description s;
    stack.describe(s);
    TEST_ASSERT_EQUAL_STRING("dialog", s.kind);
    TEST_ASSERT_EQUAL_STRING("Reset?", s.title);
    TEST_ASSERT_EQUAL(1, s.selected);
    TEST_ASSERT_EQUAL_STRING("Yes", s.label[1]);
    TEST_ASSERT_EQUAL_STRING("Saved", s.toast);
    // more rows than it holds: the total still counted
    Description many;
    for(int i = 0; i < Description::ROWS + 3; i++){
        many.add("row");
    }
    TEST_ASSERT_EQUAL(Description::ROWS, many.count);
    TEST_ASSERT_EQUAL(Description::ROWS + 3, many.total);
}

int main(int, char**){
    UNITY_BEGIN();
    RUN_TEST(test_screens_describe_themselves);
    RUN_TEST(test_long_text_scrolls_in_the_selected_row);
    RUN_TEST(test_scroll_text_stays_in_its_window);
    RUN_TEST(test_canvas_draws_with_the_robots_font);
    RUN_TEST(test_stack_push_back_root_and_the_root_stays);
    RUN_TEST(test_stack_replace_and_overlay_drawing);
    RUN_TEST(test_toast_shows_then_goes);
    RUN_TEST(test_list_moves_with_wrap_and_scrolls);
    RUN_TEST(test_list_without_scrollbar_when_it_fits);
    RUN_TEST(test_list_row_kinds);
    RUN_TEST(test_list_secret_never_shows_the_text);
    RUN_TEST(test_fit_text_cuts_with_dots);
    RUN_TEST(test_text_screen_scrolls_within_its_lines);
    RUN_TEST(test_dialog_answers_and_cancels);
    RUN_TEST(test_busy_screen_waits_then_shows_the_results);
    RUN_TEST(test_keyboard_has_every_printable_character);
    RUN_TEST(test_keyboard_navigation_wraps_and_remembers_the_column);
    RUN_TEST(test_keyboard_types_a_password_and_returns_it);
    RUN_TEST(test_keyboard_limits_and_cancel);
    RUN_TEST(test_keyboard_preview_shows_the_end_of_a_long_text);
    RUN_TEST(test_screen_saver_bounces_inside_the_screen);
    RUN_TEST(test_frame_pieces_sends_only_what_changed);
    RUN_TEST(test_frame_pieces_a_keyboard_move_is_a_few_pieces);
    return UNITY_END();
}
