#include <unity.h>
#include <stdio.h>
#include <string.h>
#include <string>
#include "../ui_test_canvas.h"
#include "../../src/ui/screenStack.h"
#include "../../src/settings/settingsScreens.h"

using namespace Ui;
using Buttons::UP;
using Buttons::DOWN;
using Buttons::LEFT;
using Buttons::RIGHT;
using Buttons::PRESS;

void setUp(void){}
void tearDown(void){}

/** HEXAPOD_UI_PRINT=1 pio test -e native -f test_settings_screens -v: the screens as ASCII art */
static void show(TestDisplay& d, const char* name){
    if(getenv("HEXAPOD_UI_PRINT") != nullptr){
        printf("--- %s\n%s", name, d.ascii().c_str());
    }
}

class FakePlatform : public SettingsUi::Platform{
public:
    Settings::Values values;
    int saves = 0, restarts = 0, scans = 0;
    Link::Status link;
    Link::ScanResults scan;
    Settings::Values stored() override { return values; }
    bool save(const Settings::Values& v) override { values = v; saves++; return true; }
    void restartWifi() override { restarts++; }
    Link::Status linkStatus() override { return link; }
    void startScan() override { scans++; scan.state = Link::SCAN_RUNNING; }
    Link::ScanResults scanResults() override { return scan; }
    PadLink::Status pad;
    PadLink::ScanResults padScan;
    PadLink::PairState pairing = PadLink::PAIR_IDLE;
    PadLink::Found paired = {};
    int padScans = 0, padScanStops = 0, forgets = 0;
    PadLink::Status padStatus() override { return pad; }
    void startPadScan() override { padScans++; padScan.state = PadLink::SCAN_RUNNING; padScan.count = 0; }
    void stopPadScan() override { padScanStops++; padScan.state = PadLink::SCAN_DONE; }
    PadLink::ScanResults padScanResults() override { return padScan; }
    void pairPad(const PadLink::Found& f) override { paired = f; pairing = PadLink::PAIR_RUNNING; }
    PadLink::PairState padPairState() override { return pairing; }
    void forgetPad() override { forgets++; pad.name[0] = 0; }
    Pad::State padNow;
    bool padOn = false;
    bool padInput(Pad::State& out) override { out = padNow; return padOn; }
    Pad::Bindings bindings = Pad::defaultBindings();
    int bindingSaves = 0;
    Pad::Bindings padBindings() override { return bindings; }
    bool setPadBindings(const Pad::Bindings& b) override { bindings = b; bindingSaves++; return true; }
    void resetPadBindings() override { bindings = Pad::defaultBindings(); }
    int infoCount() override { return 7; }
    void infoLine(int i, char* out, int size) override { snprintf(out, size, "info %d", i); }
};

/** The menu below the settings (as on the robot: the settings are pushed over it) */
class Menu : public Screen{
public:
    Result onButton(Button, uint32_t) override { return Result::none(); }
    void draw(Canvas& c, uint32_t) override { c.clear(); }
};

struct Fixture{
    FakePlatform platform;
    SettingsUi::Screens screens;
    ScreenStack stack;
    Menu menu;
    uint32_t now = 0;

    Fixture(){
        platform.link.state = Link::HOTSPOT;
        screens.begin(&platform);
        stack.reset(&menu, 0);
        stack.apply(Result::push(screens.root()), 0);
    }
    void press(Button b){
        now += 50;
        stack.onButton(b, now);
        stack.update(now);
    }
    void tick(uint32_t ms){
        now += ms;
        stack.update(now);
    }
    /** The selected row of the list on top to `row` (from wherever it is) */
    void go(int row){
        ListScreen* list = (ListScreen*)stack.top();
        while(list->selected() != row){
            press(DOWN);
        }
    }
    /** Types `text` on the keyboard on top: letters and digits only, then OK */
    void type(const char* text){
        Keyboard* k = (Keyboard*)stack.top();
        for(const char* p = text; *p; p++){
            int layer = (*p >= 'A' && *p <= 'Z') ? 1 : (*p >= '0' && *p <= '9') ? 2 : 0;
            while(k->layer() != layer){
                key(k, Keyboard::GRID_ROWS, k->layer() > 1 || layer == 2 ? Keyboard::KEY_LAYER : Keyboard::KEY_SHIFT);
            }
            for(int r = 0; r < Keyboard::GRID_ROWS; r++){
                for(int c = 0; c < Keyboard::COLUMNS; c++){
                    if(Keyboard::keyAt(layer, r, c) == *p){
                        key(k, r, c);
                        r = Keyboard::GRID_ROWS;
                        break;
                    }
                }
            }
        }
        key(k, Keyboard::GRID_ROWS, Keyboard::KEY_OK);
    }
    void key(Keyboard* k, int row, int column){
        while(k->cursorRow() != row){
            press(DOWN);
        }
        while(k->cursorColumn() != column){
            press(RIGHT);
        }
        press(PRESS);
    }
    void clearText(){
        Keyboard* k = (Keyboard*)stack.top();
        while(strlen(k->text()) > 0){
            key(k, Keyboard::GRID_ROWS, Keyboard::KEY_DELETE);
        }
    }
};

void test_root_and_leaving_to_the_menu(void){
    Fixture f;
    TestDisplay d;
    f.stack.draw(d.get(), 0);
    show(d, "settings");
    TEST_ASSERT_EQUAL_PTR(f.screens.root(), f.stack.top());
    f.press(LEFT);
    TEST_ASSERT_EQUAL_PTR(&f.menu, f.stack.top());
}

void test_hotspot_name_typed_then_applied(void){
    Fixture f;
    f.press(RIGHT);                                   // Wi-Fi
    TEST_ASSERT_EQUAL_PTR(&f.screens.connectionScreen, f.stack.top());
    f.go(1);
    f.press(RIGHT);                                   // Hotspot
    TEST_ASSERT_EQUAL_PTR(&f.screens.hotspotScreen, f.stack.top());
    f.press(PRESS);                                   // Name -> keyboard
    TEST_ASSERT_EQUAL_PTR(&f.screens.keyboard, f.stack.top());
    TEST_ASSERT_EQUAL_STRING("H2S_HEX", f.screens.keyboard.text());
    f.clearText();
    f.type("Hexa2");
    TEST_ASSERT_EQUAL_PTR(&f.screens.hotspotScreen, f.stack.top());
    TEST_ASSERT_EQUAL_STRING("Hexa2", f.screens.draft.hotspotName);
    TEST_ASSERT_EQUAL_STRING("H2S_HEX", f.platform.values.hotspotName);   // not applied yet
    TestDisplay d;
    f.stack.draw(d.get(), 0);
    show(d, "hotspot");
    f.press(LEFT);                                    // back to Wi-Fi: Apply shows the change
    TEST_ASSERT_TRUE(f.screens.wifiChanged());
    f.go(3);
    f.press(PRESS);
    TEST_ASSERT_EQUAL_STRING("Hexa2", f.platform.values.hotspotName);
    TEST_ASSERT_EQUAL(1, f.platform.restarts);
    TEST_ASSERT_EQUAL_STRING("Wi-Fi restarting", f.stack.toastShown());
    TEST_ASSERT_FALSE(f.screens.wifiChanged());
}

void test_apply_greyed_out_without_changes(void){
    Fixture f;
    f.press(RIGHT);                                   // Wi-Fi
    f.go(3);                                          // Apply, nothing changed
    TestDisplay greyed;
    f.stack.draw(greyed.get(), 0);
    show(greyed, "wifi, Apply greyed out");
    f.press(PRESS);
    TEST_ASSERT_EQUAL_STRING("Nothing changed", f.stack.toastShown());
    TEST_ASSERT_EQUAL(0, f.platform.restarts);
    // the Apply row (the 4th, inverted): greyed = the label struck through, its pixels otherwise untouched
    int top = ListScreen::TOP + 3 * ListScreen::ROW_HEIGHT;
    int base = top + ListScreen::ROW_HEIGHT - 3;
    TestDisplay label;                                               // the label as an inverted row draws it
    label.get().font(Ui::FONT_TEXT);
    label.get().color(Ui::LIGHT);
    label.get().box(0, top, 120, ListScreen::ROW_HEIGHT);
    label.get().color(Ui::DARK);
    int w = label.get().text(2, base, "Apply");
    for(int x = 1; x < 3 + w; x++){
        TEST_ASSERT_FALSE(greyed.lit(x, base - 3));                 // the line, dark on the inverted bar
    }
    TEST_ASSERT_EQUAL_STRING(label.ascii(0, top, 3 + w, base - 4).c_str(), greyed.ascii(0, top, 3 + w, base - 4).c_str());
    TEST_ASSERT_EQUAL_STRING(label.ascii(0, base - 2, 3 + w, top + ListScreen::ROW_HEIGHT - 1).c_str(),
                             greyed.ascii(0, base - 2, 3 + w, top + ListScreen::ROW_HEIGHT - 1).c_str());
}

void test_leaving_wifi_with_changes_asks(void){
    Fixture f;
    f.press(RIGHT);
    f.go(1);
    f.press(RIGHT);
    f.go(2);                                          // Channel
    f.press(PRESS);
    f.press(RIGHT);
    f.press(RIGHT);
    f.press(PRESS);
    TEST_ASSERT_EQUAL(3, f.screens.draft.hotspotChannel);
    f.press(LEFT);                                    // Hotspot -> Wi-Fi
    f.press(LEFT);                                    // Wi-Fi -> the dialog
    TEST_ASSERT_EQUAL_PTR(&f.screens.dialog, f.stack.top());
    TestDisplay d;
    f.stack.draw(d.get(), 0);
    show(d, "leave Wi-Fi dialog");
    f.press(LEFT);                                    // stay
    TEST_ASSERT_EQUAL_PTR(&f.screens.connectionScreen, f.stack.top());
    f.press(LEFT);
    f.press(PRESS);                                   // Discard (the first)
    TEST_ASSERT_EQUAL_PTR(f.screens.root(), f.stack.top());
    TEST_ASSERT_EQUAL(1, f.screens.draft.hotspotChannel);
    TEST_ASSERT_EQUAL(0, f.platform.restarts);
    f.press(RIGHT);                                   // again, apply this time
    f.go(0);
    f.press(PRESS);                                   // Mode: edit - hotspot -> wifi -> bluetooth -> disabled -> hotspot
    f.press(RIGHT);
    f.press(RIGHT);
    TEST_ASSERT_EQUAL(Settings::WIFI_BLUETOOTH, f.screens.draft.wifiMode);
    f.press(RIGHT);
    TEST_ASSERT_EQUAL(Settings::WIFI_DISABLED, f.screens.draft.wifiMode);
    f.press(RIGHT);
    TEST_ASSERT_EQUAL(Settings::WIFI_HOTSPOT, f.screens.draft.wifiMode);
    f.press(LEFT);
    TEST_ASSERT_EQUAL(Settings::WIFI_DISABLED, f.screens.draft.wifiMode);
    f.press(LEFT);
    f.press(LEFT);
    f.press(PRESS);
    TEST_ASSERT_EQUAL(Settings::WIFI_NETWORK, f.screens.draft.wifiMode);
    f.press(LEFT);
    f.press(DOWN);
    f.press(PRESS);                                   // Apply - no network chosen yet: refused, stays
    TEST_ASSERT_EQUAL_STRING("No network chosen", f.stack.toastShown());
    TEST_ASSERT_EQUAL_PTR(&f.screens.connectionScreen, f.stack.top());
}

/** The rows the Connection screen shows (its labels) */
static std::string rowsShown(Fixture& f){
    SettingsUi::ConnectionScreen::RowId ids[SettingsUi::ConnectionScreen::ROW_ID_COUNT];
    int n = f.screens.connectionScreen.rowIds(ids);
    static const char* const NAMES[] = {"Mode", "Hotspot", "Network", "Gamepad", "Apply", "Status"};
    std::string out;
    for(int i = 0; i < n; i++){
        out += std::string(i > 0 ? " " : "") + NAMES[ids[i]];
    }
    return out;
}

void test_connection_rows_follow_the_mode(void){
    Fixture f;
    f.press(RIGHT);                                   // Connection
    TEST_ASSERT_EQUAL_STRING("Mode Hotspot Network Apply Status", rowsShown(f).c_str());
    f.press(PRESS);
    f.press(RIGHT);                                   // wifi
    TEST_ASSERT_EQUAL_STRING("Mode Hotspot Network Apply Status", rowsShown(f).c_str());
    f.press(RIGHT);                                   // bluetooth: the gamepad, no network rows (seen while still choosing)
    TEST_ASSERT_EQUAL_STRING("Mode Gamepad Apply Status", rowsShown(f).c_str());
    TestDisplay d;
    f.stack.draw(d.get(), 0);
    show(d, "connection, bluetooth");
    TEST_ASSERT_EQUAL_STRING("bluetooth", Settings::wifiModeName(f.screens.draft.wifiMode));
    f.press(RIGHT);                                   // disabled
    TEST_ASSERT_EQUAL_STRING("Mode Apply Status", rowsShown(f).c_str());
    f.press(PRESS);
    f.go(1);
    f.press(PRESS);                                   // Apply (row 1 now): no restart for disabled
    TEST_ASSERT_EQUAL_STRING("Wi-Fi off", f.stack.toastShown());
    TEST_ASSERT_EQUAL(1, f.platform.restarts);
}

void test_bluetooth_asks_before_the_restart(void){
    Fixture f;
    f.press(RIGHT);                                   // Connection
    f.press(PRESS);
    f.press(RIGHT);
    f.press(RIGHT);
    f.press(PRESS);                                   // bluetooth
    TEST_ASSERT_TRUE(f.screens.restartNeeded());
    f.go(2);
    f.press(PRESS);                                   // Apply -> the confirmation
    TEST_ASSERT_EQUAL_PTR(&f.screens.dialog, f.stack.top());
    TestDisplay d;
    f.stack.draw(d.get(), 0);
    show(d, "restart dialog");
    f.press(PRESS);                                   // Cancel (the first)
    TEST_ASSERT_EQUAL_PTR(&f.screens.connectionScreen, f.stack.top());
    TEST_ASSERT_EQUAL(0, f.platform.saves);
    f.press(PRESS);
    f.press(DOWN);
    f.press(PRESS);                                   // Restart
    TEST_ASSERT_EQUAL(Settings::WIFI_BLUETOOTH, f.platform.values.wifiMode);
    TEST_ASSERT_EQUAL(1, f.platform.restarts);        // the link sees the mode and restarts the board
    f.tick(10);
    TEST_ASSERT_EQUAL_STRING("Restarting...", f.stack.toastShown());

    // and back: leaving with the change asks to restart too
    f.go(0);
    f.press(PRESS);
    f.press(LEFT);
    f.press(PRESS);                                   // bluetooth -> wifi
    TEST_ASSERT_EQUAL(Settings::WIFI_NETWORK, f.screens.draft.wifiMode);
    TEST_ASSERT_EQUAL_STRING("Mode Hotspot Network Apply Status", rowsShown(f).c_str());
    f.press(LEFT);
    TEST_ASSERT_EQUAL_PTR(&f.screens.dialog, f.stack.top());
    f.stack.draw(d.get(), 0);
    show(d, "restart to apply dialog");
    f.press(PRESS);                                   // Discard
    TEST_ASSERT_EQUAL_PTR(f.screens.root(), f.stack.top());
    TEST_ASSERT_EQUAL(Settings::WIFI_BLUETOOTH, f.platform.values.wifiMode);
}

void test_gamepad_pairing(void){
    Fixture f;
    f.platform.values.wifiMode = Settings::WIFI_BLUETOOTH;   // booted in bluetooth mode
    f.screens.draft = f.platform.values;
    f.platform.pad.state = PadLink::NO_PAD;
    f.press(RIGHT);                                   // Connection
    TEST_ASSERT_EQUAL_STRING("Mode Gamepad Apply Status", rowsShown(f).c_str());
    f.go(1);
    f.press(RIGHT);                                   // Gamepad
    TEST_ASSERT_EQUAL_PTR(&f.screens.gamepadScreen, f.stack.top());
    f.go(5);
    f.press(PRESS);                                   // Forget: none paired
    TEST_ASSERT_EQUAL_STRING("No pad paired", f.stack.toastShown());
    f.go(4);
    f.press(PRESS);                                   // Pair new: the list at once, the scan running
    TEST_ASSERT_EQUAL(1, f.platform.padScans);
    TEST_ASSERT_EQUAL_PTR(&f.screens.padScanScreen, f.stack.top());
    TestDisplay d;
    f.stack.draw(d.get(), 0);
    show(d, "searching for gamepads");
    f.press(LEFT);                                    // left: the scan stopped
    TEST_ASSERT_EQUAL(1, f.platform.padScanStops);
    TEST_ASSERT_EQUAL_PTR(&f.screens.gamepadScreen, f.stack.top());
    f.press(PRESS);
    TEST_ASSERT_EQUAL(2, f.platform.padScans);
    f.platform.padScan.count = 1;                     // found while the list is shown: added
    f.platform.padScan.found[0] = {"Xbox Wireless Controller", "0c:35:26:3e:b8:b9", 0, -55};
    f.tick(20);
    f.platform.padScan.count = 2;
    f.platform.padScan.found[1] = {"Steam Controller", "aa:bb:cc:dd:ee:ff", 1, -70};
    f.tick(20);
    TEST_ASSERT_EQUAL_PTR(&f.screens.padScanScreen, f.stack.top());
    f.stack.draw(d.get(), 0);
    show(d, "gamepads found");
    f.press(DOWN);
    f.press(PRESS);                                   // the Steam Controller
    TEST_ASSERT_EQUAL_STRING("aa:bb:cc:dd:ee:ff", f.platform.paired.address);
    TEST_ASSERT_EQUAL(1, f.platform.paired.addressType);
    TEST_ASSERT_EQUAL_PTR(&f.screens.busy, f.stack.top());
    f.tick(1000);
    TEST_ASSERT_EQUAL_PTR(&f.screens.busy, f.stack.top());
    f.platform.pairing = PadLink::PAIR_DONE;
    strcpy(f.platform.pad.name, "Steam Controller");
    f.platform.pad.state = PadLink::CONNECTED;
    f.platform.pad.battery = 80;
    f.tick(20);
    TEST_ASSERT_EQUAL_PTR(&f.screens.gamepadScreen, f.stack.top());
    TEST_ASSERT_EQUAL_STRING("Paired", f.stack.toastShown());
    f.stack.draw(d.get(), 0);
    show(d, "gamepad paired");
    // Input: the sticks, the triggers, the button events newest first
    f.go(2);
    f.press(RIGHT);
    TEST_ASSERT_EQUAL_PTR(&f.screens.padInputScreen, f.stack.top());
    TEST_ASSERT_TRUE(f.stack.keepsAwake());           // watched, no buttons touched: no screen saver
    f.platform.padOn = true;
    f.tick(20);
    f.platform.padNow.buttons = Pad::BTN_A;
    f.platform.padNow.lx = 100;
    f.platform.padNow.ry = -50;
    f.platform.padNow.rt = 60;
    f.tick(20);
    f.platform.padNow.buttons = Pad::BTN_A | Pad::BTN_RIGHT;
    f.tick(20);
    f.platform.padNow.buttons = Pad::BTN_RIGHT;
    f.tick(20);
    char event[16];
    TEST_ASSERT_EQUAL(3, f.screens.padInputScreen.eventCount());
    f.screens.padInputScreen.eventText(0, event, sizeof(event));
    TEST_ASSERT_EQUAL_STRING("A up", event);
    f.screens.padInputScreen.eventText(2, event, sizeof(event));
    TEST_ASSERT_EQUAL_STRING("A Stand / lie", event);
    f.stack.draw(d.get(), 0);
    show(d, "gamepad input");
    TEST_ASSERT_TRUE(d.lit(24, 14 + 12));                     // the left stick's dot at the right edge
    f.press(LEFT);
    TEST_ASSERT_EQUAL_PTR(&f.screens.gamepadScreen, f.stack.top());
    f.go(5);
    f.press(PRESS);                                   // Forget -> dialog -> Forget
    f.press(DOWN);
    f.press(PRESS);
    TEST_ASSERT_EQUAL(1, f.platform.forgets);
    // the Status screen's lines in bluetooth mode
    f.press(LEFT);
    f.go(3);
    f.press(RIGHT);
    TEST_ASSERT_EQUAL_PTR(&f.screens.linkScreen, f.stack.top());
    f.stack.draw(d.get(), 0);
    show(d, "bluetooth status");
}

static std::string binding(Fixture& f, int action){
    char text[24];
    Pad::bindingText(f.platform.bindings, action, text, sizeof(text));
    return text;
}

void test_gamepad_buttons_rebound(void){
    Fixture f;
    f.platform.values.wifiMode = Settings::WIFI_BLUETOOTH;
    f.screens.draft = f.platform.values;
    f.platform.pad.state = PadLink::CONNECTED;
    strcpy(f.platform.pad.name, "Xbox Wireless Controller");
    f.platform.padOn = true;
    f.press(RIGHT);
    f.go(1);
    f.press(RIGHT);                                   // Gamepad
    f.go(3);
    f.press(RIGHT);                                   // Buttons
    TEST_ASSERT_EQUAL_PTR(&f.screens.padBindingsScreen, f.stack.top());
    TestDisplay d;
    f.stack.draw(d.get(), 0);
    show(d, "gamepad buttons");
    // Walk: the stick held when the capture opens counts only after it comes back; pushed down = the axis inverted
    f.platform.padNow.ly = 80;
    f.press(PRESS);
    TEST_ASSERT_EQUAL_PTR(&f.screens.padCaptureScreen, f.stack.top());
    TEST_ASSERT_TRUE(f.stack.keepsAwake());
    f.tick(20);
    f.tick(20);
    TEST_ASSERT_EQUAL_PTR(&f.screens.padCaptureScreen, f.stack.top());
    f.stack.draw(d.get(), 0);
    show(d, "capture walk forward");
    f.platform.padNow.ly = 0;
    f.tick(20);
    f.platform.padNow.ly = -80;
    f.tick(20);
    TEST_ASSERT_EQUAL_PTR(&f.screens.padBindingsScreen, f.stack.top());
    TEST_ASSERT_EQUAL_STRING("Bound", f.stack.toastShown());
    TEST_ASSERT_EQUAL_STRING("LY inv", binding(f, 0).c_str());
    f.platform.padNow = Pad::State();
    // Turn on two buttons: RB, then (RB again ignored) LB
    f.go(1);
    f.press(PRESS);
    f.tick(20);
    f.platform.padNow.buttons = Pad::BTN_RB;
    f.tick(20);
    TEST_ASSERT_EQUAL_PTR(&f.screens.padCaptureScreen, f.stack.top());   // now the minus
    f.platform.padNow.buttons = 0;
    f.tick(20);
    f.platform.padNow.buttons = Pad::BTN_RB;
    f.tick(20);
    TEST_ASSERT_EQUAL_PTR(&f.screens.padCaptureScreen, f.stack.top());
    f.platform.padNow.buttons = Pad::BTN_LB;
    f.tick(20);
    TEST_ASSERT_EQUAL_PTR(&f.screens.padBindingsScreen, f.stack.top());
    TEST_ASSERT_EQUAL_STRING("RB/LB", binding(f, 1).c_str());
    f.platform.padNow = Pad::State();
    // Stand / lie on B: taken from 4 / 6 legs
    f.go(6);
    f.press(PRESS);
    f.tick(20);
    f.platform.padNow.buttons = Pad::BTN_B;
    f.tick(20);
    TEST_ASSERT_EQUAL_STRING("Was: 4 / 6 legs", f.stack.toastShown());
    TEST_ASSERT_EQUAL_STRING("B", binding(f, 6).c_str());
    TEST_ASSERT_EQUAL_STRING("-", binding(f, 9).c_str());
    f.platform.padNow = Pad::State();
    // Level unbound with the board's PRESS; Dance: LEFT leaves it as it was
    f.go(8);
    f.press(PRESS);
    f.press(PRESS);
    TEST_ASSERT_EQUAL_STRING("Unbound", f.stack.toastShown());
    TEST_ASSERT_EQUAL_STRING("-", binding(f, 8).c_str());
    f.go(10);
    f.press(PRESS);
    f.press(LEFT);
    TEST_ASSERT_EQUAL_STRING("View", binding(f, 10).c_str());
    // the pad gone: nothing captured
    f.platform.padOn = false;
    f.press(PRESS);
    f.platform.padNow.buttons = Pad::BTN_X;
    f.tick(20);
    f.tick(20);
    f.stack.draw(d.get(), 0);
    show(d, "capture without the pad");
    TEST_ASSERT_EQUAL_PTR(&f.screens.padCaptureScreen, f.stack.top());
    f.press(LEFT);
    f.platform.padOn = true;
    f.platform.padNow = Pad::State();
    // reset
    f.go(12);
    f.press(PRESS);
    f.press(DOWN);
    f.press(PRESS);
    f.tick(20);
    TEST_ASSERT_EQUAL_STRING("Defaults", f.stack.toastShown());
    TEST_ASSERT_EQUAL_STRING("LY", binding(f, 0).c_str());
    TEST_ASSERT_EQUAL_STRING("A", binding(f, 6).c_str());
}

void test_gamepad_needs_the_restart_first(void){
    Fixture f;                                        // booted with the hotspot
    f.press(RIGHT);
    f.press(PRESS);
    f.press(RIGHT);
    f.press(RIGHT);
    f.press(PRESS);                                   // bluetooth picked, not applied
    f.go(1);
    f.press(RIGHT);
    TEST_ASSERT_EQUAL_PTR(&f.screens.connectionScreen, f.stack.top());
    TEST_ASSERT_EQUAL_STRING("Apply first (restart)", f.stack.toastShown());
}

void test_scan_pick_a_network_type_its_password(void){
    Fixture f;
    f.press(RIGHT);
    f.go(2);
    f.press(RIGHT);                                   // Network
    f.press(PRESS);                                   // Scan
    TEST_ASSERT_EQUAL(1, f.platform.scans);
    TEST_ASSERT_EQUAL_PTR(&f.screens.busy, f.stack.top());
    f.tick(500);
    TEST_ASSERT_EQUAL_PTR(&f.screens.busy, f.stack.top());
    f.platform.scan.state = Link::SCAN_DONE;
    f.platform.scan.count = 2;
    f.platform.scan.networks[0] = {"Dom 5G", -55, true};
    f.platform.scan.networks[1] = {"Kawiarnia", -80, false};
    f.tick(20);
    TEST_ASSERT_EQUAL_PTR(&f.screens.scanScreen, f.stack.top());
    TestDisplay d;
    f.stack.draw(d.get(), 0);
    show(d, "scan results");
    f.press(PRESS);                                   // Dom 5G: secured -> its password
    TEST_ASSERT_EQUAL_PTR(&f.screens.keyboard, f.stack.top());
    f.type("haslo1234");
    TEST_ASSERT_EQUAL_PTR(&f.screens.networkScreen, f.stack.top());
    TEST_ASSERT_EQUAL_STRING("Dom 5G", f.screens.draft.networkName);
    TEST_ASSERT_EQUAL_STRING("haslo1234", f.screens.draft.networkPassword);
    // an open one: no password
    f.go(0);
    f.press(PRESS);
    f.platform.scan.state = Link::SCAN_DONE;
    f.tick(20);
    f.press(DOWN);
    f.press(PRESS);
    TEST_ASSERT_EQUAL_PTR(&f.screens.networkScreen, f.stack.top());
    TEST_ASSERT_EQUAL_STRING("Kawiarnia", f.screens.draft.networkName);
    TEST_ASSERT_EQUAL_STRING("", f.screens.draft.networkPassword);
}

void test_scan_timeout_and_cancel(void){
    Fixture f;
    f.press(RIGHT);
    f.go(2);
    f.press(RIGHT);
    f.press(PRESS);
    f.tick(SettingsUi::NetworkScreen::SCAN_TIMEOUT_MS);
    TEST_ASSERT_EQUAL_PTR(&f.screens.networkScreen, f.stack.top());
    TEST_ASSERT_EQUAL_STRING("No scan results", f.stack.toastShown());
    f.press(PRESS);
    f.press(LEFT);
    TEST_ASSERT_EQUAL_PTR(&f.screens.networkScreen, f.stack.top());
}

void test_hostname_is_checked(void){
    Fixture f;
    f.press(RIGHT);
    f.go(2);
    f.press(RIGHT);
    f.go(3);
    f.press(PRESS);
    f.clearText();
    f.type("hexa");
    // an '_' (layer 0, bottom row) is not allowed in a host name
    Keyboard* k = &f.screens.keyboard;
    TEST_ASSERT_EQUAL_PTR(&f.screens.networkScreen, f.stack.top());
    TEST_ASSERT_EQUAL_STRING("hexa", f.screens.draft.hostname);
    f.press(PRESS);
    f.key(k, 2, 8);   // '_'
    f.key(k, Keyboard::GRID_ROWS, Keyboard::KEY_OK);
    TEST_ASSERT_EQUAL_STRING("a-z 0-9 - only", f.stack.toastShown());
    TEST_ASSERT_EQUAL_PTR(k, f.stack.top());
}

void test_battery_and_display_are_saved_at_once(void){
    Fixture f;
    f.go(1);
    f.press(RIGHT);                                   // Battery
    f.press(PRESS);
    f.press(UP);
    f.press(PRESS);
    TEST_ASSERT_EQUAL(3, f.platform.values.batteryCells);
    f.press(DOWN);
    f.press(PRESS);
    f.press(LEFT);
    f.press(LEFT);
    f.press(Buttons::LONG_PRESS);                     // cancelled: not saved
    TEST_ASSERT_EQUAL(3500, f.platform.values.lowCellMv);
    f.press(PRESS);
    f.press(UP);
    f.press(PRESS);
    TEST_ASSERT_EQUAL(3550, f.platform.values.lowCellMv);
    TestDisplay d;
    f.stack.draw(d.get(), 0);
    show(d, "battery");
    f.press(LEFT);
    f.go(2);
    f.press(RIGHT);                                   // Display
    f.go(1);
    f.press(PRESS);
    f.press(UP);
    f.press(UP);
    f.press(PRESS);
    TEST_ASSERT_EQUAL(5, f.platform.values.sleepMinutes);
    TEST_ASSERT_EQUAL(0, f.platform.restarts);
}

void test_reset_asks_then_restores_the_defaults(void){
    Fixture f;
    f.platform.values.batteryCells = 3;
    strcpy(f.platform.values.hotspotName, "Other");
    f.go(5);
    f.press(PRESS);
    TEST_ASSERT_EQUAL_PTR(&f.screens.dialog, f.stack.top());
    f.press(PRESS);                                   // No
    TEST_ASSERT_EQUAL(3, f.platform.values.batteryCells);
    f.press(PRESS);
    f.press(DOWN);
    f.press(PRESS);                                   // Reset all
    TEST_ASSERT_EQUAL(2, f.platform.values.batteryCells);
    TEST_ASSERT_EQUAL_STRING("H2S_HEX", f.platform.values.hotspotName);
    TEST_ASSERT_EQUAL(1, f.platform.restarts);
    TEST_ASSERT_EQUAL_STRING("Defaults restored", f.stack.toastShown());
}

void test_info_and_qr(void){
    Fixture f;
    f.go(3);
    f.press(RIGHT);
    TestDisplay d;
    f.stack.draw(d.get(), 0);
    show(d, "info");
    TEST_ASSERT_EQUAL_PTR(&f.screens.infoScreen, f.stack.top());
    f.press(LEFT);
    f.go(0);
    f.press(RIGHT);
    f.go(1);
    f.press(RIGHT);
    f.go(3);
    f.press(RIGHT);
    TEST_ASSERT_EQUAL_PTR(&f.screens.qrScreen, f.stack.top());
    TestDisplay qr;
    f.stack.draw(qr.get(), 0);
    show(qr, "qr");
    // the default hotspot (34 characters) needs version 3 (29 modules, 2 px each = 58 px): a light quiet zone of 3 px
    // around it, the top left finder pattern dark from (3, 3), the top right one ends at 3 + 58 - 1
    TEST_ASSERT_TRUE(qr.lit(1, 32));
    TEST_ASSERT_TRUE(qr.lit(2, 2));
    TEST_ASSERT_FALSE(qr.lit(3, 3));
    TEST_ASSERT_FALSE(qr.lit(3 + 58 - 1, 3));
    TEST_ASSERT_TRUE(qr.lit(3 + 58, 3));
    // encoded once, not every frame
    TestDisplay again;
    f.stack.draw(again.get(), 40);
    TEST_ASSERT_EQUAL_STRING(qr.ascii().c_str(), again.ascii().c_str());
    TEST_ASSERT_EQUAL(1, f.screens.qrScreen.encodings());
}

/** The link screen's text, line after line */
static std::string linkText(Fixture& f){
    f.screens.linkScreen.onShow(0);
    TestDisplay d;
    f.stack.draw(d.get(), 0);
    show(d, "link status");
    std::string all;
    char out[40];
    struct Peek : SettingsUi::LinkScreen{
        using LinkScreen::lineCount;
        using LinkScreen::line;
    };
    Peek* p = (Peek*)&f.screens.linkScreen;
    int n = p->lineCount();
    for(int i = 0; i < n; i++){
        p->line(i, out, sizeof(out));
        all += out;
        all += "\n";
    }
    return all;
}

void test_wifi_status_opens_the_link_details(void){
    Fixture f;
    f.press(RIGHT);
    f.go(4);
    f.platform.link.state = Link::CONNECTED;
    strcpy(f.platform.link.name, "Dom 5G");
    strcpy(f.platform.link.ip, "192.168.1.23");
    strcpy(f.platform.link.host, "hexapod.local");
    strcpy(f.platform.link.gateway, "192.168.1.1");
    f.platform.link.rssi = -60;
    f.platform.link.channel = 6;
    f.platform.link.seconds = 185;
    f.platform.link.clients = 1;
    TestDisplay d;
    f.stack.draw(d.get(), 0);
    show(d, "wifi with status");
    f.press(RIGHT);
    TEST_ASSERT_EQUAL_PTR(&f.screens.linkScreen, f.stack.top());
    std::string text = linkText(f);
    TEST_ASSERT_TRUE(text.find("Connected, 3m 05s\n") != std::string::npos);
    TEST_ASSERT_TRUE(text.find("Network Dom 5G\n") != std::string::npos);
    TEST_ASSERT_TRUE(text.find("IP 192.168.1.23\nor hexapod.local\n") != std::string::npos);
    TEST_ASSERT_TRUE(text.find("Gateway 192.168.1.1\n") != std::string::npos);
    TEST_ASSERT_TRUE(text.find("Signal -60 dBm, 80%\n") != std::string::npos);
    // not joined: which network, why
    f.platform.link = Link::Status();
    f.platform.link.state = Link::FALLBACK;
    strcpy(f.platform.link.name, "H2S_HEX");
    strcpy(f.platform.values.networkName, "Dom 5G");
    f.platform.link.reason = 202;
    text = linkText(f);
    TEST_ASSERT_TRUE(text.find("Network not joined\nTried Dom 5G\nWhy: wrong password?\n") != std::string::npos);
    f.platform.link.reason = 0;
    TEST_ASSERT_TRUE(linkText(f).find("Why: no answer in 20 s\n") != std::string::npos);
    f.platform.link = Link::Status();
    f.platform.link.state = Link::CONNECTING;
    f.platform.link.secondsLeft = 12;
    f.platform.link.reason = 201;
    text = linkText(f);
    TEST_ASSERT_TRUE(text.find("Joining... 12s left\n") != std::string::npos);
    TEST_ASSERT_TRUE(text.find("Last try: network not found\n") != std::string::npos);
    f.platform.link = Link::Status();
    f.platform.link.state = Link::TURNED_OFF;
    text = linkText(f);
    TEST_ASSERT_TRUE(text.find("Wi-Fi disabled\n") != std::string::npos);
    TEST_ASSERT_TRUE(text.find("IP") == std::string::npos);
    f.press(LEFT);
    TEST_ASSERT_EQUAL_PTR(&f.screens.connectionScreen, f.stack.top());
}

void test_led_guide_lines_fit(void){
    Fixture f;
    f.go(4);
    f.press(RIGHT);
    TEST_ASSERT_EQUAL_PTR(&f.screens.ledGuideScreen, f.stack.top());
    TestDisplay d;
    f.stack.draw(d.get(), 0);
    show(d, "LED guide");
    d.get().font(FONT_TEXT);
    for(int i = 0; i < SettingsUi::LedGuideScreen::lines(); i++){
        const char* line = SettingsUi::LedGuideScreen::lineText(i);
        TEST_ASSERT_TRUE_MESSAGE((int)strlen(line) <= SettingsUi::LedGuideScreen::LED_GUIDE_CHARS, line);
        TEST_ASSERT_TRUE_MESSAGE(d.get().textWidth(line) <= 128 - 4, line);   // beside the scrollbar, never cut
    }
}

void test_wifi_qr_text_escapes(void){
    char out[160];
    SettingsUi::wifiQrText("H2S_HEX", "36496481", out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("WIFI:T:WPA;S:H2S_HEX;P:36496481;;", out);
    SettingsUi::wifiQrText("a;b", "p:\\\"", out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("WIFI:T:WPA;S:a\\;b;P:p\\:\\\\\\\";;", out);
}

int main(int, char**){
    UNITY_BEGIN();
    RUN_TEST(test_root_and_leaving_to_the_menu);
    RUN_TEST(test_hotspot_name_typed_then_applied);
    RUN_TEST(test_apply_greyed_out_without_changes);
    RUN_TEST(test_leaving_wifi_with_changes_asks);
    RUN_TEST(test_connection_rows_follow_the_mode);
    RUN_TEST(test_bluetooth_asks_before_the_restart);
    RUN_TEST(test_gamepad_pairing);
    RUN_TEST(test_gamepad_buttons_rebound);
    RUN_TEST(test_gamepad_needs_the_restart_first);
    RUN_TEST(test_scan_pick_a_network_type_its_password);
    RUN_TEST(test_scan_timeout_and_cancel);
    RUN_TEST(test_hostname_is_checked);
    RUN_TEST(test_battery_and_display_are_saved_at_once);
    RUN_TEST(test_reset_asks_then_restores_the_defaults);
    RUN_TEST(test_info_and_qr);
    RUN_TEST(test_wifi_status_opens_the_link_details);
    RUN_TEST(test_led_guide_lines_fit);
    RUN_TEST(test_wifi_qr_text_escapes);
    return UNITY_END();
}
