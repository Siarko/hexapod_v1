#ifndef SETTINGS_SCREENS_H2S_H
#define SETTINGS_SCREENS_H2S_H

#include "settings.h"
#include "../web/link.h"
#include "../gamepad/padLink.h"
#include "../gamepad/padMapping.h"
#include "../ui/listScreen.h"
#include "../ui/textScreen.h"
#include "../ui/dialog.h"
#include "../ui/busyScreen.h"
#include "../ui/keyboard.h"
#include <qrcode.h>

/*
 * The settings on the OLED (docs/firmware.md Settings):
 *
 *   Settings: Connection >, Battery >, Display >, Info >, LED guide >, Reset settings
 *   Connection: Mode (hotspot / wifi / bluetooth / disabled), then the mode's rows: Hotspot >, Network > (the Wi-Fi
 *     modes), Gamepad > (bluetooth); then Apply, Status > (the link's state, its details). A change to or from
 *     bluetooth restarts the board
 *   Connection>Gamepad: the pad's state, Input (what it sends), Buttons (rebinding), Pair new (the list filled live by the scan, pairing), Forget
 *   Wi-Fi>Hotspot: Name, Password, Channel, QR code >
 *   Wi-Fi>Network: Scan..., Name, Password, Robot name
 *   Battery: Cells (2S / 3S), Low per cell;  Display: Brightness, Saver after (the screen saver)
 *
 * The Wi-Fi fields are edited in a draft and applied together (Apply, or the dialog on leaving the Connection screen) -
 * the Wi-Fi restarts then (the board, with a confirmation, when Bluetooth is on either side); the others are saved as soon as they change. What the robot does is behind Platform, so the
 * screens run in the host tests too (test_settings_screens).
 */
namespace SettingsUi {

    class Platform{
    public:
        /** The settings in use */
        virtual Settings::Values stored() = 0;
        /** @return false: not saved (used until reboot) */
        virtual bool save(const Settings::Values& values) = 0;
        virtual void restartWifi() = 0;
        virtual Link::Status linkStatus() = 0;
        virtual void startScan() = 0;
        virtual Link::ScanResults scanResults() = 0;
        /** The Bluetooth gamepad (bluetooth mode, gamepad/bluetoothPad.h) */
        virtual PadLink::Status padStatus() = 0;
        virtual void startPadScan() = 0;
        virtual void stopPadScan() = 0;
        virtual PadLink::ScanResults padScanResults() = 0;
        virtual void pairPad(const PadLink::Found& pad) = 0;
        virtual PadLink::PairState padPairState() = 0;
        virtual void forgetPad() = 0;
        /** The pad's latest input (all released before its first report). @return false: not connected */
        virtual bool padInput(Pad::State& out) = 0;
        /** The paired pad's bindings (its profile, padProfiles) */
        virtual Pad::Bindings padBindings() = 0;
        /** Saved as the paired pad's profile, the mapper uses them at once. @return false: not saved */
        virtual bool setPadBindings(const Pad::Bindings& b) = 0;
        virtual void resetPadBindings() = 0;
        /** The Info screen's lines */
        virtual int infoCount() = 0;
        virtual void infoLine(int i, char* out, int size) = 0;
    };

    class Screens;

    /** A list screen of the settings - all share the draft, the keyboard, the dialog through Screens */
    class SettingsList : public Ui::ListScreen{
    protected:
        Screens* screens = nullptr;
        /** A toast to show from the next update() (a dialog's answer can't return one) */
        const char* message = nullptr;
        /** Close this screen at the next update() */
        bool leave = false;
        Ui::Result update(uint32_t nowMs) override;
        friend class Screens;
    };

    class RootScreen : public SettingsList, public Ui::DialogListener{
    protected:
        const char* title() override { return "Settings"; }
        int rowCount() override { return 6; }
        void row(int i, Ui::Row& r) override;
        Ui::Result activate(int i, uint32_t nowMs) override;
        void onShow(uint32_t nowMs) override;
    public:
        void onDialog(int id, int choice, uint32_t nowMs) override;
    };

    class ConnectionScreen : public SettingsList, public Ui::DialogListener{
    public:
        /** The rows there can be; which are shown follows the draft's mode (rowIds) */
        enum RowId { ROW_MODE, ROW_HOTSPOT, ROW_NETWORK, ROW_GAMEPAD, ROW_APPLY, ROW_STATUS, ROW_ID_COUNT };
        /** The rows shown now, in order. @return how many */
        int rowIds(RowId* ids);
    protected:
        const char* title() override { return "Settings>Connection"; }
        int rowCount() override;
        void row(int i, Ui::Row& r) override;
        Ui::Result activate(int i, uint32_t nowMs) override;
        void adjust(int i, int delta) override;
        void editStarted(int i) override;
        void editEnded(int i, bool keep) override;
        Ui::Result back(uint32_t nowMs) override;
    public:
        void onDialog(int id, int choice, uint32_t nowMs) override;
    private:
        uint8_t keptMode = 0;
        RowId rowId(int i);
        /** Apply pressed, or Apply picked on leaving: the draft applied - or the restart's confirmation first */
        Ui::Result apply(bool leaving);
    };

    class HotspotScreen : public SettingsList, public Ui::TextListener{
    protected:
        const char* title() override { return "Wi-Fi>Hotspot"; }
        int rowCount() override { return 4; }
        void row(int i, Ui::Row& r) override;
        Ui::Result activate(int i, uint32_t nowMs) override;
        void adjust(int i, int delta) override;
        void editStarted(int i) override;
        void editEnded(int i, bool keep) override;
    public:
        void onText(int id, const char* text, uint32_t nowMs) override;
        const char* check(int id, const char* text) override;
    private:
        uint8_t keptChannel = 1;
    };

    class NetworkScreen : public SettingsList, public Ui::TextListener, public Ui::BusyTask{
    public:
        /** A scan gives up after this, ms */
        static const uint32_t SCAN_TIMEOUT_MS = 15000;
        void onText(int id, const char* text, uint32_t nowMs) override;
        const char* check(int id, const char* text) override;
        Ui::Result busyUpdate(int id, uint32_t nowMs) override;
        void busyCancelled(int id) override { (void)id; }
    protected:
        const char* title() override { return "Wi-Fi>Network"; }
        int rowCount() override { return 4; }
        void row(int i, Ui::Row& r) override;
        Ui::Result activate(int i, uint32_t nowMs) override;
    private:
        uint32_t scanStartMs = 0;
    };

    class ScanScreen : public SettingsList{
    protected:
        const char* title() override { return "Networks"; }
        int rowCount() override;
        void row(int i, Ui::Row& r) override;
        Ui::Result activate(int i, uint32_t nowMs) override;
        void onShow(uint32_t nowMs) override;
    private:
        Link::ScanResults results;
        /** A network was picked: back to the network screen when its password is typed */
        bool picked = false;
        friend class Screens;
    };

    /** Connection>Gamepad: the paired pad, pairing a new one, forgetting it */
    class GamepadScreen : public SettingsList, public Ui::BusyTask, public Ui::DialogListener{
    public:
        enum BusyId { BUSY_PAIR };
        /** Pairing gives up after this, ms (three tries of 3 s, the set-up) */
        static const uint32_t PAIR_TIMEOUT_MS = 30000;
        Ui::Result busyUpdate(int id, uint32_t nowMs) override;
        void busyCancelled(int id) override { (void)id; }
        void onDialog(int id, int choice, uint32_t nowMs) override;
        /** The pad picked from the scan's list: pairing starts, the busy screen waits for it */
        Ui::Result pair(const PadLink::Found& pad, uint32_t nowMs);
    protected:
        const char* title() override { return "Conn.>Gamepad"; }
        int rowCount() override { return 6; }
        void row(int i, Ui::Row& r) override;
        Ui::Result activate(int i, uint32_t nowMs) override;
    private:
        uint32_t busySinceMs = 0;
    };

    /** Pair new: the scan runs while this is shown, the gamepads found are added to the list as they come */
    class PadScanScreen : public SettingsList{
    protected:
        const char* title() override { return "Pair a pad"; }
        void titleRight(char* out, int size) override;
        int rowCount() override;
        void row(int i, Ui::Row& r) override;
        Ui::Result activate(int i, uint32_t nowMs) override;
        void onShow(uint32_t nowMs) override;
        Ui::Result update(uint32_t nowMs) override;
        Ui::Result back(uint32_t nowMs) override;
    private:
        PadLink::ScanResults results;
        uint32_t lastMs = 0;
        friend class Screens;
    };

    /**
     * Connection>Gamepad>Input: what the pad sends - the sticks (a dot in a square), the triggers (bars), the buttons held
     * and the last button events (newest first). LEFT / PRESS: back (the pad drives nothing here: settings mode)
     */
    class PadInputScreen : public Ui::Screen{
    public:
        static const int EVENTS = 6;
        Ui::Result onButton(Ui::Button button, uint32_t nowMs) override;
        Ui::Result update(uint32_t nowMs) override;
        void draw(Ui::Canvas& canvas, uint32_t nowMs) override;
        void onShow(uint32_t nowMs) override;
        bool keepsAwake() const override { return true; }
        int eventCount() const { return events; }
        /** Event i (0 = the newest) as shown: "A down" */
        void eventText(int i, char* out, int size) const;
    private:
        Screens* screens = nullptr;
        bool connected = false;
        Pad::State state;
        Pad::Bindings bindings = Pad::defaultBindings();
        /** The buttons at the last update (the events: what changed) */
        uint32_t lastButtons = 0;
        bool haveLast = false;
        struct Event{ int8_t button; bool down; };
        /** [0] = the newest */
        Event log[EVENTS] = {};
        int events = 0;
        void addEvent(int button, bool down);
        friend class Screens;
    };

    /** Gamepad>Buttons: the robot's actions and what drives each on the pad; PRESS rebinds one, the last row resets */
    class PadBindingsScreen : public SettingsList, public Ui::DialogListener{
    public:
        void onDialog(int id, int choice, uint32_t nowMs) override;
    protected:
        const char* title() override { return "Gamepad>Buttons"; }
        int rowCount() override { return Pad::ACTION_COUNT + 1; }
        void row(int i, Ui::Row& r) override;
        Ui::Result activate(int i, uint32_t nowMs) override;
    };

    /**
     * One action rebound: waits for the pad - the first source pushed over half way (one already pushed when the
     * screen opened counts only after it comes back). An analog / stepping action: its plus, then its minus (a stick's
     * half fills the other half at once). The board's PRESS: the action unbound, LEFT: back
     */
    class PadCaptureScreen : public Ui::Screen{
    public:
        void setup(int action);
        Ui::Result onButton(Ui::Button button, uint32_t nowMs) override;
        Ui::Result update(uint32_t nowMs) override;
        void draw(Ui::Canvas& canvas, uint32_t nowMs) override;
        bool keepsAwake() const override { return true; }
    private:
        Screens* screens = nullptr;
        int actionIndex = 0;
        /** 0: the plus slot, 1: the minus slot */
        int stage = 0;
        bool connected = false;
        /** Which sources are back under the release value (may be captured) */
        bool armed[Pad::SOURCE_COUNT] = {};
        bool armedKnown = false;
        /** "Was: Turn" - a source taken from another action */
        const char* taken = nullptr;
        void rearm(const Pad::State& st);
        Ui::Result captured(Pad::Source s);
        friend class Screens;
    };

    class BatteryScreen : public SettingsList{
    protected:
        const char* title() override { return "Settings>Battery"; }
        int rowCount() override { return 2; }
        void row(int i, Ui::Row& r) override;
        void adjust(int i, int delta) override;
        void editStarted(int i) override;
        void editEnded(int i, bool keep) override;
    private:
        Settings::Values kept;
    };

    class DisplayScreen : public SettingsList{
    protected:
        const char* title() override { return "Settings>Display"; }
        int rowCount() override { return 2; }
        void row(int i, Ui::Row& r) override;
        void adjust(int i, int delta) override;
        void editStarted(int i) override;
        void editEnded(int i, bool keep) override;
    private:
        Settings::Values kept;
    };

    class InfoScreen : public Ui::TextScreen{
    protected:
        const char* title() override { return "Info"; }
        int lineCount() override;
        void line(int i, char* out, int size) override;
    private:
        Screens* screens = nullptr;
        friend class Screens;
    };

    /**
     * What the board's LEDs say (user 2026-10-27: "dokumentacja w samym robocie, żebym nie musiał zaglądać do kodu") -
     * the boot's stages and the live status of diagnostics/statusLeds.h, a line at most LED_GUIDE_CHARS characters
     */
    class LedGuideScreen : public Ui::TextScreen{
    public:
        static const int LED_GUIDE_CHARS = 20;
        static int lines();
        static const char* lineText(int i);
    protected:
        const char* title() override { return "LED guide"; }
        int lineCount() override { return lines(); }
        void line(int i, char* out, int size) override;
    };

    /** The link's details (Connection > Status): the state, the address, the signal, why a network was not joined */
    class LinkScreen : public Ui::TextScreen{
    public:
        static const int MAX_LINES = 12;
    protected:
        const char* title() override { return "Connection>Status"; }
        int lineCount() override;
        void line(int i, char* out, int size) override;
    private:
        int padLines();
        Screens* screens = nullptr;
        char lines[MAX_LINES][34] = {};
        int count = 0;
        friend class Screens;
    };

    /** The hotspot's QR code (a phone joins by scanning it) with its name and password */
    class QrScreen : public Ui::Screen{
    public:
        Ui::Result onButton(Ui::Button button, uint32_t nowMs) override;
        void draw(Ui::Canvas& canvas, uint32_t nowMs) override;
        bool isRightFree() const override { return true; }
        /** How many times the code was encoded (the tests: once, not every frame) */
        int encodings() const { return encoded; }
    private:
        Screens* screens = nullptr;
        /**
         * The code encoded for `content`, kept: encoding is slow (on the ESP32 it made every frame's tick overrun - the
         * "slow ticks" problem, user 2026-10-27); a frame only draws the modules
         */
        char content[160] = "";
        uint8_t modules[512] = {};   // qrcode_getBufferSize(10) = 407
        QRCode qr = {};
        bool valid = false;
        int encoded = 0;
        friend class Screens;
    };

    /** "WIFI:T:WPA;S:<name>;P:<password>;;" with \ ; , : " escaped (the phones' Wi-Fi QR format). @return its length */
    int wifiQrText(const char* name, const char* password, char* out, int size);

    class Screens{
    public:
        enum TextId { TEXT_HOTSPOT_NAME, TEXT_HOTSPOT_PASSWORD, TEXT_NETWORK_NAME, TEXT_NETWORK_PASSWORD, TEXT_HOSTNAME };
        enum DialogId { DIALOG_RESET, DIALOG_LEAVE_WIFI, DIALOG_RESTART, DIALOG_LEAVE_RESTART, DIALOG_FORGET_PAD, DIALOG_RESET_BUTTONS };

        void begin(Platform* platform);
        /** The first settings screen (opened over the menu) */
        Ui::Screen* root(){ return &rootScreen; }

        Platform* platform = nullptr;
        /** What the screens show and change; the Wi-Fi fields wait here for Apply */
        Settings::Values draft;

        Ui::Keyboard keyboard;
        Ui::Dialog dialog;
        Ui::BusyScreen busy;
        RootScreen rootScreen;
        ConnectionScreen connectionScreen;
        HotspotScreen hotspotScreen;
        NetworkScreen networkScreen;
        ScanScreen scanScreen;
        GamepadScreen gamepadScreen;
        PadScanScreen padScanScreen;
        PadInputScreen padInputScreen;
        PadBindingsScreen padBindingsScreen;
        PadCaptureScreen padCaptureScreen;
        BatteryScreen batteryScreen;
        DisplayScreen displayScreen;
        InfoScreen infoScreen;
        LinkScreen linkScreen;
        LedGuideScreen ledGuideScreen;
        QrScreen qrScreen;

        /** The draft's Wi-Fi fields differ from the settings in use */
        bool wifiChanged();
        /** Applying the draft restarts the board (Bluetooth on either side) */
        bool restartNeeded();
        /** The draft's Wi-Fi fields saved, the Wi-Fi restarted (the link restarts the board when Settings::needsBoardRestart) */
        void applyWifi();
        /** The draft's Wi-Fi fields back to the settings in use */
        void discardWifi();
        /** One field of the draft saved now (not the Wi-Fi ones). @return false: the save failed */
        bool saveNow(Settings::Field field);
    };
}

#endif
