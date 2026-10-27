#include "settingsScreens.h"
#include <stdio.h>
#include <string.h>

using Ui::Result;
using Ui::Row;

namespace SettingsUi {

    static const char* const BRIGHTNESS_NAMES[Settings::BRIGHTNESS_LEVELS] = {"low", "medium", "high"};

    static void text(Row& r, const char* label, Ui::RowKind kind, const char* value){
        r.label = label;
        r.kind = kind;
        snprintf(r.value, sizeof(r.value), "%s", value);
    }

    /** The settings lists' common end: a toast or leaving asked for while something else was on top */
    Result SettingsList::update(uint32_t nowMs){
        (void)nowMs;
        Result r = leave ? Result::back() : Result::none();
        leave = false;
        if(message != nullptr){
            r = r.toast(message);
            message = nullptr;
        }
        return r;
    }

    // --- Settings ---

    void RootScreen::row(int i, Row& r){
        static const char* const LABELS[] = {"Connection", "Battery", "Display", "Info", "LED guide"};
        if(i < 5){
            text(r, LABELS[i], Ui::ROW_SUBMENU, "");
        }else{
            text(r, "Reset settings", Ui::ROW_ACTION, "");
        }
    }

    void RootScreen::onShow(uint32_t nowMs){
        ListScreen::onShow(nowMs);
        // the settings in use: the Connection screen applied / discarded its draft before coming back here
        screens->draft = screens->platform->stored();
    }

    Result RootScreen::activate(int i, uint32_t nowMs){
        (void)nowMs;
        switch(i){
            case 0: return Result::push(&screens->connectionScreen);
            case 1: return Result::push(&screens->batteryScreen);
            case 2: return Result::push(&screens->displayScreen);
            case 3: return Result::push(&screens->infoScreen);
            case 4: return Result::push(&screens->ledGuideScreen);
            default: {
                static const char* const OPTIONS[] = {"No", "Reset all"};
                screens->dialog.setup(this, Screens::DIALOG_RESET, "Reset settings?", OPTIONS, 2);
                return Result::push(&screens->dialog);
            }
        }
    }

    void RootScreen::onDialog(int id, int choice, uint32_t nowMs){
        (void)nowMs;
        if(id != Screens::DIALOG_RESET || choice != 1){
            return;
        }
        Settings::Values defaults;
        bool saved = screens->platform->save(defaults);
        screens->platform->restartWifi();
        screens->draft = defaults;
        message = saved ? "Defaults restored" : "Save failed";
    }

    // --- Connection ---

    int ConnectionScreen::rowIds(RowId* ids){
        uint8_t mode = screens->draft.wifiMode;
        int n = 0;
        ids[n++] = ROW_MODE;
        if(mode == Settings::WIFI_HOTSPOT || mode == Settings::WIFI_NETWORK){
            ids[n++] = ROW_HOTSPOT;
            ids[n++] = ROW_NETWORK;
        }else if(mode == Settings::WIFI_BLUETOOTH){
            ids[n++] = ROW_GAMEPAD;
        }
        ids[n++] = ROW_APPLY;
        ids[n++] = ROW_STATUS;
        return n;
    }

    int ConnectionScreen::rowCount(){
        RowId ids[ROW_ID_COUNT];
        return rowIds(ids);
    }

    ConnectionScreen::RowId ConnectionScreen::rowId(int i){
        RowId ids[ROW_ID_COUNT];
        int n = rowIds(ids);
        return i >= 0 && i < n ? ids[i] : ROW_STATUS;
    }

    void ConnectionScreen::row(int i, Row& r){
        Settings::Values& d = screens->draft;
        switch(rowId(i)){
            case ROW_MODE:
                text(r, "Mode", Ui::ROW_CHOICE, Settings::wifiModeName(d.wifiMode));
                break;
            case ROW_HOTSPOT:
                text(r, "Hotspot", Ui::ROW_SUBMENU, "");
                break;
            case ROW_NETWORK:
                text(r, "Network", Ui::ROW_SUBMENU, "");
                break;
            case ROW_GAMEPAD:
                if(screens->platform->stored().wifiMode != Settings::WIFI_BLUETOOTH){
                    text(r, "Gamepad", Ui::ROW_SUBMENU, "");
                    r.disabledWhy = "Apply first (restart)";
                }else{
                    PadLink::Status pad = screens->platform->padStatus();
                    text(r, "Gamepad", Ui::ROW_SUBMENU, pad.name[0] != 0 ? PadLink::stateName(pad.state) : "none");
                }
                break;
            case ROW_APPLY:
                text(r, "Apply", Ui::ROW_ACTION, !screens->wifiChanged() ? "" : screens->restartNeeded() ? "restart" : "changed");
                r.disabledWhy = screens->wifiChanged() ? nullptr : "Nothing changed";
                break;
            default:
                text(r, "Status", Ui::ROW_SUBMENU, screens->platform->stored().wifiMode == Settings::WIFI_BLUETOOTH
                     ? "bluetooth" : Link::stateName(screens->platform->linkStatus().state));
                break;
        }
    }

    /** The toast after the draft was applied */
    static const char* appliedText(Screens* screens, bool restart){
        return restart ? "Restarting..." : screens->draft.wifiMode == Settings::WIFI_DISABLED ? "Wi-Fi off" : "Wi-Fi restarting";
    }

    Result ConnectionScreen::apply(bool leaving){
        if(screens->draft.wifiMode == Settings::WIFI_NETWORK && screens->draft.networkName[0] == 0){
            return Result::none().toast("No network chosen");
        }
        if(screens->restartNeeded() && !leaving){
            static const char* const OPTIONS[] = {"Cancel", "Restart"};
            screens->dialog.setup(this, Screens::DIALOG_RESTART, "Restart the robot?", OPTIONS, 2);
            return Result::push(&screens->dialog);
        }
        bool restart = screens->restartNeeded();
        screens->applyWifi();
        return Result::none().toast(appliedText(screens, restart));
    }

    Result ConnectionScreen::activate(int i, uint32_t nowMs){
        (void)nowMs;
        switch(rowId(i)){
            case ROW_HOTSPOT: return Result::push(&screens->hotspotScreen);
            case ROW_NETWORK: return Result::push(&screens->networkScreen);
            case ROW_GAMEPAD: return Result::push(&screens->gamepadScreen);
            case ROW_STATUS: return Result::push(&screens->linkScreen);
            case ROW_APPLY:
                if(!screens->wifiChanged()){
                    return Result::none().toast("Nothing changed");
                }
                return apply(false);
            default:
                return Result::none();
        }
    }

    void ConnectionScreen::adjust(int i, int delta){
        if(rowId(i) == ROW_MODE){
            screens->draft.wifiMode = Settings::stepWifiMode(screens->draft.wifiMode, delta);
        }
    }

    void ConnectionScreen::editStarted(int i){
        (void)i;
        keptMode = screens->draft.wifiMode;
    }

    void ConnectionScreen::editEnded(int i, bool keep){
        (void)i;
        if(!keep){
            screens->draft.wifiMode = keptMode;
        }
    }

    Result ConnectionScreen::back(uint32_t nowMs){
        (void)nowMs;
        if(!screens->wifiChanged()){
            return Result::back();
        }
        if(screens->restartNeeded()){
            static const char* const OPTIONS[] = {"Discard", "Restart"};
            screens->dialog.setup(this, Screens::DIALOG_LEAVE_RESTART, "Restart to apply?", OPTIONS, 2);
        }else{
            static const char* const OPTIONS[] = {"Discard", "Apply"};
            screens->dialog.setup(this, Screens::DIALOG_LEAVE_WIFI, "Apply the changes?", OPTIONS, 2);
        }
        return Result::push(&screens->dialog);
    }

    void ConnectionScreen::onDialog(int id, int choice, uint32_t nowMs){
        (void)nowMs;
        if(choice < 0){
            return;   // LEFT: stay
        }
        if(id == Screens::DIALOG_RESTART){
            if(choice == 1){
                screens->applyWifi();
                message = appliedText(screens, true);
            }
            return;
        }
        if(id != Screens::DIALOG_LEAVE_WIFI && id != Screens::DIALOG_LEAVE_RESTART){
            return;
        }
        if(choice == 1){
            message = apply(true).message;
            if(screens->wifiChanged()){
                return;   // not applied (no network chosen): stay
            }
        }else{
            screens->discardWifi();
        }
        leave = true;
    }

    // --- Wi-Fi > Hotspot ---

    void HotspotScreen::row(int i, Row& r){
        Settings::Values& d = screens->draft;
        switch(i){
            case 0: text(r, "Name", Ui::ROW_TEXT, d.hotspotName); break;
            case 1: text(r, "Password", Ui::ROW_SECRET, d.hotspotPassword); break;
            case 2:
                text(r, "Channel", Ui::ROW_NUMBER, "");
                snprintf(r.value, sizeof(r.value), "%d", d.hotspotChannel);
                break;
            default: text(r, "QR code", Ui::ROW_SUBMENU, ""); break;
        }
    }

    Result HotspotScreen::activate(int i, uint32_t nowMs){
        (void)nowMs;
        Settings::Values& d = screens->draft;
        switch(i){
            case 0:
                screens->keyboard.setup(this, Screens::TEXT_HOTSPOT_NAME, "Hotspot name", d.hotspotName, Settings::WIFI_NAME_MAX, 1);
                return Result::push(&screens->keyboard);
            case 1:
                screens->keyboard.setup(this, Screens::TEXT_HOTSPOT_PASSWORD, "Hotspot password", d.hotspotPassword,
                                        Settings::WIFI_PASSWORD_MAX, Settings::WIFI_PASSWORD_MIN);
                return Result::push(&screens->keyboard);
            case 3:
                return Result::push(&screens->qrScreen);
            default:
                return Result::none();
        }
    }

    void HotspotScreen::adjust(int i, int delta){
        if(i == 2){
            int c = screens->draft.hotspotChannel - 1 + delta;
            screens->draft.hotspotChannel = (c + Settings::CHANNEL_MAX) % Settings::CHANNEL_MAX + 1;
        }
    }

    void HotspotScreen::editStarted(int i){
        (void)i;
        keptChannel = screens->draft.hotspotChannel;
    }

    void HotspotScreen::editEnded(int i, bool keep){
        (void)i;
        if(!keep){
            screens->draft.hotspotChannel = keptChannel;
        }
    }

    void HotspotScreen::onText(int id, const char* value, uint32_t nowMs){
        (void)nowMs;
        Settings::Values& d = screens->draft;
        char* field = id == Screens::TEXT_HOTSPOT_NAME ? d.hotspotName : d.hotspotPassword;
        size_t size = id == Screens::TEXT_HOTSPOT_NAME ? sizeof(d.hotspotName) : sizeof(d.hotspotPassword);
        snprintf(field, size, "%s", value);
    }

    const char* HotspotScreen::check(int id, const char* value){
        if(id == Screens::TEXT_HOTSPOT_NAME){
            return Settings::validName(value) ? nullptr : "Not a valid name";
        }
        return Settings::validPassword(value, false) ? nullptr : "8-63 characters";
    }

    // --- Wi-Fi > Network ---

    void NetworkScreen::row(int i, Row& r){
        Settings::Values& d = screens->draft;
        switch(i){
            case 0: text(r, "Scan networks", Ui::ROW_ACTION, ""); break;
            case 1: text(r, "Name", Ui::ROW_TEXT, d.networkName[0] != 0 ? d.networkName : "-"); break;
            case 2: text(r, "Password", Ui::ROW_SECRET, d.networkPassword); break;
            default: text(r, "Robot name", Ui::ROW_TEXT, d.hostname); break;
        }
    }

    Result NetworkScreen::activate(int i, uint32_t nowMs){
        Settings::Values& d = screens->draft;
        switch(i){
            case 0:
                screens->platform->startScan();
                scanStartMs = nowMs;
                screens->busy.setup(this, 0, "Scanning...");
                return Result::push(&screens->busy);
            case 1:
                screens->keyboard.setup(this, Screens::TEXT_NETWORK_NAME, "Network name", d.networkName, Settings::WIFI_NAME_MAX, 1);
                return Result::push(&screens->keyboard);
            case 2:
                screens->keyboard.setup(this, Screens::TEXT_NETWORK_PASSWORD, "Password (none: open)", d.networkPassword,
                                        Settings::WIFI_PASSWORD_MAX, 0);
                return Result::push(&screens->keyboard);
            default:
                screens->keyboard.setup(this, Screens::TEXT_HOSTNAME, "Robot name", d.hostname, Settings::HOSTNAME_MAX, 1);
                return Result::push(&screens->keyboard);
        }
    }

    void NetworkScreen::onText(int id, const char* value, uint32_t nowMs){
        (void)nowMs;
        Settings::Values& d = screens->draft;
        switch(id){
            case Screens::TEXT_NETWORK_NAME: snprintf(d.networkName, sizeof(d.networkName), "%s", value); break;
            case Screens::TEXT_NETWORK_PASSWORD: snprintf(d.networkPassword, sizeof(d.networkPassword), "%s", value); break;
            default: snprintf(d.hostname, sizeof(d.hostname), "%s", value); break;
        }
    }

    const char* NetworkScreen::check(int id, const char* value){
        switch(id){
            case Screens::TEXT_NETWORK_NAME: return Settings::validName(value) ? nullptr : "Not a valid name";
            case Screens::TEXT_NETWORK_PASSWORD: return Settings::validPassword(value, true) ? nullptr : "None or 8-63 chars";
            default: return Settings::validHostname(value) ? nullptr : "a-z 0-9 - only";
        }
    }

    Result NetworkScreen::busyUpdate(int id, uint32_t nowMs){
        (void)id;
        Link::ScanResults results = screens->platform->scanResults();
        if(results.state == Link::SCAN_DONE){
            return Result::replace(&screens->scanScreen);
        }
        if(results.state == Link::SCAN_FAILED){
            return Result::back().toast("Scan failed");
        }
        if(nowMs - scanStartMs >= SCAN_TIMEOUT_MS){
            return Result::back().toast("No scan results");
        }
        return Result::none();
    }

    // --- the scan's results ---

    void ScanScreen::onShow(uint32_t nowMs){
        if(picked){
            picked = false;
            leave = true;   // the password typed (or not): back to the network screen
            return;
        }
        results = screens->platform->scanResults();
        select(0);
        ListScreen::onShow(nowMs);
    }

    int ScanScreen::rowCount(){
        return results.count > 0 ? results.count : 1;
    }

    void ScanScreen::row(int i, Row& r){
        if(results.count == 0){
            text(r, "No networks found", Ui::ROW_INFO, "");
            return;
        }
        const Link::Network& n = results.networks[i];
        int quality = Link::signalPercent(n.rssi);
        r.label = n.name;
        r.kind = Ui::ROW_ACTION;
        snprintf(r.value, sizeof(r.value), "%d%%%s", quality, n.secured ? "*" : "");
    }

    Result ScanScreen::activate(int i, uint32_t nowMs){
        (void)nowMs;
        if(results.count == 0){
            return Result::none();
        }
        const Link::Network& n = results.networks[i];
        Settings::Values& d = screens->draft;
        snprintf(d.networkName, sizeof(d.networkName), "%s", n.name);
        if(!n.secured){
            d.networkPassword[0] = 0;
            return Result::back();
        }
        picked = true;
        screens->keyboard.setup(&screens->networkScreen, Screens::TEXT_NETWORK_PASSWORD, "Network password", "",
                                Settings::WIFI_PASSWORD_MAX, Settings::WIFI_PASSWORD_MIN);
        return Result::push(&screens->keyboard);
    }

    // --- Connection > Gamepad ---

    void GamepadScreen::row(int i, Row& r){
        PadLink::Status pad = screens->platform->padStatus();
        switch(i){
            case 0:
                text(r, "State", Ui::ROW_INFO, PadLink::stateName(pad.state));
                if(pad.state == PadLink::CONNECTED && pad.battery >= 0){
                    snprintf(r.value, sizeof(r.value), "on, %d%%", pad.battery);
                }
                break;
            case 1: text(r, "Pad", Ui::ROW_INFO, pad.name[0] != 0 ? pad.name : "none"); break;
            case 2:
                text(r, "Input", Ui::ROW_SUBMENU, "");
                r.disabledWhy = pad.state == PadLink::CONNECTED ? nullptr : "No pad connected";
                break;
            case 3:
                text(r, "Buttons", Ui::ROW_SUBMENU, "");
                r.disabledWhy = pad.name[0] != 0 ? nullptr : "No pad paired";
                break;
            case 4: text(r, "Pair new", Ui::ROW_ACTION, ""); break;
            default:
                text(r, "Forget", Ui::ROW_ACTION, "");
                r.disabledWhy = pad.name[0] != 0 ? nullptr : "No pad paired";
                break;
        }
    }

    Result GamepadScreen::activate(int i, uint32_t nowMs){
        (void)nowMs;
        if(i == 2){
            return Result::push(&screens->padInputScreen);
        }
        if(i == 3){
            return Result::push(&screens->padBindingsScreen);
        }
        if(i == 4){
            screens->platform->startPadScan();
            return Result::push(&screens->padScanScreen);
        }
        if(i == 5){
            static const char* const OPTIONS[] = {"No", "Forget"};
            screens->dialog.setup(this, Screens::DIALOG_FORGET_PAD, "Forget the pad?", OPTIONS, 2);
            return Result::push(&screens->dialog);
        }
        return Result::none();
    }

    void GamepadScreen::onDialog(int id, int choice, uint32_t nowMs){
        (void)nowMs;
        if(id == Screens::DIALOG_FORGET_PAD && choice == 1){
            screens->platform->forgetPad();
            message = "Forgotten";
        }
    }

    Result GamepadScreen::pair(const PadLink::Found& pad, uint32_t nowMs){
        screens->platform->pairPad(pad);   // stops the scan
        busySinceMs = nowMs;
        screens->busy.setup(this, BUSY_PAIR, "Pairing...");
        return Result::replace(&screens->busy);
    }

    Result GamepadScreen::busyUpdate(int id, uint32_t nowMs){
        (void)id;
        PadLink::PairState state = screens->platform->padPairState();
        if(state == PadLink::PAIR_DONE){
            return Result::back().toast("Paired");
        }
        if(state == PadLink::PAIR_FAILED){
            PadLink::Status pad = screens->platform->padStatus();
            return Result::back().toast(pad.error[0] != 0 ? pad.error : "Pairing failed");
        }
        return nowMs - busySinceMs >= PAIR_TIMEOUT_MS ? Result::back().toast("Pairing failed") : Result::none();
    }

    void PadScanScreen::onShow(uint32_t nowMs){
        results = screens->platform->padScanResults();
        lastMs = nowMs;
        select(0);
        ListScreen::onShow(nowMs);
    }

    Result PadScanScreen::update(uint32_t nowMs){
        // the scan's results read at every update: new pads appear as they are found (and the scan knows it is watched)
        results = screens->platform->padScanResults();
        lastMs = nowMs;
        if(results.state == PadLink::SCAN_FAILED){
            return Result::back().toast("Scan failed");
        }
        return SettingsList::update(nowMs);
    }

    Result PadScanScreen::back(uint32_t nowMs){
        (void)nowMs;
        screens->platform->stopPadScan();
        return Result::back();
    }

    void PadScanScreen::titleRight(char* out, int size){
        // searching: the dots count up
        static const char* const DOTS[] = {".", "..", "..."};
        snprintf(out, size, "%s", results.state == PadLink::SCAN_RUNNING ? DOTS[(lastMs / 400) % 3] : "");
    }

    int PadScanScreen::rowCount(){
        return results.count > 0 ? results.count : 2;
    }

    void PadScanScreen::row(int i, Row& r){
        if(results.count == 0){
            text(r, i == 0 ? "Searching for pads" : "in pairing mode", Ui::ROW_INFO, "");
            return;
        }
        const PadLink::Found& f = results.found[i];
        r.label = f.name;
        r.kind = Ui::ROW_ACTION;
        snprintf(r.value, sizeof(r.value), "%d%%", Link::signalPercent(f.rssi));
    }

    Result PadScanScreen::activate(int i, uint32_t nowMs){
        if(results.count == 0){
            return Result::none();
        }
        return screens->gamepadScreen.pair(results.found[i], nowMs);
    }

    // --- Connection > Gamepad > Input ---

    void PadInputScreen::onShow(uint32_t nowMs){
        (void)nowMs;
        events = 0;
        haveLast = false;
        connected = false;
    }

    Result PadInputScreen::onButton(Ui::Button button, uint32_t nowMs){
        (void)nowMs;
        return button == Buttons::LEFT || button == Buttons::PRESS ? Result::back() : Result::none();
    }

    void PadInputScreen::addEvent(int button, bool down){
        for(int i = EVENTS - 1; i > 0; i--){
            log[i] = log[i - 1];
        }
        log[0] = {(int8_t)button, down};
        if(events < EVENTS){
            events++;
        }
    }

    void PadInputScreen::eventText(int i, char* out, int size) const{
        // pressed: what it does ("A Stand / lie"); unbound: "A down"
        int slot = Pad::slotOfSource(bindings, Pad::buttonSource(log[i].button));
        if(log[i].down && slot >= 0){
            snprintf(out, size, "%s %s", Pad::buttonName(log[i].button), Pad::action(Pad::actionOfSlot(slot)).name);
        }else{
            snprintf(out, size, "%s %s", Pad::buttonName(log[i].button), log[i].down ? "down" : "up");
        }
    }

    Result PadInputScreen::update(uint32_t nowMs){
        (void)nowMs;
        connected = screens->platform->padInput(state);
        bindings = screens->platform->padBindings();
        if(!connected){
            haveLast = false;   // a reconnection: no events for what is held then
            return Result::none();
        }
        if(haveLast){
            uint32_t changed = state.buttons ^ lastButtons;
            for(int i = 0; i < Pad::BUTTON_COUNT; i++){
                if(changed & (1u << i)){
                    addEvent(i, (state.buttons >> i) & 1);
                }
            }
        }
        lastButtons = state.buttons;
        haveLast = true;
        return Result::none();
    }

    /** A stick: a square, its centre marked, the position as a 3 x 3 dot */
    static void drawStick(Ui::Canvas& canvas, int x, int y, int size, int sx, int sy){
        canvas.frame(x, y, size, size);
        int c = size / 2;
        canvas.pixel(x + c, y + c);
        int px = x + c + sx * (c - 2) / 100, py = y + c - sy * (c - 2) / 100;
        canvas.box(px - 1, py - 1, 3, 3);
    }

    /** A trigger: a bar filling from the left */
    static void drawTrigger(Ui::Canvas& canvas, int x, int y, int w, int value){
        canvas.frame(x, y, w, 4);
        canvas.box(x, y, w * value / 100, 4);
    }

    void PadInputScreen::draw(Ui::Canvas& canvas, uint32_t nowMs){
        (void)nowMs;
        canvas.clear();
        Ui::drawTitle(canvas, "Gamepad>Input", "");
        if(!connected){
            canvas.text(0, 34, "No pad connected");
            return;
        }
        const int STICK = 25, TOP = 14;
        drawStick(canvas, 0, TOP, STICK, state.lx, state.ly);
        drawStick(canvas, STICK + 4, TOP, STICK, state.rx, state.ry);
        drawTrigger(canvas, 0, TOP + STICK + 2, STICK, state.lt);
        drawTrigger(canvas, STICK + 4, TOP + STICK + 2, STICK, state.rt);
        // the buttons held, under the sticks
        canvas.font(Ui::FONT_SMALL);
        char held[40] = "";
        for(int i = 0; i < Pad::BUTTON_COUNT; i++){
            if(state.buttons & (1u << i)){
                if(held[0] != 0){
                    strncat(held, " ", sizeof(held) - strlen(held) - 1);
                }
                strncat(held, Pad::buttonName(i), sizeof(held) - strlen(held) - 1);
            }
        }
        char shown[40];
        Ui::fitText(canvas, held, 2 * STICK + 4, shown, sizeof(shown));
        canvas.text(0, 63, shown);
        // the events, newest first, right of a line
        int x = 2 * STICK + 8;
        canvas.vLine(x - 3, TOP, 64 - TOP);
        for(int i = 0; i < events; i++){
            char line[32];
            eventText(i, line, sizeof(line));
            Ui::fitText(canvas, line, canvas.width() - x, shown, sizeof(shown));
            canvas.text(x, TOP + 7 + i * 8, shown);
        }
        canvas.font(Ui::FONT_TEXT);
    }

    // --- Connection > Gamepad > Buttons ---

    void PadBindingsScreen::row(int i, Row& r){
        if(i == Pad::ACTION_COUNT){
            text(r, "Reset to defaults", Ui::ROW_ACTION, "");
            return;
        }
        r.label = Pad::action(i).name;
        r.kind = Ui::ROW_ACTION;
        Pad::Bindings b = screens->platform->padBindings();
        Pad::bindingText(b, i, r.value, sizeof(r.value));
    }

    Result PadBindingsScreen::activate(int i, uint32_t nowMs){
        (void)nowMs;
        if(i == Pad::ACTION_COUNT){
            static const char* const OPTIONS[] = {"No", "Reset"};
            screens->dialog.setup(this, Screens::DIALOG_RESET_BUTTONS, "Default buttons?", OPTIONS, 2);
            return Result::push(&screens->dialog);
        }
        screens->padCaptureScreen.setup(i);
        return Result::push(&screens->padCaptureScreen);
    }

    void PadBindingsScreen::onDialog(int id, int choice, uint32_t nowMs){
        (void)nowMs;
        if(id == Screens::DIALOG_RESET_BUTTONS && choice == 1){
            screens->platform->resetPadBindings();
            message = "Defaults";
        }
    }

    void PadCaptureScreen::setup(int action){
        actionIndex = action;
        stage = 0;
        armedKnown = false;
        taken = nullptr;
    }

    void PadCaptureScreen::rearm(const Pad::State& st){
        for(int s = 0; s < Pad::SOURCE_COUNT; s++){
            armed[s] = Pad::sourceValue(st, (Pad::Source)s) < Pad::Mapper::RELEASE;
        }
        armedKnown = true;
    }

    Result PadCaptureScreen::onButton(Ui::Button button, uint32_t nowMs){
        (void)nowMs;
        if(button == Buttons::LEFT){
            return Result::back();
        }
        if(button == Buttons::PRESS){
            const Pad::Action& a = Pad::action(actionIndex);
            Pad::Bindings b = screens->platform->padBindings();
            b.slot[a.plus] = Pad::SRC_NONE;
            if(a.minus != Pad::SLOT_COUNT){
                b.slot[a.minus] = Pad::SRC_NONE;
            }
            screens->platform->setPadBindings(b);
            return Result::back().toast("Unbound");
        }
        return Result::none();
    }

    Result PadCaptureScreen::update(uint32_t nowMs){
        (void)nowMs;
        Pad::State st;
        connected = screens->platform->padInput(st);
        if(!connected){
            armedKnown = false;   // what is held when it comes back counts only after a release
            return Result::none();
        }
        if(!armedKnown){
            rearm(st);
            return Result::none();
        }
        // the minus: not the plus' own source again
        Pad::Source plus = stage == 1 ? (Pad::Source)screens->platform->padBindings().slot[Pad::action(actionIndex).plus]
                                      : Pad::SRC_NONE;
        for(int s = Pad::SRC_BUTTON; s < Pad::SOURCE_COUNT; s++){
            int v = Pad::sourceValue(st, (Pad::Source)s);
            if(s == plus){
                continue;
            }
            if(!armed[s]){
                armed[s] = v < Pad::Mapper::RELEASE;
            }else if(v >= Pad::Mapper::PRESS){
                Result r = captured((Pad::Source)s);
                rearm(st);
                return r;
            }
        }
        return Result::none();
    }

    Result PadCaptureScreen::captured(Pad::Source s){
        const Pad::Action& a = Pad::action(actionIndex);
        Pad::Bindings b = screens->platform->padBindings();
        Pad::Slot slot = stage == 0 ? a.plus : a.minus;
        int was = Pad::bind(b, slot, s);
        Pad::Source other = Pad::oppositeHalf(s);
        bool done = a.minus == Pad::SLOT_COUNT || stage == 1;
        if(stage == 0 && a.minus != Pad::SLOT_COUNT && other != Pad::SRC_NONE){
            // a stick's half: the action gets the whole axis
            int was2 = Pad::bind(b, a.minus, other);
            was = was >= 0 ? was : was2;
            done = true;
        }
        if(was >= 0 && Pad::actionOfSlot(was) != actionIndex){
            taken = Pad::action(Pad::actionOfSlot(was)).name;
        }
        bool saved = screens->platform->setPadBindings(b);
        if(!done){
            stage = 1;
            return Result::none();
        }
        if(!saved){
            return Result::back().toast("Not saved");
        }
        if(taken != nullptr){
            static char text[32];
            snprintf(text, sizeof(text), "Was: %s", taken);
            return Result::back().toast(text);
        }
        return Result::back().toast("Bound");
    }

    void PadCaptureScreen::draw(Ui::Canvas& canvas, uint32_t nowMs){
        (void)nowMs;
        const Pad::Action& a = Pad::action(actionIndex);
        canvas.clear();
        Ui::drawTitle(canvas, a.name, "");
        char line[40];
        if(!connected){
            canvas.text(0, 30, "No pad connected");
        }else{
            snprintf(line, sizeof(line), "Bind: %s", stage == 0 ? a.plusName : a.minusName);
            canvas.text(0, 26, line);
            canvas.text(0, 40, "Press or move it");
            canvas.text(0, 50, "on the pad");
        }
        canvas.font(Ui::FONT_SMALL);
        canvas.text(0, 63, "PRESS unbind  LEFT back");
        canvas.font(Ui::FONT_TEXT);
    }

    // --- Battery ---

    void BatteryScreen::row(int i, Row& r){
        Settings::Values& d = screens->draft;
        if(i == 0){
            // the voltage divider was calibrated at 2S only (hardware/boardConfig.h)
            text(r, "Cells", Ui::ROW_CHOICE, d.batteryCells == 3 ? "3S uncal." : "2S");
        }else{
            text(r, "Low per cell", Ui::ROW_NUMBER, "");
            snprintf(r.value, sizeof(r.value), "%d.%02d V", d.lowCellMv / 1000, d.lowCellMv % 1000 / 10);
        }
    }

    void BatteryScreen::adjust(int i, int delta){
        Settings::Values& d = screens->draft;
        if(i == 0){
            d.batteryCells = d.batteryCells == 2 ? 3 : 2;
            return;
        }
        int mv = d.lowCellMv + delta * Settings::LOW_CELL_STEP_MV;
        if(mv >= Settings::LOW_CELL_MIN_MV && mv <= Settings::LOW_CELL_MAX_MV){
            d.lowCellMv = mv;
        }
    }

    void BatteryScreen::editStarted(int i){
        (void)i;
        kept = screens->draft;
    }

    void BatteryScreen::editEnded(int i, bool keep){
        Settings::Field field = i == 0 ? Settings::BATTERY_CELLS : Settings::LOW_CELL_MV;
        if(!keep){
            screens->draft = kept;
        }else if(!Settings::same(screens->draft, kept, field) && !screens->saveNow(field)){
            message = "Save failed";
        }
    }

    // --- Display ---

    void DisplayScreen::row(int i, Row& r){
        Settings::Values& d = screens->draft;
        if(i == 0){
            text(r, "Brightness", Ui::ROW_CHOICE, BRIGHTNESS_NAMES[d.brightness]);
        }else{
            text(r, "Saver after", Ui::ROW_CHOICE, "");
            if(d.sleepMinutes == 0){
                snprintf(r.value, sizeof(r.value), "never");
            }else{
                snprintf(r.value, sizeof(r.value), "%d min", d.sleepMinutes);
            }
        }
    }

    void DisplayScreen::adjust(int i, int delta){
        Settings::Values& d = screens->draft;
        if(i == 0){
            int b = d.brightness + delta;
            d.brightness = b < 0 ? 0 : b >= Settings::BRIGHTNESS_LEVELS ? Settings::BRIGHTNESS_LEVELS - 1 : b;
            return;
        }
        int at = 0;
        for(int k = 0; k < Settings::SLEEP_CHOICE_COUNT; k++){
            if(Settings::SLEEP_CHOICES[k] == d.sleepMinutes){
                at = k;
            }
        }
        at += delta;
        at = at < 0 ? 0 : at >= Settings::SLEEP_CHOICE_COUNT ? Settings::SLEEP_CHOICE_COUNT - 1 : at;
        d.sleepMinutes = Settings::SLEEP_CHOICES[at];
    }

    void DisplayScreen::editStarted(int i){
        (void)i;
        kept = screens->draft;
    }

    void DisplayScreen::editEnded(int i, bool keep){
        Settings::Field field = i == 0 ? Settings::BRIGHTNESS : Settings::SLEEP_MINUTES;
        if(!keep){
            screens->draft = kept;
        }else if(!Settings::same(screens->draft, kept, field) && !screens->saveNow(field)){
            message = "Save failed";
        }
    }

    // --- LED guide (diagnostics/statusLeds.h - keep the two in step) ---

    static const char* const LED_GUIDE[] = {
        "POWER ON, in order:",
        "Red    setup started",
        "Grn1   I2C bus ok",
        "  blinks: a device",
        "  missing: OLED, IMU",
        "  or servo driver",
        "Grn2   storage ok",
        "  blinks: no SD card",
        "Yellow all started",
        "Stuck on one LED:",
        "  the next step hung",
        "2 s, all off, then",
        "LIVE:",
        "Yellow 1 flash/s:",
        "  alive, servos off",
        "Yellow on, 1 dip/s:",
        "  servos driven",
        "Yellow not changing:",
        "  the board hung",
        "Grn1 on: Wi-Fi up",
        "Grn1 2/s: joining",
        "Grn1 double flash:",
        "  fallback hotspot",
        "Grn1 off: no Wi-Fi",
        "Bluetooth mode, Grn1",
        "  = the gamepad: on,",
        "  2/s: waiting",
        "Grn2 on: controlled",
        "Grn2 1/s: control,",
        "  no commands",
        "Red on: a problem",
        "Red fast: critical",
        "  (battery, servos",
        "  off, link lost)",
        "Problems: RIGHT",
    };

    int LedGuideScreen::lines(){
        return sizeof(LED_GUIDE) / sizeof(LED_GUIDE[0]);
    }

    const char* LedGuideScreen::lineText(int i){
        return LED_GUIDE[i];
    }

    void LedGuideScreen::line(int i, char* out, int size){
        snprintf(out, size, "%s", LED_GUIDE[i]);
    }

    // --- Info ---

    int InfoScreen::lineCount(){
        return screens->platform->infoCount();
    }

    void InfoScreen::line(int i, char* out, int size){
        screens->platform->infoLine(i, out, size);
    }

    // --- Wi-Fi > Status ---

    /** "1h 02m", "3m 05s", "12s" */
    static void duration(uint32_t s, char* out, int size){
        if(s >= 3600){
            snprintf(out, size, "%luh %02lum", (unsigned long)(s / 3600), (unsigned long)(s / 60 % 60));
        }else if(s >= 60){
            snprintf(out, size, "%lum %02lus", (unsigned long)(s / 60), (unsigned long)(s % 60));
        }else{
            snprintf(out, size, "%lus", (unsigned long)s);
        }
    }

    /** All the lines from one status (the screen asks for the count first, every frame) */
    int LinkScreen::lineCount(){
        Link::Status st = screens->platform->linkStatus();
        Settings::Values v = screens->platform->stored();
        if(v.wifiMode == Settings::WIFI_BLUETOOTH){
            return padLines();
        }
        char since[16];
        duration(st.seconds, since, sizeof(since));
        count = 0;
        auto add = [this](const char* format, const char* a, const char* b){
            if(count < MAX_LINES){
                snprintf(lines[count++], sizeof(lines[0]), format, a, b);
            }
        };
        char number[24];
        switch(st.state){
            case Link::HOTSPOT: add("Hotspot on, %s%s", since, ""); break;
            case Link::CONNECTING:
                snprintf(number, sizeof(number), "%d", st.secondsLeft);
                add("Joining... %ss left%s", number, "");
                break;
            case Link::CONNECTED: add("Connected, %s%s", since, ""); break;
            case Link::FALLBACK: add("Network not joined%s%s", "", ""); break;
            case Link::TURNED_OFF:
                add(v.wifiMode == Settings::WIFI_BLUETOOTH ? "Bluetooth mode%s%s" : "Wi-Fi disabled%s%s", "", "");
                add("(Connection > Mode)%s%s", "", "");
                break;
            default: add("Wi-Fi off%s%s", "", ""); break;
        }
        if(st.state == Link::FALLBACK){
            add("Tried %s%s", v.networkName, "");
            add("Why: %s%s", st.reason != 0 ? Link::reasonText(st.reason) : "no answer in 20 s", "");
            add("Hotspot %s for %s", st.name, since);
        }else if(st.state != Link::OFF && st.state != Link::TURNED_OFF){
            add(st.state == Link::HOTSPOT ? "Hotspot %s%s" : "Network %s%s", st.name, "");
        }
        if(st.state == Link::CONNECTING && st.reason != 0){
            add("Last try: %s%s", Link::reasonText(st.reason), "");
        }
        if(st.ip[0] != 0 && st.state != Link::CONNECTING){
            add("IP %s%s", st.ip, "");
            if(st.host[0] != 0){
                add("or %s%s", st.host, "");   // the browser's address: http://hexapod.local
            }
        }
        if(st.state == Link::CONNECTED){
            add("Gateway %s%s", st.gateway, "");
            snprintf(number, sizeof(number), "%d dBm, %d%%", st.rssi, Link::signalPercent(st.rssi));
            add("Signal %s%s", number, "");
        }
        if(st.channel != 0){
            snprintf(number, sizeof(number), "%d", st.channel);
            add("Channel %s%s", number, "");
        }
        if(st.state == Link::HOTSPOT || st.state == Link::FALLBACK){
            snprintf(number, sizeof(number), "%d", st.stations);
            add("Devices %s%s", number, "");
        }
        snprintf(number, sizeof(number), "%d", st.clients);
        add("Clients %s%s", number, "");
        if(st.mac[0] != 0){
            add("MAC %s%s", st.mac, "");
        }
        return count;
    }

    /** Bluetooth mode: the gamepad's link */
    int LinkScreen::padLines(){
        PadLink::Status pad = screens->platform->padStatus();
        char since[16], number[24];
        duration(pad.seconds, since, sizeof(since));
        count = 0;
        auto add = [this](const char* format, const char* a, const char* b){
            if(count < MAX_LINES){
                snprintf(lines[count++], sizeof(lines[0]), format, a, b);
            }
        };
        add("Bluetooth, Wi-Fi off%s%s", "", "");
        add("Pad %s%s", pad.name[0] != 0 ? pad.name : "none paired", "");
        add("%s, %s", PadLink::stateName(pad.state), since);
        if(pad.state == PadLink::CONNECTED){
            add("Type %s%s", Pad::kindName(pad.kind), "");
            if(pad.battery >= 0){
                snprintf(number, sizeof(number), "%d%%", pad.battery);
                add("Battery %s%s", number, "");
            }
            snprintf(number, sizeof(number), "%d dBm", pad.rssi);
            add("Signal %s%s", number, "");
            snprintf(number, sizeof(number), "%lu", (unsigned long)pad.reports);
            add("Reports %s%s", number, "");
        }
        if(pad.address[0] != 0){
            add("%s%s", pad.address, "");
        }
        if(pad.error[0] != 0){
            add("Last: %s%s", pad.error, "");
        }
        return count;
    }

    void LinkScreen::line(int i, char* out, int size){
        snprintf(out, size, "%s", i < count ? lines[i] : "");
    }

    // --- QR code ---

    int wifiQrText(const char* name, const char* password, char* out, int size){
        int n = snprintf(out, size, "WIFI:T:WPA;S:");
        for(int part = 0; part < 2; part++){
            for(const char* c = part == 0 ? name : password; *c && n < size - 4; c++){
                if(strchr("\\;,:\"", *c) != nullptr){
                    out[n++] = '\\';
                }
                out[n++] = *c;
            }
            n += snprintf(out + n, size - n, part == 0 ? ";P:" : ";;");
        }
        return n;
    }

    Result QrScreen::onButton(Ui::Button button, uint32_t nowMs){
        (void)nowMs;
        return button == Buttons::LEFT || button == Buttons::PRESS ? Result::back() : Result::none();
    }

    void QrScreen::draw(Ui::Canvas& canvas, uint32_t nowMs){
        (void)nowMs;
        // what works now: the settings in use, not the draft
        Settings::Values v = screens->platform->stored();
        char text[sizeof(content)];
        wifiQrText(v.hotspotName, v.hotspotPassword, text, sizeof(text));
        if(strcmp(text, content) != 0){
            // the smallest version that holds it (byte mode, ECC low - the library does not check the capacity
            // itself): 2 px a module up to version 3 (29 modules = 58 px), 1 px above
            static const uint16_t CAPACITY[11] = {0, 17, 32, 53, 78, 106, 134, 154, 192, 230, 271};
            strcpy(content, text);
            int length = strlen(content);
            int version = 1;
            while(version <= 10 && CAPACITY[version] < length){
                version++;
            }
            valid = version <= 10 && qrcode_initText(&qr, modules, version, ECC_LOW, content) == 0;
            encoded++;
        }
        canvas.clear();
        canvas.color(Ui::LIGHT);
        if(valid){
            int scale = qr.size * 2 <= canvas.height() - 4 ? 2 : 1;
            int side = qr.size * scale;
            // a light quiet zone around the dark modules (the OLED: lit = light) - as wide as the screen's height allows
            int quiet = (canvas.height() - side) / 2;
            quiet = quiet > 4 * scale ? 4 * scale : quiet;
            int x0 = quiet, y0 = (canvas.height() - side) / 2;
            canvas.box(x0 - quiet, y0 - quiet, side + 2 * quiet, side + 2 * quiet);
            canvas.color(Ui::DARK);
            for(int y = 0; y < qr.size; y++){
                for(int x = 0; x < qr.size; x++){
                    if(qrcode_getModule(&qr, x, y)){
                        canvas.box(x0 + x * scale, y0 + y * scale, scale, scale);
                    }
                }
            }
            canvas.color(Ui::LIGHT);
        }
        int textX = 72;
        char shown[40];
        canvas.font(Ui::FONT_SMALL);
        canvas.text(textX, 8, "Hotspot");
        Ui::fitText(canvas, v.hotspotName, canvas.width() - textX, shown, sizeof(shown));
        canvas.text(textX, 18, shown);
        canvas.text(textX, 32, "Password");
        // the password in two lines if it is long (5 px characters: 11 a line)
        char first[16];
        snprintf(first, sizeof(first), "%.11s", v.hotspotPassword);
        canvas.text(textX, 42, first);
        if(strlen(v.hotspotPassword) > 11){
            Ui::fitText(canvas, v.hotspotPassword + 11, canvas.width() - textX, shown, sizeof(shown));
            canvas.text(textX, 50, shown);
        }
        canvas.text(textX, 63, "L: back");
        canvas.font(Ui::FONT_TEXT);
    }

    // --- the shared state ---

    void Screens::begin(Platform* p){
        platform = p;
        draft = p->stored();
        rootScreen.screens = this;
        connectionScreen.screens = this;
        hotspotScreen.screens = this;
        networkScreen.screens = this;
        scanScreen.screens = this;
        gamepadScreen.screens = this;
        padScanScreen.screens = this;
        padInputScreen.screens = this;
        padBindingsScreen.screens = this;
        padCaptureScreen.screens = this;
        batteryScreen.screens = this;
        displayScreen.screens = this;
        infoScreen.screens = this;
        linkScreen.screens = this;
        qrScreen.screens = this;
    }

    bool Screens::wifiChanged(){
        return Settings::differ(draft, platform->stored(), Settings::APPLY_WIFI);
    }

    bool Screens::restartNeeded(){
        return Settings::needsBoardRestart(platform->stored().wifiMode, draft.wifiMode);
    }

    void Screens::applyWifi(){
        Settings::Values v = platform->stored();
        for(int f = 0; f < Settings::FIELD_COUNT; f++){
            if(Settings::spec((Settings::Field)f).apply == Settings::APPLY_WIFI){
                memcpy(Settings::fieldOf(v, (Settings::Field)f), Settings::fieldOf(draft, (Settings::Field)f),
                       Settings::spec((Settings::Field)f).size);
            }
        }
        platform->save(v);
        platform->restartWifi();
    }

    void Screens::discardWifi(){
        Settings::Values stored = platform->stored();
        for(int f = 0; f < Settings::FIELD_COUNT; f++){
            if(Settings::spec((Settings::Field)f).apply == Settings::APPLY_WIFI){
                memcpy(Settings::fieldOf(draft, (Settings::Field)f), Settings::fieldOf(stored, (Settings::Field)f),
                       Settings::spec((Settings::Field)f).size);
            }
        }
    }

    bool Screens::saveNow(Settings::Field field){
        Settings::Values v = platform->stored();
        memcpy(Settings::fieldOf(v, field), Settings::fieldOf(draft, field), Settings::spec(field).size);
        return platform->save(v);
    }
}
