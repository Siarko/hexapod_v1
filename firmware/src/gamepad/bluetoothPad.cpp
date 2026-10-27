#include "bluetoothPad.h"
#include <Arduino.h>
#include <Preferences.h>
#include <NimBLEDevice.h>
#include <esp_bt.h>

namespace BluetoothPad {

    namespace {
        const char* PREFS = "hexpad";
        /** The pairing scan runs while the OLED's list asks for its results; stopped this long after the last ask, ms */
        const uint32_t SCAN_UNWATCHED_MS = 3000;
        /** One try to reach the paired pad, ms (another right after: the pad connects whenever it is switched on) */
        const uint32_t CONNECT_TRY_MS = 3000;
        /** Connection interval 7.5-15 ms, no latency, supervision timeout 500 ms (10 ms units) */
        const uint16_t INTERVAL_MIN = 6, INTERVAL_MAX = 12, TIMEOUT_10MS = 50;
        /** A pad's own connection parameters with a longer timeout are refused */
        const uint16_t TIMEOUT_MAX_10MS = 100;

        const NimBLEUUID HID_SERVICE((uint16_t)0x1812), REPORT((uint16_t)0x2A4D), REPORT_REFERENCE((uint16_t)0x2908);
        const NimBLEUUID DEVICE_INFO((uint16_t)0x180A), PNP_ID((uint16_t)0x2A50);
        const NimBLEUUID BATTERY_SERVICE((uint16_t)0x180F), BATTERY_LEVEL((uint16_t)0x2A19);

        portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
        bool running = false;
        PadLink::Status st;
        uint32_t stateSinceMs = 0;
        PadLink::ScanResults scanned;
        PadLink::PairState pairing = PadLink::PAIR_IDLE;
        Pad::State input;
        bool inputValid = false;
        uint32_t connectionNumber = 0;
        Pad::Kind connectedKind = Pad::KIND_UNKNOWN;

        // the UI's requests for the task
        volatile bool scanWanted = false, scanStopWanted = false, pairWanted = false, forgetWanted = false;
        volatile uint32_t scanReadMs = 0;
        PadLink::Found pairTarget;

        // the paired pad (NVS)
        char savedAddress[18] = "";
        uint8_t savedType = 0;
        char savedName[PadLink::PAD_NAME_MAX + 1] = "";

        NimBLEClient* client = nullptr;
        NimBLERemoteCharacteristic* steamFeature = nullptr;
        /** The input report parsed (the others subscribed too - see setUp - but ignored) */
        uint16_t inputHandle = 0;
        uint32_t lizardMs = 0, rssiMs = 0;

        void setState(PadLink::State s){
            portENTER_CRITICAL(&lock);
            if(st.state != s){
                st.state = s;
                stateSinceMs = millis();
            }
            portEXIT_CRITICAL(&lock);
        }

        void setError(const char* text){
            portENTER_CRITICAL(&lock);
            snprintf(st.error, sizeof(st.error), "%s", text);
            portEXIT_CRITICAL(&lock);
            if(text[0] != 0){
                Serial.printf("PAD -> %s\n", text);
            }
        }

        void loadSaved(){
            Preferences prefs;
            savedAddress[0] = savedName[0] = 0;
            savedType = 0;
            if(prefs.begin(PREFS, true)){
                prefs.getString("addr", savedAddress, sizeof(savedAddress));
                prefs.getString("name", savedName, sizeof(savedName));
                savedType = prefs.getUChar("type", 0);
                prefs.end();
            }
            portENTER_CRITICAL(&lock);
            snprintf(st.name, sizeof(st.name), "%s", savedName);
            snprintf(st.address, sizeof(st.address), "%s", savedAddress);
            portEXIT_CRITICAL(&lock);
        }

        void save(const PadLink::Found& pad){
            Preferences prefs;
            if(prefs.begin(PREFS, false)){
                prefs.putString("addr", pad.address);
                prefs.putString("name", pad.name);
                prefs.putUChar("type", pad.addressType);
                prefs.end();
            }
            loadSaved();
        }

        void clearSaved(){
            Preferences prefs;
            if(prefs.begin(PREFS, false)){
                prefs.clear();
                prefs.end();
            }
            loadSaved();
        }

        /** NimBLE's host task: an input report */
        void onReport(NimBLERemoteCharacteristic* c, uint8_t* data, size_t length, bool){
            if(c->getHandle() != inputHandle){
                return;
            }
            Pad::State parsed;
            if(!Pad::parse(connectedKind, data, length, parsed)){
                return;
            }
            portENTER_CRITICAL(&lock);
            input = parsed;
            inputValid = true;
            st.reports++;
            portEXIT_CRITICAL(&lock);
        }

        void onBattery(NimBLERemoteCharacteristic*, uint8_t* data, size_t length, bool){
            if(length >= 1){
                portENTER_CRITICAL(&lock);
                st.battery = (int8_t)data[0];
                portEXIT_CRITICAL(&lock);
            }
        }

        class ClientEvents : public NimBLEClientCallbacks{
            void onDisconnect(NimBLEClient*, int reason) override {
                portENTER_CRITICAL(&lock);
                inputValid = false;
                portEXIT_CRITICAL(&lock);
                steamFeature = nullptr;
                Serial.printf("PAD -> disconnected (reason %d)\n", reason);
                setState(savedAddress[0] != 0 ? PadLink::SEARCHING : PadLink::NO_PAD);
            }
            bool onConnParamsUpdateRequest(NimBLEClient*, const ble_gap_upd_params* params) override {
                // the pad's own wish - but never a supervision timeout that would hide a lost pad for seconds
                bool ok = params->supervision_timeout <= TIMEOUT_MAX_10MS;
                Serial.printf("PAD -> connection parameters asked: interval %u-%u, latency %u, timeout %u0 ms - %s\n",
                              params->itvl_min, params->itvl_max, params->latency, params->supervision_timeout,
                              ok ? "accepted" : "refused");
                return ok;
            }
        };
        ClientEvents clientEvents;

        class ScanEvents : public NimBLEScanCallbacks{
            void onResult(const NimBLEAdvertisedDevice* d) override {
                bool hid = d->isAdvertisingService(HID_SERVICE);
                // BLE appearance 0x03C0-0x03CF: HID (0x03C3 joystick, 0x03C4 gamepad)
                bool pad = d->haveAppearance() && (d->getAppearance() & 0xFFF0) == 0x03C0;
                if(!hid && !pad){
                    return;
                }
                std::string address = d->getAddress().toString();
                std::string name = d->getName();
                portENTER_CRITICAL(&lock);
                int at = -1;
                for(int i = 0; i < scanned.count; i++){
                    if(strcmp(scanned.found[i].address, address.c_str()) == 0){
                        at = i;
                    }
                }
                if(at < 0 && scanned.count < PadLink::FOUND_MAX){
                    at = scanned.count++;
                    scanned.found[at].name[0] = 0;
                }
                if(at >= 0){
                    PadLink::Found& f = scanned.found[at];
                    snprintf(f.address, sizeof(f.address), "%s", address.c_str());
                    if(!name.empty()){
                        snprintf(f.name, sizeof(f.name), "%s", name.c_str());
                    }else if(f.name[0] == 0){
                        snprintf(f.name, sizeof(f.name), "%s", f.address);
                    }
                    f.addressType = d->getAddress().getType();
                    f.rssi = d->getRSSI();
                }
                portEXIT_CRITICAL(&lock);
            }
            void onScanEnd(const NimBLEScanResults&, int) override {
                portENTER_CRITICAL(&lock);
                if(scanned.state == PadLink::SCAN_RUNNING){
                    scanned.state = PadLink::SCAN_DONE;
                }
                portEXIT_CRITICAL(&lock);
            }
        };
        ScanEvents scanEvents;

        /** The pad's kind: the PnP ID's vendor, else its name */
        Pad::Kind findKind(const char* name){
            NimBLERemoteService* info = client->getService(DEVICE_INFO);
            NimBLERemoteCharacteristic* pnp = info != nullptr ? info->getCharacteristic(PNP_ID) : nullptr;
            if(pnp != nullptr){
                NimBLEAttValue v = pnp->readValue();
                if(v.size() >= 3){
                    Pad::Kind kind = Pad::kindOfVendor((uint16_t)(v.data()[1] | (v.data()[2] << 8)));
                    if(kind != Pad::KIND_UNKNOWN){
                        return kind;
                    }
                }
            }
            return Pad::kindOfName(name);
        }

        /** Connected: encryption (bonding), the kind, the input report subscribed. @return "" or why not */
        const char* setUp(const char* name){
            if(!client->secureConnection()){
                return "pairing refused";
            }
            connectedKind = findKind(name);
            if(connectedKind == Pad::KIND_UNKNOWN){
                return "not a known pad";
            }
            NimBLERemoteService* hid = client->getService(HID_SERVICE);
            if(hid == nullptr){
                return "no HID service";
            }
            uint8_t wanted = Pad::reportIdOf(connectedKind);
            bool subscribed = false;
            steamFeature = nullptr;
            inputHandle = 0;
            // like the hosts the pads know: every readable characteristic read (the report map, the reports - the Xbox
            // pad sent nothing, its light blinking, while only its report was subscribed), every input report subscribed
            for(NimBLERemoteCharacteristic* c : hid->getCharacteristics(true)){
                if(c->canRead()){
                    c->readValue();
                }
                if(c->getUUID() != REPORT){
                    continue;
                }
                NimBLERemoteDescriptor* ref = c->getDescriptor(REPORT_REFERENCE);
                if(ref == nullptr){
                    continue;
                }
                NimBLEAttValue v = ref->readValue();
                if(v.size() < 2){
                    continue;
                }
                uint8_t id = v.data()[0], type = v.data()[1];   // type: 1 input, 2 output, 3 feature
                if(type == 1 && c->canNotify()){
                    bool ok = c->subscribe(true, onReport);
                    if(ok && id == wanted && inputHandle == 0){
                        inputHandle = c->getHandle();
                        subscribed = true;
                    }
                }
                if(connectedKind == Pad::KIND_STEAM && type == 3 && id == Pad::STEAM_FEATURE_REPORT_ID){
                    steamFeature = c;
                }
            }
            if(!subscribed){
                return "its report not found";
            }
            NimBLERemoteService* battery = client->getService(BATTERY_SERVICE);
            NimBLERemoteCharacteristic* level = battery != nullptr ? battery->getCharacteristic(BATTERY_LEVEL) : nullptr;
            if(level != nullptr){
                NimBLEAttValue v = level->readValue();
                if(v.size() >= 1){
                    onBattery(level, (uint8_t*)v.data(), v.size(), false);
                }
                if(level->canNotify()){
                    level->subscribe(true, onBattery);
                }
            }
            lizardMs = 0;
            return "";
        }

        /** One connection attempt (CONNECT_TRY_MS) and the set-up. @return true if connected and set up */
        bool connectTo(const char* address, uint8_t type, const char* name){
            setState(PadLink::CONNECTING);
            NimBLEAddress peer(std::string(address), type);
            client->setConnectTimeout(CONNECT_TRY_MS);
            if(!client->connect(peer)){
                return false;
            }
            Serial.printf("PAD -> connected to %s (%s)\n", name, address);
            const char* problem = setUp(name);
            if(problem[0] != 0){
                setError(problem);
                client->disconnect();
                return false;
            }
            // getRssi asks the controller and waits for its answer: never inside the lock (interrupts off -> the
            // interrupt watchdog restarted the board)
            int8_t rssi = (int8_t)client->getRssi();
            portENTER_CRITICAL(&lock);
            input = Pad::State();   // nothing from the last connection
            connectionNumber++;
            st.reports = 0;
            st.kind = connectedKind;
            st.rssi = rssi;
            st.error[0] = 0;
            portEXIT_CRITICAL(&lock);
            setState(PadLink::CONNECTED);
            Serial.printf("PAD -> %s ready (%s)\n", name, Pad::kindName(connectedKind));
            return true;
        }

        void task(void*){
            for(;;){
                vTaskDelay(pdMS_TO_TICKS(50));
                bool connected = client->isConnected();
                if(forgetWanted){
                    forgetWanted = false;
                    if(savedAddress[0] != 0){
                        NimBLEDevice::deleteBond(NimBLEAddress(std::string(savedAddress), savedType));
                    }
                    clearSaved();
                    if(connected){
                        client->disconnect();
                    }
                    setState(PadLink::NO_PAD);
                    Serial.print("PAD -> forgotten\n");
                    continue;
                }
                if(scanWanted){
                    scanWanted = false;
                    NimBLEScan* scan = NimBLEDevice::getScan();
                    scan->stop();
                    portENTER_CRITICAL(&lock);
                    scanned.state = PadLink::SCAN_RUNNING;
                    scanned.count = 0;
                    portEXIT_CRITICAL(&lock);
                    scan->setScanCallbacks(&scanEvents, true);
                    scan->setActiveScan(true);   // the names come in the scan responses
                    scan->setInterval(100);
                    scan->setWindow(90);
                    scanReadMs = millis();
                    if(!scan->start(0, false, true)){   // until stopped
                        portENTER_CRITICAL(&lock);
                        scanned.state = PadLink::SCAN_FAILED;
                        portEXIT_CRITICAL(&lock);
                    }
                    continue;
                }
                if(NimBLEDevice::getScan()->isScanning()){
                    // stopped: asked to, a pad picked, or the list gone without saying so
                    if(scanStopWanted || pairWanted || millis() - scanReadMs >= SCAN_UNWATCHED_MS){
                        NimBLEDevice::getScan()->stop();
                    }
                    scanStopWanted = false;
                    continue;
                }
                scanStopWanted = false;
                if(pairWanted){
                    pairWanted = false;
                    PadLink::Found target;
                    portENTER_CRITICAL(&lock);
                    target = pairTarget;
                    pairing = PadLink::PAIR_RUNNING;
                    portEXIT_CRITICAL(&lock);
                    if(connected){
                        client->disconnect();
                        vTaskDelay(pdMS_TO_TICKS(300));
                    }
                    if(savedAddress[0] != 0 && strcmp(savedAddress, target.address) != 0){
                        NimBLEDevice::deleteBond(NimBLEAddress(std::string(savedAddress), savedType));
                    }
                    bool ok = false;
                    for(int attempt = 0; attempt < 3 && !ok; attempt++){
                        ok = connectTo(target.address, target.addressType, target.name);
                    }
                    if(ok){
                        save(target);
                    }else{
                        if(st.error[0] == 0){
                            setError("pad not reached");
                        }
                        setState(savedAddress[0] != 0 ? PadLink::SEARCHING : PadLink::NO_PAD);
                    }
                    portENTER_CRITICAL(&lock);
                    pairing = ok ? PadLink::PAIR_DONE : PadLink::PAIR_FAILED;
                    portEXIT_CRITICAL(&lock);
                    continue;
                }
                if(connected){
                    if(steamFeature != nullptr && millis() - lizardMs >= Pad::STEAM_LIZARD_OFF_MS){
                        uint8_t report[Pad::STEAM_FEATURE_BYTES];
                        Pad::steamLizardOff(report);
                        steamFeature->writeValue(report, sizeof(report), true);
                        lizardMs = millis();
                    }
                    if(millis() - rssiMs >= 1000){
                        rssiMs = millis();
                        int8_t rssi = (int8_t)client->getRssi();
                        portENTER_CRITICAL(&lock);
                        st.rssi = rssi;
                        portEXIT_CRITICAL(&lock);
                    }
                    continue;
                }
                if(savedAddress[0] == 0){
                    setState(PadLink::NO_PAD);
                    continue;
                }
                // the paired pad: a connection attempt waits for its advertising (it reconnects when switched on)
                if(!connectTo(savedAddress, savedType, savedName)){
                    setState(PadLink::SEARCHING);
                }
            }
        }
    }

    void releaseMemory(){
        size_t before = heap_caps_get_free_size(MALLOC_CAP_8BIT);
        esp_err_t err = esp_bt_mem_release(ESP_BT_MODE_BTDM);
        Serial.printf("PAD -> Bluetooth's memory %s (heap %u -> %u)\n", err == ESP_OK ? "given to the heap" : "not released",
                      (unsigned)before, (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT));
    }

    void begin(){
        loadSaved();
        if(!NimBLEDevice::init("hexapod")){
            Serial.print("PAD -> Bluetooth did not start\n");
            return;
        }
        NimBLEDevice::setSecurityAuth(true, false, true);   // bonding, no passkey (the pads have no display), secure connections
        NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
        client = NimBLEDevice::createClient();
        client->setClientCallbacks(&clientEvents, false);
        client->setConnectionParams(INTERVAL_MIN, INTERVAL_MAX, 0, TIMEOUT_10MS);
        setState(savedAddress[0] != 0 ? PadLink::SEARCHING : PadLink::NO_PAD);
        running = xTaskCreatePinnedToCore(task, "pad", 4096, nullptr, 2, nullptr, 0) == pdPASS;
        Serial.printf("PAD -> Bluetooth on, %s%s\n", savedAddress[0] != 0 ? "waiting for " : "no pad paired",
                      savedName);
    }

    bool isRunning(){
        return running;
    }

    PadLink::Status status(){
        portENTER_CRITICAL(&lock);
        PadLink::Status s = st;
        s.seconds = (millis() - stateSinceMs) / 1000;
        portEXIT_CRITICAL(&lock);
        return s;
    }

    void startScan(){
        portENTER_CRITICAL(&lock);
        scanned.state = PadLink::SCAN_RUNNING;
        scanned.count = 0;
        portEXIT_CRITICAL(&lock);
        scanStopWanted = false;
        scanWanted = true;
    }

    void stopScan(){
        scanStopWanted = true;
    }

    PadLink::ScanResults scanResults(){
        scanReadMs = millis();
        portENTER_CRITICAL(&lock);
        PadLink::ScanResults r = scanned;
        portEXIT_CRITICAL(&lock);
        return r;
    }

    void pair(const PadLink::Found& pad){
        portENTER_CRITICAL(&lock);
        pairTarget = pad;
        pairing = PadLink::PAIR_RUNNING;
        st.error[0] = 0;
        portEXIT_CRITICAL(&lock);
        pairWanted = true;
    }

    PadLink::PairState pairState(){
        portENTER_CRITICAL(&lock);
        PadLink::PairState p = pairing;
        portEXIT_CRITICAL(&lock);
        return p;
    }

    void forget(){
        forgetWanted = true;
    }

    bool peek(Pad::State& out){
        portENTER_CRITICAL(&lock);
        bool ok = st.state == PadLink::CONNECTED;
        out = input;
        portEXIT_CRITICAL(&lock);
        return ok;
    }

    bool read(Pad::State& out, uint32_t& connection){
        portENTER_CRITICAL(&lock);
        bool ok = inputValid && st.state == PadLink::CONNECTED;
        out = input;
        connection = connectionNumber;
        portEXIT_CRITICAL(&lock);
        return ok;
    }
}
