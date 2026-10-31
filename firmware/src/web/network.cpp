#include "../diagnostics/memReport.h"
#include "../diagnostics/restartNote.h"
#include "network.h"
#include <WiFi.h>
#include <ESPmDNS.h>
#include <ESPAsyncWebServer.h>
#include "websocket.h"
#include "fileApi.h"
#include "serialLink.h"
#include "screenShot.h"
#include "remoteSettings.h"
#include "remoteMessages.h"
#include "remoteCommands.h"
#include "../blackbox/blackbox.h"
#include "../control/telemetry.h"
#include "../hardware/legConfig.h"
#include "../hardware/sdCard.h"
#include "../gait/servoLimits.h"
#include "../settings/settingsStore.h"
#include "link.h"

/*
 * The web side (cleanup F-INO - it was in Hexapod.ino): the web task on core 0 (Wi-Fi, the HTTP server with the
 * WebSocket, the serial link's polling, robotState / telemetry / servo limits out) and the packet handlers that run
 * on the AsyncTCP task - to and from the control loop only through Control::Channels.
 */

namespace {

AsyncWebServer server(80);
bool sdAvailable = false;
Control::Channels* channels = nullptr;

/** The web task: how often it polls (the serial link, robotState / telemetry timers), ms - 11 ticks until 2026-10-24
 * (the tick is 1 ms: the same) */
const uint32_t WEB_POLL_MS = 11;
/** Its stack, bytes (10000 until 2026-10-31; at 6144 only 1.2 KB were left - robotState stackFreeB[1]); its priority -
 * below the control loop (12) and AsyncTCP (10); core 0 with the network */
const uint32_t WEB_TASK_STACK = 8192;
const UBaseType_t WEB_TASK_PRIORITY = 6;
const BaseType_t WEB_TASK_CORE = 0;

/** robotState to the observers every this many Control::STATE_PERIOD_MS (1 s) */
const uint32_t OBSERVER_STATE_EVERY = 5;

/** Joining a network gives up and starts the hotspot after this */
const uint32_t WIFI_CONNECT_TIMEOUT_MS = 20000;
/** A scan's longest time on one channel, ms (scanLoop) */
const uint32_t SCAN_MS_PER_CHANNEL = 600;
/** Link::status refreshed this often, ms */
const uint32_t LINK_STATUS_MS = 500;

void webSetup();
void webLoop();
void beginServer();

/** controlUpdate (AsyncTCP task / web task) -> control loop */
void onControlUpdate(JsonObjectConst data){
    int64_t remoteTimeMs;
    uint32_t now = millis();
    Control::Command command = Remote::parseControlUpdate(data, now, remoteTimeMs);
    Blackbox::clock(now, remoteTimeMs);   // the remote's Unix time, once per file
    channels->commands.post(command);
}

/** setMode -> control loop; seq tells a new request from the one already done */
void onSetMode(JsonObjectConst data){
    static uint32_t seq = 0;
    BoardMode::Mode mode;
    if(Remote::parseSetMode(data, mode)){
        channels->modes.post({mode, ++seq});
    }
}

/** imuLevel -> control loop (it checks that the robot lies still) */
void onImuLevel(JsonObjectConst){
    static uint32_t seq = 0;
    channels->imuLevelRequests.post(++seq);
}

/** button -> control loop (the OLED's screens as if the on-board joystick was used) */
void onButton(JsonObjectConst data){
    Buttons::Button button;
    if(Remote::parseButton(data, button)){
        channels->buttons.push((uint8_t)button);
    }
}

/** manualPose -> control loop */
void onManualPose(JsonObjectConst data){
    Manual::Pose pose;
    if(Remote::parseManualPose(data, millis(), pose)){
        channels->manualPoses.post(pose);
    }
}

const Websocket::CommandHandler COMMANDS[] = {
    {Remote::CONTROL_UPDATE, onControlUpdate},
    {Remote::SET_MODE, onSetMode},
    {Remote::MANUAL_POSE, onManualPose},
    {Remote::IMU_LEVEL, onImuLevel},
    {Remote::BUTTON, onButton},
};

void webTaskCode(void * pvParameters){
    Serial.printf("WEB -> thread running on core %d\n", xPortGetCoreID());
    webSetup();
    for(;;){
        webLoop();
        vTaskDelay(pdMS_TO_TICKS(WEB_POLL_MS));
    }
}

/** A station joined / left the access point: into the black box with the free heap (the dropped links) */
static void onStation(arduino_event_id_t event, arduino_event_info_t info){
    bool joined = event == ARDUINO_EVENT_WIFI_AP_STACONNECTED;
    const uint8_t* mac = joined ? info.wifi_ap_staconnected.mac : info.wifi_ap_stadisconnected.mac;
    char text[20];
    snprintf(text, sizeof(text), "%02x:%02x:%02x:%02x:%02x:%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    Blackbox::logEvent(Blackbox::EV_LINK, millis(), joined ? Blackbox::LINK_STATION_JOINED : Blackbox::LINK_STATION_LEFT,
                       (int32_t)ESP.getFreeHeap(), text);
}

/** The link's state for the other tasks (Link::status), and the requests to the web task */
portMUX_TYPE linkLock = portMUX_INITIALIZER_UNLOCKED;
Link::Status linkStatus;
Link::ScanResults scanned;
volatile bool restartWanted = false;
volatile bool scanWanted = false;
/** The settings the link runs with, and when joining started */
Settings::Values linkSettings;
Link::State linkState = Link::OFF;
uint32_t connectStartMs = 0;
/** The network's last disconnect reason (wifi_err_reason_t, from the Wi-Fi event task) */
volatile uint8_t lastReason = 0;

/** Access point with the settings' name / password / channel. @return true if it started */
bool startHotspot(){
    static bool hooked = false;
    if(!hooked){
        hooked = true;
        WiFi.onEvent(onStation, ARDUINO_EVENT_WIFI_AP_STACONNECTED);
        WiFi.onEvent(onStation, ARDUINO_EVENT_WIFI_AP_STADISCONNECTED);
    }
    if(WiFi.softAP(linkSettings.hotspotName, linkSettings.hotspotPassword, linkSettings.hotspotChannel)){
        Serial.printf("WEB -> AccessPoint %s (channel %d) => active, ip: %s\n", linkSettings.hotspotName,
                      linkSettings.hotspotChannel, WiFi.softAPIP().toString().c_str());
        return true;
    }
    Serial.print("WEB -> AccessPoint => ERROR\n");
    return false;
}

/**
 * mDNS in hotspot mode too (~6 KB of heap): off since 2026-10-31 (user) - the hotspot's address is always 192.168.4.1;
 * on a network (wifi mode) <hostname>.local stays
 */
#ifndef MDNS_IN_HOTSPOT
#define MDNS_IN_HOTSPOT 0
#endif

/** mDNS answers for <hostname>.local (the browser's address instead of the IP) */
bool mdnsRunning = false;

/** <hostname>.local on the link that just came up (the hotspot or the network) */
void startMdns(){
    if(mdnsRunning){
        MDNS.end();
    }
    mdnsRunning = MDNS.begin(linkSettings.hostname);
    if(mdnsRunning){
        MDNS.addService("http", "tcp", 80);
    }
    Serial.printf("WEB -> mDNS %s.local %s (heap %u)\n", linkSettings.hostname, mdnsRunning ? "on" : "FAILED",
                  (unsigned)ESP.getFreeHeap());
}

/** The network dropped us / refused us: why (the link screen) */
static void onStationDisconnected(arduino_event_id_t event, arduino_event_info_t info){
    (void)event;
    // 8 (ASSOC_LEAVE) is our own disconnect - the fallback, a restart: the reason before it stays
    if(info.wifi_sta_disconnected.reason != 8){
        lastReason = info.wifi_sta_disconnected.reason;
    }
}

/** The link as the settings say: the hotspot, or joining the network (linkLoop waits for it) */
void startLink(){
    static bool hooked = false;
    if(!hooked){
        hooked = true;
        WiFi.onEvent(onStationDisconnected, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
    }
    lastReason = 0;
    linkSettings = SettingsStore::get();
    // the Wi-Fi settings come from our own settings at every boot - don't let the Wi-Fi stack rewrite them in NVS each
    // time (it filled the partition and the servo calibration stored there got lost)
    WiFi.persistent(false);
    if(linkSettings.wifiMode == Settings::WIFI_DISABLED || linkSettings.wifiMode == Settings::WIFI_BLUETOOTH){
        WiFi.mode(WIFI_OFF);
        linkState = Link::TURNED_OFF;
        Serial.print(linkSettings.wifiMode == Settings::WIFI_BLUETOOTH ? "WEB -> WiFi => off: Bluetooth mode (settings)\n"
                     : "WEB -> WiFi => disabled (settings) - USB and the robot's screen only\n");
        return;
    }
    bool network = linkSettings.wifiMode == Settings::WIFI_NETWORK && linkSettings.networkName[0] != 0;
    if(!network){
        WiFi.mode(WIFI_AP);
        MemReport::mark("wifi on (ap)");
        linkState = startHotspot() ? Link::HOTSPOT : Link::OFF;
        MemReport::mark("hotspot up");
#if MDNS_IN_HOTSPOT
        if(linkState != Link::OFF){
            startMdns();
            MemReport::mark("mdns");
        }
#endif
        return;
    }
    WiFi.mode(WIFI_STA);
    MemReport::mark("wifi on (sta)");
    WiFi.setHostname(linkSettings.hostname);
    WiFi.begin(linkSettings.networkName, linkSettings.networkPassword[0] != 0 ? linkSettings.networkPassword : nullptr);
    Serial.printf("WEB -> WiFi => joining %s as %s...\n", linkSettings.networkName, linkSettings.hostname);
    linkState = Link::CONNECTING;
    connectStartMs = millis();
}

/** Everything off: the clients, the access point, the network */
void stopLink(){
    if(mdnsRunning){
        MDNS.end();
        mdnsRunning = false;
    }
    if(Websocket::getServer() != nullptr){
        Websocket::getServer()->closeAll();
    }
    WiFi.scanDelete();
    WiFi.softAPdisconnect(true);
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    linkState = Link::OFF;
    vTaskDelay(pdMS_TO_TICKS(200));
}

void restartLink(){
    stopLink();
    startLink();
}

/** Web task: joining a network - connected, or the hotspot after the timeout; a lost network is joined again */
void linkLoop(uint32_t now){
    static uint32_t boardRestartAtMs = 0;
    if(boardRestartAtMs != 0 && (int32_t)(now - boardRestartAtMs) >= 0){
        Serial.print("WEB -> restarting the board (Bluetooth is set up at boot)\n");
        esp_restart();
    }
    if(restartWanted && boardRestartAtMs == 0
       && Settings::needsBoardRestart(linkSettings.wifiMode, SettingsStore::get().wifiMode)){
        restartWanted = false;
        // after the answers / the OLED's "Restarting..." went out
        boardRestartAtMs = now + 1500;
        Blackbox::logEvent(Blackbox::EV_TEXT, now, 0, 0, "board restarts (Bluetooth setting)");
    }
    if(restartWanted){
        restartWanted = false;
        Serial.print("WEB -> WiFi => restarting with the new settings\n");
        Blackbox::logEvent(Blackbox::EV_TEXT, now, 0, 0, "Wi-Fi restarted (settings)");
        restartLink();
        beginServer();
        now = millis();
    }
    wl_status_t status = WiFi.status();
    if(linkState == Link::CONNECTING){
        if(status == WL_CONNECTED){
            linkState = Link::CONNECTED;
            Serial.printf("WEB -> WiFi => connected to %s, ip: %s\n", linkSettings.networkName, WiFi.localIP().toString().c_str());
            startMdns();
            Blackbox::logEvent(Blackbox::EV_TEXT, now, 0, 0, "Wi-Fi: joined the network");
        }else if(now - connectStartMs >= WIFI_CONNECT_TIMEOUT_MS){
            // out of reach / a wrong password: the robot reachable anyway
            Serial.printf("WEB -> WiFi => could not join %s (status %d): falling back to the hotspot\n",
                          linkSettings.networkName, status);
            Blackbox::logEvent(Blackbox::EV_TEXT, now, 0, 0, "Wi-Fi: network not joined, hotspot instead");
            WiFi.disconnect(true);
            WiFi.mode(WIFI_AP);
            linkState = startHotspot() ? Link::FALLBACK : Link::OFF;
            if(mdnsRunning){
                MDNS.end();   // the network's
                mdnsRunning = false;
            }
#if MDNS_IN_HOTSPOT
            if(linkState != Link::OFF){
                startMdns();
            }
#endif
        }
    }else if(linkState == Link::CONNECTED && status != WL_CONNECTED){
        Serial.print("WEB -> WiFi => the network was lost, joining again\n");
        linkState = Link::CONNECTING;
        connectStartMs = now;
        WiFi.reconnect();
    }
}

/** Web task: a scan asked for - started (async; the hotspot needs the station side on for it), collected when done */
void scanLoop(){
    static bool running = false;
    if(scanWanted && !running){
        scanWanted = false;
        if((WiFi.getMode() & WIFI_MODE_STA) == 0){
            WiFi.mode((WiFi.getMode() & WIFI_MODE_AP) ? WIFI_AP_STA : WIFI_STA);
        }
        WiFi.scanDelete();
        // the library gives up after 20 x the time per channel: with the hotspot running the radio keeps going back to
        // its channel and a scan takes ~7.5 s (2026-10-27) - 300 ms (6 s) failed, 600 ms (12 s) leaves room
        bool started = WiFi.scanNetworks(true, false, false, SCAN_MS_PER_CHANNEL) == WIFI_SCAN_RUNNING;
        portENTER_CRITICAL(&linkLock);
        scanned.state = started ? Link::SCAN_RUNNING : Link::SCAN_FAILED;
        scanned.count = 0;
        portEXIT_CRITICAL(&linkLock);
        running = started;
        Serial.printf("WEB -> WiFi scan %s\n", started ? "started" : "FAILED to start");
        return;
    }
    if(!running){
        return;
    }
    int16_t found = WiFi.scanComplete();
    if(found == WIFI_SCAN_RUNNING){
        return;
    }
    running = false;
    Link::ScanResults results;
    results.state = found < 0 ? Link::SCAN_FAILED : Link::SCAN_DONE;
    for(int i = 0; i < found; i++){
        String name = WiFi.SSID(i);
        if(name.length() == 0 || name.length() > (unsigned)Settings::WIFI_NAME_MAX){
            continue;   // hidden / not a name we can store
        }
        int8_t rssi = WiFi.RSSI(i);
        int at = -1;
        for(int k = 0; k < results.count; k++){
            if(strcmp(results.networks[k].name, name.c_str()) == 0){
                at = k;
            }
        }
        if(at >= 0){
            if(rssi > results.networks[at].rssi){
                results.networks[at].rssi = rssi;   // the strongest of its access points
            }
            continue;
        }
        if(results.count >= Link::SCAN_MAX && rssi <= results.networks[results.count - 1].rssi){
            continue;
        }
        Link::Network n;
        strncpy(n.name, name.c_str(), sizeof(n.name));
        n.name[sizeof(n.name) - 1] = 0;
        n.rssi = rssi;
        n.secured = WiFi.encryptionType(i) != WIFI_AUTH_OPEN;
        int k = results.count < Link::SCAN_MAX ? results.count++ : Link::SCAN_MAX - 1;
        // insertion: strongest first
        while(k > 0 && results.networks[k - 1].rssi < rssi){
            results.networks[k] = results.networks[k - 1];
            k--;
        }
        results.networks[k] = n;
    }
    WiFi.scanDelete();
    if(linkState == Link::HOTSPOT || linkState == Link::FALLBACK){
        WiFi.mode(WIFI_AP);   // the station side only for the scan
    }else if(linkState == Link::TURNED_OFF){
        WiFi.mode(WIFI_OFF);   // the radio was on only for the scan
    }
    portENTER_CRITICAL(&linkLock);
    scanned = results;
    portEXIT_CRITICAL(&linkLock);
    Serial.printf("WEB -> WiFi scan: %d networks\n", results.count);
}

/** Web task: Link::status for the other tasks */
void publishLinkStatus(){
    Link::Status s;
    s.state = linkState;
    bool ap = linkState == Link::HOTSPOT || linkState == Link::FALLBACK;
    bool down = linkState == Link::OFF || linkState == Link::TURNED_OFF;
    if(!down){
        strncpy(s.name, ap ? linkSettings.hotspotName : linkSettings.networkName, sizeof(s.name));
        s.name[sizeof(s.name) - 1] = 0;
    }
    if(!down && linkState != Link::CONNECTING){   // joining: no address yet (it would say 0.0.0.0)
        snprintf(s.ip, sizeof(s.ip), "%s", (ap ? WiFi.softAPIP() : WiFi.localIP()).toString().c_str());
        snprintf(s.mac, sizeof(s.mac), "%s", (ap ? WiFi.softAPmacAddress() : WiFi.macAddress()).c_str());
    }
    s.stations = ap ? WiFi.softAPgetStationNum() : 0;
    s.clients = Websocket::getServer() != nullptr ? Websocket::getServer()->count() : 0;
    s.rssi = linkState == Link::CONNECTED ? WiFi.RSSI() : 0;
    if(linkState == Link::CONNECTED){
        snprintf(s.gateway, sizeof(s.gateway), "%s", WiFi.gatewayIP().toString().c_str());
    }
    s.channel = down ? 0 : ap ? linkSettings.hotspotChannel : WiFi.channel();
    static Link::State lastState = Link::OFF;
    static uint32_t stateSinceMs = 0;
    uint32_t now = millis();
    if(linkState != lastState){
        lastState = linkState;
        stateSinceMs = now;
    }
    s.seconds = (now - stateSinceMs) / 1000;
    if(linkState == Link::CONNECTING){
        uint32_t elapsed = now - connectStartMs;
        s.secondsLeft = elapsed >= WIFI_CONNECT_TIMEOUT_MS ? 0 : (WIFI_CONNECT_TIMEOUT_MS - elapsed + 999) / 1000;
    }
    s.reason = lastReason;
    if(mdnsRunning){
        snprintf(s.host, sizeof(s.host), "%s.local", linkSettings.hostname);
    }
    portENTER_CRITICAL(&linkLock);
    linkStatus = s;
    portEXIT_CRITICAL(&linkLock);
}

/**
 * The HTTP server (the WebSocket inside it) once the Wi-Fi is up: with the Wi-Fi disabled from the boot the network stack
 * isn't started and binding the server's socket would fail - it begins when the Wi-Fi is first switched on
 */
void beginServer(){
    static bool started = false;
    if(!started && linkState != Link::OFF && linkState != Link::TURNED_OFF){
        server.begin();
        started = true;
    }
}

void webSetup(){
    startLink();

    // the remote protocol also without Wi-Fi: the serial client uses the same packets and gets robotState
    Websocket::setCommandHandlers(COMMANDS, sizeof(COMMANDS) / sizeof(COMMANDS[0]));
    AsyncWebSocket* ws = Websocket::init();
    {
        server.addHandler(ws);

        FileApi::registerHandlers(server);   // before the catch-all below
        // the black box recordings with their start time and length, from their headers (tools/blackbox.py list)
        server.on("/api/blackbox", HTTP_GET, [](AsyncWebServerRequest* request){
            request->send(200, "application/json", Blackbox::listJson());
        });

        server.on("/*", HTTP_GET, [](AsyncWebServerRequest *request){
            AsyncWebServerResponse *response;
            String msg = "";
            if(sdAvailable){
                String url = request->url();
                url = url.endsWith("/") ? url+"index.html":url;
                SdCard::Guard guard;
                response = SdCard::fileResponse(request, url);   // content type from the extension
                if(response != nullptr){
                    msg = "OK (200)";
                }else{
                    response = request->beginResponse(404, "text/html", "Requested file was not found");
                    msg = "Not found (404)";
                }
            }else{
                msg = "NO SD (500)";
                response = request->beginResponse(500, "text/html", "SD card not available");
            }
            request->send(response);
            Serial.printf("REQUEST[GET]: %s -> %s\n", request->url().c_str(), msg.c_str());
        });

    }
    MemReport::mark("handlers");
    beginServer();
    MemReport::mark("server");

    Serial.print("WEB -> Initialization complete\n");
}

/** Web task: the queued telemetry samples to the clients that asked, a few ticks per message */
void sendTelemetry(){
    // the buffers (6.5 KB) only while someone subscribes (the simulator) - not kept in RAM for the phone
    struct Buffers{
        Control::TelemetrySample batch[Control::TELEMETRY_QUEUE / 2];
        char text[4096];
        Control::ImuSample imu[Control::IMU_QUEUE];
    };
    static Buffers* buffers = nullptr;
    channels->telemetryWanted = Websocket::hasTelemetryClients();
    if(channels->telemetryWanted && buffers == nullptr){
        buffers = (Buffers*)malloc(sizeof(Buffers));
    }else if(!channels->telemetryWanted && buffers != nullptr){
        free(buffers);
        buffers = nullptr;
    }
    if(buffers == nullptr){
        // drained even with nobody listening - no stale samples for the next client
        Control::TelemetrySample sample;
        while(channels->telemetry.pop(sample)){
        }
        Control::ImuSample imuSample;
        while(channels->imuSamples.pop(imuSample)){
        }
        return;
    }
    Control::TelemetrySample* batch = buffers->batch;
    char* text = buffers->text;
    const size_t textSize = sizeof(buffers->text);
    int count;
    do{
        count = 0;
        while(count < Control::TELEMETRY_QUEUE / 2 && channels->telemetry.pop(batch[count])){
            count++;
        }
        int length = count > 0 ? Control::formatTelemetry(text, textSize, batch, count, channels->telemetryDropped) : 0;
        if(length > 0 && channels->telemetryWanted){
            Websocket::sendTelemetry(text, length);
        }
    }while(count == Control::TELEMETRY_QUEUE / 2);
    // the IMU while the servos are not driven: to the telemetry clients the same way
    Control::ImuSample* imu = buffers->imu;
    int n = 0;
    while(n < Control::IMU_QUEUE && channels->imuSamples.pop(imu[n])){
        n++;
    }
    int length = n > 0 ? Control::formatImu(text, textSize, imu, n) : 0;
    if(length > 0 && channels->telemetryWanted){
        Websocket::sendTelemetry(text, length);
    }
}

/**
  * Web task: the servo travel from the calibration (planner legs, as the gait plans with it) to the telemetry clients -
  * to a client that just subscribed, and to all when the calibration changed (checked once a second)
  */
void sendServoLimits(bool force){
    static float sentCenter[LegConfig::LEG_COUNT][3], sentHalf[LegConfig::LEG_COUNT][3];
    static bool sent = false;
    float center[LegConfig::LEG_COUNT][3], half[LegConfig::LEG_COUNT][3];
    for(int i = 0; i < LegConfig::LEG_COUNT; i++){
        Gait::JointLimits l = Gait::limitsFromCalibration(LegConfig::calibration[LegConfig::PLANNER_TO_FIRMWARE_LEG[i]],
                                                          Gait::RobotGeometry::LEGS[i]);
        for(int j = 0; j < 3; j++){
            center[i][j] = l.center[j];
            half[i][j] = l.half[j];
        }
    }
    bool changed = !sent || memcmp(center, sentCenter, sizeof(center)) != 0 || memcmp(half, sentHalf, sizeof(half)) != 0;
    if(!force && !changed){
        return;
    }
    static char text[512];
    int length = Control::formatServoLimits(text, sizeof(text), center, half, LegConfig::LEG_COUNT);
    if(length > 0){
        Websocket::sendTelemetry(text, length);
        memcpy(sentCenter, center, sizeof(center));
        memcpy(sentHalf, half, sizeof(half));
        sent = true;
    }
}

/** Web task: the robot state to every remote, every Control::STATE_PERIOD_MS; the telemetry */
/** Web task: the black box's events to every remote (WebSocket, serial) as they come */
void sendEvents(){
    static char text[256];
    Blackbox::Event e;
    for(int n = 0; n < Control::EVENT_QUEUE && channels->events.pop(e); n++){
        if(Websocket::getServer()->count() > 0 || SerialLink::isActive()){
            Websocket::sendLive(text, Remote::event(e, text, sizeof(text)));
        }
    }
}

/**
 * The health monitor's self-repair (diagnostics/health.h, the menu only - no servo is driven): the Wi-Fi starved of
 * memory (B32: a dead Wi-Fi that never came back) -> restart the access point (its clients and their buffers go);
 * still starved -> restart the board, a note for the next boot's popup
 */
void selfRepair(){
    uint8_t repair = channels->repair;
    if(repair == Health::REPAIR_NONE){
        return;
    }
    channels->repair = Health::REPAIR_NONE;
    if(repair == Health::REPAIR_WIFI){
        Serial.print("HEALTH -> the Wi-Fi is starved of memory: restarting it\n");
        Blackbox::logEvent(Blackbox::EV_TEXT, millis(), 0, 0, "self-repair: Wi-Fi restarted (no memory)");
        restartLink();
    }else if(repair == Health::REPAIR_BOARD){
        Serial.print("HEALTH -> still starved of memory: restarting the board\n");
        Blackbox::logEvent(Blackbox::EV_TEXT, millis(), 0, 0, "self-repair: board restart (no memory)");
        RestartNote::leave(Health::RESTART_NO_MEMORY);
        Serial.flush();
        esp_restart();
    }
}

void webLoop(){
    static uint32_t lastStateMs = 0, lastTelemetryMs = 0, lastLimitsMs = 0;
    static bool memReported = false;
    if(!memReported && millis() > 4000){
        // what followed the start too (AsyncTCP's task, the first events)
        memReported = true;
        MemReport::mark("settled (4 s)");
        MemReport::print();
    }
    uint32_t now = millis();
    AsyncWebSocket* ws = Websocket::getServer();
    selfRepair();
    linkLoop(now);
    scanLoop();
    static uint32_t lastLinkMs = 0;
    if(now - lastLinkMs >= LINK_STATUS_MS){
        lastLinkMs = now;
        publishLinkStatus();
    }
    SerialLink::poll();   // the serial remote: its messages, a file going out
    ScreenShot::poll();
    RemoteSettings::poll(*channels);
    if(Websocket::takeTokenFreed()){
        Websocket::sendTokenInfoToAll();   // the lost controller's token (the control loop freed it)
    }
    bool started = Websocket::takeTelemetryStart();
    if(started || now - lastLimitsMs >= 1000){
        lastLimitsMs = now;
        sendServoLimits(started);
    }
    if(now - lastTelemetryMs >= Control::TELEMETRY_PERIOD_MS){
        lastTelemetryMs = now;
        sendTelemetry();
    }
    sendEvents();
    if(now - lastStateMs < Control::STATE_PERIOD_MS){
        return;
    }
    lastStateMs = now;
    ws->cleanupClients();
    Websocket::enforceClientLimit();
    // the observers (neither controlling nor a simulator) once a second - less for the Wi-Fi to carry
    static uint32_t stateCount = 0;
    bool observersToo = stateCount++ % OBSERVER_STATE_EVERY == 0;
    Control::RobotState state;
    if((ws->count() > 0 || SerialLink::isActive()) && channels->states.read(state)){
        static char text[1536];
        Websocket::sendLive(text, Remote::robotState(state, Websocket::controllerName(), text, sizeof(text)), observersToo);
    }
}

}

namespace Link {
    Status status(){
        portENTER_CRITICAL(&linkLock);
        Status copy = linkStatus;
        portEXIT_CRITICAL(&linkLock);
        return copy;
    }

    void requestRestart(){
        restartWanted = true;
    }

    void requestScan(){
        portENTER_CRITICAL(&linkLock);
        scanned.state = SCAN_RUNNING;
        scanned.count = 0;
        portEXIT_CRITICAL(&linkLock);
        scanWanted = true;
    }

    ScanResults scanResults(){
        portENTER_CRITICAL(&linkLock);
        ScanResults copy = scanned;
        portEXIT_CRITICAL(&linkLock);
        return copy;
    }
}

namespace Network {
    void start(bool sdCardAvailable, Control::Channels& controlChannels){
        sdAvailable = sdCardAvailable;
        channels = &controlChannels;
        controlChannels.begin();   // before the web task can post
        // the black box's events to the remotes: queued here, sent by the web task (sendEvents)
        Blackbox::setEventListener([](const Blackbox::Event& e){ channels->events.push(e); });
        xTaskCreatePinnedToCore(webTaskCode, "WebThread", WEB_TASK_STACK, NULL, WEB_TASK_PRIORITY, nullptr, WEB_TASK_CORE);
    }
}
