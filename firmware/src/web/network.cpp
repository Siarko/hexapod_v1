#include "../diagnostics/restartNote.h"
#include "network.h"
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include "websocket.h"
#include "fileApi.h"
#include "serialLink.h"
#include "screenShot.h"
#include "remoteMessages.h"
#include "remoteCommands.h"
#include "../blackbox/blackbox.h"
#include "../control/telemetry.h"
#include "../hardware/legConfig.h"
#include "../hardware/sdCard.h"
#include "../gait/servoLimits.h"

/*
 * The web side (cleanup F-INO - it was in Hexapod.ino): the web task on core 0 (Wi-Fi, the HTTP server with the
 * WebSocket, the serial link's polling, robotState / telemetry / servo limits out) and the packet handlers that run
 * on the AsyncTCP task - to and from the control loop only through Control::Channels.
 */

namespace {

AsyncWebServer server(80);
Config* config = nullptr;
Control::Channels* channels = nullptr;

/** The web task: how often it polls (the serial link, robotState / telemetry timers), ms - 11 ticks until 2026-10-24
 * (the tick is 1 ms: the same) */
const uint32_t WEB_POLL_MS = 11;
/** Its stack, bytes; its priority - below the control loop (12) and AsyncTCP (10); core 0 with the network */
const uint32_t WEB_TASK_STACK = 10000;
const UBaseType_t WEB_TASK_PRIORITY = 6;
const BaseType_t WEB_TASK_CORE = 0;

/** robotState to the observers every this many Control::STATE_PERIOD_MS (1 s) */
const uint32_t OBSERVER_STATE_EVERY = 5;

/** Client mode gives up and starts the hotspot after this */
const uint32_t WIFI_CONNECT_TIMEOUT_MS = 20000;
/** For now the robot always starts its own access point, the client mode config on the SD card is ignored */
const bool ALWAYS_HOTSPOT = true;

void webSetup();
void webLoop();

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

/** Access point with the hotspot config. @return true if it started */
bool startHotspot(){
    static bool hooked = false;
    if(!hooked){
        hooked = true;
        WiFi.onEvent(onStation, ARDUINO_EVENT_WIFI_AP_STACONNECTED);
        WiFi.onEvent(onStation, ARDUINO_EVENT_WIFI_AP_STADISCONNECTED);
    }
    if(WiFi.softAP(config->hotspotSSID.c_str(), config->hotspotPassword.c_str())){
        Serial.printf("WEB -> AccessPoint => active, ip: %s\n", WiFi.softAPIP().toString().c_str());
        return true;
    }
    Serial.print("WEB -> AccessPoint => ERROR\n");
    return false;
}

/** Client mode with the wifi config, gives up after WIFI_CONNECT_TIMEOUT_MS. @return true if connected */
bool connectToWifi(){
    WiFi.begin(config->wifiSSID.c_str(), config->wifiPassword.c_str());
    wl_status_t lastStatus = WiFi.status();
    Serial.printf("WEB -> WiFi => Connecting to %s p:[%s]...\n", config->wifiSSID.c_str(), config->wifiPassword.c_str());
    uint32_t startMs = millis();
    while(millis() - startMs < WIFI_CONNECT_TIMEOUT_MS){
        if(WiFi.status() == WL_CONNECTED){
            Serial.printf("WEB -> WiFi => Connected, ip:%s\n", WiFi.localIP().toString().c_str());
            return true;
        }else if(WiFi.status() == WL_CONNECT_FAILED){
            Serial.print("WEB -> WiFi => Connection failed\n");
            return false;
        }else if(lastStatus != WiFi.status()){
            Serial.printf("WEB -> WiFi => %d\n", WiFi.status());
        }
        lastStatus = WiFi.status();
        vTaskDelay(pdMS_TO_TICKS(WEB_POLL_MS));
    }
    Serial.print("WEB -> WiFi => Timeout\n");
    return false;
}

void webSetup(){
    bool success = false;
    // the Wi-Fi settings come from the code/SD card at every boot - don't let the Wi-Fi stack rewrite them
    // in NVS each time (it filled the partition and the servo calibration stored there got lost)
    WiFi.persistent(false);
    if(ALWAYS_HOTSPOT || config->createHotspot){
        success = startHotspot();
    }else{
        success = connectToWifi();
        if(!success){
            // the configured network is out of reach - make the robot reachable anyway
            Serial.print("WEB -> WiFi => falling back to the hotspot\n");
            WiFi.disconnect(true);
            success = startHotspot();
        }
    }

    // the remote protocol also without Wi-Fi: the serial client uses the same packets and gets robotState
    Websocket::setCommandHandlers(COMMANDS, sizeof(COMMANDS) / sizeof(COMMANDS[0]));
    AsyncWebSocket* ws = Websocket::init();
    if(success){
        server.addHandler(ws);

        FileApi::registerHandlers(server);   // before the catch-all below
        // the black box recordings with their start time and length, from their headers (tools/blackbox.py list)
        server.on("/api/blackbox", HTTP_GET, [](AsyncWebServerRequest* request){
            request->send(200, "application/json", Blackbox::listJson());
        });

        server.on("/*", HTTP_GET, [](AsyncWebServerRequest *request){
            AsyncWebServerResponse *response;
            String msg = "";
            if(config->isStorageAvailable()){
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

        server.begin();
    }

    Serial.print("WEB -> Initialization complete\n");
}

/** Web task: the queued telemetry samples to the clients that asked, a few ticks per message */
void sendTelemetry(){
    static Control::TelemetrySample batch[Control::TELEMETRY_QUEUE / 2];
    static char text[4096];
    channels->telemetryWanted = Websocket::hasTelemetryClients();
    // drained even with nobody listening - no stale samples for the next client
    int count;
    do{
        count = 0;
        while(count < Control::TELEMETRY_QUEUE / 2 && channels->telemetry.pop(batch[count])){
            count++;
        }
        int length = count > 0 ? Control::formatTelemetry(text, sizeof(text), batch, count, channels->telemetryDropped) : 0;
        if(length > 0 && channels->telemetryWanted){
            Websocket::sendTelemetry(text, length);
        }
    }while(count == Control::TELEMETRY_QUEUE / 2);
    // the IMU while the servos are not driven: to the telemetry clients the same way
    static Control::ImuSample imu[Control::IMU_QUEUE];
    int n = 0;
    while(n < Control::IMU_QUEUE && channels->imuSamples.pop(imu[n])){
        n++;
    }
    int length = n > 0 ? Control::formatImu(text, sizeof(text), imu, n) : 0;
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
        Websocket::getServer()->closeAll();
        WiFi.softAPdisconnect(true);
        WiFi.mode(WIFI_OFF);
        vTaskDelay(pdMS_TO_TICKS(200));
        startHotspot();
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
    uint32_t now = millis();
    AsyncWebSocket* ws = Websocket::getServer();
    selfRepair();
    SerialLink::poll();   // the serial remote: its messages, a file going out
    ScreenShot::poll();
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

namespace Network {
    void start(Config& robotConfig, Control::Channels& controlChannels){
        config = &robotConfig;
        channels = &controlChannels;
        controlChannels.begin();   // before the web task can post
        // the black box's events to the remotes: queued here, sent by the web task (sendEvents)
        Blackbox::setEventListener([](const Blackbox::Event& e){ channels->events.push(e); });
        xTaskCreatePinnedToCore(webTaskCode, "WebThread", WEB_TASK_STACK, NULL, WEB_TASK_PRIORITY, nullptr, WEB_TASK_CORE);
    }
}
