#include "network.h"
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include "websocket.h"
#include "fileApi.h"
#include "serialLink.h"
#include "dataPacketTypes/ControllUpdatePacket.h"
#include "dataPacketTypes/RobotStatePacket.h"
#include "dataPacketTypes/ModeRequestPacket.h"
#include "dataPacketTypes/ManualPosePacket.h"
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
RobotStatePacket statePacket;
Config* config = nullptr;
Control::Channels* channels = nullptr;

/** Client mode gives up and starts the hotspot after this */
const uint32_t WIFI_CONNECT_TIMEOUT_MS = 20000;
/** For now the robot always starts its own access point, the client mode config on the SD card is ignored */
const bool ALWAYS_HOTSPOT = true;

void webSetup();
void webLoop();

/** WebSocket (AsyncTCP task) -> control loop */
void updateControls(AbstractDataPacket* p){
    ControllUpdatePacket* packet = (ControllUpdatePacket*)p;
    Blackbox::clock(millis(), packet->timestamp);   // the remote's Unix time, once per file
    channels->commands.post(Control::fromPacket(packet->getLeftX(), packet->getLeftY(),
                                                packet->getRightX(), packet->getRightY(), millis(),
                                                packet->getMaxSpeed(), packet->isActive(), packet->getStepHeight(),
                                                packet->isTilt(), packet->isQuadruped(), packet->isDance(),
                                                packet->getTempo()));
}

/** WebSocket (AsyncTCP task) -> control loop */
void requestMode(AbstractDataPacket* p){
    ModeRequestPacket* packet = (ModeRequestPacket*)p;
    static uint32_t seq = 0;
    if(packet->isKnown()){
        channels->modes.post({packet->getTarget(), ++seq});
    }
}

/** WebSocket (AsyncTCP task) -> control loop */
void updateManualPose(AbstractDataPacket* p){
    ManualPosePacket* packet = (ManualPosePacket*)p;
    if(packet->isComplete()){
        Manual::Pose pose;
        packet->copyTo(pose);
        pose.receivedMs = millis();
        channels->manualPoses.post(pose);
    }
}

void webTaskCode(void * pvParameters){
    Serial.printf("WEB -> thread running on core %d\n", xPortGetCoreID());
    webSetup();
    for(;;){
        webLoop();
        vTaskDelay(11);
    }
}

/** Access point with the hotspot config. @return true if it started */
bool startHotspot(){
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
        vTaskDelay(11);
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
    Websocket::addPacketHandler(ControllUpdatePacket::ID, updateControls);
    Websocket::addPacket(new ModeRequestPacket());
    Websocket::addPacketHandler(ModeRequestPacket::ID, requestMode);
    Websocket::addPacket(new ManualPosePacket());
    Websocket::addPacketHandler(ManualPosePacket::ID, updateManualPose);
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
void webLoop(){
    static uint32_t lastStateMs = 0, lastTelemetryMs = 0, lastLimitsMs = 0;
    uint32_t now = millis();
    AsyncWebSocket* ws = Websocket::getServer();
    SerialLink::poll();   // the serial remote: its messages, a file going out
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
    if(now - lastStateMs < Control::STATE_PERIOD_MS){
        return;
    }
    lastStateMs = now;
    ws->cleanupClients();
    Control::RobotState state;
    if((ws->count() > 0 || SerialLink::isActive()) && channels->states.read(state)){
        statePacket.set(state);
        statePacket.setController(Websocket::controllerName());
        Websocket::sendLive(&statePacket);
    }
}

}

namespace Network {
    void start(Config& robotConfig, Control::Channels& controlChannels){
        config = &robotConfig;
        channels = &controlChannels;
        controlChannels.begin();   // before the web task can post
        xTaskCreatePinnedToCore(webTaskCode, "WebThread", 10000, NULL, 6, nullptr, 0);
    }
}
