#include "../diagnostics/memReport.h"
#include "websocket.h"
#include "screenShot.h"
#include "remoteSettings.h"
#include "remoteCommands.h"
#include "configFile.h"
#include "../settings/settingsStore.h"
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>

#include "remoteMessages.h"
#include "controlToken.h"
#include "../blackbox/blackbox.h"
#include "serialLink.h"

AsyncWebSocket* Websocket::wsServer = nullptr;
const Websocket::CommandHandler* Websocket::commandHandlers = nullptr;
int Websocket::commandHandlerCount = 0;
uint32_t Websocket::telemetryClients[Websocket::MAX_TELEMETRY_CLIENTS] = {};
std::atomic<bool> Websocket::telemetryStarted(false);
std::atomic<bool> Websocket::tokenFreed(false);
uint32_t Websocket::simulatorClients[Websocket::MAX_TELEMETRY_CLIENTS] = {};
volatile bool Websocket::testResetAllowed = false;
portMUX_TYPE Websocket::telemetryLock = portMUX_INITIALIZER_UNLOCKED;
/** Who controls the robot - lock-free (web/controlToken.h says why) */
static ControlToken token;

/* CLIENT SETS (client ids are never 0 - AsyncWebSocket counts from 1) */
/** Adds / removes the id in a small set of client ids (0 = a free slot); the caller holds telemetryLock */
static void setMember(uint32_t* set, int size, uint32_t clientId, bool on){
    int freeSlot = -1;
    bool found = false;
    for(int i = 0; i < size; i++){
        if(set[i] == clientId){
            found = true;
            if(!on){
                set[i] = 0;
            }
        }else if(set[i] == 0 && freeSlot < 0){
            freeSlot = i;
        }
    }
    if(on && !found && freeSlot >= 0){
        set[freeSlot] = clientId;
    }
}
void Websocket::setTelemetry(uint32_t clientId, bool on){
    portENTER_CRITICAL(&telemetryLock);
    setMember(telemetryClients, MAX_TELEMETRY_CLIENTS, clientId, on);
    portEXIT_CRITICAL(&telemetryLock);
    if(on){
        telemetryStarted = true;
    }
}
void Websocket::setSimulator(uint32_t clientId, bool on){
    portENTER_CRITICAL(&telemetryLock);
    setMember(simulatorClients, MAX_TELEMETRY_CLIENTS, clientId, on);
    portEXIT_CRITICAL(&telemetryLock);
}

/* CONTROL PRIORITY (user 2026-10-23): the serial link, then the simulator over Wi-Fi, then the other remotes */
static ControlToken::Level levelOf(uint32_t clientId){
    if(clientId == Websocket::SERIAL_CLIENT){
        return ControlToken::SERIAL_LINK;   // the connection decides: the simulator over USB, the tools
    }
    return Websocket::isSimulator(clientId) ? ControlToken::SIMULATOR : ControlToken::APP;
}
bool Websocket::isSimulator(uint32_t clientId){
    bool found = false;
    portENTER_CRITICAL(&telemetryLock);
    for(int i = 0; i < MAX_TELEMETRY_CLIENTS; i++){
        found |= simulatorClients[i] == clientId;
    }
    portEXIT_CRITICAL(&telemetryLock);
    return found;
}
const char* Websocket::controllerName(){
    uint32_t holder = token.holder();
    if(holder == 0){
        return "none";
    }
    if(holder == GAMEPAD_CLIENT){
        return "gamepad";
    }
    switch(levelOf(holder)){
        case ControlToken::SERIAL_LINK: return "serial";
        case ControlToken::SIMULATOR: return "simulator";
        default: return "app";
    }
}
bool Websocket::hasTelemetryClients(){
    bool any = false;
    portENTER_CRITICAL(&telemetryLock);
    for(int i = 0; i < MAX_TELEMETRY_CLIENTS; i++){
        any |= telemetryClients[i] != 0;
    }
    portEXIT_CRITICAL(&telemetryLock);
    return any;
}
int Websocket::sendTelemetry(const char* text, size_t length){
    uint32_t ids[MAX_TELEMETRY_CLIENTS];
    portENTER_CRITICAL(&telemetryLock);
    memcpy(ids, telemetryClients, sizeof(ids));
    portEXIT_CRITICAL(&telemetryLock);
    int sent = 0;
    for(int i = 0; i < MAX_TELEMETRY_CLIENTS; i++){
        if(ids[i] == SERIAL_CLIENT){
            sent += SerialLink::sendJson(text, length);
            continue;
        }
        AsyncWebSocketClient* client = ids[i] ? Websocket::getServer()->client(ids[i]) : nullptr;
        // a slow client misses messages instead of getting them late
        if(client != nullptr && keepsUp(client, length) && client->text(text, length)){
            sent++;
        }
    }
    return sent;
}

AsyncWebSocket* Websocket::getServer(){
    return Websocket::wsServer;
}

void Websocket::setCommandHandlers(const CommandHandler* handlers, int count){
    commandHandlers = handlers;
    commandHandlerCount = count;
}
void Websocket::sendTo(uint32_t clientId, const char* text, size_t length){
    if(length == 0){
        return;
    }
    if(clientId == SERIAL_CLIENT){
        SerialLink::sendJson(text, length);
        return;
    }
    AsyncWebSocketClient* client = Websocket::getServer()->client(clientId);
    if(client != nullptr){
        client->text(text, length);
    }
}
void Websocket::sendTokenInfo(AsyncWebSocketClient* client){
    char text[48];
    size_t length = Remote::tokenInfo(token.viewFor(client->id()), text, sizeof(text));
    if(length > 0){
        client->text(text, length);
    }
}
void Websocket::sendLimits(uint32_t clientId){
    char text[320];   // on the stack: the AsyncTCP task (a WebSocket hello) and the web task (the serial one)
    sendTo(clientId, text, Remote::limits(text, sizeof(text)));
}
bool Websocket::gamepadTakesToken(){
    if(token.isOwner(GAMEPAD_CLIENT)){
        return true;
    }
    if(!token.takeIfFree(GAMEPAD_CLIENT)){
        return false;
    }
    tokenFreed = true;   // the web task tells the clients who holds it now
    Serial.print("PAD -> control token taken by the gamepad\n");
    return true;
}
void Websocket::gamepadFreesToken(){
    if(token.release(GAMEPAD_CLIENT)){
        tokenFreed = true;
    }
}
void Websocket::freeTokenOfLostController(){
    uint32_t holder = token.holder();
    if(token.release(holder)){
        tokenFreed = true;
    }
}
bool Websocket::keepsUp(AsyncWebSocketClient* client, size_t length){
    if(client->status() != WS_CONNECTED || client->queueLen() > 0){
        return false;
    }
    AsyncClient* tcp = client->client();
    if(tcp == nullptr){
        return false;
    }
    // the buffer's free space read from this task: a stale value only delays / skips one message
    size_t space = tcp->space();
    size_t waiting = space < CONFIG_LWIP_TCP_SND_BUF_DEFAULT ? CONFIG_LWIP_TCP_SND_BUF_DEFAULT - space : 0;
    return space >= length && (waiting == 0 || waiting + length <= LIVE_MAX_WAITING);
}
bool Websocket::isPrivileged(uint32_t clientId){
    return clientId == SERIAL_CLIENT || token.holder() == clientId || isSimulator(clientId);
}
void Websocket::sendLive(const char* text, size_t length, bool observersToo){
    if(length == 0){
        return;
    }
    for(AsyncWebSocketClient& client : Websocket::getServer()->getClients()){
        if((observersToo || isPrivileged(client.id())) && keepsUp(&client, length)){
            client.text(text, length);
        }
    }
    SerialLink::sendJson(text, length);
}
void Websocket::sendTokenInfoToAll(){
    for(AsyncWebSocketClient& client : Websocket::getServer()->getClients()){
        if(client.status() == WS_CONNECTED){
            sendTokenInfo(&client);
        }
    }
    if(SerialLink::isActive()){
        char text[48];
        sendTo(SERIAL_CLIENT, text, Remote::tokenInfo(token.viewFor(SERIAL_CLIENT), text, sizeof(text)));
    }
}

AsyncWebSocket* Websocket::init(){
    Websocket::wsServer = new AsyncWebSocket("/ws");
    Websocket::wsServer->onEvent(Websocket::handleEvent);
    return Websocket::wsServer;
}

void Websocket::handleEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len){
    if(type == WS_EVT_CONNECT){
        Websocket::onConnect(server, client);
    }else if(type == WS_EVT_DISCONNECT){
        Websocket::onDisconnect(server, client);
    }else if(type == WS_EVT_DATA){
         AwsFrameInfo *info = (AwsFrameInfo*)arg;
        if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
            data[len] = 0;
            Websocket::onMessage(server, client, data);
        }
    }else if(type == WS_EVT_ERROR){
        Websocket::onError(server, client, data);
    }
}

/**
 * The clients' IPs by id, kept from the connect: at the disconnect the library has dropped the TCP client
 * (remoteIP() = 0.0.0.0). Only the AsyncTCP task calls these (the WebSocket events)
 */
static const int IP_SLOTS = 8;
static struct { uint32_t id; uint32_t ip; } clientIps[IP_SLOTS] = {};
static int nextIpSlot = 0;

static uint32_t clientIp(AsyncWebSocketClient* client, bool connected){
    for(auto& slot : clientIps){
        if(slot.id == client->id()){
            uint32_t ip = slot.ip;
            if(!connected){
                slot.id = 0;
            }
            return ip;
        }
    }
    uint32_t ip = (uint32_t)client->remoteIP();
    if(connected){
        clientIps[nextIpSlot] = {client->id(), ip};
        nextIpSlot = (nextIpSlot + 1) % IP_SLOTS;
    }
    return ip;
}

/** A link event into the black box: the client and the free heap (a dropped link - 00063: the heap 31 -> 3 KB) */
static void logLink(Blackbox::LinkEvent what, AsyncWebSocketClient* client){
    char text[32];
    snprintf(text, sizeof(text), "#%u %s", (unsigned)client->id(),
             IPAddress(clientIp(client, what != Blackbox::LINK_WS_DISCONNECTED)).toString().c_str());
    Blackbox::logEvent(Blackbox::EV_LINK, millis(), what, (int32_t)ESP.getFreeHeap(), text);
}

void Websocket::enforceClientLimit(){
    for(;;){
        int connected = 0;
        AsyncWebSocketClient* oldestObserver = nullptr;
        AsyncWebSocketClient* newestSimulator = nullptr;
        uint32_t holder = token.holder();
        for(AsyncWebSocketClient& client : getServer()->getClients()){
            if(client.status() != WS_CONNECTED){
                continue;
            }
            connected++;
            if(client.id() == holder){
                continue;   // the controller is never closed
            }
            if(isSimulator(client.id())){
                if(newestSimulator == nullptr || client.id() > newestSimulator->id()){
                    newestSimulator = &client;
                }
            }else if(oldestObserver == nullptr || client.id() < oldestObserver->id()){
                oldestObserver = &client;
            }
        }
        AsyncWebSocketClient* victim = oldestObserver != nullptr ? oldestObserver : newestSimulator;
        if(connected <= MAX_WS_CLIENTS || victim == nullptr){
            return;
        }
        Serial.printf("WEB -> WebSocket client #%u closed: over %d clients\n", (unsigned)victim->id(), MAX_WS_CLIENTS);
        logLink(Blackbox::LINK_WS_CLOSED_OVER_LIMIT, victim);
        victim->close(1008, "too many clients");   // its status leaves WS_CONNECTED: not counted again
    }
}

void Websocket::onConnect(AsyncWebSocket *server, AsyncWebSocketClient *client){
    Serial.printf("WEB -> WebSocket client #%u connected from %s\n", client->id(), client->remoteIP().toString().c_str());
    logLink(Blackbox::LINK_WS_CONNECTED, client);
    // its view only - connecting takes no token (until 2026-10-23 the first WebSocket client got it, even from
    // the serial client, and an observing simulator connected first kept the phone's commands out)
    sendTokenInfo(client);
    char text[320];   // as sendTokenInfo: straight to the client (its lookup by id is not for this callback)
    size_t length = Remote::limits(text, sizeof(text));
    if(length > 0){
        client->text(text, length);
    }
}

void Websocket::onDisconnect(AsyncWebSocket *server, AsyncWebSocketClient *client){
    Serial.printf("WEB -> WebSocket client #%u disconnected\n", client->id());
    logLink(Blackbox::LINK_WS_DISCONNECTED, client);
    Websocket::setTelemetry(client->id(), false);
    Websocket::setSimulator(client->id(), false);
    if(token.release(client->id())){
        Websocket::sendTokenInfoToAll();
    }
}
void Websocket::onError(AsyncWebSocket *server, AsyncWebSocketClient *client, uint8_t *data){
    logLink(Blackbox::LINK_WS_ERROR, client);
}
void Websocket::onMessage(AsyncWebSocket *server, AsyncWebSocketClient *client, uint8_t *data){
    Websocket::handleMessage(client->id(), client->remoteIP().toString().c_str(), (char*)data);
}

void Websocket::handleMessage(uint32_t clientId, const char* who, char* data){
    // the AsyncTCP task (WebSocket) and the web task (serial): one message at a time (the token check + its handler). Lock order:
    // this mutex, then the library's locks - never taken in onConnect / onDisconnect, which run under the library's
    // client list lock (the token is lock-free for them)
    static SemaphoreHandle_t lock = xSemaphoreCreateMutex();
    xSemaphoreTake(lock, portMAX_DELAY);
    handleMessageLocked(clientId, who, data);
    xSemaphoreGive(lock);
}

/** testHeapHog's blocks (512 B each - a full heap of them leaves no big block) */
static void testHeapHog(int leaveKb){
    static const int MAX_BLOCKS = 256;
    static void** blocks = nullptr;   // the list only while blocks are held (1 KB)
    static int count = 0;
    while(count > 0){
        free(blocks[--count]);
    }
    free(blocks);
    blocks = nullptr;
    if(leaveKb > 0 && (blocks = (void**)malloc(sizeof(void*) * MAX_BLOCKS)) != nullptr){
        while(count < MAX_BLOCKS && heap_caps_get_free_size(MALLOC_CAP_8BIT) > (size_t)leaveKb * 1024 + 512){
            void* b = heap_caps_malloc(512, MALLOC_CAP_8BIT);
            if(b == nullptr){
                break;
            }
            blocks[count++] = b;
        }
    }
    Serial.printf("WEB -> testHeapHog: %d blocks held, %u B free, largest block %u B\n", count,
                  (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
}

void Websocket::handleMessageLocked(uint32_t clientId, const char* who, char* data){
    StaticJsonDocument<JSON_OBJECT_SIZE(40)> doc;
    DeserializationError err = deserializeJson(doc, data);
    if(err){
        Serial.printf("JSON Deserialization error: %s\n", err.c_str());
        return;
    }
    // read-only, anyone may watch (the simulator as an observer) - before the token is granted
    if(doc["type"] == "telemetry"){
        Websocket::setTelemetry(clientId, doc["data"]["on"] | false);
        return;
    }
    // a software reset to test the black box (menu only - no servo is driven); nothing is flushed first
    // fills the heap to test the health monitor, its popup and the self-repair (menu only, as testReset):
    // {"type":"testHeapHog","data":{"leaveKb":N}} - small blocks until N KB are left (fragmented, as B32); 0 frees all
    if(doc["type"] == "testHeapHog"){
        if(!Websocket::testResetAllowed){
            Serial.print("WEB -> testHeapHog refused (only in the menu)\n");
            return;
        }
        testHeapHog(doc["data"]["leaveKb"] | 0);
        return;
    }
    if(doc["type"] == "testReset"){
        if(Websocket::testResetAllowed){
            Serial.print("WEB -> test reset\n");
            esp_restart();
        }
        Serial.print("WEB -> test reset refused (only in the menu)\n");
        return;
    }
    // what the OLED shows (robot.py screen): anyone may, read-only
    if(doc["type"] == "screen"){
        ScreenShot::request(clientId);
        return;
    }
    // the screen as text (robot.py ui): anyone may, read-only
    // what the start took from the heap, step by step (robot.py memreport): anyone may, read-only
    if(doc["type"] == "memReport"){
        const size_t SIZE = 2048;
        char* text = (char*)malloc(SIZE);   // only for the answer
        if(text != nullptr){
            sendTo(clientId, text, MemReport::json(text, SIZE));
            free(text);
        }
        return;
    }
    if(doc["type"] == "ui"){
        ScreenShot::requestUi(clientId);
        return;
    }
    // the robot's settings (docs/firmware.md Protocol): anyone may read them, the passwords only the token holder
    if(doc["type"] == "settingsGet"){
        RemoteSettings::requestGet(clientId, token.isOwner(clientId));
        return;
    }
    // the configuration exports on the SD card: anyone may list them
    if(doc["type"] == "settingsExports"){
        RemoteSettings::requestList(clientId);
        return;
    }
    // a change / a scan / an export (the passwords) / an import: the token holder, or a client taking a free token
    if(doc["type"] == "settingsSet" || doc["type"] == "wifiScan" || doc["type"] == "settingsExport"
       || doc["type"] == "settingsImport"){
        if(!token.isOwner(clientId)){
            if(!token.takeIfFree(clientId)){
                char text[160];
                sendTo(clientId, text, Remote::settingsResult(false, "", "another client controls the robot", false,
                                                              text, sizeof(text)));
                return;
            }
            Websocket::sendTokenInfoToAll();
            Serial.printf("WEB -> control token granted to %s\n", who);
        }
        if(doc["type"] == "wifiScan"){
            RemoteSettings::requestScan(clientId);
            return;
        }
        if(doc["type"] == "settingsExport" || doc["type"] == "settingsImport"){
            const char* name = doc["data"]["name"] | "";
            if(!Remote::validConfigName(name)){
                char text[160];
                sendTo(clientId, text, Remote::settingsResult(false, "name", "1-24 of A-Z a-z 0-9 _ -", false, text, sizeof(text)));
                return;
            }
            if(doc["type"] == "settingsExport"){
                RemoteSettings::requestExport(clientId, name);
            }else{
                RemoteSettings::requestImport(clientId, name);
            }
            return;
        }
        Settings::Values values = SettingsStore::get();
        const char* key;
        const char* error;
        if(!Remote::parseSettingsSet(doc["data"].as<JsonObjectConst>(), values, key, error)){
            char text[200];
            sendTo(clientId, text, Remote::settingsResult(false, key, error, false, text, sizeof(text)));
            return;
        }
        RemoteSettings::requestSet(clientId, values);
        return;
    }
    // "Mark in log": anyone may - it only writes into the black box
    if(doc["type"] == "mark"){
        Blackbox::mark(millis(), doc["data"]["text"] | "");
        return;
    }
    // the simulator says who it is (any connection): over Wi-Fi it gets the simulator's control priority
    if(doc["type"] == "hello"){
        if(clientId != SERIAL_CLIENT && strcmp(doc["data"]["client"] | "", "simulator") == 0){
            Websocket::setSimulator(clientId, true);
        }
        sendLimits(clientId);   // the serial remote has no connect event
        return;
    }
    // the sender becomes the controller (the simulator's "Control robot") unless a client of a higher priority
    // holds it: the other remotes' commands are ignored from now on; it gives the token back with tokenFree,
    // then the next remote to send a command takes it
    if(doc["type"] == "takeControl"){
        if(token.take(clientId, levelOf)){
            Websocket::sendTokenInfoToAll();
            Serial.printf("WEB -> control token taken by %s\n", who);
        }else{
            char text[48];
            sendTo(clientId, text, Remote::tokenInfo(token.viewFor(clientId), text, sizeof(text)));
            Serial.printf("WEB -> control token refused to %s (%s holds it)\n", who, Websocket::controllerName());
        }
        return;
    }
    if(doc["type"] == "tokenFree"){
        if(token.release(clientId)){
            Websocket::sendTokenInfoToAll();
        }
        return;
    }

    const char* type = doc["type"] | "";
    const CommandHandler* handler = nullptr;
    for(int i = 0; i < commandHandlerCount && handler == nullptr; i++){
        if(strcmp(commandHandlers[i].type, type) == 0){
            handler = &commandHandlers[i];
        }
    }
    if(handler == nullptr){
        Serial.printf("No parser found for request type: %s\n", type);
        return;
    }
    // a command: takes the token if nobody holds it, ignored if another client does
    if(!token.isOwner(clientId)){
        if(!token.takeIfFree(clientId)){
            return;
        }
        Websocket::sendTokenInfoToAll();
        Serial.printf("WEB -> control token granted to %s\n", who);
    }
    if(doc.containsKey("data")){
        handler->handle(doc["data"].as<JsonObjectConst>());
    }
}
