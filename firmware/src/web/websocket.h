#ifndef WEBSOCKET_H2S_H
#define WEBSOCKET_H2S_H

#include <atomic>

#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>

class Websocket{
    public:
    
    static AsyncWebSocket* init();
    static AsyncWebSocket* getServer();
    static void handleEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len);

    /** The serial port as a client (web/serialLink.h) - AsyncWebSocket counts its clients from 1 up */
    static const uint32_t SERIAL_CLIENT = 0x80000000u;
    /** The Bluetooth gamepad's id for the token (gamepad/bluetoothPad.h) - an app's level */
    static const uint32_t GAMEPAD_CLIENT = 0x80000001u;
    /** The gamepad's command (the control loop): takes the token if free. @return true if it holds it */
    static bool gamepadTakesToken();
    /** The gamepad gone: its token freed */
    static void gamepadFreesToken();

    /**
     * A message from a client - a WebSocket text frame or a serial line, the same handling (control token,
     * packets). Any task: serialised by a mutex. data is parsed in place.
     */
    static void handleMessage(uint32_t clientId, const char* who, char* data);

    /** A message (web/remoteMessages.h) to one client, WebSocket or serial */
    static void sendTo(uint32_t clientId, const char* text, size_t length);
    /**
     * Live data (robotState) to every client, the serial one too (once it has spoken) - a WebSocket client whose
     * link falls behind misses it (keepsUp). observersToo false: only the controller, the simulators and the serial link
     */
    static void sendLive(const char* text, size_t length, bool observersToo = true);
    /**
     * At most this many WebSocket clients (2026-10-26, B32: each costs memory the Wi-Fi needs); the web task closes the
     * extra ones (enforceClientLimit) - the oldest observer first, never the controller
     */
    static const int MAX_WS_CLIENTS = 3;
    /** Closes the clients over MAX_WS_CLIENTS (the web task) */
    static void enforceClientLimit();
    /** The client controls the robot or is a simulator: it gets everything at the full rate (the others: observers) */
    static bool isPrivileged(uint32_t clientId);
    /** Who holds the control token, to every client - each from its own point of view (1 = you, 0 = another, -1 = nobody) */
    static void sendTokenInfoToAll();
    /** The ranges the robot applies (Remote::limits) to one remote - on its hello (onConnect sends them itself) */
    static void sendLimits(uint32_t clientId);

    /** Who controls the robot, for robotState: "serial", "simulator", "app" or "none" */
    static const char* controllerName();
    /** The WebSocket client introduced itself as the simulator (hello) */
    static bool isSimulator(uint32_t clientId);

    /** Some client asked for the telemetry ({"type":"telemetry","data":{"on":true}}) */
    static bool hasTelemetryClients();
    /** The text to every client that asked for the telemetry, if its link keeps up (keepsUp). @return how many got it */
    static int sendTelemetry(const char* text, size_t length);
    /** A client asked for the telemetry since the last call (it needs the servo limits once) - clears the request */
    static bool takeTelemetryStart(){ return telemetryStarted.exchange(false); }
    /**
     * The controller is lost (Control::ControllerWatchdog): whoever holds the control token loses it - a serial client
     * never disconnects, its token stayed and locked the other remotes out. Any task (the control loop): the token is
     * atomic, the clients hear of it from the web task (takeTokenFreed)
     */
    static void freeTokenOfLostController();
    /**
     * The control loop changed the token since the last call (freeTokenOfLostController, the gamepad took / freed it) -
     * tell the clients (web task)
     */
    static bool takeTokenFreed(){ return tokenFreed.exchange(false); }

    /**
     * {type:"testReset"} restarts the board (esp_restart) - to test the black box's tail after a reset.
     * Only while allowed (the control loop allows it in the menu: no servo is driven then).
     */
    static void setTestResetAllowed(bool allowed){ testResetAllowed = allowed; }
    /** A command type the remotes may send (the control token guards it) and what handles its `data` object */
    struct CommandHandler{
        const char* type;
        void (*handle)(JsonObjectConst data);
    };
    /** The commands (web/network.cpp; web/remoteCommands.h parses them) - before any client can send */
    static void setCommandHandlers(const CommandHandler* handlers, int count);

    private:
    /** tokenInfo as this client sees it (directly - onConnect runs under the library's client list lock) */
    static void sendTokenInfo(AsyncWebSocketClient* client);
    static AsyncWebSocket* wsServer;
    static const CommandHandler* commandHandlers;
    static int commandHandlerCount;

    static volatile bool testResetAllowed;
    static const int MAX_TELEMETRY_CLIENTS = 4;
    /**
     * Live data waits at most this much in a client's TCP send buffer (not acknowledged yet), bytes: ~300 ms of
     * telemetry. The library queues up to 32 messages per client - after a Wi-Fi slowdown the queue stayed full and
     * the simulator showed the robot seconds late for good (cleanup B25).
     */
    static const size_t LIVE_MAX_WAITING = 2048;
    /** A live message of length bytes may go to the client now: nothing in its queue, little in its TCP buffer */
    static bool keepsUp(AsyncWebSocketClient* client, size_t length);
    /** Client ids, 0 = free; written by the AsyncTCP task, read by the web task - under telemetryLock */
    static uint32_t telemetryClients[MAX_TELEMETRY_CLIENTS];
    static portMUX_TYPE telemetryLock;
    static void setTelemetry(uint32_t clientId, bool on);
    static std::atomic<bool> telemetryStarted;
    static std::atomic<bool> tokenFreed;
    /** WebSocket clients that said {type:"hello",data:{client:"simulator"}} - control priority 2; under telemetryLock */
    static uint32_t simulatorClients[MAX_TELEMETRY_CLIENTS];
    static void setSimulator(uint32_t clientId, bool on);


    static void onConnect(AsyncWebSocket *server, AsyncWebSocketClient *client);
    static void onDisconnect(AsyncWebSocket *server, AsyncWebSocketClient *client);
    static void onMessage(AsyncWebSocket *server, AsyncWebSocketClient *client, uint8_t *data);
    static void handleMessageLocked(uint32_t clientId, const char* who, char* data);
    static void onError(AsyncWebSocket *server, AsyncWebSocketClient *client, uint8_t *data);
};

#endif