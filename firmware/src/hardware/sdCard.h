#ifndef SD_CARD_H2S_H
#define SD_CARD_H2S_H

#include <stdint.h>
#include <WString.h>

class AsyncWebServerRequest;
class AsyncWebServerResponse;

/*
 * The SD card shared by the tasks (docs/firmware.md "SD card"): the black box writer, AsyncTCP (file API, the web
 * app's files, /api/blackbox) and the web task (serial fileGet, blackboxList). FatFs itself is thread safe; what is
 * not is remounting it (SD.end / SD.begin - the black box does it after a write error) under another task's
 * operation or open file: the fds of the old mount become invalid and new files may reuse their numbers.
 *
 * - Short operations (exists, open, remove, rename, listing) run under Guard.
 * - Files that stay open across calls - a download, an upload, the serial transfer - are counted as streams.
 * - remount() takes the lock and refuses while a stream is open (or closed less than a second ago: the library
 *   closes a response's file just after its disconnect callback).
 */
namespace SdCard {

    void lock();
    void unlock();

    /** Holds the lock for its scope - recursive, a guarded function may call another */
    class Guard{
    public:
        Guard(){ lock(); }
        ~Guard(){ unlock(); }
        Guard(const Guard&) = delete;
        Guard& operator=(const Guard&) = delete;
    };

    /** A file stays open after the operation (call under Guard, with the open) */
    void streamOpened();
    /** That file was closed */
    void streamClosed();
    /** streamOpened now, streamClosed when the request's connection closes (its response / upload file with it) */
    void trackRequest(AsyncWebServerRequest* request);

    /**
     * A response with the file at path, opened here (call under Guard; counted as a stream like trackRequest), or
     * nullptr if it is not a file. Content type: given, or from the extension. Use it instead of
     * request->send(SD, path): the library reads the card in the async_tcp task on core 0 and the SD driver waits
     * for every SPI transfer in a loop - a download kept that core busy until IDLE0 starved for 5 s and the task
     * watchdog reset the board (2026-10-23: after 23-80 s of downloading). This one sleeps 2 ms after every read
     * (~11 % slower): 1 ms stopped the resets, but with some builds the Wi-Fi stack still wedged within 1-3 large
     * downloads (no ARP answers until a reset) - 2 ms: none.
     */
    AsyncWebServerResponse* fileResponse(AsyncWebServerRequest* request, const String& path,
                                         const char* contentType = nullptr);

    enum Remount : uint8_t { REMOUNTED, BUSY, FAILED };
    /** SD.end() + SD.begin() unless a stream is open */
    Remount remount(uint32_t spiHz);
}

#endif
