#ifndef SD_CARD_H2S_H
#define SD_CARD_H2S_H

#include <stdint.h>
#include <WString.h>
#include <FS.h>

class AsyncWebServerRequest;
class AsyncWebServerResponse;

/*
 * The SD card shared by the tasks (docs/firmware.md "SD card"): the black box writer, AsyncTCP (file API, the web
 * app's files, /api/blackbox) and the web task (serial fileGet, blackboxList). FatFs itself is thread safe; what is
 * not is remounting it (unmount + mount - the black box does it after a write error) under another task's
 * operation or open file: the fds of the old mount become invalid and new files may reuse their numbers.
 *
 * - Short operations (exists, open, remove, rename, listing) run under Guard.
 * - Files that stay open across calls - a download, an upload, the serial transfer - are counted as streams.
 * - remount() takes the lock and refuses while a stream is open (or closed less than a second ago: the library
 *   closes a response's file just after its disconnect callback).
 */
namespace SdCard {

    /**
     * Mounts the card at /sd (VSPI: SCK 18, MISO 19, MOSI 23, CS 5); false = no card / unreadable. Never formats.
     * The ESP-IDF SDSPI driver, not the Arduino SD library (docs/cleanup.md F-SDSPI): data blocks go by DMA - the
     * task sleeps instead of polling the SPI (commands and the card's busy time are still polled); mounted from a
     * task on core 0, so the SPI interrupt stays off the control loop's core.
     */
    bool begin(uint32_t spiHz);
    /** The card's files (valid after a successful begin) */
    fs::FS& fs();
    uint64_t totalBytes();
    uint64_t usedBytes();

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
     * request->send(fs(), path): the file is read in the async_tcp task on core 0, one read per ACK event, and
     * AsyncTCP's event queue has no limit - when that task falls behind, the queue eats the heap and at ~2 KB free
     * the Wi-Fi stack stops for good (B17, 2026-10-23). So this one sends nothing while the free heap is low (the
     * queue drains; the library asks again on the next ACK / poll), and sleeps 2 ms after every read: a slower
     * download (230 KB/s), a shorter queue, core 0 left for the rest. (B15: with the Arduino SD driver's
     * busy-wait reads the downloads also starved IDLE0 - the task watchdog reset the board.)
     */
    AsyncWebServerResponse* fileResponse(AsyncWebServerRequest* request, const String& path,
                                         const char* contentType = nullptr);

    enum Remount : uint8_t { REMOUNTED, BUSY, FAILED };
    /** Unmount + begin() unless a stream is open */
    Remount remount(uint32_t spiHz);
}

#endif
