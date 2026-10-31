#include "sdCard.h"
#include <Arduino.h>
#include <ESPAsyncWebServer.h>
#include <atomic>
#include <esp_heap_caps.h>
#include <memory>
#include <sys/stat.h>
#include <vfs_api.h>
#include <esp_vfs_fat.h>
#include <driver/sdspi_host.h>
#include <sdmmc_cmd.h>
#include <diskio_sdmmc.h>

#ifdef CPU_PROFILE
/** fileResponse's reads, reported by diagnostics/cpuProfile */
std::atomic<uint32_t> diagReadUs(0), diagReadBytes(0), diagReads(0), diagReadMaxUs(0), diagHeldBack(0);
#endif

namespace SdCard {

    static const char* const MOUNT_POINT = "/sd";
    /** VSPI - the board's wiring (SD_MMC's fixed pins are not available) */
    static const spi_host_device_t HOST = SPI3_HOST;
    /**
     * Files open at once: the black box's, one web response's (SENDING_MAX), one more (an upload, the recordings'
     * listing, a serial transfer). FatFs reserves a 4 KB sector buffer for each at the mount (FF_MAX_SS 4096 with a
     * per-file cache): 5 (the Arduino default) until 2026-10-31 cost ~9 KB more
     */
    static const int MAX_FILES = 3;
    static const uint32_t MOUNT_STACK = 4096;

    /** fs::FS over the VFS mount - File, open, exists, openNextFile... as with the Arduino SD library */
    class VfsCard : public fs::FS {
    public:
        VfsCard() : fs::FS(fs::FSImplPtr(new VFSImpl())) {}
        void setMountpoint(const char* path){ _impl->mountpoint(path); }
    };

    static VfsCard card;
    static sdmmc_card_t* mounted = nullptr;
    static bool busReady = false;

    static bool mount(uint32_t spiHz){
        if(!busReady){
            spi_bus_config_t bus = {};
            bus.mosi_io_num = MOSI;
            bus.miso_io_num = MISO;
            bus.sclk_io_num = SCK;
            bus.quadwp_io_num = -1;
            bus.quadhd_io_num = -1;
            bus.max_transfer_sz = 4096;
            esp_err_t err = spi_bus_initialize(HOST, &bus, SPI_DMA_CH_AUTO);
            if(err != ESP_OK){
                Serial.printf("SD -> SPI bus: %s\n", esp_err_to_name(err));
                return false;
            }
            gpio_set_pull_mode((gpio_num_t)MISO, GPIO_PULLUP_ONLY);   // SD in SPI mode: MISO idles high
            busReady = true;
        }
        sdmmc_host_t host = SDSPI_HOST_DEFAULT();
        host.max_freq_khz = spiHz / 1000;
        sdspi_device_config_t device = SDSPI_DEVICE_CONFIG_DEFAULT();
        device.host_id = HOST;
        device.gpio_cs = (gpio_num_t)SS;
        esp_vfs_fat_sdmmc_mount_config_t config = {};
        config.format_if_mount_failed = false;   // never formats (user: formatting is theirs to do)
        config.max_files = MAX_FILES;
        esp_err_t err = esp_vfs_fat_sdspi_mount(MOUNT_POINT, &host, &device, &config, &mounted);
        if(err != ESP_OK){
            Serial.printf("SD -> mount: %s\n", esp_err_to_name(err));
            mounted = nullptr;
            return false;
        }
        // IDF 4.4 switches from the 400 kHz probing clock only to 20 MHz or more (sdmmc_init_host_frequency) - any
        // slower clock stays at 400 kHz: set it here
        if(mounted->max_freq_khz < SDMMC_FREQ_DEFAULT){
            err = sdspi_host_set_card_clk(mounted->host.slot, mounted->max_freq_khz);
            if(err != ESP_OK){
                Serial.printf("SD -> clock %u kHz: %s\n", (unsigned)mounted->max_freq_khz, esp_err_to_name(err));
            }
        }
        card.setMountpoint(MOUNT_POINT);
        Serial.printf("SD -> SDSPI %u kHz, %s, %llu MB\n", (unsigned)mounted->max_freq_khz, mounted->cid.name,
                      (unsigned long long)mounted->csd.capacity * mounted->csd.sector_size / (1024 * 1024));
        return true;
    }

    static void unmount(){
        if(mounted != nullptr){
            card.setMountpoint(nullptr);
            esp_vfs_fat_sdcard_unmount(MOUNT_POINT, mounted);
            mounted = nullptr;
        }
    }

    struct MountCall{
        uint32_t spiHz;
        bool result;
        TaskHandle_t caller;
    };

    /**
     * mount() in its own task on core 0: the SPI driver's interrupt is allocated on the core that sets the bus up,
     * and mounting needs more stack than some callers have (FatFs)
     */
    static bool mountOnCore0(uint32_t spiHz){
        MountCall call = {spiHz, false, xTaskGetCurrentTaskHandle()};
        xTaskCreatePinnedToCore([](void* arg){
            MountCall* call = (MountCall*)arg;
            call->result = mount(call->spiHz);
#ifdef CPU_PROFILE
            Serial.printf("SD -> mount task stack left %u B\n", (unsigned)uxTaskGetStackHighWaterMark(nullptr));
#endif
            xTaskNotifyGive(call->caller);
            vTaskDelete(nullptr);
        }, "SdMount", MOUNT_STACK, &call, 5, nullptr, 0);
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        return call.result;
    }

    bool begin(uint32_t spiHz){
        return mountOnCore0(spiHz);
    }

    fs::FS& fs(){
        return card;
    }

    /** FatFs' cluster counts of the mounted card (0 without one) */
    static bool clusters(uint64_t& total, uint64_t& free){
        total = free = 0;
        if(mounted == nullptr){
            return false;
        }
        char drive[3] = {(char)('0' + ff_diskio_get_pdrv_card(mounted)), ':', 0};
        FATFS* fat;
        DWORD freeClusters;
        if(f_getfree(drive, &freeClusters, &fat) != FR_OK){
            return false;
        }
        uint64_t clusterBytes = (uint64_t)fat->csize * mounted->csd.sector_size;
        total = (uint64_t)(fat->n_fatent - 2) * clusterBytes;
        free = (uint64_t)freeClusters * clusterBytes;
        return true;
    }

    uint64_t totalBytes(){
        uint64_t total, free;
        clusters(total, free);
        return total;
    }

    uint64_t usedBytes(){
        uint64_t total, free;
        clusters(total, free);
        return total - free;
    }

    /**
     * Below this much free heap a big download sends nothing until AsyncTCP's queue has drained (B17: the queue has no
     * limit; at 1.8 KB free the Wi-Fi stack stopped). Quiet: ~57 KB free, a download in flight ~45 KB. 28 KB since
     * B30 (2026-10-24): at 16 the minimum (the black box's system record) still fell to 5-6 KB - the buffers in flight
     * go ~10 KB below the brake; at 28 it stays at 19 KB, the same 11 s for 2.6 MB. Since 2026-10-25 only big files
     * (BRAKE_FROM_SIZE).
     */
    static const size_t LOW_HEAP = 28 * 1024;
    /**
     * At most this many files are open for sending at once (2026-10-25); the other responses wait for a slot
     * (RESPONSE_TRY_AGAIN) without their file open - as browsers queue requests. Each open file costs ~10 KB of heap
     * (FatFs keeps a sector cache per file, CONFIG_FATFS_PER_FILE_CACHE, plus the C library's buffer): the responses
     * used to open their file at once - two clients loading the web app (8 files) sank the heap to 3 KB, the Wi-Fi
     * stack stopped (B17's symptom), and the VFS's 5 open files gave 404s. With the LOW_HEAP brake on every file
     * instead, the waiting responses held the memory they waited for and no file was ever sent (the web app did
     * not load).
     */
    static const int SENDING_MAX = 1;   // 2 until 2026-10-31 (MAX_FILES: one file less)
    /**
     * A file is opened for sending only with this much heap free (MALLOC_CAP_8BIT) and a block this big (2026-10-26):
     * a sending response costs ~13 KB until its last ACK (the open file, the library's send buffer of 2 MSS, the
     * unacknowledged TCP segments). With the web app's WebSocket open (control every 50 ms) one page load took
     * the heap to a 1 KB largest block (00070, reproduced in the menu): the Wi-Fi driver could not take in the ACKs
     * that would free the memory - every response stuck, the Wi-Fi dead until a reset ("no route to host").
     * Waiting happens before the first byte only (polled every ~0.5 s): mid-file RESPONSE_TRY_AGAIN can stall for
     * good (B31). Measured: ~26 KB free with the app connected - one file at a time; 5 page loads x 5 files with the
     * WebSocket sending: 25 / 25, at most 0.5 s each, the largest block >= 12 KB.
     */
    static const size_t OPEN_MIN_FREE = 20 * 1024;
    static const size_t OPEN_MIN_BLOCK = 8 * 1024;
    /** The C library's buffer of a file being sent (the Arduino default 4 KB): the reads are 1-2 KB anyway */
    static const size_t SEND_FILE_BUFFER = 512;
    /** Only files this big wait for LOW_HEAP (the recordings, B17 / B30); the web app's (17 KB at most) never do */
    static const size_t BRAKE_FROM_SIZE = 64 * 1024;

    static std::atomic<int> sending(0);

    /** One file response: its file (open only while it holds a sending slot) */
    struct FileStream{
        String path;
        File file;
        bool slot = false;
        void release(){
            if(slot){
                slot = false;
                file.close();
                sending--;
            }
        }
    };

    /** A stream closed this recently still has its file open (the library closes it after the callback) */
    static const uint32_t STREAM_SETTLE_MS = 1000;

    static std::atomic<int> streams(0);
    static std::atomic<uint32_t> lastClosedMs(0);

    static SemaphoreHandle_t mutex(){
        static SemaphoreHandle_t m = xSemaphoreCreateRecursiveMutex();
        return m;
    }

    void lock(){
        xSemaphoreTakeRecursive(mutex(), portMAX_DELAY);
    }

    void unlock(){
        xSemaphoreGiveRecursive(mutex());
    }

    void streamOpened(){
        streams++;
    }

    void streamClosed(){
        lastClosedMs = millis();
        streams--;
    }

    void trackRequest(AsyncWebServerRequest* request){
        streamOpened();
        request->onDisconnect([](){ streamClosed(); });
    }

    static const char* contentTypeOf(const String& path){
        static const char* const TYPES[][2] = {
            {".html", "text/html"}, {".htm", "text/html"}, {".css", "text/css"}, {".js", "text/javascript"},
            {".json", "application/json"}, {".png", "image/png"}, {".ico", "image/x-icon"},
            {".svg", "image/svg+xml"}, {".txt", "text/plain"},
        };
        for(const auto& type : TYPES){
            if(path.endsWith(type[0])){
                return type[1];
            }
        }
        return "application/octet-stream";
    }

    AsyncWebServerResponse* fileResponse(AsyncWebServerRequest* request, const String& path, const char* contentType){
        // its size only (stat: no file opened - its buffers would cost what the page load is short of)
        struct stat info;
        if(stat((String(MOUNT_POINT) + path).c_str(), &info) != 0 || S_ISDIR(info.st_mode)){
            return nullptr;
        }
        size_t size = info.st_size;
        auto stream = std::make_shared<FileStream>();
        stream->path = path;
        bool braked = size >= BRAKE_FROM_SIZE;
        streamOpened();
        request->onDisconnect([stream](){
            stream->release();   // cut off before the end
            streamClosed();
        });
        return request->beginResponse(contentType ? contentType : contentTypeOf(path), size,
                                      [stream, braked, size](uint8_t* buffer, size_t maxLen, size_t index) -> size_t {
            // asked again on the next ACK or poll (~0.5 s) after RESPONSE_TRY_AGAIN; AsyncTCP's task - one at a time
            if(!stream->slot){
                if(sending >= SENDING_MAX || (index == 0 && (heap_caps_get_free_size(MALLOC_CAP_8BIT) < OPEN_MIN_FREE
                        || heap_caps_get_largest_free_block(MALLOC_CAP_8BIT) < OPEN_MIN_BLOCK))){
#ifdef CPU_PROFILE
                    diagHeldBack++;
#endif
                    return RESPONSE_TRY_AGAIN;
                }
                Guard guard;
                stream->file = fs().open(stream->path, FILE_READ);
                if(!stream->file || !stream->file.seek(index)){
                    stream->file.close();
                    return 0;   // gone meanwhile: the response ends short
                }
                stream->file.setBufferSize(SEND_FILE_BUFFER);
                sending++;
                stream->slot = true;
            }
            if(braked && heap_caps_get_free_size(MALLOC_CAP_8BIT) < LOW_HEAP){
#ifdef CPU_PROFILE
                diagHeldBack++;
#endif
                return RESPONSE_TRY_AGAIN;
            }
#ifdef CPU_PROFILE
            uint32_t began = micros();
#endif
            int n = stream->file.read(buffer, maxLen);
#ifdef CPU_PROFILE
            uint32_t us = micros() - began;
            diagReadUs += us; diagReads++; diagReadBytes += n > 0 ? n : 0;
            if(us > diagReadMaxUs) diagReadMaxUs = us;
#endif
            if(n <= 0 || index + n >= size){
                stream->release();   // all read: the slot to the next file
            }
            vTaskDelay(2);   // a slower download, AsyncTCP's queue stays short (see the header)
            return n > 0 ? n : 0;
        });
    }

    Remount remount(uint32_t spiHz){
        Guard guard;
        if(streams > 0 || millis() - lastClosedMs < STREAM_SETTLE_MS){
            return BUSY;
        }
        unmount();
        return mountOnCore0(spiHz) ? REMOUNTED : FAILED;
    }
}
