#ifndef BLACKBOX_H2S_H
#define BLACKBOX_H2S_H

#include <stdint.h>
#include <Arduino.h>
#include "record.h"
#include "state.h"

/*
 * Black box: a flight recorder of the walking sessions on the SD card (docs/firmware.md "Black box").
 * log() copies a record into a queue and never waits - from any task (the control loop: ticks; the web
 * task: marks, the remote's clock); a full queue drops the record and counts it. A low priority task on
 * core 0 writes the queue to /blackbox/NNNNN.hbb in 4 KB blocks and flushes every second (a power loss
 * costs at most that). One file per session: created by start() (walk / manual began), closed by stop() (back to
 * the menu) once the records queued before it are written.
 * Without a card everything is dropped quietly - the robot works as usual. After a write error (checked: the
 * file's size on the card after every flush) the card is remounted and the recording goes on in a new file.
 */
namespace Blackbox {

    /**
     * The SD card's SPI clock (SdCard::begin, also the remount): the SDSPI driver's default speed (2026-10-23: reads
     * 1.37 MB/s, writes ~0.85 MB/s on the robot's card, CRC on; the Arduino library ran 4 MHz)
     */
    const uint32_t SD_SPI_HZ = 20000000;

    struct Status{
        State state = NO_CARD;
        uint32_t session = 0;       // the file number
        uint32_t bytes = 0;         // written to the file so far
        uint32_t dropped = 0;       // records lost (the queue was full, or the card failed) since boot
        uint32_t marks = 0;         // "Mark in log" received
        uint32_t errors = 0;        // write errors since boot (each: card remounted, a new file)
        uint32_t queueMax = 0;      // the most records waiting in the queue at once, since boot
    };

    /** After SdCard::begin() - nothing is recorded without a card */
    void begin(bool card);
    /**
     * Walk / manual began: the writer opens a new file (the first call of a session).
     * @param header the calibration as it is now (session and start time are set here)
     */
    void start(const Header& header);
    /**
     * The session is over (walk / manual left): the records queued so far still go into its file, then it is closed;
     * the next start() creates a new one. Nothing is recorded meanwhile. False: the queue was full - call it again
     * (never waits)
     */
    bool stop();
    bool isStarted();
    /** A RECORD_SIZE record (Tick / Event / System) - any task, never blocks */
    void log(const void* record);
    void logEvent(EventCode code, uint32_t ms, int32_t a = 0, int32_t b = 0, const char* text = nullptr);

    /**
     * Every event logEvent gets - recorded or not (outside a session too) - also to this (the remotes' live log: the web
     * side queues it, docs/firmware.md Protocol "event"). Called from the caller's task: it must only queue.
     */
    typedef void (*EventListener)(const Event& event);
    void setEventListener(EventListener listener);
    /** "Mark in log" from a remote */
    void mark(uint32_t ms, const char* text);
    /**
     * The remote's Unix time in ms at millis() ms - remembered (the file's header gets the start time,
     * also afterwards) and logged once per file
     */
    void clock(uint32_t ms, int64_t remoteMs);
    /**
     * The recordings, JSON: [{name, size, start (Unix ms, 0 = unknown), seconds, id, recording}] - from their
     * headers and last records, nothing downloaded. Any task (the SD card is locked by FatFs).
     */
    String listJson();
    /**
     * The file being recorded (or about to get more records) - the file API must not delete or overwrite it:
     * FatFs here does not lock open files (FF_FS_LOCK 0). Case-insensitive like FAT.
     */
    bool isRecordingPath(const char* path);
    Status status();
    /** The slowest block write and flush of the current file, ms (diagnostics: CpuProfile) */
    void slowest(uint32_t& writeMs, uint32_t& flushMs);
}

#endif
