#ifndef SD_FILES_H2S_H
#define SD_FILES_H2S_H

#include <Arduino.h>
#include <FS.h>

/*
 * SD card file management shared by the HTTP file API (fileApi.*) and the serial link (serialLink.*): the same
 * checks and the same answers over both. Every function takes the card's lock itself (SdCard::Guard); a file
 * written across calls (openPart .. finishPart) is a stream - the caller counts it (SdCard::trackRequest /
 * streamOpened) so a remount waits for it.
 */
namespace SdFiles {

    enum Result : uint8_t { OK, INVALID_PATH, NOT_FOUND, NOT_A_DIRECTORY, BEING_RECORDED, FAILED };

    /** What happened: the result and a short text for the client ("not found", "being recorded"...) */
    struct Outcome{
        Result result;
        const char* message;
        bool ok() const { return result == OK; }
    };

    /** The entries of a directory as a JSON array [{"name":..,"size":..,"dir":..}, ...] into json */
    Outcome list(const String& path, String& json);
    /** A file or an empty directory; never the root or the file being recorded */
    Outcome remove(const String& path);
    /** A directory with its parents; ok if it exists */
    Outcome makeDir(const String& path);

    /**
     * Writing a file: <path>.part is opened (parents created) into file, renamed over path by finishPart - a
     * broken transfer never leaves a half file under the real name. Never the root or the file being recorded.
     */
    Outcome openPart(const String& path, File& file);
    /** Closes file; written must be expected, then <path>.part replaces path. The .part is removed on failure */
    Outcome finishPart(const String& path, File& file, size_t written, size_t expected);
    /** Closes file and removes <path>.part */
    void abortPart(const String& path, File& file);
}

#endif
