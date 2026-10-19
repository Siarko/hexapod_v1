#ifndef BLACKBOX_RETENTION_H2S_H
#define BLACKBOX_RETENTION_H2S_H

#include <stdint.h>
#include <stdio.h>
#include <string.h>

/*
 * Which black box files stay on the SD card: /blackbox/NNNNN.hbb, numbered from 1 up. Before a new file is
 * created the oldest ones go while the files take more than LIMIT_BYTES - NEW_SESSION_BYTES (all the logs
 * together stay around 1 GB, user 2026-10-19: 8 GB card) or the card has less than MIN_FREE_PERCENT free.
 * Other files on the card are never touched. No Arduino dependencies, unit tested on the host.
 */
namespace Blackbox {

    static const char* DIRECTORY = "/blackbox";
    const uint64_t LIMIT_BYTES = 1024ULL * 1024 * 1024;
    /** Room kept for the new session (~4.5 h of walking at 4 KB/s) */
    const uint64_t NEW_SESSION_BYTES = 64ULL * 1024 * 1024;
    const int MIN_FREE_PERCENT = 10;
    const int MAX_FILES = 256;

    struct FileInfo{
        uint32_t number;
        uint64_t size;
    };

    /** "00042.hbb" -> 42. @return false for anything else (other files are left alone) */
    inline bool parseName(const char* name, uint32_t& number){
        const char* slash = strrchr(name, '/');
        if(slash != nullptr){
            name = slash + 1;
        }
        if(strlen(name) != 9 || strcmp(name + 5, ".hbb") != 0){
            return false;
        }
        number = 0;
        for(int i = 0; i < 5; i++){
            if(name[i] < '0' || name[i] > '9'){
                return false;
            }
            number = number * 10 + (name[i] - '0');
        }
        return number > 0;
    }

    /** "/blackbox/00042.hbb" */
    inline void pathOf(uint32_t number, char* out, size_t size){
        snprintf(out, size, "%s/%05u.hbb", DIRECTORY, (unsigned)(number % 100000));
    }

    /** The number for a new file: one after the newest */
    inline uint32_t nextNumber(const FileInfo* files, int count){
        uint32_t newest = 0;
        for(int i = 0; i < count; i++){
            if(files[i].number > newest){
                newest = files[i].number;
            }
        }
        return newest + 1;
    }

    /**
     * Marks the files to delete before a new one is created: the oldest first, until the rest fits.
     * @param remove out, per file
     * @return how many
     */
    inline int chooseDeletions(const FileInfo* files, int count, uint64_t freeBytes, uint64_t totalBytes, bool* remove){
        uint64_t used = 0;
        for(int i = 0; i < count; i++){
            remove[i] = false;
            used += files[i].size;
        }
        int removed = 0;
        while(removed < count){
            bool tooMuch = used + NEW_SESSION_BYTES > LIMIT_BYTES;
            bool tooFull = freeBytes * 100 < totalBytes * MIN_FREE_PERCENT;
            if(!tooMuch && !tooFull){
                break;
            }
            int oldest = -1;
            for(int i = 0; i < count; i++){
                if(!remove[i] && (oldest < 0 || files[i].number < files[oldest].number)){
                    oldest = i;
                }
            }
            remove[oldest] = true;
            used -= files[oldest].size;
            freeBytes += files[oldest].size;
            removed++;
        }
        return removed;
    }
}

#endif
