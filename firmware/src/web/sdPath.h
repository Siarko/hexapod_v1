#ifndef SD_PATH_H2S_H
#define SD_PATH_H2S_H

#include <string.h>

/*
 * Paths received over the network for the SD card file API. No Arduino dependencies, unit tested on the host.
 */
namespace SdPath {

    const size_t MAX_LENGTH = 255;

    /**
     * Absolute ("/..."), no "." or ".." segments, no empty segments ("//"), no backslashes or control
     * characters, at most MAX_LENGTH characters. "/" itself is valid (the root).
     */
    inline bool isSafe(const char* path){
        if(path == nullptr || path[0] != '/'){
            return false;
        }
        size_t length = strlen(path);
        if(length > MAX_LENGTH){
            return false;
        }
        if(length == 1){
            return true;
        }
        if(path[length - 1] == '/'){
            return false;
        }
        const char* segment = path + 1;
        for(const char* c = path + 1; ; c++){
            if(*c == '/' || *c == 0){
                size_t segmentLength = c - segment;
                if(segmentLength == 0){
                    return false;
                }
                if(segmentLength <= 2 && strncmp(segment, "..", segmentLength) == 0){
                    return false;   // "." or ".."
                }
                if(*c == 0){
                    return true;
                }
                segment = c + 1;
            }else if(*c == '\\' || (unsigned char)*c < 0x20){
                return false;
            }
        }
    }
}

#endif
