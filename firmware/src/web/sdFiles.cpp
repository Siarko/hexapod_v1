#include "sdFiles.h"
#include <FS.h>
#include "sdPath.h"
#include "../hardware/sdCard.h"
#include "../blackbox/blackbox.h"

namespace SdFiles {

    static const char* PART_SUFFIX = ".part";

    static const Outcome DONE = {OK, "ok"};

    static void appendJsonString(String& out, const char* text){
        out += '"';
        for(const char* c = text; *c; c++){
            if(*c == '"' || *c == '\\'){
                out += '\\';
            }
            out += *c;
        }
        out += '"';
    }

    /** Create every directory on the way to path (not path itself) */
    static bool makeParents(const String& path){
        for(int slash = path.indexOf('/', 1); slash > 0; slash = path.indexOf('/', slash + 1)){
            String dir = path.substring(0, slash);
            if(!SdCard::fs().exists(dir) && !SdCard::fs().mkdir(dir)){
                return false;
            }
        }
        return true;
    }

    Outcome list(const String& path, String& json){
        if(!SdPath::isSafe(path.c_str())){
            return {INVALID_PATH, "invalid path"};
        }
        SdCard::Guard guard;
        if(!SdCard::fs().exists(path)){   // open() of a missing path prints the driver's error
            return {NOT_A_DIRECTORY, "not a directory"};
        }
        File dir = SdCard::fs().open(path);
        if(!dir || !dir.isDirectory()){
            return {NOT_A_DIRECTORY, "not a directory"};
        }
        json = "[";
        bool first = true;
        for(File entry = dir.openNextFile(); entry; entry = dir.openNextFile()){
            if(!first){
                json += ',';
            }
            first = false;
            json += "{\"name\":";
            appendJsonString(json, entry.name());
            json += ",\"size\":";
            json += String((unsigned long)entry.size());
            json += ",\"dir\":";
            json += entry.isDirectory() ? "true" : "false";
            json += '}';
        }
        json += ']';
        return DONE;
    }

    Outcome remove(const String& path){
        if(!SdPath::isSafe(path.c_str())){
            return {INVALID_PATH, "invalid path"};
        }
        if(path == "/"){
            return {INVALID_PATH, "cannot remove the root"};
        }
        SdCard::Guard guard;
        if(Blackbox::isRecordingPath(path.c_str())){
            return {BEING_RECORDED, "being recorded"};
        }
        File file = SdCard::fs().exists(path) ? SdCard::fs().open(path) : File();
        if(!file){
            return {NOT_FOUND, "not found"};
        }
        bool isDir = file.isDirectory();
        file.close();
        bool removed = isDir ? SdCard::fs().rmdir(path) : SdCard::fs().remove(path);
        if(!removed){
            return {FAILED, isDir ? "remove failed (directory not empty?)" : "remove failed"};
        }
        Serial.printf("FILES: removed %s\n", path.c_str());
        return DONE;
    }

    Outcome makeDir(const String& path){
        if(!SdPath::isSafe(path.c_str())){
            return {INVALID_PATH, "invalid path"};
        }
        SdCard::Guard guard;
        if(SdCard::fs().exists(path) || (makeParents(path) && SdCard::fs().mkdir(path))){
            return DONE;
        }
        return {FAILED, "mkdir failed"};
    }

    Outcome openPart(const String& path, File& file){
        if(!SdPath::isSafe(path.c_str()) || path == "/"){
            return {INVALID_PATH, "invalid path"};
        }
        SdCard::Guard guard;
        if(Blackbox::isRecordingPath(path.c_str())){
            return {BEING_RECORDED, "being recorded"};
        }
        if(!makeParents(path)){
            return {FAILED, "cannot create directories"};
        }
        file = SdCard::fs().open(path + PART_SUFFIX, FILE_WRITE);
        if(!file){
            return {FAILED, "write failed"};
        }
        return DONE;
    }

    Outcome finishPart(const String& path, File& file, size_t written, size_t expected){
        SdCard::Guard guard;
        String part = path + PART_SUFFIX;
        if(file){
            file.close();
        }
        if(written != expected){
            SdCard::fs().remove(part);
            return {FAILED, "incomplete write"};
        }
        if(Blackbox::isRecordingPath(path.c_str())){
            SdCard::fs().remove(part);
            return {BEING_RECORDED, "being recorded"};
        }
        if(SdCard::fs().exists(path)){
            SdCard::fs().remove(path);
        }
        if(!SdCard::fs().rename(part, path)){
            return {FAILED, "rename failed"};
        }
        Serial.printf("FILES: wrote %s (%u B)\n", path.c_str(), (unsigned)written);
        return DONE;
    }

    void abortPart(const String& path, File& file){
        SdCard::Guard guard;
        if(file){
            file.close();
        }
        String part = path + PART_SUFFIX;
        if(SdCard::fs().exists(part)){   // remove() of a missing file prints the driver's error
            SdCard::fs().remove(part);
        }
    }
}
