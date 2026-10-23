#include "fileApi.h"
#include <SD.h>
#include "sdPath.h"
#include "../hardware/sdCard.h"
#include "../blackbox/blackbox.h"

namespace FileApi {

    static const char* PART_SUFFIX = ".part";

    /** The ?path= parameter if it is a safe path, otherwise sends 400 and returns an empty string */
    static String pathParam(AsyncWebServerRequest* request){
        if(!request->hasParam("path")){
            request->send(400, "text/plain", "missing path");
            return String();
        }
        String path = request->getParam("path")->value();
        if(!SdPath::isSafe(path.c_str())){
            request->send(400, "text/plain", "invalid path");
            return String();
        }
        return path;
    }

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
            if(!SD.exists(dir) && !SD.mkdir(dir)){
                return false;
            }
        }
        return true;
    }

    /** The black box's current file can't be deleted or overwritten: sends 409. @return true if it is that file */
    static bool refuseRecording(AsyncWebServerRequest* request, const String& path){
        if(!Blackbox::isRecordingPath(path.c_str())){
            return false;
        }
        request->send(409, "text/plain", "being recorded");
        return true;
    }

    static void list(AsyncWebServerRequest* request){
        String path = pathParam(request);
        if(path.isEmpty()){
            return;
        }
        SdCard::Guard guard;
        File dir = SD.open(path);
        if(!dir || !dir.isDirectory()){
            request->send(404, "text/plain", "not a directory");
            return;
        }
        String json = "[";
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
        request->send(200, "application/json", json);
    }

    static void download(AsyncWebServerRequest* request){
        String path = pathParam(request);
        if(path.isEmpty()){
            return;
        }
        SdCard::Guard guard;
        AsyncWebServerResponse* response = SdCard::fileResponse(request, path, "application/octet-stream");
        if(response == nullptr){
            request->send(404, "text/plain", "not found");
            return;
        }
        request->send(response);
    }

    static void uploadBody(AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total){
        if(index == 0){
            String path = request->hasParam("path") ? request->getParam("path")->value() : String();
            SdCard::Guard guard;
            if(!SdPath::isSafe(path.c_str()) || path == "/" || Blackbox::isRecordingPath(path.c_str())
                    || !makeParents(path)){
                return;   // no _tempFile -> the request handler answers with an error
            }
            request->_tempFile = SD.open(path + PART_SUFFIX, FILE_WRITE);
            if(request->_tempFile){
                SdCard::trackRequest(request);   // open until the upload ends
            }
            // bytes written so far (File::size() is stale while writing); freed with the request
            request->_tempObject = calloc(1, sizeof(size_t));
        }
        if(request->_tempFile && request->_tempObject != nullptr){
            if(request->_tempFile.write(data, len) == len){
                *(size_t*)request->_tempObject += len;
            }else{
                request->_tempFile.close();   // card full or gone - reported as an error
            }
        }
    }

    /** Called once the whole body has arrived */
    static void uploadDone(AsyncWebServerRequest* request){
        String path = pathParam(request);
        if(path.isEmpty()){
            return;
        }
        if(path == "/"){
            request->send(400, "text/plain", "invalid path");
            return;
        }
        SdCard::Guard guard;
        if(refuseRecording(request, path)){
            if(request->_tempFile){
                request->_tempFile.close();
                SD.remove(path + PART_SUFFIX);
            }
            return;
        }
        String part = path + PART_SUFFIX;
        if(request->contentLength() == 0){
            // no body -> onBody never ran: an empty file
            if(!makeParents(path)){
                request->send(500, "text/plain", "cannot create directories");
                return;
            }
            request->_tempFile = SD.open(part, FILE_WRITE);
        }
        if(!request->_tempFile){
            SD.remove(part);
            request->send(500, "text/plain", "write failed");
            return;
        }
        size_t written = request->_tempObject != nullptr ? *(size_t*)request->_tempObject : 0;
        request->_tempFile.close();
        if(written != request->contentLength()){
            SD.remove(part);
            request->send(500, "text/plain", "incomplete write");
            return;
        }
        if(SD.exists(path)){
            SD.remove(path);
        }
        if(!SD.rename(part, path)){
            request->send(500, "text/plain", "rename failed");
            return;
        }
        Serial.printf("FILES: wrote %s (%u B)\n", path.c_str(), (unsigned)written);
        request->send(200, "text/plain", "ok");
    }

    static void remove(AsyncWebServerRequest* request){
        String path = pathParam(request);
        if(path.isEmpty()){
            return;
        }
        if(path == "/"){
            request->send(400, "text/plain", "cannot remove the root");
            return;
        }
        SdCard::Guard guard;
        if(refuseRecording(request, path)){
            return;
        }
        File file = SD.open(path);
        if(!file){
            request->send(404, "text/plain", "not found");
            return;
        }
        bool isDir = file.isDirectory();
        file.close();
        bool removed = isDir ? SD.rmdir(path) : SD.remove(path);
        if(!removed){
            request->send(500, "text/plain", isDir ? "remove failed (directory not empty?)" : "remove failed");
            return;
        }
        Serial.printf("FILES: removed %s\n", path.c_str());
        request->send(200, "text/plain", "ok");
    }

    static void makeDir(AsyncWebServerRequest* request){
        String path = pathParam(request);
        if(path.isEmpty()){
            return;
        }
        SdCard::Guard guard;
        if(SD.exists(path) || (makeParents(path) && SD.mkdir(path))){
            request->send(200, "text/plain", "ok");
        }else{
            request->send(500, "text/plain", "mkdir failed");
        }
    }

    void registerHandlers(AsyncWebServer& server){
        server.on("/api/ls", HTTP_GET, list);
        server.on("/api/file", HTTP_GET, download);
        server.on("/api/file", HTTP_PUT, uploadDone, nullptr, uploadBody);
        server.on("/api/file", HTTP_DELETE, remove);
        server.on("/api/mkdir", HTTP_POST, makeDir);
    }
}
