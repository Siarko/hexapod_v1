#include "fileApi.h"
#include <FS.h>
#include "sdPath.h"
#include "sdFiles.h"
#include "../hardware/sdCard.h"
#include "../blackbox/blackbox.h"

namespace FileApi {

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

    static int httpStatus(SdFiles::Result result){
        switch(result){
            case SdFiles::OK: return 200;
            case SdFiles::INVALID_PATH: return 400;
            case SdFiles::NOT_FOUND:
            case SdFiles::NOT_A_DIRECTORY: return 404;
            case SdFiles::BEING_RECORDED: return 409;
            default: return 500;
        }
    }

    static void answer(AsyncWebServerRequest* request, SdFiles::Outcome outcome){
        request->send(httpStatus(outcome.result), "text/plain", outcome.message);
    }

    static void list(AsyncWebServerRequest* request){
        String path = pathParam(request);
        if(path.isEmpty()){
            return;
        }
        String json;
        SdFiles::Outcome outcome = SdFiles::list(path, json);
        if(outcome.ok()){
            request->send(200, "application/json", json);
        }else{
            answer(request, outcome);
        }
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
            if(!SdFiles::openPart(path, request->_tempFile).ok()){
                return;   // no _tempFile -> the request handler answers with an error
            }
            SdCard::trackRequest(request);   // open until the upload ends
            // bytes written so far (File::size() is stale while writing); freed with the request
            request->_tempObject = calloc(1, sizeof(size_t));
        }
        if(request->_tempFile && request->_tempObject != nullptr){
            size_t written = request->_tempFile.write(data, len);
            if(written == len){
                *(size_t*)request->_tempObject += len;
            }else{
                Serial.printf("FILES: write failed at %u: %u of %u B\n", (unsigned)index, (unsigned)written, (unsigned)len);
                request->_tempFile.close();   // card full or gone - reported as an error
            }
            // a pause like SdCard::fileResponse's: the SD driver still polls the card while it is busy writing, here
            // in async_tcp on core 0 (with the Arduino driver a 5 MB upload reset the board by the task watchdog,
            // 2026-10-23 - once leaving the card unmounted until the next reset)
            vTaskDelay(2);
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
        if(Blackbox::isRecordingPath(path.c_str())){
            SdFiles::abortPart(path, request->_tempFile);
            request->send(409, "text/plain", "being recorded");
            return;
        }
        if(request->contentLength() == 0){
            // no body -> onBody never ran: an empty file
            SdFiles::Outcome opened = SdFiles::openPart(path, request->_tempFile);
            if(!opened.ok()){
                answer(request, opened);
                return;
            }
        }
        if(!request->_tempFile){
            SdFiles::abortPart(path, request->_tempFile);
            request->send(500, "text/plain", "write failed");
            return;
        }
        size_t written = request->_tempObject != nullptr ? *(size_t*)request->_tempObject : 0;
        answer(request, SdFiles::finishPart(path, request->_tempFile, written, request->contentLength()));
    }

    static void remove(AsyncWebServerRequest* request){
        String path = pathParam(request);
        if(!path.isEmpty()){
            answer(request, SdFiles::remove(path));
        }
    }

    static void makeDir(AsyncWebServerRequest* request){
        String path = pathParam(request);
        if(!path.isEmpty()){
            SdFiles::Outcome outcome = SdFiles::makeDir(path);
            // the old answers: "ok" or 500 "mkdir failed"
            request->send(outcome.ok() ? 200 : 500, "text/plain", outcome.message);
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
