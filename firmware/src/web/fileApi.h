#ifndef FILE_API_H2S_H
#define FILE_API_H2S_H

#include <ESPAsyncWebServer.h>

/*
 * SD card file management over HTTP, for development without taking the card out
 * (client: tools/sd.py). Anyone on the robot's network can use it - the access point has a password.
 *
 *   GET    /api/ls?path=/dir      -> [{"name":"a.html","size":123,"dir":false}, ...]
 *   GET    /api/file?path=/a.html -> file contents
 *   PUT    /api/file?path=/a.html  body = new contents (application/octet-stream); creates the parent
 *                                 directories, written to <path>.part and renamed when complete
 *   DELETE /api/file?path=/a.html  file or empty directory
 *   POST   /api/mkdir?path=/dir
 *
 * Register before the catch-all static file handler.
 */
namespace FileApi {
    void registerHandlers(AsyncWebServer& server);
}

#endif
