#ifndef SERIAL_LINK_H2S_H
#define SERIAL_LINK_H2S_H

#include <Arduino.h>

/*
 * The remote protocol over the USB serial port, like the WebSocket (docs/firmware.md "Serial link"): a line
 * starting with '{' is a message (the same as a WebSocket text frame), the robot answers with lines
 * "JSON:{...}" (robotState, telemetry, tokenInfo...) - only once a message came over the serial port, a
 * plain serial monitor gets no flood. The serial client is one more client (Websocket::SERIAL_CLIENT): the
 * same messages, the same control token.
 *
 * Serial only: {"type":"blackboxList"} -> "JSON:{type:blackboxList,data:[...]}" (like /api/blackbox);
 * {"type":"fileGet","data":{"path":"/blackbox/00003.hbb"}} -> "FILE:BEGIN <size>", "FILE:<base64 of up to 192
 * bytes>" lines, then "FILE:END <size> <crc32 hex>" (or "FILE:ERROR <reason>"); while a file goes out no other
 * JSON: stream line is sent. The SD card like the HTTP file API (web/sdFiles.h - the same checks and texts):
 * fileList {path} -> fileList {path, ok, entries | error}; fileRemove / fileMkdir {path} -> fileResult {op, path,
 * ok, error}; upload: filePut {path, size} -> fileResult, then fileData {offset, data: base64 of <= 512 B, crc: hex
 * of the part} each answered by fileAck {offset: bytes the robot has} - the host sends the part at that offset
 * next (a damaged / repeated part is not written, the same offset comes back; no answer in 1 s: the host resends);
 * filePutEnd {crc: hex of the file} -> fileResult (size + CRC32 checked, <path>.part renamed). No fileData for 5 s:
 * aborted. One transfer at a time. fileCancel: the host gave up - a file going out stops ("FILE:ERROR cancelled"), one
 * coming in is dropped (its .part removed).
 * Writes never wait: a line that does not fit into the TX buffer is dropped (and counted).
 *
 * Every output on Serial, in any task, is whole lines in ONE write - Serial.printf("...\n") or Serial.print of a
 * string ending in "\n", never print + println (println is two writes): a single write is atomic (the core's
 * UART lock), so a log line can't land inside a JSON: / FILE: line, which the hosts would then skip or fail.
 */
namespace SerialLink {

    /** Baud rate - robotState + telemetry are ~12 KB/s, more than 115200 carries */
    const uint32_t BAUD = 921600;
    /** Serial.setTxBufferSize: the largest message (a telemetry batch, ~3 KB) fits */
    const size_t TX_BUFFER = 4096;
    /** Serial.setRxBufferSize: a whole fileData line (~750 B) arrives between two polls of the web task */
    const size_t RX_BUFFER = 2048;
    /**
     * The UART's RX interrupt when its 128 B FIFO holds this many bytes (the driver's default 120 left 8 bytes =
     * 87 us at 921600 Bd: an upload lost 16 characters now and then, 2026-10-23)
     */
    const uint8_t RX_FIFO_THRESHOLD = 64;

    /** From the web task: reads the lines, handles them, sends the next part of a file */
    void poll();
    /** A message came over the serial port: the robot's messages go there too */
    bool isActive();
    /** "JSON:" + json + "\n" if the client is active, there is room and no file is going out */
    bool sendJson(const char* json, size_t length);
    /** Lines dropped because the TX buffer was full */
    uint32_t dropped();
}

#endif
