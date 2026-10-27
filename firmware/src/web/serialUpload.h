#ifndef SERIAL_UPLOAD_H2S_H
#define SERIAL_UPLOAD_H2S_H

#include <stdint.h>
#include <stddef.h>

/*
 * The serial link's file transfers (serialLink.*): CRC32, base64 and the state of an upload (filePut / fileData /
 * filePutEnd). No Arduino dependencies, unit tested on the host (test/test_serial_upload).
 */
namespace SerialUpload {

    /** Raw bytes per fileData line at most (684 base64 characters - the line buffer is 1024) */
    const size_t MAX_CHUNK = 512;
    /** No fileData for this long: the host is gone, the upload is aborted */
    const uint32_t TIMEOUT_MS = 5000;

    /** CRC-32 (IEEE, zlib's crc32): c = 0 to start, then the running value */
    inline uint32_t crc32Update(uint32_t c, const uint8_t* data, size_t length){
        c = ~c;
        for(size_t i = 0; i < length; i++){
            c ^= data[i];
            for(int k = 0; k < 8; k++){
                c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1)));
            }
        }
        return ~c;
    }

    /** Standard base64 with '=' padding into out (4 * ((length + 2) / 3) + 1 bytes). @return its length */
    inline size_t base64Encode(const uint8_t* in, size_t length, char* out){
        static const char* TABLE = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        size_t n = 0;
        for(size_t i = 0; i < length; i += 3){
            uint32_t v = (uint32_t)in[i] << 16;
            if(i + 1 < length){
                v |= (uint32_t)in[i + 1] << 8;
            }
            if(i + 2 < length){
                v |= in[i + 2];
            }
            out[n++] = TABLE[(v >> 18) & 63];
            out[n++] = TABLE[(v >> 12) & 63];
            out[n++] = i + 1 < length ? TABLE[(v >> 6) & 63] : '=';
            out[n++] = i + 2 < length ? TABLE[v & 63] : '=';
        }
        out[n] = 0;
        return n;
    }

    inline int base64Value(char c){
        if(c >= 'A' && c <= 'Z') return c - 'A';
        if(c >= 'a' && c <= 'z') return c - 'a' + 26;
        if(c >= '0' && c <= '9') return c - '0' + 52;
        if(c == '+') return 62;
        if(c == '/') return 63;
        return -1;
    }

    /**
     * Standard base64 (with '=' padding, length a multiple of 4) into out.
     * @return the number of bytes, -1 if the text is not valid base64 or does not fit into outSize
     */
    inline int base64Decode(const char* in, size_t length, uint8_t* out, size_t outSize){
        if(length % 4 != 0){
            return -1;
        }
        size_t n = 0;
        for(size_t i = 0; i < length; i += 4){
            int v[4];
            int pad = 0;
            for(int k = 0; k < 4; k++){
                char c = in[i + k];
                if(c == '=' && i + 4 == length && k >= 2){
                    v[k] = 0;
                    pad++;
                }else{
                    if(pad > 0){
                        return -1;   // data after '='
                    }
                    v[k] = base64Value(c);
                    if(v[k] < 0){
                        return -1;
                    }
                }
            }
            uint32_t bits = (uint32_t)v[0] << 18 | (uint32_t)v[1] << 12 | (uint32_t)v[2] << 6 | (uint32_t)v[3];
            int bytes = 3 - pad;
            if(n + bytes > outSize){
                return -1;
            }
            out[n++] = bits >> 16;
            if(bytes > 1) out[n++] = (bits >> 8) & 0xFF;
            if(bytes > 2) out[n++] = bits & 0xFF;
        }
        return (int)n;
    }

    /** An upload in progress: what arrived, its CRC, when the last part came */
    class State{
    public:
        enum Check : uint8_t { ACCEPT, NOT_ACTIVE, WRONG_OFFSET, PAST_THE_END };

        void begin(uint32_t size, uint32_t nowMs){
            active = true;
            expected = size;
            received = 0;
            crc = 0;
            lastMs = nowMs;
        }

        /** May length bytes at offset be written next? */
        Check check(uint32_t offset, size_t length) const {
            if(!active) return NOT_ACTIVE;
            if(offset != received) return WRONG_OFFSET;
            if(received + length > expected) return PAST_THE_END;
            return ACCEPT;
        }

        /** The part was written */
        void add(const uint8_t* data, size_t length, uint32_t nowMs){
            crc = crc32Update(crc, data, length);
            received += length;
            lastMs = nowMs;
        }

        /** Everything arrived and the host's CRC matches */
        bool isComplete(uint32_t hostCrc) const {
            return active && received == expected && crc == hostCrc;
        }

        bool isTimedOut(uint32_t nowMs) const {
            return active && nowMs - lastMs > TIMEOUT_MS;
        }

        void end(){ active = false; }

        bool isActive() const { return active; }
        uint32_t getReceived() const { return received; }
        uint32_t getExpected() const { return expected; }
        uint32_t getCrc() const { return crc; }

    private:
        bool active = false;
        uint32_t expected = 0, received = 0, crc = 0, lastMs = 0;
    };
}

#endif
