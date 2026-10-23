#ifndef CONTROL_TOKEN_H2S_H
#define CONTROL_TOKEN_H2S_H

#include <atomic>
#include <stdint.h>

/*
 * Which remote controls the robot (docs/firmware.md Protocol, tokenInfo). No Arduino dependencies, unit tested on
 * the host. Lock-free: the WebSocket connect / disconnect events come while AsyncWebSocket holds its client list
 * lock, and the serial path holds Websocket's message mutex while it calls the library - taking that mutex there
 * would deadlock, so the token is one atomic owner id. Client ids are never 0 (AsyncWebSocket counts from 1, the
 * serial client is 0x80000000).
 *
 * Priorities (user 2026-10-23): the serial link first, then the simulator over Wi-Fi, then the other remotes, which
 * pass the token among themselves. takeControl takes it from a holder of the same or a lower level; a command only
 * takes a free token. The level of a client comes from the caller (Websocket: the connection / hello).
 */
class ControlToken{
    std::atomic<uint32_t> owner{0};   // 0 = free

public:
    enum Level : int { NOBODY = 0, APP = 1, SIMULATOR = 2, SERIAL_LINK = 3 };
    typedef Level (*LevelOf)(uint32_t id);

    /**
     * takeControl: the client becomes the controller unless a client of a higher level holds the token.
     * @return true if the client holds it now
     */
    bool take(uint32_t id, LevelOf levelOf){
        Level mine = levelOf(id);
        uint32_t now = owner;
        while(now != id && (now == 0 || levelOf(now) <= mine)){
            if(owner.compare_exchange_weak(now, id)){
                return true;
            }
        }
        return now == id;
    }

    /** A command from the client: takes the token if free. @return true if the client holds it now */
    bool takeIfFree(uint32_t id){
        uint32_t expected = 0;
        return owner.compare_exchange_strong(expected, id) || expected == id;
    }

    /** tokenFree / disconnect: only the holder frees it. @return true if it was freed */
    bool release(uint32_t id){
        uint32_t expected = id;
        return id != 0 && owner.compare_exchange_strong(expected, 0);
    }

    bool isOwner(uint32_t id) const {
        return id != 0 && owner == id;
    }

    /** The holder's id, 0 = free */
    uint32_t holder() const {
        return owner;
    }

    /** tokenInfo as the client sees it: 1 = you, 0 = another client, -1 = nobody */
    int viewFor(uint32_t id) const {
        uint32_t now = owner;
        return now == 0 ? -1 : (now == id ? 1 : 0);
    }
};

#endif
