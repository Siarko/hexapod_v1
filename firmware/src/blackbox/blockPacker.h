#ifndef BLACKBOX_BLOCK_PACKER_H2S_H
#define BLACKBOX_BLOCK_PACKER_H2S_H

#include <stdint.h>
#include <string.h>

/*
 * The black box writer's blocks (blackbox.cpp): records copied one after the other into a block of SIZE bytes (whole
 * SD sectors), a record that does not fit split at the block's end. No Arduino dependencies, unit tested on the host.
 *
 *   if(packer.add(record, length)){ write(packer.data(), SIZE); packer.carry(); }   // a full block: out, then the rest
 *   ...                                                                             // once a second: the part done
 *   write(packer.data(), packer.used()); packer.clear();
 */
namespace Blackbox {

    template<int SIZE>
    class BlockPacker{
    public:
        /** Copies a record in. @return true when the block is full: write it, then carry() the rest of the record */
        bool add(const void* record, int length){
            int first = SIZE - filled < length ? SIZE - filled : length;
            memcpy(block + filled, record, first);
            filled += first;
            rest = (const uint8_t*)record + first;
            restLength = length - first;
            return filled == SIZE;
        }

        /** After the full block went out: the part of the last record that did not fit starts the next block */
        void carry(){
            memcpy(block, rest, restLength);
            filled = restLength;
            restLength = 0;
        }

        /** The block written (a write error drops it, the rest of a split record too) */
        void clear(){
            filled = 0;
            restLength = 0;
        }

        const uint8_t* data() const { return block; }
        int used() const { return filled; }

    private:
        uint8_t block[SIZE];
        int filled = 0;
        /** The part of the last added record that did not fit (valid until carry(): the caller's record) */
        const uint8_t* rest = nullptr;
        int restLength = 0;
    };
}

#endif
