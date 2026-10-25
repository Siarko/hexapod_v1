// A black box recording's walk ticks through GaitDriver on the PC (as the gait bench does on the ESP32): the replay
// checked against the recording, tick times, and with -DGAIT_IK_STATS how often an IK input repeats (B29: an IK cache).
//   g++ -O2 -std=c++17 -DGAIT_IK_STATS -Isrc -o /tmp/bb_replay tools/blackbox_replay.cpp src/gait/*.cpp && \
//       /tmp/bb_replay blackbox/00039.hbb
#include <chrono>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unordered_set>
#include <vector>
#include <algorithm>
#include "gait/gaitProfile.h"
#include "blackbox/replay.h"
#include "control/gaitDriver.h"
#include "diagnostics/boardMode.h"
#include "hardware/boardConfig.h"

#ifdef GAIT_IK_STATS
struct Key {
    uint32_t x, y, z;
    bool operator==(const Key& o) const { return x == o.x && y == o.y && z == o.z; }
};
struct KeyHash {
    size_t operator()(const Key& k) const { return (k.x * 73856093u) ^ (k.y * 19349663u) ^ (k.z * 83492791u); }
};
static Key keyOf(float x, float y, float z){
    Key k;
    memcpy(&k.x, &x, 4);
    memcpy(&k.y, &y, 4);
    memcpy(&k.z, &z, 4);
    return k;
}
static std::unordered_set<Key, KeyHash> seenThisTick, seenLastTick;
/** Fully associative LRU caches of these sizes, emptied every tick: hits */
static const int SIZES[] = {4, 8, 16, 32, 64, 128};
static const int SIZE_COUNT = sizeof(SIZES) / sizeof(SIZES[0]);
static std::vector<Key> lru[SIZE_COUNT];   // the most recent first
static long calls = 0, repeats = 0, fromLastTick = 0, cacheHits[SIZE_COUNT] = {};
static long tickCalls = 0, tickRepeats = 0, tickHits[SIZE_COUNT] = {};

#ifdef GAIT_PROFILE
#include <map>
#include <string>
#include <unordered_map>
/** Where an IK call comes from: the profiled sections on the way, innermost last (IK itself left out) */
static std::string path(){
    const Gait::Profile::State& st = Gait::Profile::state();
    std::string p;
    for(int d = 1; d < st.depth - 1 && d < 24; d++){   // 0 = tick, depth - 1 = IK
        p += (p.empty() ? "" : ">");
        p += Gait::Profile::name(st.stack[d].section);
    }
    return p.empty() ? "(tick)" : p;
}
static std::unordered_map<Key, std::string, KeyHash> firstPath;
/** "first call's path  ->  the repeat's path": count */
static std::map<std::string, long> repeatPairs;
static std::map<std::string, long> callPaths;
#endif

void Gait::ikStatsNote(float x, float y, float z){
    Key k = keyOf(x, y, z);
    calls++;
    tickCalls++;
#ifdef GAIT_PROFILE
    std::string here = path();
    callPaths[here]++;
#endif
    if(!seenThisTick.insert(k).second){
        repeats++;
        tickRepeats++;
#ifdef GAIT_PROFILE
        repeatPairs[firstPath[k] + "  ->  " + here]++;
#endif
    }else{
#ifdef GAIT_PROFILE
        firstPath[k] = here;
#endif
        if(seenLastTick.count(k)){
            fromLastTick++;
        }
    }
    for(int s = 0; s < SIZE_COUNT; s++){
        std::vector<Key>& v = lru[s];
        size_t at = 0;
        while(at < v.size() && !(v[at] == k)){
            at++;
        }
        if(at < v.size()){
            cacheHits[s]++;
            tickHits[s]++;
            v.erase(v.begin() + at);
        }else if((int)v.size() == SIZES[s]){
            v.pop_back();
        }
        v.insert(v.begin(), k);
    }
}

static void newTick(){
    seenLastTick.swap(seenThisTick);
    seenThisTick.clear();
    tickCalls = tickRepeats = 0;
    for(int s = 0; s < SIZE_COUNT; s++){
        lru[s].clear();
        tickHits[s] = 0;
    }
}
#endif

/** Servo channels: any (nothing is driven - only how many commands GaitDriver writes) */
static const int SERVO_IDS[Gait::RobotGeometry::LEG_COUNT][3] = {
    {0, 1, 2}, {3, 4, 5}, {6, 7, 8}, {9, 10, 11}, {12, 13, 14}, {15, 16, 17}};

int main(int argc, char** argv){
    if(argc < 2){
        fprintf(stderr, "usage: %s RECORDING.hbb\n", argv[0]);
        return 2;
    }
    FILE* f = fopen(argv[1], "rb");
    if(!f){
        perror(argv[1]);
        return 2;
    }
    Blackbox::Header header;
    if(fread(&header, sizeof(header), 1, f) != 1 || memcmp(header.magic, Blackbox::MAGIC, 8) != 0
            || header.recordSize != Blackbox::RECORD_SIZE){
        fprintf(stderr, "%s: not a format 4 black box recording\n", argv[1]);
        return 2;
    }
    static LegMath::Calibration calibration[Gait::RobotGeometry::LEG_COUNT];
    static int firmwareLeg[Gait::RobotGeometry::LEG_COUNT];
    Blackbox::replayCalibration(header, calibration, firmwareLeg);
    static GaitDriver::Driver driver(SERVO_IDS, calibration, firmwareLeg, Board::BODY_REST_HEIGHT,
                                     Board::BODY_STAND_HEIGHT);
#ifdef GAIT_IK_STATS
    // the busy ticks (many IK calls): their own share
    long busyTicks = 0, busyCalls = 0, busyRepeats = 0, busyHits[SIZE_COUNT] = {};
    const int BUSY = 200;
#endif
    int ids[GaitDriver::MAX_COMMANDS];
    float angles[GaitDriver::MAX_COMMANDS];
    uint8_t record[Blackbox::RECORD_SIZE];
    int ticks = 0, runs = 0, postureMismatches = 0;
    float maxHeightDiff = 0, maxPositionDiff = 0;
    double totalUs = 0, worstUs = 0;
    bool walking = false;
    while(fread(record, sizeof(record), 1, f) == 1){
        if(record[0] != Blackbox::TICK){
            continue;
        }
        const Blackbox::Tick& t = *(const Blackbox::Tick*)record;
        if(t.mode != BoardMode::WALK){
            walking = false;
            continue;
        }
        if(!walking){
            walking = true;
            driver.begin();
            runs++;
        }
        bool fresh;
        Control::Command command = Blackbox::replayCommand(t, fresh);
#ifdef GAIT_IK_STATS
        newTick();
#endif
        bool imuUsable;
        float imuRoll, imuPitch;
        Blackbox::replayImu(t, imuUsable, imuRoll, imuPitch);
        driver.setImu(imuUsable, imuRoll, imuPitch);
        auto start = std::chrono::steady_clock::now();
        driver.tick(command, fresh, 0.02f, t.ms, ids, angles);
        double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
        totalUs += us;
        worstUs = fmax(worstUs, us);
        ticks++;
#ifdef GAIT_IK_STATS
        if(tickCalls >= BUSY){
            busyTicks++;
            busyCalls += tickCalls;
            busyRepeats += tickRepeats;
            for(int s = 0; s < SIZE_COUNT; s++){
                busyHits[s] += tickHits[s];
            }
        }
#endif
        const Gait::GaitPlanner& p = driver.getPlanner();
        postureMismatches += (int)p.getPosture() != t.posture;
        maxHeightDiff = fmaxf(maxHeightDiff, fabsf(p.getPose().z - t.pose[2]));
        maxPositionDiff = fmaxf(maxPositionDiff, hypotf(p.getPose().x - t.pose[0], p.getPose().y - t.pose[1]));
    }
    fclose(f);
    printf("%d walk ticks in %d runs; tick mean %.0f us, worst %.0f us (this PC)\n", ticks, runs,
           ticks ? totalUs / ticks : 0, worstUs);
    printf("IK cache (LegKinematics): %u hits\n", driver.getKinematics().getCacheHits());
    printf("replay vs recording: posture differs in %d ticks, height up to %.2f mm, position up to %.2f mm\n",
           postureMismatches, maxHeightDiff, maxPositionDiff);
#ifdef GAIT_IK_STATS
    printf("IK: %ld calls (%.1f per tick); the same input again in the same tick: %ld (%.1f %%); "
           "new this tick but seen in the previous tick: %ld (%.1f %%)\n", calls, (double)calls / ticks, repeats,
           100.0 * repeats / calls, fromLastTick, 100.0 * fromLastTick / calls);
    printf("busy ticks (>= %d IK): %ld, %.0f IK each, repeats %.1f %%\n", BUSY, busyTicks,
           busyTicks ? (double)busyCalls / busyTicks : 0, busyCalls ? 100.0 * busyRepeats / busyCalls : 0);
    printf("LRU cache, emptied every tick - hits all ticks / busy ticks:\n");
    for(int s = 0; s < SIZE_COUNT; s++){
        printf("  %3d entries: %5.1f %% / %5.1f %%\n", SIZES[s], 100.0 * cacheHits[s] / calls,
               busyCalls ? 100.0 * busyHits[s] / busyCalls : 0);
    }
#ifdef GAIT_PROFILE
    std::vector<std::pair<long, std::string>> sorted;
    for(auto& e : callPaths) sorted.push_back({e.second, e.first});
    std::sort(sorted.rbegin(), sorted.rend());
    printf("IK calls by where they come from (top 15):\n");
    for(size_t k = 0; k < sorted.size() && k < 15; k++){
        printf("  %8ld %5.1f %%  %s\n", sorted[k].first, 100.0 * sorted[k].first / calls, sorted[k].second.c_str());
    }
    sorted.clear();
    for(auto& e : repeatPairs) sorted.push_back({e.second, e.first});
    std::sort(sorted.rbegin(), sorted.rend());
    printf("repeats: first computed at  ->  computed again at (top 20, %% of all IK calls):\n");
    for(size_t k = 0; k < sorted.size() && k < 20; k++){
        printf("  %8ld %5.1f %%  %s\n", sorted[k].first, 100.0 * sorted[k].first / calls, sorted[k].second.c_str());
    }
#endif
#endif
    return 0;
}
