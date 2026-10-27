#include <unity.h>
#include <stddef.h>
#include <stdio.h>

#include "../../src/blackbox/record.h"
#include "../../src/blackbox/retention.h"
#include "../../src/blackbox/tail.h"
#include "../../src/blackbox/blockPacker.h"
#include "../../src/blackbox/tickBuilder.h"
#include "../../src/diagnostics/systemStats.h"

using namespace Blackbox;

void setUp(void){}
void tearDown(void){}

/** The layout tools/blackbox.py reads - change both together (and FORMAT_VERSION) */
void test_record_layout_matches_the_decoder(void){
    TEST_ASSERT_EQUAL(96, sizeof(Tick));
    TEST_ASSERT_EQUAL(96, sizeof(Event));
    TEST_ASSERT_EQUAL(96, sizeof(System));
    TEST_ASSERT_EQUAL(512, sizeof(Header));
    TEST_ASSERT_EQUAL(4, offsetof(Tick, ms));
    TEST_ASSERT_EQUAL(10, offsetof(Tick, sticks));
    TEST_ASSERT_EQUAL(16, offsetof(Tick, speedScale));
    TEST_ASSERT_EQUAL(20, offsetof(Tick, pose));
    TEST_ASSERT_EQUAL(36, offsetof(Tick, joints));
    TEST_ASSERT_EQUAL(72, offsetof(Tick, batteryMv));
    TEST_ASSERT_EQUAL(78, offsetof(Tick, dropped));
    TEST_ASSERT_EQUAL(79, offsetof(Tick, governor));
    TEST_ASSERT_EQUAL(80, offsetof(Tick, flags2));
    TEST_ASSERT_EQUAL(81, offsetof(Tick, crawlNext));
    TEST_ASSERT_EQUAL(82, offsetof(Tick, velocity));
    TEST_ASSERT_EQUAL(88, offsetof(Tick, heightSpeed));
    TEST_ASSERT_EQUAL(90, offsetof(Tick, imuUpX));
    TEST_ASSERT_EQUAL(92, offsetof(Tick, imuUpY));
    TEST_ASSERT_EQUAL(94, offsetof(Tick, imuYawRate));
    TEST_ASSERT_EQUAL(4, offsetof(System, ms));
    TEST_ASSERT_EQUAL(8, offsetof(System, heapFree));
    TEST_ASSERT_EQUAL(20, offsetof(System, idle));
    TEST_ASSERT_EQUAL(24, offsetof(System, stackFree));
    TEST_ASSERT_EQUAL(32, offsetof(System, loopMaxUs));
    TEST_ASSERT_EQUAL(38, offsetof(System, queueMax));
    TEST_ASSERT_EQUAL(40, offsetof(System, overruns));
    TEST_ASSERT_EQUAL(44, offsetof(System, dropped));
    TEST_ASSERT_EQUAL(16, offsetof(Event, text));
    TEST_ASSERT_EQUAL(16, offsetof(Header, session));
    TEST_ASSERT_EQUAL(24, offsetof(Header, build));
    TEST_ASSERT_EQUAL(56, offsetof(Header, offsetDeg));
    TEST_ASSERT_EQUAL(128, offsetof(Header, inverted));
    TEST_ASSERT_EQUAL(146, offsetof(Header, firmwareLeg));
    TEST_ASSERT_EQUAL(152, offsetof(Header, startUnixMs));
    TEST_ASSERT_EQUAL(160, offsetof(Header, recordingId));
}

void test_values_are_encoded_within_their_range(void){
    TEST_ASSERT_EQUAL(450, tenthsOfDegree((float)(M_PI / 4)));
    TEST_ASSERT_EQUAL(-32767, tenthsOfDegree(-1000));
    TEST_ASSERT_EQUAL(-100, stick(-100));
    TEST_ASSERT_EQUAL(127, stick(300));
    TEST_ASSERT_EQUAL(65535, saturate16(100000));
    Event e = event(EV_MARK, 1234, 1, 2, "a mark that is far too long to fit into the eighty bytes of the event text, it goes on and on");
    TEST_ASSERT_EQUAL(EVENT, e.type);
    TEST_ASSERT_EQUAL(79, strlen(e.text));
}

void test_file_names(void){
    uint32_t n = 0;
    TEST_ASSERT_TRUE(parseName("00042.hbb", n));
    TEST_ASSERT_EQUAL(42, n);
    TEST_ASSERT_TRUE(parseName("/blackbox/00007.hbb", n));
    TEST_ASSERT_EQUAL(7, n);
    TEST_ASSERT_FALSE(parseName("notes.txt", n));
    TEST_ASSERT_FALSE(parseName("0004a.hbb", n));
    TEST_ASSERT_FALSE(parseName("00000.hbb", n));
    char path[32];
    pathOf(42, path, sizeof(path));
    TEST_ASSERT_EQUAL_STRING("/blackbox/00042.hbb", path);
    FileInfo files[] = {{3, 0}, {12, 0}, {5, 0}};
    TEST_ASSERT_EQUAL(13, nextNumber(files, 3));
    TEST_ASSERT_EQUAL(1, nextNumber(files, 0));
}

void test_the_oldest_files_go_when_over_the_limit_or_the_card_fills(void){
    const uint64_t MB = 1024 * 1024;
    const uint64_t CARD = 8000 * MB;
    FileInfo files[] = {{7, 300 * MB}, {3, 300 * MB}, {9, 300 * MB}, {5, 100 * MB}};
    bool remove[4];
    // 1000 MB + room for the new one > 1 GB: the oldest (3) goes
    TEST_ASSERT_EQUAL(1, chooseDeletions(files, 4, 4000 * MB, CARD, remove));
    TEST_ASSERT_TRUE(remove[1]);
    TEST_ASSERT_FALSE(remove[0] || remove[2] || remove[3]);
    // the card almost full (other files): oldest first until 10 % is free
    TEST_ASSERT_EQUAL(3, chooseDeletions(files, 4, 300 * MB, CARD, remove));
    TEST_ASSERT_TRUE(remove[1] && remove[3] && remove[0]);
    TEST_ASSERT_FALSE(remove[2]);
    // plenty of room: nothing
    FileInfo small[] = {{1, 10 * MB}, {2, 10 * MB}};
    TEST_ASSERT_EQUAL(0, chooseDeletions(small, 2, 4000 * MB, CARD, remove));
}

static Tick tickAt(uint32_t ms){
    Tick t;
    t.ms = ms;
    return t;
}

void test_the_tail_keeps_the_newest_records(void){
    static Tail tail;
    tailReset(tail, 7);
    TEST_ASSERT_TRUE(tailValid(tail));
    for(int k = 0; k < TAIL_RECORDS + 10; k++){
        Tick t = tickAt(1000 + k * 20);
        tailAdd(tail, &t);
    }
    TEST_ASSERT_TRUE(tailValid(tail));
    TEST_ASSERT_EQUAL(TAIL_RECORDS, tail.count);
    TEST_ASSERT_EQUAL(1000 + 10 * 20, recordMs(tailAt(tail, 0)));
    TEST_ASSERT_EQUAL(1000 + (TAIL_RECORDS + 9) * 20, recordMs(tailAt(tail, TAIL_RECORDS - 1)));
    // garbage after a power loss
    tail.count = 3;
    TEST_ASSERT_FALSE(tailValid(tail));
}

void test_only_what_the_file_misses_is_appended(void){
    static Tail tail;
    tailReset(tail, 7);
    for(int k = 0; k < 20; k++){
        Tick t = tickAt(1000 + k * 20);
        tailAdd(tail, &t);
        if(k == 12){
            Event e = event(EV_MARK, t.ms);   // same ms as a tick
            tailAdd(tail, &e);
        }
    }
    // the file ends with the 12th tick's mark: everything after it
    Event lastInFile = event(EV_MARK, 1000 + 12 * 20);
    TEST_ASSERT_EQUAL(14, tailMissingFrom(tail, (const uint8_t*)&lastInFile));
    // the file's last record is not in the tail any more: the newer ones
    Tick older = tickAt(1000 + 5 * 20 + 5);
    TEST_ASSERT_EQUAL(6, tailMissingFrom(tail, (const uint8_t*)&older));
    // the file has everything
    Tick newest = tickAt(1000 + 19 * 20);
    TEST_ASSERT_EQUAL(21, tailMissingFrom(tail, (const uint8_t*)&newest));
    TEST_ASSERT_EQUAL(0, tailMissingFrom(tail, nullptr));
}

/** A small file for tools/blackbox.py (python3 tools/blackbox.py summary .pio/blackbox_sample.hbb) */
void test_writes_a_sample_for_the_decoder(void){
    FILE* f = fopen(".pio/blackbox_sample.hbb", "wb");
    TEST_ASSERT_NOT_NULL(f);
    Header header;
    header.session = 42;
    header.startMs = 1000;
    header.startUnixMs = 1792440000000LL;   // 2026-10-19 20:00 UTC
    header.recordingId = 0x12345679;
    strcpy(header.build, "test");
    for(int i = 0; i < LEGS * 3; i++){
        header.offsetDeg[i] = 70 + i;
    }
    fwrite(&header, sizeof(header), 1, f);
    Event start = event(EV_SESSION, 1000, 1, 1000, "test");
    fwrite(&start, sizeof(start), 1, f);
    for(int k = 0; k < 150; k++){
        Tick t;
        t.mode = 2;                         // WALK
        t.posture = 2;                      // STANDING
        t.ms = 1000 + k * 20;
        t.flags = FLAG_COMMAND_FRESH | FLAG_ACTIVE | FLAG_BATTERY_VALID | FLAG_GAIT_STARTED;
        t.sticks[1] = 100;
        t.maxSpeed = 80;
        t.speedScale = (uint16_t)(k < 100 ? 1000 : 100);   // held back while stopped: a real stall
        t.pose[1] = k < 100 ? k * 1.6f : 160;   // stops after 2 s: a stall for the summary
        t.pose[2] = 80;
        t.joints[0] = 450;
        t.batteryMv = (uint16_t)(k == 120 ? 6900 : 7600);
        t.roll = halfDegrees(k >= 140 ? 0.1f : 0);   // tilted 5.7 deg at the end
        t.workUs = (uint16_t)(k == 50 ? 21000 : 9000);
        t.governor = (uint8_t)(k >= 120 ? 120 : 200);   // the governor limits the last 0.6 s to 60 %
        // the stick mode TILT and an IMU reading at the end: the right side up 5.7 deg, the front up 2.9 deg (the up
        // vector of roll -0.1, pitch 0.05 rad); the last tick upside down
        t.flags2 = k >= 140 ? FLAG2_TILT | FLAG2_IMU_UP | (k == 149 ? FLAG2_IMU_DOWN : 0) : 0;
        if(k >= 140){
            t.imuUpX = 2991;                               // -sin(-0.1) cos(0.05) x 30000
            t.imuUpY = 1500;                               // sin(0.05) x 30000
            t.imuYawRate = 122;                            // 0.122 rad/s to the left
        }
        t.velocity[1] = 800;                               // 80 mm/s forward (held back after 2 s: the stall)
        t.velocity[2] = -150;                              // -0.15 rad/s
        t.heightSpeed = 25;                                // 2.5 mm/s
        fwrite(&t, sizeof(t), 1, f);
        if(k % 50 == 49){
            System system;
            system.ms = t.ms;
            system.controller = 3;
            system.wifiClients = 1;
            system.heapFree = 90000 - k * 100;
            system.heapMin = 80000;
            system.heapLargest = 60000;
            system.idle[0] = 700;
            system.idle[1] = (uint16_t)(k == 99 ? 350 : 400);
            system.stackFree[0] = 3000;
            system.stackFree[1] = 4000;
            system.stackFree[2] = 5000;
            system.stackFree[3] = 0xFFFF;
            system.loopMaxUs = 13000;
            system.queueMax = 12;
            fwrite(&system, sizeof(system), 1, f);
        }
        if(k == 75){
            Event mark = event(EV_MARK, t.ms, 0, 0, "leg 3 looked weak");
            fwrite(&mark, sizeof(mark), 1, f);
        }
    }
    fclose(f);
}

void test_tick_built_from_the_planner_and_the_sources(){
    Gait::LegKinematics kinematics(Gait::RobotGeometry::COXA_LENGTH, Gait::RobotGeometry::FEMUR_LENGTH,
                                   Gait::RobotGeometry::TIBIA_LENGTH);
    Gait::JointLimits limits[Gait::RobotGeometry::LEG_COUNT];
    for(int i = 0; i < Gait::RobotGeometry::LEG_COUNT; i++){
        limits[i] = Gait::simulatorLimits(Gait::RobotGeometry::LEGS[i]);
    }
    Gait::GaitPlanner planner(kinematics, Gait::RobotGeometry::LEGS, limits, Gait::RobotGeometry::LEG_COUNT);
    TEST_ASSERT_TRUE(planner.reset(50));
    Control::TelemetrySample sample;
    sample.swinging = 5;
    sample.driven = 63;
    sample.joints[0] = (float)(M_PI / 4);
    sample.joints[17] = -0.1f;
    Blackbox::TickSource s;
    s.mode = 2;
    s.ms = 12345;
    s.sample = &sample;
    s.command = Control::fromPacket(-150, 50, 0, 100, 0, 300, true, 20, false, true);
    s.fresh = true;
    s.gaitStarted = true;
    s.batteryValid = true;
    s.batteryVolts = 7.4567f;
    s.workUs = 70000;
    s.dropped = 300;
    Blackbox::Tick t;
    Blackbox::buildTick(planner, s, t);
    TEST_ASSERT_EQUAL(2, t.mode);
    TEST_ASSERT_EQUAL(12345, t.ms);
    TEST_ASSERT_EQUAL(Gait::GaitPlanner::STANDING, t.posture);
    TEST_ASSERT_EQUAL(5, t.swinging);
    TEST_ASSERT_EQUAL(63, t.driven);
    TEST_ASSERT_EQUAL(450, t.joints[0]);
    TEST_ASSERT_EQUAL(-57, t.joints[17]);
    TEST_ASSERT_EQUAL(Blackbox::FLAG_COMMAND_FRESH | Blackbox::FLAG_ACTIVE | Blackbox::FLAG_QUADRUPED
                      | Blackbox::FLAG_BATTERY_VALID | Blackbox::FLAG_GAIT_STARTED, t.flags);
    TEST_ASSERT_EQUAL(-100, t.sticks[0]);   // clamped by the packet already
    TEST_ASSERT_EQUAL(100, t.sticks[3]);
    TEST_ASSERT_EQUAL(255, t.maxSpeed);
    TEST_ASSERT_EQUAL(20, t.stepHeight);
    TEST_ASSERT_EQUAL(1000, t.speedScale);
    TEST_ASSERT_EQUAL_FLOAT(50, t.pose[2]);
    TEST_ASSERT_EQUAL(7457, t.batteryMv);
    TEST_ASSERT_EQUAL(65535, t.workUs);
    TEST_ASSERT_EQUAL(255, t.dropped);
    TEST_ASSERT_EQUAL(200, t.governor);
    TEST_ASSERT_EQUAL(0, t.flags2);
    TEST_ASSERT_EQUAL(-1, t.crawlNext);     // six legs
    TEST_ASSERT_EQUAL(0, t.velocity[1]);
    // walking: the planner's velocity (after its acceleration limit), the stick mode TILT
    for(int k = 0; k < 10; k++){
        planner.tick(0.02f, 0, 100, 5, 0.2f);
    }
    s.command = Control::fromPacket(0, 50, 0, 0, 0, 0, true, 0, true, false);
    s.command.level = true;
    Blackbox::buildTick(planner, s, t);
    TEST_ASSERT_EQUAL(Blackbox::FLAG2_TILT | Blackbox::FLAG2_LEVEL, t.flags2);
    s.command.level = false;
    Blackbox::buildTick(planner, s, t);
    TEST_ASSERT_EQUAL(Blackbox::FLAG2_TILT, t.flags2);
    TEST_ASSERT_TRUE(t.velocity[1] > 0);
    TEST_ASSERT_EQUAL(lroundf(planner.getCommandVy() * 10), t.velocity[1]);
    TEST_ASSERT_EQUAL(lroundf(planner.getCommandYawRate() * 1000), t.velocity[2]);
    TEST_ASSERT_EQUAL(lroundf(planner.getHeightSpeed() * 10), t.heightSpeed);
    TEST_ASSERT_EQUAL(0, t.imuUpX);   // no IMU reading
    // the IMU's reading: the up vector (x, y; z's sign as a flag) - upright, then upside down
    ImuFrame::Body imu;
    imu.valid = true;
    imu.up[0] = 0.1f;
    imu.up[1] = -0.6f;
    imu.up[2] = 0.7937f;
    imu.yawRate = 0.122f;
    s.imu = &imu;
    Blackbox::buildTick(planner, s, t);
    TEST_ASSERT_EQUAL(Blackbox::FLAG2_TILT | Blackbox::FLAG2_IMU_UP, t.flags2);
    TEST_ASSERT_EQUAL(3000, t.imuUpX);
    TEST_ASSERT_EQUAL(-18000, t.imuUpY);
    TEST_ASSERT_EQUAL(122, t.imuYawRate);
    imu.up[2] = -0.7937f;
    Blackbox::buildTick(planner, s, t);
    TEST_ASSERT_EQUAL(Blackbox::FLAG2_TILT | Blackbox::FLAG2_IMU_UP | Blackbox::FLAG2_IMU_DOWN, t.flags2);
    imu.valid = false;
    Blackbox::Tick noImu;
    Blackbox::buildTick(planner, s, noImu);
    TEST_ASSERT_EQUAL(Blackbox::FLAG2_TILT, noImu.flags2);
    TEST_ASSERT_EQUAL(0, noImu.imuUpY);
    // no gait yet, no battery reading: those stay 0
    s.sample = nullptr;
    s.batteryValid = false;
    Blackbox::Tick empty;
    Blackbox::buildTick(planner, s, empty);
    TEST_ASSERT_EQUAL(0, empty.driven);
    TEST_ASSERT_EQUAL(0, empty.joints[0]);
    TEST_ASSERT_EQUAL(0, empty.batteryMv);
}

/** Records -> 4 KB blocks and the flushed rest: the bytes on the card are the records in order, split ones whole */
void test_blocks_keep_the_records_in_order(){
    static BlockPacker<4096> packer;
    static uint8_t card[20000], expected[20000];
    int written = 0, blocks = 0, total = 0;
    uint8_t record[RECORD_SIZE];
    for(int k = 0; k < 150; k++){
        for(int b = 0; b < RECORD_SIZE; b++){
            record[b] = (uint8_t)(k * 7 + b);
        }
        memcpy(expected + total, record, RECORD_SIZE);
        total += RECORD_SIZE;
        if(packer.add(record, RECORD_SIZE)){
            memcpy(card + written, packer.data(), 4096);
            written += 4096;
            blocks++;
            packer.carry();
        }
        if(k == 100){   // a flush in between: the part done goes out
            memcpy(card + written, packer.data(), packer.used());
            written += packer.used();
            packer.clear();
        }
    }
    memcpy(card + written, packer.data(), packer.used());
    written += packer.used();
    TEST_ASSERT_EQUAL(150 * RECORD_SIZE, written);
    TEST_ASSERT_EQUAL(3, blocks);   // 4096 / 96 = 42.7 records a block: the 43rd split
    TEST_ASSERT_EQUAL_MEMORY(expected, card, total);
}

void test_system_values(){
    TEST_ASSERT_EQUAL(500, SystemStats::idlePermille(120000000, 240000000ull));
    TEST_ASSERT_EQUAL(1000, SystemStats::idlePermille(250000000, 240000000ull));
    TEST_ASSERT_EQUAL(0, SystemStats::idlePermille(5, 0));
    TEST_ASSERT_EQUAL(0, SystemStats::controllerCode("none"));
    TEST_ASSERT_EQUAL(1, SystemStats::controllerCode("serial"));
    TEST_ASSERT_EQUAL(2, SystemStats::controllerCode("simulator"));
    TEST_ASSERT_EQUAL(3, SystemStats::controllerCode("app"));
    TEST_ASSERT_EQUAL(4, SystemStats::controllerCode("gamepad"));
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_record_layout_matches_the_decoder);
    RUN_TEST(test_values_are_encoded_within_their_range);
    RUN_TEST(test_file_names);
    RUN_TEST(test_the_oldest_files_go_when_over_the_limit_or_the_card_fills);
    RUN_TEST(test_the_tail_keeps_the_newest_records);
    RUN_TEST(test_only_what_the_file_misses_is_appended);
    RUN_TEST(test_writes_a_sample_for_the_decoder);
    RUN_TEST(test_tick_built_from_the_planner_and_the_sources);
    RUN_TEST(test_system_values);
    RUN_TEST(test_blocks_keep_the_records_in_order);
    return UNITY_END();
}
