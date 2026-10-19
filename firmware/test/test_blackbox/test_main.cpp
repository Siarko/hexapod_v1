#include <unity.h>
#include <stddef.h>
#include <stdio.h>

#include "../../src/blackbox/record.h"
#include "../../src/blackbox/retention.h"

using namespace Blackbox;

void setUp(void){}
void tearDown(void){}

/** The layout tools/blackbox.py reads - change both together (and FORMAT_VERSION) */
void test_record_layout_matches_the_decoder(void){
    TEST_ASSERT_EQUAL(80, sizeof(Tick));
    TEST_ASSERT_EQUAL(80, sizeof(Event));
    TEST_ASSERT_EQUAL(512, sizeof(Header));
    TEST_ASSERT_EQUAL(4, offsetof(Tick, ms));
    TEST_ASSERT_EQUAL(10, offsetof(Tick, sticks));
    TEST_ASSERT_EQUAL(16, offsetof(Tick, speedScale));
    TEST_ASSERT_EQUAL(20, offsetof(Tick, pose));
    TEST_ASSERT_EQUAL(36, offsetof(Tick, joints));
    TEST_ASSERT_EQUAL(72, offsetof(Tick, batteryMv));
    TEST_ASSERT_EQUAL(78, offsetof(Tick, dropped));
    TEST_ASSERT_EQUAL(16, offsetof(Event, text));
    TEST_ASSERT_EQUAL(16, offsetof(Header, session));
    TEST_ASSERT_EQUAL(24, offsetof(Header, build));
    TEST_ASSERT_EQUAL(56, offsetof(Header, offsetDeg));
    TEST_ASSERT_EQUAL(128, offsetof(Header, inverted));
    TEST_ASSERT_EQUAL(146, offsetof(Header, firmwareLeg));
}

void test_values_are_encoded_within_their_range(void){
    TEST_ASSERT_EQUAL(450, tenthsOfDegree((float)(M_PI / 4)));
    TEST_ASSERT_EQUAL(-32767, tenthsOfDegree(-1000));
    TEST_ASSERT_EQUAL(-100, stick(-100));
    TEST_ASSERT_EQUAL(127, stick(300));
    TEST_ASSERT_EQUAL(65535, saturate16(100000));
    Event e = event(EV_MARK, 1234, 1, 2, "a mark that is far too long to fit into the sixty four bytes of the event text");
    TEST_ASSERT_EQUAL(EVENT, e.type);
    TEST_ASSERT_EQUAL(63, strlen(e.text));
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

/** A small file for tools/blackbox.py (python3 tools/blackbox.py summary .pio/blackbox_sample.hbb) */
void test_writes_a_sample_for_the_decoder(void){
    FILE* f = fopen(".pio/blackbox_sample.hbb", "wb");
    TEST_ASSERT_NOT_NULL(f);
    Header header;
    header.session = 42;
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
        t.speedScale = 1000;
        t.pose[1] = k < 100 ? k * 1.6f : 160;   // stops after 2 s: a stall for the summary
        t.pose[2] = 80;
        t.joints[0] = 450;
        t.batteryMv = (uint16_t)(k == 120 ? 6900 : 7600);
        t.batteryMinMv = t.batteryMv;
        t.workUs = (uint16_t)(k == 50 ? 21000 : 9000);
        fwrite(&t, sizeof(t), 1, f);
        if(k == 75){
            Event mark = event(EV_MARK, t.ms, 0, 0, "leg 3 looked weak");
            fwrite(&mark, sizeof(mark), 1, f);
        }
    }
    fclose(f);
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_record_layout_matches_the_decoder);
    RUN_TEST(test_values_are_encoded_within_their_range);
    RUN_TEST(test_file_names);
    RUN_TEST(test_the_oldest_files_go_when_over_the_limit_or_the_card_fills);
    RUN_TEST(test_writes_a_sample_for_the_decoder);
    return UNITY_END();
}
