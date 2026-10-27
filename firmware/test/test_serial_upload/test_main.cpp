#include <unity.h>
#include <string.h>

#include "../../src/web/serialUpload.h"

using namespace SerialUpload;

void setUp(void){}
void tearDown(void){}

static int decode(const char* text, uint8_t* out, size_t outSize = 64){
    return base64Decode(text, strlen(text), out, outSize);
}

void test_crc32_matches_zlib(void){
    const uint8_t text[] = "123456789";
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926u, crc32Update(0, text, 9));
    // in parts the same
    uint32_t c = crc32Update(0, text, 4);
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926u, crc32Update(c, text + 4, 5));
    TEST_ASSERT_EQUAL_HEX32(0u, crc32Update(0, text, 0));
}

void test_base64_rfc4648_vectors(void){
    uint8_t out[16];
    TEST_ASSERT_EQUAL(0, decode("", out));
    TEST_ASSERT_EQUAL(1, decode("Zg==", out));
    TEST_ASSERT_EQUAL_MEMORY("f", out, 1);
    TEST_ASSERT_EQUAL(2, decode("Zm8=", out));
    TEST_ASSERT_EQUAL_MEMORY("fo", out, 2);
    TEST_ASSERT_EQUAL(3, decode("Zm9v", out));
    TEST_ASSERT_EQUAL_MEMORY("foo", out, 3);
    TEST_ASSERT_EQUAL(6, decode("Zm9vYmFy", out));
    TEST_ASSERT_EQUAL_MEMORY("foobar", out, 6);
    TEST_ASSERT_EQUAL(4, decode("AP+/gA==", out));
    const uint8_t binary[] = {0x00, 0xFF, 0xBF, 0x80};
    TEST_ASSERT_EQUAL_MEMORY(binary, out, 4);
}

void test_base64_encode_rfc4648_vectors(void){
    static const char* const PLAIN[] = {"", "f", "fo", "foo", "foob", "fooba", "foobar"};
    static const char* const CODED[] = {"", "Zg==", "Zm8=", "Zm9v", "Zm9vYg==", "Zm9vYmE=", "Zm9vYmFy"};
    char out[16];
    for(int i = 0; i < 7; i++){
        TEST_ASSERT_EQUAL(strlen(CODED[i]), base64Encode((const uint8_t*)PLAIN[i], strlen(PLAIN[i]), out));
        TEST_ASSERT_EQUAL_STRING(CODED[i], out);
    }
}

void test_base64_rejects_bad_text(void){
    uint8_t out[16];
    TEST_ASSERT_EQUAL(-1, decode("Zm9", out));        // not a multiple of 4
    TEST_ASSERT_EQUAL(-1, decode("Zm9v!A==", out));   // bad character
    TEST_ASSERT_EQUAL(-1, decode("Zg==Zm9v", out));   // padding in the middle
    TEST_ASSERT_EQUAL(-1, decode("Z===", out));       // too much padding
    TEST_ASSERT_EQUAL(-1, decode("Zm9vYmFy", out, 5)); // does not fit
}

void test_upload_in_order(void){
    State state;
    const uint8_t data[] = "hello world";
    state.begin(11, 100);
    TEST_ASSERT_EQUAL(State::ACCEPT, state.check(0, 5));
    state.add(data, 5, 200);
    TEST_ASSERT_EQUAL(State::ACCEPT, state.check(5, 6));
    state.add(data + 5, 6, 300);
    TEST_ASSERT_EQUAL(11u, state.getReceived());
    TEST_ASSERT_TRUE(state.isComplete(crc32Update(0, data, 11)));
    TEST_ASSERT_FALSE(state.isComplete(0x12345678));   // wrong CRC
}

void test_upload_rejects_wrong_offset_and_overflow(void){
    State state;
    const uint8_t data[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    TEST_ASSERT_EQUAL(State::NOT_ACTIVE, state.check(0, 1));
    state.begin(6, 0);
    TEST_ASSERT_EQUAL(State::WRONG_OFFSET, state.check(4, 2));   // skipped a part
    state.add(data, 4, 10);
    TEST_ASSERT_EQUAL(State::WRONG_OFFSET, state.check(0, 4));   // the same part again
    TEST_ASSERT_EQUAL(State::PAST_THE_END, state.check(4, 4));   // more than announced
    TEST_ASSERT_FALSE(state.isComplete(crc32Update(0, data, 4)));   // not all there
}

void test_upload_times_out_and_ends(void){
    State state;
    TEST_ASSERT_FALSE(state.isTimedOut(100000));   // nothing going on
    state.begin(10, 1000);
    TEST_ASSERT_FALSE(state.isTimedOut(1000 + TIMEOUT_MS));
    TEST_ASSERT_TRUE(state.isTimedOut(1001 + TIMEOUT_MS));
    state.end();
    TEST_ASSERT_FALSE(state.isActive());
    TEST_ASSERT_FALSE(state.isTimedOut(100000));
    TEST_ASSERT_EQUAL(State::NOT_ACTIVE, state.check(0, 1));
}

int main(int argc, char** argv){
    UNITY_BEGIN();
    RUN_TEST(test_crc32_matches_zlib);
    RUN_TEST(test_base64_rfc4648_vectors);
    RUN_TEST(test_base64_encode_rfc4648_vectors);
    RUN_TEST(test_base64_rejects_bad_text);
    RUN_TEST(test_upload_in_order);
    RUN_TEST(test_upload_rejects_wrong_offset_and_overflow);
    RUN_TEST(test_upload_times_out_and_ends);
    return UNITY_END();
}
