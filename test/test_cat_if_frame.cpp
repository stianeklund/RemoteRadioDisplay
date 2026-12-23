// Runs on the host, as cat_if_frame has no ESP-IDF or LVGL dependency:
//   clang -c -I $IDF_PATH/components/unity/unity/src $IDF_PATH/components/unity/unity/src/unity.c -o unity.o
//   clang++ -std=c++20 -I $IDF_PATH/components/unity/unity/src -I main/radio \
//       test/test_cat_if_frame.cpp main/radio/cat_if_frame.cpp unity.o -o if_frame_test

#include <cstring>
#include <string>

#include "cat_if_frame.h"
#include "unity.h"

namespace {

// P1 (11) P2 (5 spaces) P3 (5) P4 P5 P6 P7 (2) P8-P13 P14 (2) P15
const std::string kFrame = std::string("IF") + "00014070000" + "     " + "+0000" + "0" + "0" + "0" + "00" +
                           "0" + "2" + "0" + "0" + "0" + "0" + "00" + "0";

// MR0 + channel 012, frequency, mode..., then the memory name
std::string memory_answer(const char *name) {
    return "MR001200014070000200000000000000000000000" + std::string(name);
}

void test_frame_is_the_length_in_the_spec() {
    TEST_ASSERT_EQUAL_INT(kIfFrameLength, static_cast<int>(kFrame.size()));
}

void test_finds_frame_after_a_lost_terminator() {
    const std::string text = "FA00014070000" + kFrame;
    TEST_ASSERT_EQUAL_PTR(text.c_str() + 13, find_embedded_if_frame(text.c_str()));
}

void test_finds_frame_after_a_truncated_frame() {
    const std::string text = "IF000140" + kFrame;
    TEST_ASSERT_EQUAL_PTR(text.c_str() + 8, find_embedded_if_frame(text.c_str()));
}

void test_ignores_memory_names_containing_if() {
    for (const char *name : {"IF", "IFTEST", "HIFI", "MY IF 12", "IF123456"}) {
        TEST_ASSERT_NULL_MESSAGE(find_embedded_if_frame(memory_answer(name).c_str()), name);
    }
}

void test_ignores_long_text_containing_if() {
    TEST_ASSERT_NULL(find_embedded_if_frame("MXR01CHECK IF THE FILTER IS WIDE ENOUGH FOR THIS STATION"));
}

void test_ignores_truncated_frame() {
    const std::string text = "FA00014070000" + kFrame.substr(0, kFrame.size() - 1);
    TEST_ASSERT_NULL(find_embedded_if_frame(text.c_str()));
}

void test_ignores_text_without_if() {
    TEST_ASSERT_NULL(find_embedded_if_frame("FA00014070000"));
    TEST_ASSERT_NULL(find_embedded_if_frame(""));
}

}  // namespace

void setUp() {}
void tearDown() {}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_frame_is_the_length_in_the_spec);
    RUN_TEST(test_finds_frame_after_a_lost_terminator);
    RUN_TEST(test_finds_frame_after_a_truncated_frame);
    RUN_TEST(test_ignores_memory_names_containing_if);
    RUN_TEST(test_ignores_long_text_containing_if);
    RUN_TEST(test_ignores_truncated_frame);
    RUN_TEST(test_ignores_text_without_if);
    return UNITY_END();
}
