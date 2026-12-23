#include "cat_if_frame.h"

#include <cstring>

namespace {

constexpr int kFrequencyDigits = 11;  // P1

bool is_if_frame(const char *text) {
    if (strnlen(text, kIfFrameLength) < kIfFrameLength) return false;
    for (int i = 0; i < kFrequencyDigits; ++i) {
        const char c = text[2 + i];
        if (c < '0' || c > '9') return false;
    }
    return true;
}

}  // namespace

const char *find_embedded_if_frame(const char *response) {
    for (const char *p = strstr(response, "IF"); p != nullptr; p = strstr(p + 1, "IF")) {
        if (is_if_frame(p)) return p;
    }
    return nullptr;
}
