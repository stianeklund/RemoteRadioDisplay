#pragma once

// "IF" + 35 payload characters (P1-P15), without the ';' terminator
inline constexpr int kIfFrameLength = 37;

// Finds a complete IF answer behind other text, as happens when a terminator is lost on
// the wire. Plain text containing "IF", such as a memory channel name, does not match.
// Returns nullptr when there is none.
const char *find_embedded_if_frame(const char *response);
