// Seven-segment digit encoding. No Arduino dependencies.
#ifndef CAR_LOGIC_SEVEN_SEGMENT_H
#define CAR_LOGIC_SEVEN_SEGMENT_H

#include <stdint.h>

namespace logic {

// Bit positions: bit 0 = segment a ... bit 6 = segment g.
//
//      aaa
//     f   b
//      ggg
//     e   c
//      ddd
const uint8_t SEGMENT_COUNT = 7;
const uint8_t SEGMENTS_BLANK = 0x00;
const uint8_t SEGMENTS_LETTER_E = 0x79;  // a d e f g

// Segment pattern for a digit 0-9 (1 = segment lit). Anything else is blank.
inline uint8_t segmentsForDigit(uint8_t digit) {
  switch (digit) {
    case 0: return 0x3F;  // a b c d e f
    case 1: return 0x06;  //   b c
    case 2: return 0x5B;  // a b   d e   g
    case 3: return 0x4F;  // a b c d     g
    case 4: return 0x66;  //   b c     f g
    case 5: return 0x6D;  // a   c d   f g
    case 6: return 0x7D;  // a   c d e f g
    case 7: return 0x07;  // a b c
    case 8: return 0x7F;  // a b c d e f g
    case 9: return 0x6F;  // a b c d   f g
    default: return SEGMENTS_BLANK;
  }
}

// Logic level to put on a segment pin. Common-cathode displays light a
// segment with HIGH, common-anode displays with LOW.
inline bool segmentPinLevel(bool lit, bool commonAnode) {
  return commonAnode ? !lit : lit;
}

// Level for segment `index` (0 = a ... 6 = g) of a pattern.
inline bool segmentPinLevel(uint8_t pattern, uint8_t index, bool commonAnode) {
  const bool lit = index < SEGMENT_COUNT && ((pattern >> index) & 0x01) != 0;
  return segmentPinLevel(lit, commonAnode);
}

}  // namespace logic

#endif  // CAR_LOGIC_SEVEN_SEGMENT_H
