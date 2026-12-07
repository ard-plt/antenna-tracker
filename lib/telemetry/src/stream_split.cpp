#include "stream_split.h"

#include <string.h>

namespace trk {

StreamSplitter::StreamSplitter() {
  memset(&rx_buf_, 0, sizeof(rx_buf_));
  memset(&rx_status_, 0, sizeof(rx_status_));
  memset(&msg_, 0, sizeof(msg_));
  memset(&msg_status_, 0, sizeof(msg_status_));
  line_[0] = '\0';
}

StreamSplitter::Event StreamSplitter::feed(uint8_t b) {
  const bool parser_idle = rx_status_.parse_state <= MAVLINK_PARSE_STATE_IDLE;
  const bool is_stx = b == MAVLINK_STX || b == MAVLINK_STX_MAVLINK1;

  const uint8_t r = mavlink_frame_char_buffer(&rx_buf_, &rx_status_, b, &msg_, &msg_status_);
  if (r == MAVLINK_FRAMING_OK) return Event::kMavlink;
  if (r == MAVLINK_FRAMING_BAD_CRC || r == MAVLINK_FRAMING_BAD_SIGNATURE) {
    ++crc_errors_;
    return Event::kNone;
  }
  if (!parser_idle || is_stx) return Event::kNone;  // byte belongs to MAVLink

  if (b == '\r' || b == '\n') {
    Event ev = Event::kNone;
    if (line_overflow_) {
      ev = Event::kTextOverflow;
    } else if (!line_bad_ && line_len_ > 0) {
      line_[line_len_] = '\0';
      ev = Event::kTextLine;
    }
    line_len_ = 0;
    line_bad_ = false;
    line_overflow_ = false;
    return ev;
  }
  if (b < 0x20 || b > 0x7E) {
    line_bad_ = true;  // noise: drop the rest of this line
    return Event::kNone;
  }
  if (line_bad_ || line_overflow_) return Event::kNone;
  if (line_len_ + 1 >= kLineMax) {
    line_overflow_ = true;
    return Event::kNone;
  }
  line_[line_len_++] = static_cast<char>(b);
  return Event::kNone;
}

}  // namespace trk
