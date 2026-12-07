// Splits one byte stream into MAVLink frames and text console lines.
//
// UART0 (USB) carries both MAVLink from mavlink-router and typed commands.
// Every byte goes to the MAVLink parser. A byte only counts as text when the
// parser was idle before it, it is not a MAVLink start byte (0xFD / 0xFE) and
// it is printable ASCII. Text lines end at \r or \n. A non-printable byte in
// the middle of a line throws that line away (it was noise, not typing).
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "mavlink_include.h"

namespace trk {

class StreamSplitter {
 public:
  enum class Event {
    kNone,
    kMavlink,       // message() holds a complete, CRC-checked message
    kTextLine,      // line() holds a text line without the line ending
    kTextOverflow,  // a line longer than kLineMax was dropped
  };

  static constexpr size_t kLineMax = 96;  // incl. terminator

  StreamSplitter();
  Event feed(uint8_t byte);

  const mavlink_message_t& message() const { return msg_; }
  const char* line() const { return line_; }
  uint32_t crc_errors() const { return crc_errors_; }

 private:
  mavlink_message_t rx_buf_;
  mavlink_status_t rx_status_;
  mavlink_message_t msg_;
  mavlink_status_t msg_status_;
  char line_[kLineMax];
  size_t line_len_ = 0;
  bool line_bad_ = false;       // dropping until end of line
  bool line_overflow_ = false;
  uint32_t crc_errors_ = 0;
};

}  // namespace trk
