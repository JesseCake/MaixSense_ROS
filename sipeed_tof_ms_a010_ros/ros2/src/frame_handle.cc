#include <stdlib.h>
#include <string.h>

#include <cstddef>
#include <numeric>
#include <string>
#include <vector>

#include "frame_struct.h"

// Adds s to the bytes received so far and returns the next complete frame, or
// NULL if there isn't one yet. Call again with an empty string to get any
// further frames. The caller must free() the result.
frame_t *handle_process(std::string s) {
  static std::vector<uint8_t> buf;
  static const size_t kMaxPayload = 100 * 100;

  buf.insert(buf.end(), s.cbegin(), s.cend());

  size_t pos = 0;
  frame_t *result = NULL;

  while (pos + FRAME_HEAD_SIZE <= buf.size()) {
    if (buf[pos] != (FRAME_BEGIN_FLAG & 0xff) ||
        buf[pos + 1] != (FRAME_BEGIN_FLAG >> 8)) {
      pos++;
      continue;
    }

    frame_head_t head;
    memcpy(&head, &buf[pos], sizeof(head));
    const size_t payload = (size_t)head.resolution_rows * head.resolution_cols;
    if (payload == 0 || payload > kMaxPayload ||
        head.frame_data_len != FRAME_HEAD_DATA_SIZE + payload) {
      pos++;  // not really a frame start, or a damaged one
      continue;
    }

    const size_t body = FRAME_HEAD_SIZE + payload;
    if (pos + body + FRAME_CHECKSUM_SIZE + FRAME_END_SIZE > buf.size()) {
      break;  // the rest hasn't arrived yet
    }

    const uint8_t sum = std::accumulate(buf.begin() + pos,
                                        buf.begin() + pos + body, (uint8_t)0);
    if (sum != buf[pos + body] ||
        buf[pos + body + FRAME_CHECKSUM_SIZE] != FRAME_END_FLAG) {
      pos++;
      continue;
    }

    result = (frame_t *)malloc(body);
    if (result) memcpy(result, &buf[pos], body);
    pos += body + FRAME_CHECKSUM_SIZE + FRAME_END_SIZE;
    break;
  }

  buf.erase(buf.begin(), buf.begin() + pos);
  return result;
}
