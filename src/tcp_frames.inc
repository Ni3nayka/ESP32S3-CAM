// CAM1/RAW1 framing retained from the Wi-Fi firmware. Included inside main's namespace.
void putUint16Be(uint8_t *destination, uint16_t value) {
  destination[0] = static_cast<uint8_t>(value >> 8);
  destination[1] = static_cast<uint8_t>(value);
}

bool writeAll(WiFiClient &client, const uint8_t *data, size_t length) {
  size_t sent = 0;
  uint32_t lastProgressAt = millis();
  while (sent < length && client.connected()) {
    // Configuration wins over a slow TCP reader. Abort this connection at a
    // packet boundary failure, return its camera buffer, then handle USB.
    if (Serial.available() > 0) return false;
    const size_t chunk = min(STREAM_CHUNK_SIZE, length - sent);
    const int written = ::send(client.fd(), data + sent, chunk, MSG_DONTWAIT);
    if (written > 0) {
      sent += written;
      lastProgressAt = millis();
      continue;
    }
    if (written < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) return false;
    if (millis() - lastProgressAt > CLIENT_WRITE_TIMEOUT_MS) {
      return false;
    }
    delay(1);
  }
  return sent == length;
}

bool sendFrame(WiFiClient &client, camera_fb_t *frame, uint32_t captureMs) {
  uint8_t header[24] = {'C', 'A', 'M', '1'};
  putUint32Be(header + 4, nextFrameId);
  putUint32Be(header + 8, static_cast<uint32_t>(frame->len));
  putUint32Be(header + 12, frame->width);
  putUint32Be(header + 16, frame->height);
  putUint32Be(header + 20, captureMs);

  if (!writeAll(client, header, sizeof(header))) {
    return false;
  }
  if (!writeAll(client, frame->buf, frame->len)) {
    return false;
  }
  ++nextFrameId;
  return true;
}

bool writeLosslessChunk(WiFiClient &client, const uint8_t *data, uint16_t length,
                        size_t *wireBytes) {
  uint8_t chunkHeader[2] = {};
  putUint16Be(chunkHeader, length);
  if (!writeAll(client, chunkHeader, sizeof(chunkHeader))) {
    return false;
  }
  *wireBytes += sizeof(chunkHeader);
  if (length == 0) {
    return true;
  }
  if (!writeAll(client, data, length)) {
    return false;
  }
  *wireBytes += length;
  return true;
}

struct LosslessOutputContext {
  WiFiClient *client;
  size_t *wireBytes;
  bool writeSucceeded;
};

mz_bool writeDeflateOutput(const void *data, int length, void *userContext) {
  auto *context = static_cast<LosslessOutputContext *>(userContext);
  if (length < 0 || length > UINT16_MAX) {
    context->writeSucceeded = false;
    return 0;
  }
  context->writeSucceeded = writeLosslessChunk(
      *context->client, static_cast<const uint8_t *>(data), static_cast<uint16_t>(length),
      context->wireBytes);
  return context->writeSucceeded ? 1 : 0;
}

bool sendLosslessFrame(WiFiClient &client, camera_fb_t *frame, uint32_t captureMs,
                       size_t *wireBytes) {
  // RAW1 is a zlib/Deflate stream of the exact RGB565 frame bytes. Chunks make
  // the payload streamable without allocating a second 4 MB Full HD buffer.
  uint8_t header[24] = {'R', 'A', 'W', '1'};
  putUint32Be(header + 4, nextFrameId);
  putUint32Be(header + 8, static_cast<uint32_t>(frame->len));
  putUint32Be(header + 12, frame->width);
  putUint32Be(header + 16, frame->height);
  putUint32Be(header + 20, captureMs);
  if (!writeAll(client, header, sizeof(header))) {
    return false;
  }
  *wireBytes = sizeof(header);

  LosslessOutputContext context = {&client, wireBytes, true};
  constexpr int deflateFlags = TDEFL_WRITE_ZLIB_HEADER |
                               TDEFL_GREEDY_PARSING_FLAG |
                               1;  // one dictionary probe: prioritise FPS
  const tdefl_status initialized =
      tdefl_init(losslessCompressor, writeDeflateOutput, &context, deflateFlags);
  if (initialized != TDEFL_STATUS_OKAY) {
    return false;
  }
  const tdefl_status compressed =
      tdefl_compress_buffer(losslessCompressor, frame->buf, frame->len, TDEFL_FINISH);
  if (compressed != TDEFL_STATUS_DONE || !context.writeSucceeded) {
    return false;
  }
  if (!writeLosslessChunk(client, nullptr, 0, wireBytes)) {
    return false;
  }
  ++nextFrameId;
  return true;
}
