#include <Arduino.h>
#include <Wire.h>
#include <cstring>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <lwip/sockets.h>
#include <cerrno>
#include "esp32s3/rom/miniz.h"
#include "power_manager.h"
#include "config.h"
#include "esp_camera.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"

namespace {

// Waveshare ESP32-S3-CAM-OV3660: camera and CH32V003 share I2C controller 1.
PowerManager powerManager;
Settings settings, pending;
bool pendingDirty = false;
bool loadedConfig = false;
String lastError;
WiFiServer streamServer(1000);
WiFiClient streamClient;
bool networkReady = false;
uint32_t lastReconnect = 0;
uint32_t lastFrameAt = 0;
uint32_t nextFrameId = 1;
uint32_t streamedFrames = 0;
constexpr uint32_t CLIENT_WRITE_TIMEOUT_MS = 2000;
constexpr size_t STREAM_CHUNK_SIZE = 4096;
tdefl_compressor *losslessCompressor = nullptr;
void serviceSerial();
constexpr uint32_t WRITE_TIMEOUT_MS = 10000;
constexpr size_t USB_WRITE_CHUNK_SIZE = 4096;
constexpr size_t CAMERA_BUFFER_COUNT = 2;
constexpr int64_t MAX_FRAME_AGE_US = 1000000;
constexpr size_t MAX_JPEG_SIZE = 2 * 1024 * 1024;
bool boardReady = false;
bool cameraReady = false;
framesize_t activeSize = FRAMESIZE_QXGA;
unsigned activeQuality = 4;
int64_t framesValidAfterUs = 0;

struct Resolution {
  const char *name;
  framesize_t size;
  uint16_t width;
  uint16_t height;
};

constexpr Resolution RESOLUTIONS[] = {
    {"QVGA", FRAMESIZE_QVGA, 320, 240},
    {"VGA", FRAMESIZE_VGA, 640, 480},
    {"HD", FRAMESIZE_HD, 1280, 720},
    {"FHD", FRAMESIZE_FHD, 1920, 1080},
    {"QXGA", FRAMESIZE_QXGA, 2048, 1536},
};

enum Error : uint32_t {
  OK = 0,
  NO_PSRAM = 1,
  BOARD_INIT_FAILED = 2,
  CAMERA_INIT_FAILED = 3,
  WRONG_SENSOR = 4,
  SETTINGS_FAILED = 5,
  CAPTURE_FAILED = 6,
  INVALID_JPEG = 7,
  WRONG_DIMENSIONS = 8,
  BAD_REQUEST = 9,
  WRONG_TRANSPORT = 10,
};

const Resolution &resolutionFor(const String &name) {
  for (const auto &r : RESOLUTIONS) if (name == r.name) return r;
  return RESOLUTIONS[0]; // All callers validate first.
}

Error initializeCamera() {
  if (cameraReady) {
    return OK;
  }
  if (!boardReady) {
    return BOARD_INIT_FAILED;
  }
  if (ESP.getPsramSize() == 0) {
    return NO_PSRAM;
  }
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = 45;
  config.pin_d1 = 47;
  config.pin_d2 = 48;
  config.pin_d3 = 46;
  config.pin_d4 = 42;
  config.pin_d5 = 40;
  config.pin_d6 = 39;
  config.pin_d7 = 21;
  config.pin_xclk = 38;
  config.pin_pclk = 41;
  config.pin_vsync = 17;
  config.pin_href = 18;
  config.pin_sccb_sda = -1;
  config.pin_sccb_scl = -1;
  config.sccb_i2c_port = 1;
  config.pin_pwdn = -1;
  config.pin_reset = -1;
  config.xclk_freq_hz = 20000000;
  bool lossless = settings.codec == "lossless";
  if (lossless && !losslessCompressor) {
    losslessCompressor = static_cast<tdefl_compressor *>(
        heap_caps_malloc(sizeof(tdefl_compressor), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!losslessCompressor) return NO_PSRAM;
  }
  config.pixel_format = lossless ? PIXFORMAT_RGB565 : PIXFORMAT_JPEG;
  // Allocate for the largest supported image and high JPEG quality up front.
  // Changing sensor registers later cannot grow the driver's frame buffer.
  config.frame_size = lossless ? resolutionFor(settings.resolution).size : FRAMESIZE_QXGA;
  config.jpeg_quality = 4;
  // The driver captures on core 0 while the Arduino loop sends on core 1.
  // LATEST keeps one queued frame; the application owns the other during TX.
  config.fb_count = lossless ? 1 : CAMERA_BUFFER_COUNT;
  config.grab_mode = lossless ? CAMERA_GRAB_WHEN_EMPTY : CAMERA_GRAB_LATEST;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  if (esp_camera_init(&config) != ESP_OK) {
    return CAMERA_INIT_FAILED;
  }
  sensor_t *sensor = esp_camera_sensor_get();
  if (sensor == nullptr || sensor->id.PID != OV3660_PID) {
    esp_camera_deinit();
    return WRONG_SENSOR;
  }
  // OV3660 generates grayscale pixels and compresses them itself. Keep JPEG;
  // raw Y8 would require 3 MiB per QXGA frame on the USB link.
  if (sensor->set_vflip(sensor, 1) != 0 || sensor->set_hmirror(sensor, 0) != 0 ||
      sensor->set_special_effect(sensor, settings.grayscale ? 2 : 0) != 0 ||
      sensor->set_framesize(sensor, resolutionFor(settings.resolution).size) != 0 ||
      (!lossless && sensor->set_quality(sensor, settings.quality) != 0)) {
    esp_camera_deinit();
    return SETTINGS_FAILED;
  }
  activeSize = resolutionFor(settings.resolution).size;
  activeQuality = settings.quality;
  cameraReady = true;
  delay(250);
  framesValidAfterUs = esp_timer_get_time();
  return OK;
}

void putUint32Be(uint8_t *out, uint32_t value) {
  out[0] = value >> 24;
  out[1] = value >> 16;
  out[2] = value >> 8;
  out[3] = value;
}

bool writeAll(const uint8_t *data, size_t length) {
  uint32_t lastProgress = millis();
  uint32_t lastYield = lastProgress;
  while (length > 0) {
    if (millis() - lastProgress >= WRITE_TIMEOUT_MS) {
      return false;
    }
    // HWCDC's sampled connection flag can briefly drop during active USB
    // traffic. Preserve this frame and offset while the driver reconnects;
    // only the bounded no-progress deadline may abandon a partial response.
    if (!Serial) {
      delay(1);
      lastYield = millis();
      continue;
    }
    const int available = Serial.availableForWrite();
    if (available <= 0) {
      delay(1);
      lastYield = millis();
      continue;
    }
    const size_t count = min(length, min(USB_WRITE_CHUNK_SIZE, size_t(available)));
    const size_t written = Serial.write(data, count);
    if (written > 0) {
      data += written;
      length -= written;
      lastProgress = millis();
    }
    // Normally the full ring above yields naturally. Bound CPU occupancy even
    // if a fast host keeps draining it; never sleep after every successful KB.
    if (written == 0 || millis() - lastYield >= 10) {
      delay(1);
      lastYield = millis();
    }
  }
  return true;
}

bool sendPacket(uint32_t requestId, camera_fb_t *frame, uint32_t timingOrError) {
  // Network byte order; CRC-32/ISO-HDLC, identical to Python zlib.crc32.
  uint8_t header[32] = {};
  memcpy(header, frame ? "CAM2" : "ERR2", 4);
  putUint32Be(header + 4, requestId);
  if (frame) {
    putUint32Be(header + 8, frame->len);
    putUint32Be(header + 12, frame->width);
    putUint32Be(header + 16, frame->height);
    putUint32Be(header + 24, esp_rom_crc32_le(0, frame->buf, frame->len));
  }
  putUint32Be(header + 20, timingOrError);
  putUint32Be(header + 28, esp_rom_crc32_le(0, header, 28));
  return writeAll(header, sizeof(header)) &&
         (!frame || writeAll(frame->buf, frame->len));
}

void capture(uint32_t requestId, const Resolution &resolution, unsigned quality) {
  if (settings.transport != "usb") {
    sendPacket(requestId, nullptr, WRONG_TRANSPORT);
    return;
  }
  if (settings.fpsLimit) {
    const uint32_t interval = 1000 / settings.fpsLimit;
    const uint32_t elapsed = millis() - lastFrameAt;
    if (elapsed < interval) delay(interval - elapsed);
  }
  lastFrameAt = millis();
  const Error initError = initializeCamera();
  if (initError != OK) {
    sendPacket(requestId, nullptr, initError);
    return;
  }
  sensor_t *sensor = esp_camera_sensor_get();
  if (activeSize != resolution.size || activeQuality != quality) {
    if ((activeSize != resolution.size && sensor->set_framesize(sensor, resolution.size) != 0) ||
        (activeQuality != quality && sensor->set_quality(sensor, quality) != 0)) {
      esp_camera_deinit();
      cameraReady = false;
      sendPacket(requestId, nullptr, SETTINGS_FAILED);
      return;
    }
    activeSize = resolution.size;
    activeQuality = quality;
    delay(100);
    framesValidAfterUs = esp_timer_get_time();
  }
  settings.resolution = resolution.name;
  settings.quality = quality;
  if (!pendingDirty) pending = settings;
  const uint32_t started = millis();
  const int64_t oldestAllowedUs = max(framesValidAfterUs,
                                    esp_timer_get_time() - MAX_FRAME_AGE_US);
  camera_fb_t *frame = nullptr;
  // The normal streaming path gets exactly one frame. Only discard old frames
  // after reconfiguration or a slow/disconnected host. Bound retries so a broken
  // sensor cannot trap the command loop. A get itself has the driver's timeout.
  for (size_t attempt = 0; attempt < CAMERA_BUFFER_COUNT + 2; ++attempt) {
    frame = esp_camera_fb_get();
    if (frame == nullptr) {
      break;
    }
    const int64_t frameStartedUs = int64_t(frame->timestamp.tv_sec) * 1000000 +
                                   frame->timestamp.tv_usec;
    if (frameStartedUs >= oldestAllowedUs) {
      break;
    }
    esp_camera_fb_return(frame);
    frame = nullptr;
  }
  if (frame == nullptr) {
    sendPacket(requestId, nullptr, CAPTURE_FAILED);
    return;
  }
  const uint32_t captureMs = millis() - started;
  Error error = OK;
  if (frame->format != PIXFORMAT_JPEG || frame->len < 4 ||
      frame->len > MAX_JPEG_SIZE || frame->buf[0] != 0xFF ||
      frame->buf[1] != 0xD8 || frame->buf[frame->len - 2] != 0xFF ||
      frame->buf[frame->len - 1] != 0xD9) {
    error = INVALID_JPEG;
  } else if (frame->width != resolution.width || frame->height != resolution.height) {
    error = WRONG_DIMENSIONS;
  }
  if (error == OK) {
    sendPacket(requestId, frame, captureMs);
  } else {
    sendPacket(requestId, nullptr, error);
  }
  // writeAll copies into the USB TX ring; no USB task retains frame->buf.
  esp_camera_fb_return(frame);
}

#include "tcp_frames.inc"
#include "control.inc"

void processCommand(const char *command) {
  if (command[0] == '{') {
    processControl(command);
    return;
  }
  unsigned long requestId = 0;
  unsigned quality = 0;
  char name[8] = {};
  char extra = 0;
  if (sscanf(command, "GET %lu %7s %u %c", &requestId, name, &quality, &extra) != 3) {
    return;
  }
  if (quality >= 4 && quality <= 63) {
    for (const Resolution &resolution : RESOLUTIONS) {
      if (strcmp(name, resolution.name) == 0) {
        capture(requestId, resolution, quality);
        return;
      }
    }
  }
  sendPacket(requestId, nullptr, BAD_REQUEST);
}

void serviceSerial() {
  static char command[1024] = {};
  static size_t length = 0;
  static bool overflow = false;
  // Bound input processing so a noisy host cannot starve network/power service.
  for (size_t read = 0; read < 2048 && Serial.available() > 0; ++read) {
    const int value = Serial.read();
    if (value == '\n') {
      command[length] = '\0';
      if (!overflow && length > 0) {
        processCommand(command);
      }
      length = 0;
      overflow = false;
    } else if (value >= 0 && value != '\r' && !overflow) {
      if (length + 1 < sizeof(command)) {
        command[length++] = static_cast<char>(value);
      } else {
        overflow = true;  // Discard the entire overlong line, not just its prefix.
      }
    }
  }
}

}  // namespace

void setup() {
  boardReady = powerManager.begin(); // Latch battery supply before anything else.
  esp_log_level_set("*", ESP_LOG_NONE);
  Serial.setRxBufferSize(2048);
  Serial.setTxBufferSize(16384);
  Serial.setTxTimeoutMs(100);
  Serial.begin(115200);
  Serial.setDebugOutput(false);
  loadedConfig = loadSettings(settings);
  pending = settings;
  WiFi.persistent(false); // Only explicit save writes our versioned NVS record.
  startNetwork();
}

void loop() {
  serviceSerial(); // Always available, even with missing/bad Wi-Fi credentials.
  powerManager.service();
  serviceNetwork();
  delay(1);
}
