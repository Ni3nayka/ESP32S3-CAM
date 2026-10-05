// Single-owner camera/network/control state. No commands execute with a live
// frame buffer held; serial input during TCP TX cancels that client first.
void stopCamera() {
  if (cameraReady) esp_camera_deinit();
  cameraReady = false;
  free(losslessCompressor);
  losslessCompressor = nullptr;
}

void startNetwork() {
  streamClient.stop();
  streamServer.end();
  MDNS.end();
  networkReady = false;
  WiFi.disconnect(true, false);
  if (settings.transport == "wifi") {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.begin(settings.ssid.c_str(), settings.password.c_str());
    lastReconnect = millis();
  } else {
    WiFi.mode(WIFI_OFF);
  }
}

bool applySettings(const Settings &candidate, bool restartNetwork = true) {
  const char *invalid = validateSettings(candidate, true);
  if (invalid) { lastError = invalid; return false; }
  Settings previous = settings;
  // TCP commands run between frames and must preserve the same connection.
  if (restartNetwork) streamClient.stop();
  stopCamera();
  settings = candidate;
  Error error = initializeCamera();
  if (error != OK) {
    stopCamera();
    settings = previous;
    const Error rollback = initializeCamera();
    lastError = "camera apply failed code=" + String(unsigned(error)) +
                "; rollback code=" + String(unsigned(rollback));
    return false;
  }
  lastError = "";
  if (restartNetwork) startNetwork();
  return true;
}

void sendControl(uint32_t id, bool ok, const char *error = nullptr) {
  cJSON *doc = cJSON_CreateObject();
  cJSON_AddNumberToObject(doc, "id", id);
  cJSON_AddBoolToObject(doc, "ok", ok);
  if (error) cJSON_AddStringToObject(doc, "error", error);
  cJSON_AddStringToObject(doc, "firmware", "waveshare_esp32_s3_full/1");
  cJSON_AddNumberToObject(doc, "protocol_version", 1);
  cJSON_AddItemToObject(doc, "active", settingsJson(settings));
  cJSON_AddItemToObject(doc, "pending", settingsJson(pending));
  cJSON_AddBoolToObject(doc, "pending_dirty", pendingDirty);
  cJSON_AddBoolToObject(doc, "boot_config_loaded", loadedConfig);
  cJSON_AddBoolToObject(doc, "camera_ready", cameraReady);
  cJSON_AddBoolToObject(doc, "board_ready", boardReady);
  cJSON_AddStringToObject(doc, "last_error", lastError.c_str());
  cJSON_AddBoolToObject(doc, "wifi_connected", WiFi.status() == WL_CONNECTED);
  cJSON_AddNumberToObject(doc, "wifi_status", int(WiFi.status()));
  cJSON_AddStringToObject(doc, "ip", WiFi.localIP().toString().c_str());
  cJSON_AddStringToObject(doc, "hostname", "waveshare-cam.local");
  cJSON_AddNumberToObject(doc, "tcp_port", 1000);
  cJSON_AddNumberToObject(doc, "rssi", WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0);
  cJSON_AddNumberToObject(doc, "tcp_frames", streamedFrames);
  cJSON_AddNumberToObject(doc, "free_psram", ESP.getFreePsram());
  const float battery = powerManager.getBatteryVoltage();
  if (std::isfinite(battery)) cJSON_AddNumberToObject(doc, "battery_voltage", battery);
  else cJSON_AddNullToObject(doc, "battery_voltage");
  cJSON_AddNumberToObject(doc, "battery_percent", powerManager.getBatteryPercent());
  cJSON_AddBoolToObject(doc, "battery_low", powerManager.batteryIsLow());
  cJSON_AddBoolToObject(doc, "battery_critical", powerManager.batteryIsCritical());
  char *json = cJSON_PrintUnformatted(doc);
  if (json) {
    const size_t size = strlen(json);
    uint8_t header[20] = {'C', 'T', 'L', '1'};
    putUint32Be(header + 4, id);
    putUint32Be(header + 8, size);
    putUint32Be(header + 12, esp_rom_crc32_le(0, reinterpret_cast<const uint8_t *>(json), size));
    putUint32Be(header + 16, esp_rom_crc32_le(0, header, 16));
    if (writeAll(header, sizeof(header))) writeAll(reinterpret_cast<const uint8_t *>(json), size);
  }
  cJSON_free(json);
  cJSON_Delete(doc);
}

void processControl(const char *command) {
  // cJSON strict end-of-input: don't accept a valid prefix plus trailing data.
  cJSON *doc = cJSON_ParseWithOpts(command, nullptr, true);
  const cJSON *id = doc ? cJSON_GetObjectItemCaseSensitive(doc, "id") : nullptr;
  const cJSON *cmd = doc ? cJSON_GetObjectItemCaseSensitive(doc, "cmd") : nullptr;
  if (!cJSON_IsObject(doc) || !cJSON_IsNumber(id) || !std::isfinite(id->valuedouble) ||
      id->valuedouble < 0 || id->valuedouble > UINT32_MAX ||
      floor(id->valuedouble) != id->valuedouble || !jsonString(cmd)) {
    sendControl(0, false, "invalid JSON command/id");
    cJSON_Delete(doc);
    return;
  }
  const uint32_t request = uint32_t(id->valuedouble);
  const String action(cmd->valuestring);
  const char *error = nullptr;
  if (action == "get_status") {
    // Status omits all passwords, including staged settings.
  } else if (action == "set_config" || action == "set_camera") {
    Settings candidate = pending;
    error = patchSettings(doc, candidate);
    if (!error) { pending = candidate; pendingDirty = true; }
  } else if (action == "apply") {
    if (!applySettings(pending)) error = lastError.c_str();
    else pendingDirty = false;
  } else if (action == "save") {
    if (pendingDirty) error = "apply staged settings before save";
    else if (!saveSettings(settings)) error = "NVS save failed";
  } else if (action == "discard") {
    pending = settings;
    pendingDirty = false;
  } else if (action == "reset_config") {
    // First persist defaults, then select USB even if the sensor is broken.
    Settings defaults;
    if (!saveSettings(defaults)) error = "NVS reset failed";
    else {
      stopCamera();
      settings = pending = defaults;
      pendingDirty = false;
      lastError = "";
      startNetwork();
    }
  } else error = "unknown command";
  sendControl(request, error == nullptr, error);
  cJSON_Delete(doc);
}

void tcpCommand(const char *command) {
  Settings candidate = settings;
  if (strncmp(command, "RES ", 4) == 0) candidate.resolution = command + 4;
  else if (strncmp(command, "QUALITY ", 8) == 0) {
    char *end = nullptr;
    unsigned long value = strtoul(command + 8, &end, 10);
    if (!end || *end || end == command + 8 || value > 63) {
      lastError = "invalid TCP quality"; return;
    }
    candidate.quality = value;
  } else if (strcmp(command, "MODE LOSSLESS") == 0) candidate.codec = "lossless";
  else if (strcmp(command, "MODE JPEG") == 0) candidate.codec = "jpeg";
  else { lastError = "unknown TCP control command"; return; }
  if (applySettings(candidate, false) && !pendingDirty) pending = settings;
}

void serviceNetwork() {
  if (settings.transport != "wifi") return;
  if (WiFi.status() != WL_CONNECTED) {
    if (networkReady) { streamClient.stop(); streamServer.end(); MDNS.end(); }
    networkReady = false;
    if (millis() - lastReconnect >= 10000) { WiFi.reconnect(); lastReconnect = millis(); }
    return;
  }
  if (!networkReady) {
    streamServer.begin();
    if (MDNS.begin("waveshare-cam")) MDNS.addService("camera", "tcp", 1000);
    networkReady = true;
  }
  static char command[64] = {};
  static size_t length = 0;
  static bool overflow = false;
  if (!streamClient.connected()) {
    streamClient.stop();
    streamClient = streamServer.available();
    length = 0;
    overflow = false;
    if (!streamClient) return;
    streamClient.setNoDelay(true);
  }
  // Only one video client; reject extras rather than queue indefinitely.
  WiFiClient extra = streamServer.available();
  if (extra) extra.stop();
  for (size_t count = 0; count < 256 && streamClient.available(); ++count) {
    int ch = streamClient.read();
    if (ch == '\n') {
      command[length] = 0;
      if (!overflow && length) tcpCommand(command);
      length = 0; overflow = false;
    } else if (ch != '\r' && ch >= 0 && !overflow) {
      if (length + 1 < sizeof(command)) command[length++] = char(ch);
      else overflow = true;
    }
  }
  if (Serial.available()) return;
  if (settings.fpsLimit && millis() - lastFrameAt < 1000 / settings.fpsLimit) return;
  // Retry failed sensor initialization at most once per second.
  static uint32_t cameraRetry = 0;
  if (!cameraReady) {
    if (millis() - cameraRetry < 1000) return;
    cameraRetry = millis();
    Error error = initializeCamera();
    if (error != OK) { lastError = "camera init code=" + String(unsigned(error)); return; }
  }
  lastFrameAt = millis();
  camera_fb_t *frame = esp_camera_fb_get();
  if (!frame) { lastError = "TCP capture failed"; return; }
  const Resolution &expected = resolutionFor(settings.resolution);
  const int64_t stamp = int64_t(frame->timestamp.tv_sec) * 1000000 + frame->timestamp.tv_usec;
  bool valid = stamp >= framesValidAfterUs && frame->width == expected.width &&
               frame->height == expected.height;
  bool lossless = settings.codec == "lossless";
  valid = valid && (lossless ? frame->format == PIXFORMAT_RGB565 &&
      frame->len == size_t(expected.width) * expected.height * 2 :
      frame->format == PIXFORMAT_JPEG && frame->len >= 4 && frame->len <= 5 * 1024 * 1024);
  if (valid) {
    size_t wireBytes = 0;
    bool sent = lossless ? sendLosslessFrame(streamClient, frame, millis() - lastFrameAt, &wireBytes)
                         : sendFrame(streamClient, frame, millis() - lastFrameAt);
    if (!sent) streamClient.stop();
    else ++streamedFrames;
  }
  esp_camera_fb_return(frame);
}
