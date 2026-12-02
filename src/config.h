#pragma once

#include <Arduino.h>
#include <Preferences.h>
#include <cJSON.h>
#include <cmath>

// One transport only. No value can enable simultaneous USB and Wi-Fi video.
struct Settings {
  String transport = "usb";
  String ssid;
  String password;
  String resolution = "QXGA";
  unsigned quality = 8;
  bool grayscale = false;
  String codec = "jpeg";
  unsigned fpsLimit = 0;
};

inline const char *validateSettings(const Settings &s, bool applying) {
  if (s.transport != "usb" && s.transport != "wifi") return "transport must be usb or wifi";
  if (s.ssid.length() > 32 || s.password.length() > 63) return "Wi-Fi credentials too long";
  if (s.password.length() && s.password.length() < 8) return "WPA password requires 8..63 bytes (empty for open network)";
  if (s.resolution != "QVGA" && s.resolution != "VGA" && s.resolution != "HD" &&
      s.resolution != "FHD" && s.resolution != "QXGA") return "unsupported resolution";
  if (s.quality < 4 || s.quality > 63) return "jpeg_quality must be 4..63";
  if (s.fpsLimit > 60) return "fps_limit must be 0..60";
  if (s.codec != "jpeg" && s.codec != "lossless") return "codec must be jpeg or lossless";
  if (applying && s.codec == "lossless" && (s.transport != "wifi" || s.resolution == "QXGA"))
    return "lossless requires Wi-Fi and resolution <= FHD";
  if (applying && s.transport == "wifi" && !s.ssid.length()) return "Wi-Fi SSID required";
  return nullptr;
}

inline bool jsonString(const cJSON *item) {
  return cJSON_IsString(item) && item->valuestring != nullptr;
}

// Parse into a copy; malformed commands never partially change settings.
inline const char *patchSettings(const cJSON *doc, Settings &s) {
  const cJSON *v = nullptr;
  cJSON_ArrayForEach(v, doc) {
    String key(v->string ? v->string : "");
    if (key == "id" || key == "cmd" || key == "version") continue;
    if (key == "transport" || key == "ssid" || key == "password" ||
        key == "resolution" || key == "codec") {
      if (!jsonString(v)) return "string parameter expected";
      if (key == "transport") s.transport = v->valuestring;
      if (key == "ssid") s.ssid = v->valuestring;
      if (key == "password") s.password = v->valuestring;
      if (key == "resolution") s.resolution = v->valuestring;
      if (key == "codec") s.codec = v->valuestring;
    } else if (key == "grayscale") {
      if (!cJSON_IsBool(v)) return "grayscale must be boolean";
      s.grayscale = cJSON_IsTrue(v);
    } else if (key == "jpeg_quality" || key == "fps_limit") {
      if (!cJSON_IsNumber(v) || !std::isfinite(v->valuedouble) ||
          v->valuedouble < 0 || v->valuedouble > 63 ||
          floor(v->valuedouble) != v->valuedouble) return "integer parameter out of range";
      if (key == "jpeg_quality") s.quality = unsigned(v->valuedouble);
      else s.fpsLimit = unsigned(v->valuedouble);
    } else return "unknown configuration field";
  }
  return validateSettings(s, false);
}

inline cJSON *settingsJson(const Settings &s, bool secrets = false) {
  cJSON *obj = cJSON_CreateObject();
  cJSON_AddNumberToObject(obj, "version", 1);
  cJSON_AddStringToObject(obj, "transport", s.transport.c_str());
  cJSON_AddStringToObject(obj, "ssid", s.ssid.c_str());
  if (secrets) cJSON_AddStringToObject(obj, "password", s.password.c_str());
  else cJSON_AddBoolToObject(obj, "password_set", s.password.length() != 0);
  cJSON_AddStringToObject(obj, "resolution", s.resolution.c_str());
  cJSON_AddNumberToObject(obj, "jpeg_quality", s.quality);
  cJSON_AddBoolToObject(obj, "grayscale", s.grayscale);
  cJSON_AddStringToObject(obj, "codec", s.codec.c_str());
  cJSON_AddNumberToObject(obj, "fps_limit", s.fpsLimit);
  return obj;
}

inline bool saveSettings(const Settings &s) {
  if (validateSettings(s, true)) return false;
  cJSON *doc = settingsJson(s, true);
  char *json = cJSON_PrintUnformatted(doc);
  Preferences storage;
  bool ok = json && storage.begin("fullcam", false);
  if (ok) {
    // One NVS value: no partially updated multi-key configurations on power loss.
    ok = storage.putString("config", json) == strlen(json);
    storage.end();
  }
  cJSON_free(json);
  cJSON_Delete(doc);
  return ok;
}

inline bool loadSettings(Settings &s) {
  Preferences storage;
  if (!storage.begin("fullcam", true)) return false;
  String json = storage.getString("config", "");
  storage.end();
  cJSON *doc = cJSON_Parse(json.c_str());
  Settings loaded;
  const cJSON *version = doc ? cJSON_GetObjectItemCaseSensitive(doc, "version") : nullptr;
  bool ok = cJSON_IsObject(doc) && cJSON_IsNumber(version) && version->valuedouble == 1 &&
            !patchSettings(doc, loaded) && !validateSettings(loaded, true);
  if (ok) s = loaded;
  cJSON_Delete(doc);
  return ok;
}
