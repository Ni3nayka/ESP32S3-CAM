// Execute real production validation / NVS serialization with in-memory storage.
#include "../src/config.h"
#include <cassert>

int main() {
  Settings s;
  assert(!validateSettings(s, true));
  for (const char *transport : {"both", "auto", "USB", ""}) {
    s.transport = transport;
    assert(validateSettings(s, false));
  }
  s = Settings();
  s.transport = "wifi";
  assert(validateSettings(s, true));
  assert(!validateSettings(s, false)); // Credentials may be staged separately.
  s.ssid = "camera-net";
  s.password = "12345678";
  s.codec = "lossless";
  assert(validateSettings(s, true)); // RAW QXGA exceeds intended memory budget.
  s.resolution = "FHD";
  assert(!validateSettings(s, true));
  s.transport = "usb";
  assert(validateSettings(s, true));
  s.transport = "wifi";
  assert(saveSettings(s));
  Settings restored;
  assert(loadSettings(restored));
  assert(restored.password == s.password && restored.codec == "lossless");
  cJSON *publicStatus = settingsJson(restored);
  assert(!cJSON_GetObjectItemCaseSensitive(publicStatus, "password"));
  assert(cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(publicStatus, "password_set")));
  cJSON_Delete(publicStatus);
  for (const char *input : {"{\"jpeg_quality\":3}", "{\"jpeg_quality\":3.5}",
       "{\"grayscale\":1}", "{\"fps_limit\":61}", "{\"transport\":\"both\"}",
       "{\"ssid\":false}", "{\"password\":\"short\"}", "{\"unknown\":0}"}) {
    cJSON *doc = cJSON_Parse(input);
    Settings candidate;
    assert(patchSettings(doc, candidate));
    cJSON_Delete(doc);
  }
  cJSON *doc = cJSON_Parse("{\"transport\":\"wifi\",\"ssid\":\"robot\",\"password\":\"\",\"grayscale\":false}");
  assert(!patchSettings(doc, restored));
  assert(!restored.grayscale && restored.password.empty());
  cJSON_Delete(doc);
  Preferences::saved = "{broken";
  assert(!loadSettings(restored));
  Preferences::saved = "{\"version\":99}";
  assert(!loadSettings(restored));
}
