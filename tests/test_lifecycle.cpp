// The exact applySettings/processControl functions are extracted by the runner.
#include "../src/config.h"
#include <cassert>
#include <deque>
#include <vector>
Settings settings, pending;
bool pendingDirty = false;
String lastError;
enum Error { OK, CAMERA_ERROR };
std::deque<Error> errors;
std::vector<String> initializedTransports;
int stops = 0, restarts = 0, clientStops = 0;
bool repliedOk = false;
uint32_t replyId = 0;
struct Client { void stop() { ++clientStops; } } streamClient;
void stopCamera() { ++stops; }
void startNetwork() { ++restarts; }
Error initializeCamera() {
  initializedTransports.push_back(settings.transport);
  if (errors.empty()) return OK;
  Error result = errors.front(); errors.pop_front(); return result;
}
void sendControl(uint32_t id, bool ok, const char * = nullptr) { replyId = id; repliedOk = ok; }
#include "lifecycle.inc"

int main() {
  settings = pending = Settings();
  processControl("{\"id\":1,\"cmd\":\"set_config\",\"transport\":\"wifi\",\"ssid\":\"test\"}");
  assert(repliedOk && pendingDirty && settings.transport == "usb");
  processControl("{\"id\":2,\"cmd\":\"save\"}");
  assert(!repliedOk && Preferences::saved.empty());
  errors = {CAMERA_ERROR, OK};
  processControl("{\"id\":3,\"cmd\":\"apply\"}");
  assert(!repliedOk && settings.transport == "usb" && pendingDirty);
  assert(initializedTransports[0] == "wifi" && initializedTransports[1] == "usb");
  assert(restarts == 0);
  processControl("{\"id\":4,\"cmd\":\"apply\"}");
  assert(repliedOk && settings.transport == "wifi" && !pendingDirty && restarts == 1);
  processControl("{\"id\":5,\"cmd\":\"save\"}");
  assert(repliedOk && !Preferences::saved.empty());
  Settings loaded; assert(loadSettings(loaded) && loaded.transport == "wifi");
  processControl("{\"id\":6,\"cmd\":\"set_config\",\"ssid\":\"other\",\"transport\":\"both\"}");
  assert(!repliedOk && pending.ssid == "test" && settings.transport == "wifi");
  processControl("{\"id\":7,\"cmd\":\"set_camera\",\"grayscale\":false}");
  assert(repliedOk && settings.grayscale && !pending.grayscale);
  processControl("{\"id\":8,\"cmd\":\"discard\"}");
  assert(repliedOk && pending.grayscale && !pendingDirty);
  processControl("{\"id\":9,\"cmd\":\"reset_config\"}");
  assert(repliedOk && settings.transport == "usb" && pending.password.empty());
  assert(loadSettings(loaded) && loaded.transport == "usb");
  processControl("{\"id\":10,\"cmd\":\"apply\"} garbage");
  assert(!repliedOk);
  processControl("{\"id\":-1,\"cmd\":\"apply\"}");
  assert(!repliedOk);
}
