#pragma once
#include <Arduino.h>
struct Preferences {
  static inline String saved;
  bool begin(const char *, bool) { return true; }
  void end() {}
  size_t putString(const char *, const char *value) { saved = value; return saved.length(); }
  String getString(const char *, const char *) { return saved; }
};
