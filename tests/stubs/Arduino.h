#pragma once
#include <string>
#include <cstring>
#include <cstdint>
struct String : std::string {
  using std::string::string;
  using std::string::operator=;
  String(const std::string &s) : std::string(s) {}
  explicit String(unsigned value) : std::string(std::to_string(value)) {}
};
