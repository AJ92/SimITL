#pragma once

/**
 * \file json.h
 * \brief Minimal header-only JSON parser for Pr0Drone quad/component configs.
 */

#include <cctype>
#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "network/packets.h"

namespace json {

class JsonObject {
public:
  enum Type { Null, Number, String, Object };

  Type type = Null;
  double numberValue = 0.0;
  std::string stringValue;
  std::vector<std::pair<std::string, JsonObject>> members;

  bool has(const std::string& key) const {
    if (type != Object) return false;
    for (const auto& m : members)
      if (m.first == key) return true;
    return false;
  }

  const JsonObject& get(const std::string& key) const {
    static const JsonObject kNull;
    if (type != Object) return kNull;
    for (const auto& m : members)
      if (m.first == key) return m.second;
    return kNull;
  }

  void set(const std::string& key, JsonObject&& val) {
    members.emplace_back(key, std::move(val));
  }

  double asNumber(double def = 0.0) const {
    return type == Number ? numberValue : def;
  }

  int asInt(int def = 0) const {
    return type == Number ? static_cast<int>(numberValue) : def;
  }

  std::string asString(const std::string& def = "") const {
    return type == String ? stringValue : def;
  }

  Vec3F asVec3() const {
    Vec3F v{};
    if (type == Object) {
      v.x = static_cast<float>(get("x").asNumber(0.0));
      v.y = static_cast<float>(get("y").asNumber(0.0));
      v.z = static_cast<float>(get("z").asNumber(0.0));
    }
    return v;
  }

  Vec4F asVec4() const {
    Vec4F v{};
    if (type == Object) {
      v.x = static_cast<float>(get("x").asNumber(0.0));
      v.y = static_cast<float>(get("y").asNumber(0.0));
      v.z = static_cast<float>(get("z").asNumber(0.0));
      v.w = static_cast<float>(get("w").asNumber(0.0));
    }
    return v;
  }
};

class JsonParser {
public:
  explicit JsonParser(const std::string& input) : m_input(input), m_pos(0) {}

  JsonObject parse() {
    skipWhitespace();
    if (peek() == '{') return parseObject();
    throw std::runtime_error("json: expected top-level object");
  }

private:
  const std::string& m_input;
  size_t m_pos = 0;

  bool atEnd() const { return m_pos >= m_input.size(); }
  char peek() const { return atEnd() ? '\0' : m_input[m_pos]; }
  char consume() {
    if (atEnd()) throw std::runtime_error("json: unexpected end of input");
    return m_input[m_pos++];
  }

  void expect(char c) {
    skipWhitespace();
    char got = consume();
    if (got != c)
      throw std::runtime_error(std::string("json: expected '") + c + "' got '" + got + "'");
  }

  void skipWhitespace() {
    while (!atEnd()) {
      char c = m_input[m_pos];
      if (c == ' ' || c == '\t' || c == '\n' || c == '\r') ++m_pos;
      else break;
    }
  }

  std::string parseString() {
    skipWhitespace();
    expect('"');
    std::string result;
    result.reserve(32);
    while (!atEnd()) {
      char c = consume();
      if (c == '"') break;
      if (c == '\\' && !atEnd()) {
        char esc = consume();
        switch (esc) {
          case '"':  result += '"';  break;
          case '\\': result += '\\'; break;
          case '/':  result += '/';  break;
          case 'n':  result += '\n'; break;
          case 'r':  result += '\r'; break;
          case 't':  result += '\t'; break;
          default:   result += esc;  break;
        }
      } else {
        result += c;
      }
    }
    return result;
  }

  double parseNumber() {
    skipWhitespace();
    size_t start = m_pos;
    if (peek() == '-') consume();
    while (!atEnd() && std::isdigit(static_cast<unsigned char>(peek()))) consume();
    if (peek() == '.') {
      consume();
      while (!atEnd() && std::isdigit(static_cast<unsigned char>(peek()))) consume();
    }
    if (peek() == 'e' || peek() == 'E') {
      consume();
      if (peek() == '+' || peek() == '-') consume();
      while (!atEnd() && std::isdigit(static_cast<unsigned char>(peek()))) consume();
    }
    if (start == m_pos) throw std::runtime_error("json: expected a number");

    std::string numStr(m_input.data() + start, m_pos - start);
    char* end = nullptr;
    double val = std::strtod(numStr.c_str(), &end);
    if (end != numStr.c_str() + numStr.size())
      throw std::runtime_error("json: failed to parse number: " + numStr);
    return val;
  }

  JsonObject parseValue() {
    skipWhitespace();
    if (atEnd()) return {};
    char c = peek();
    if (c == '{') return parseObject();
    if (c == '"') {
      JsonObject obj;
      obj.type = JsonObject::String;
      obj.stringValue = parseString();
      return obj;
    }
    if (c == '-' || std::isdigit(static_cast<unsigned char>(c))) {
      JsonObject obj;
      obj.type = JsonObject::Number;
      obj.numberValue = parseNumber();
      return obj;
    }
    if (c == 't') { m_pos += 4; return {}; }
    if (c == 'f') { m_pos += 5; return {}; }
    if (c == 'n') { m_pos += 4; return {}; }
    throw std::runtime_error("json: unexpected character");
  }

  JsonObject parseObject() {
    JsonObject obj;
    obj.type = JsonObject::Object;
    expect('{');
    while (!atEnd() && peek() != '}') {
      skipWhitespace();
      std::string key = parseString();
      skipWhitespace();
      expect(':');
      obj.set(key, parseValue());
      skipWhitespace();
      if (peek() == ',') consume();
    }
    expect('}');
    return obj;
  }
};

inline std::string readFile(const std::string& path) {
  std::ifstream file(path, std::ios::binary | std::ios::ate);
  if (!file) throw std::runtime_error("Cannot open file: " + path);
  std::streamsize size = file.tellg();
  file.seekg(0, std::ios::beg);
  std::string buf(static_cast<size_t>(size), '\0');
  if (!file.read(buf.data(), size))
    throw std::runtime_error("Failed to read file: " + path);
  return buf;
}

inline JsonObject parseFile(const std::string& path) {
  auto content = readFile(path);
  JsonParser p(content);
  return p.parse();
}

} // namespace json
