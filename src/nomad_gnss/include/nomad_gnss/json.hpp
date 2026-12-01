// Minimal JSON value for the local RTK control protocol (one JSON object per line).
// Bounded recursion and size; numbers are doubles. Not a general-purpose library.
#pragma once

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace nomad_gnss {

class Json {
 public:
  enum class Type { Null, Bool, Number, String, Array, Object };
  Json() = default;
  Json(std::nullptr_t) {}
  Json(bool v) : type_(Type::Bool), b_(v) {}
  Json(int v) : type_(Type::Number), n_(v) {}
  Json(long v) : type_(Type::Number), n_(static_cast<double>(v)) {}
  Json(long long v) : type_(Type::Number), n_(static_cast<double>(v)) {}
  Json(unsigned long v) : type_(Type::Number), n_(static_cast<double>(v)) {}
  Json(unsigned long long v) : type_(Type::Number), n_(static_cast<double>(v)) {}
  Json(double v) : type_(std::isfinite(v) ? Type::Number : Type::Null), n_(v) {}
  Json(const char *v) : type_(Type::String), s_(v) {}
  Json(std::string v) : type_(Type::String), s_(std::move(v)) {}
  static Json array() { Json j; j.type_ = Type::Array; return j; }
  static Json object() { Json j; j.type_ = Type::Object; return j; }

  Type type() const { return type_; }
  bool is_object() const { return type_ == Type::Object; }
  bool is_string() const { return type_ == Type::String; }
  bool is_bool() const { return type_ == Type::Bool; }
  bool is_number() const { return type_ == Type::Number; }
  bool is_null() const { return type_ == Type::Null; }
  const std::string &str() const { return s_; }
  bool boolean() const { return b_; }
  double number() const { return n_; }
  const std::map<std::string, Json> &items() const { return o_; }
  const std::vector<Json> &elements() const { return a_; }
  bool has(const std::string &k) const { return o_.count(k) != 0; }
  const Json &at(const std::string &k) const { static const Json null; auto it = o_.find(k); return it == o_.end() ? null : it->second; }
  Json &operator[](const std::string &k) { type_ = Type::Object; return o_[k]; }
  void push(Json v) { type_ = Type::Array; a_.push_back(std::move(v)); }

  std::string dump() const {
    std::string out;
    write(out);
    return out;
  }
  static Json parse(const std::string &text) {
    std::size_t i = 0;
    Json v = value(text, i, 0);
    ws(text, i);
    if (i != text.size()) throw std::invalid_argument("trailing data");
    return v;
  }

 private:
  void write(std::string &out) const {
    switch (type_) {
      case Type::Null: out += "null"; break;
      case Type::Bool: out += b_ ? "true" : "false"; break;
      case Type::Number: {
        char buf[40];
        if (std::fabs(n_) < 9e15 && n_ == std::floor(n_)) std::snprintf(buf, sizeof buf, "%.0f", n_);
        else std::snprintf(buf, sizeof buf, "%.17g", n_);
        out += buf; break;
      }
      case Type::String: quote(s_, out); break;
      case Type::Array: {
        out += '[';
        for (std::size_t k = 0; k < a_.size(); ++k) { if (k) out += ", "; a_[k].write(out); }
        out += ']'; break;
      }
      case Type::Object: {
        out += '{';
        bool first = true;
        for (const auto &kv : o_) { if (!first) out += ", "; first = false; quote(kv.first, out); out += ": "; kv.second.write(out); }
        out += '}'; break;
      }
    }
  }
  static void quote(const std::string &s, std::string &out) {
    out += '"';
    for (unsigned char c : s) {
      if (c == '"') out += "\\\"";
      else if (c == '\\') out += "\\\\";
      else if (c < 0x20) { char buf[8]; std::snprintf(buf, sizeof buf, "\\u%04x", c); out += buf; }
      else out += static_cast<char>(c);
    }
    out += '"';
  }
  static void ws(const std::string &t, std::size_t &i) { while (i < t.size() && (t[i] == ' ' || t[i] == '\t' || t[i] == '\r' || t[i] == '\n')) ++i; }
  static Json value(const std::string &t, std::size_t &i, int depth) {
    if (depth > 16) throw std::invalid_argument("too deep");
    ws(t, i);
    if (i >= t.size()) throw std::invalid_argument("eof");
    const char c = t[i];
    if (c == '{') {
      Json o = object(); ++i; ws(t, i);
      if (i < t.size() && t[i] == '}') { ++i; return o; }
      while (true) {
        ws(t, i);
        if (i >= t.size() || t[i] != '"') throw std::invalid_argument("key");
        std::string k = string(t, i);
        ws(t, i);
        if (i >= t.size() || t[i] != ':') throw std::invalid_argument("colon");
        ++i;
        o.o_[k] = value(t, i, depth + 1);
        ws(t, i);
        if (i < t.size() && t[i] == ',') { ++i; continue; }
        if (i < t.size() && t[i] == '}') { ++i; return o; }
        throw std::invalid_argument("object");
      }
    }
    if (c == '[') {
      Json a = array(); ++i; ws(t, i);
      if (i < t.size() && t[i] == ']') { ++i; return a; }
      while (true) {
        a.a_.push_back(value(t, i, depth + 1));
        ws(t, i);
        if (i < t.size() && t[i] == ',') { ++i; continue; }
        if (i < t.size() && t[i] == ']') { ++i; return a; }
        throw std::invalid_argument("array");
      }
    }
    if (c == '"') return Json(string(t, i));
    if (t.compare(i, 4, "true") == 0) { i += 4; return Json(true); }
    if (t.compare(i, 5, "false") == 0) { i += 5; return Json(false); }
    if (t.compare(i, 4, "null") == 0) { i += 4; return Json(); }
    std::size_t end = i;
    while (end < t.size() && std::string("+-0123456789.eE").find(t[end]) != std::string::npos) ++end;
    if (end == i) throw std::invalid_argument("value");
    const std::string number = t.substr(i, end - i);
    char *stop = nullptr;
    const double v = std::strtod(number.c_str(), &stop);
    if (*stop || !std::isfinite(v)) throw std::invalid_argument("number");
    i = end;
    Json j(v);
    j.integral_ = number.find_first_of(".eE") == std::string::npos;
    return j;
  }
  static std::string string(const std::string &t, std::size_t &i) {
    ++i;
    std::string s;
    while (i < t.size()) {
      const char c = t[i++];
      if (c == '"') return s;
      if (static_cast<unsigned char>(c) < 0x20) throw std::invalid_argument("control");
      if (c != '\\') { s += c; continue; }
      if (i >= t.size()) break;
      const char e = t[i++];
      switch (e) {
        case '"': s += '"'; break; case '\\': s += '\\'; break; case '/': s += '/'; break;
        case 'b': s += '\b'; break; case 'f': s += '\f'; break; case 'n': s += '\n'; break;
        case 'r': s += '\r'; break; case 't': s += '\t'; break;
        case 'u': {
          if (i + 4 > t.size()) throw std::invalid_argument("escape");
          const unsigned code = static_cast<unsigned>(std::stoul(t.substr(i, 4), nullptr, 16));
          i += 4;
          if (code < 0x80) s += static_cast<char>(code);
          else if (code < 0x800) { s += static_cast<char>(0xc0 | (code >> 6)); s += static_cast<char>(0x80 | (code & 0x3f)); }
          else { s += static_cast<char>(0xe0 | (code >> 12)); s += static_cast<char>(0x80 | ((code >> 6) & 0x3f)); s += static_cast<char>(0x80 | (code & 0x3f)); }
          break;
        }
        default: throw std::invalid_argument("escape");
      }
    }
    throw std::invalid_argument("unterminated");
  }

  Type type_ = Type::Null;
  bool b_ = false;
  double n_ = 0;
  std::string s_;
  std::vector<Json> a_;
  std::map<std::string, Json> o_;

 public:
  bool integral_ = false;  // parsed number had no fraction/exponent (Python int semantics)
};

}  // namespace nomad_gnss
