#pragma once
// Mini JSON writer (null for missing values, overflow-safe).
// Kept in a header so the Arduino IDE does not auto-generate prototypes
// above the JsonBuf type.
#include <Arduino.h>
#include <stdarg.h>
#include <math.h>
#include "config.h"

// =====================================================================

struct JsonBuf {
  char   b[MQTT_BUFFER_SIZE - 64];
  size_t n;
  bool   first;
};

inline void jAppend(JsonBuf &j, const char *fmt, ...) {
  if (j.n >= sizeof(j.b) - 1) return;
  va_list args;
  va_start(args, fmt);
  int w = vsnprintf(j.b + j.n, sizeof(j.b) - j.n, fmt, args);
  va_end(args);
  if (w > 0) { size_t nn = j.n + (size_t)w; j.n = nn < sizeof(j.b) - 1 ? nn : sizeof(j.b) - 1; }
}

inline void jBegin(JsonBuf &j) { j.n = 0; j.first = true; j.b[0] = 0; jAppend(j, "{"); }
inline void jEnd(JsonBuf &j)   { jAppend(j, "}"); }

inline void jKey(JsonBuf &j, const char *k) {
  jAppend(j, "%s\"%s\":", j.first ? "" : ",", k);
  j.first = false;
}
inline void jStr(JsonBuf &j, const char *k, const char *v) { jKey(j, k); jAppend(j, "\"%s\"", v); }
inline void jInt(JsonBuf &j, const char *k, long v)        { jKey(j, k); jAppend(j, "%ld", v); }
inline void jFloat(JsonBuf &j, const char *k, float v, int dec) {
  jKey(j, k);
  if (isnan(v) || isinf(v)) jAppend(j, "null");
  else                      jAppend(j, "%.*f", dec, v);
}

