#pragma once

#include "../inc/MarlinConfig.h"

static inline float normalize_degrees(const float angle) {
  float normalized = fmod(angle, 360.0f);
  if (normalized < 0.0f) normalized += 360.0f;
  return normalized;
}
