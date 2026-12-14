#pragma once

#include "../inc/MarlinConfig.h"

// Represent a rotary position in [0, 360) without commanding a physical rotation.
static inline float normalize_degrees(const float angle) {
  float normalized = fmod(angle, 360.0f);
  if (normalized < 0.0f) normalized += 360.0f;
  return normalized;
}
