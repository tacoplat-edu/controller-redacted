#pragma once

typedef struct OscillationConfig {
  bool isLow = false;
  int oscillationFrequencyMs = 0; // [ms]
  double targetLow = 0.0f; // [m]
  double targetHigh = 0.0f; // [m] 
};

typedef struct ThetaRefBounds {
  double min = -0.0f; // [rad]
  double max = +0.0f; // [rad] 
};