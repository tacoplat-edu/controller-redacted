// -- CONSTANTS --
#pragma once
#include "models.h"

// Sections: [STICTION, TIMING, CONTROL, BOUNDS, PARAMETERS]

// [STICTION]: Inner-loop stiction values
static constexpr float CW_MOTOR_VOLTAGE_OFFSET = 0.0f;
static constexpr float CCW_MOTOR_VOLTAGE_OFFSET = -0.0;

// [STICTION]: Outer-loop stiction values
static constexpr float RIGHTOFTARGET_ANGLE_OFFSET = 0.0f;
static constexpr float LEFTOFTARGET_ANGLE_OFFSET = -0.0f;

// [TIMING]: Sampling times
static constexpr int SAMPLING_TIME_INNER_MS = 0;
static constexpr int SAMPLING_TIME_OUTER_MS = 0;
static constexpr int OUTPUT_PRECISION = 0;

// [CONTROL]: Control flags
static constexpr bool SHOULD_PRINT_TO_SERIAL = false;
static constexpr bool SHOULD_DISABLE_CONTROL_UPDATES = false;
static constexpr bool SHOULD_DISABLE_OSCILLATION = false;

// [BOUNDS]: Boundaries
static constexpr ThetaRefBounds THETA_REF_BOUNDS;

// [PARAMETERS]: Discrete-time controller coefficients
std::vector<double> INNER_NUMERATOR_COEFFICIENTS = {};
std::vector<double> INNER_DENOMINATOR_COEFFICIENTS = {};

std::vector<double> OUTER_NUMERATOR_COEFFICIENTS = {};
std::vector<double> OUTER_DENOMINATOR_COEFFICIENTS = {};

