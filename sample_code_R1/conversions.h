#define _USE_MATH_DEFINES
#pragma once

// Returns theta in [rad]
double potentiometerReadingToRadians(int readingVolts);

// Returns y in [m]
double positionReadingToMetres(int positionIn);