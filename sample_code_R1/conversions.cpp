#include "conversions.h"
#include <cmath>
#include <tuple>

// theta = (-45deg, 45deg)
static constexpr std::tuple<int, int> POTENTIOMETER_READINGS = std::make_tuple(2,1);
// L = (41.7cm, 0cm); 
static constexpr std::tuple<int, int> POSITION_READINGS = std::make_tuple(2,1);

static constexpr double POTENTIOMETER_READING_TO_RADIAN_SLOPE = (
  (-M_PI/2) / (
  (std::get<0>(POTENTIOMETER_READINGS) - std::get<1>(POTENTIOMETER_READINGS))
));
static constexpr double POTENTIOMETER_READING_TO_RADIAN_OFFSET = (
   (-M_PI/4) - 
  POTENTIOMETER_READING_TO_RADIAN_SLOPE*std::get<0>(POTENTIOMETER_READINGS)
);

static constexpr double POSITION_READING_TO_METRES_SLOPE = (
  1 / (
  (std::get<0>(POSITION_READINGS) - std::get<1>(POSITION_READINGS))
));
static constexpr double POSITION_READING_TO_METRES_OFFSET = (
  POSITION_READING_TO_METRES_SLOPE*std::get<0>(POSITION_READINGS)
);

// -- CONVERSION HELPERS --
double potentiometerReadingToRadians(int readingVolts) {
  return POTENTIOMETER_READING_TO_RADIAN_SLOPE * readingVolts + POTENTIOMETER_READING_TO_RADIAN_OFFSET;
}

double positionReadingToMetres(int positionIn) {
  return POSITION_READING_TO_METRES_SLOPE * positionIn + POSITION_READING_TO_METRES_OFFSET;
}