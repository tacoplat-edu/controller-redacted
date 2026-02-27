#include <Arduino.h>
#include "geeWhiz.h"
#include <cmath>
#include <vector>
#include <deque>
#include <numeric>

#include "constants.h"
#include "conversions.h"

// ================== Pins ==================
int MOT_PIN = A0;   // motor angle sensor
int BAL_PIN = A1;   // ball position sensor

volatile int angle_counts = 0;
volatile int pos_counts = 0;

volatile bool isOscillationUpdateReady = false;
volatile bool isControlUpdateReady = false;
volatile bool isOuterControlUpdateReady = false;
volatile bool isDebugPrintReady = false;

volatile double lastMotorInput = 0;
volatile double lastAngleInput = 0;

OscillationConfig oc;

int outerLoopCount = 0;

double targetM = 0.0f; // [m]
double targetRad = 0.0f; // [rad]

double saturate(double thetaRef) {
  targetRad = max(min(THETA_REF_BOUNDS.max, thetaRef), THETA_REF_BOUNDS.min);  
  return targetRad;
}

void setOscillationConfig(int frequencyMs, double targetLow, double targetHigh) {
  if (targetLow > targetHigh) {
    Serial.println("Target high is lower than target low, swapping...");
    double temp = targetHigh;
    targetHigh = targetLow;
    targetLow = temp;
  }

  oc.oscillationFrequencyMs = frequencyMs;
  oc.targetLow = targetLow;
  oc.targetHigh = targetHigh;
}

int innerDegreeDenominator = INNER_DENOMINATOR_COEFFICIENTS.size();
std::deque<double> previousU(innerDegreeDenominator-1, 0);
std::deque<double> previousE(innerDegreeDenominator-1, 0);

int outerDegreeDenominator = OUTER_DENOMINATOR_COEFFICIENTS.size();
std::deque<double> previousTheta(outerDegreeDenominator-1, 0);
std::deque<double> previousE_position(outerDegreeDenominator-1, 0);

std::deque<double> previousPosition(2, 0);

double calculateControlInput(
  std::vector<double>& nC,
  std::vector<double>& dC,
  std::deque<double>& pU,
  std::deque<double>& pE
) {
  double ret = 0;

  for (int i = 0; i < pU.size(); i++) {
    ret -= dC[i+1] * pU[i];
  }

  for (int i = 0; i < pE.size(); i++) {
    ret += nC[i] * pE[i];
  }

  return (double)ret / dC[0];
}

void recordValue(std::deque<double>& previous, double currentValue) {
  previous.pop_back();
  previous.push_front(currentValue);
}

void clearDeque(std::deque<double>& dq, double initialValue = 0) {
  int numElements = dq.size();
  for (int i = 0; i < numElements; i++) {
    dq[i] = initialValue;
  }
}

// ================== Setup ==================
void setup() {
  pinMode(A5, OUTPUT);   // A5 can be used to measure cycle time using an oscilloscope by connecting the scope to the Arduino Box Motor Leads
  Serial.begin(115200);

  geeWhizBegin();                 
  set_control_interval_ms(5);

  targetM = 0.25;
  setOscillationConfig(20000, 0.1, 0.25);
}

// ================== Loop ==================
void loop() {
  if (isOscillationUpdateReady) {
    isOscillationUpdateReady = false;
    if (oc.isLow) {
      targetM = oc.targetLow;
    } else {
      targetM = oc.targetHigh;
    }
    oc.isLow = !oc.isLow;

    clearDeque(previousU);
    clearDeque(previousE);

    clearDeque(previousTheta);
    clearDeque(previousE_position);
  }

  if (isControlUpdateReady) {
    isControlUpdateReady = false;

    double motorRad = potentiometerReadingToRadians(angle_counts); // Theta
    double errorRad = targetRad - motorRad; // E = Theta_ref - Theta

    double controlValueV = calculateControlInput(
      INNER_NUMERATOR_COEFFICIENTS,
      INNER_DENOMINATOR_COEFFICIENTS,
      previousU,
      previousE
    );

    recordValue(previousE, errorRad);
    recordValue(previousU, controlValueV);

    // stiction compensation
    if (controlValueV > 0) {
      controlValueV += CW_MOTOR_VOLTAGE_OFFSET;
    } else if (controlValueV < 0) {
      controlValueV += CCW_MOTOR_VOLTAGE_OFFSET;
    }
    lastMotorInput = controlValueV;
    setMotorVoltage(lastMotorInput);
  }

  if (isOuterControlUpdateReady) {
    isOuterControlUpdateReady = false;

    double positionM = positionReadingToMetres(pos_counts); // Y
    if (millis() > SAMPLING_TIME_OUTER_MS*previousPosition.size()) {
      double sum = 0;
      int count = 0;
      for (double element : previousPosition) {
        sum += element;
        count += 1;
      }
      positionM = 0.85*positionM + 0.15*(sum / count);
    }
    recordValue(previousPosition, positionM);

    double errorM = targetM - positionM; // E = R - Y

    double controlValueTheta = calculateControlInput(
      OUTER_NUMERATOR_COEFFICIENTS,
      OUTER_DENOMINATOR_COEFFICIENTS,
      previousTheta,
      previousE_position
    );

    lastAngleInput = saturate(controlValueTheta);

    recordValue(previousE_position, errorM);
    recordValue(previousTheta, lastAngleInput);
  }

  if (isDebugPrintReady) {
    isDebugPrintReady = false;

    double timestamp = (double)millis()/1000;

    Serial.print(timestamp, OUTPUT_PRECISION);
    Serial.print(",");
    Serial.print(potentiometerReadingToRadians(angle_counts), OUTPUT_PRECISION);
    Serial.print(",");
    Serial.println(positionReadingToMetres(pos_counts), OUTPUT_PRECISION);
  }
}

// ================== Control ISR ==================
void interval_control_code(void) {
  digitalWrite(A5,HIGH);   // A5 can be used to measure cycle time using an oscilloscope by connecting the scope to the Arduino Box Motor Leads

  // ---- Read sensors ----
  int motor = analogRead(MOT_PIN);
  int ball  = analogRead(BAL_PIN);

  angle_counts = motor;
  pos_counts = ball;

  int timeMs = millis();
  
  if (!SHOULD_DISABLE_OSCILLATION && timeMs % oc.oscillationFrequencyMs == 0) {
    isOscillationUpdateReady = true;
  }

  if (timeMs % SAMPLING_TIME_INNER_MS == 0) {
    isControlUpdateReady = !SHOULD_DISABLE_CONTROL_UPDATES;
  }

  if (timeMs % SAMPLING_TIME_OUTER_MS == 0) {
    isOuterControlUpdateReady = !SHOULD_DISABLE_CONTROL_UPDATES;
  }

  if (timeMs % SAMPLING_TIME_INNER_MS == 0) {
    isDebugPrintReady = true;
  }

  digitalWrite(A5,LOW);   // A5 can be used to measure cycle time using an oscilloscope by connecting the scope to the Arduino Box Motor Leads
}
