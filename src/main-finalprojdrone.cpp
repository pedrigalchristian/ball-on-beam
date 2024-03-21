#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_MPU6050.h>
#include <LiquidCrystal_I2C.h>

// Sensor and actuator pins
#define R_ESC_PIN 10   // Right ESC PWM pin, should be pin 10
#define L_ESC_PIN 12 // Left ESC PWM pin, should be pin 12

// User Interface Pins
#define POT1_PIN A2    // P-term potentiometer
#define POT2_PIN A3    // I-term potentiometer
#define POT3_PIN A0    // D-term potentiometer
#define POT4_PIN A1    // Desired position potentiometer
#define SW1_PIN 50     // P-term toggle switch
#define SW2_PIN 51     // I-term toggle switch
#define SW3_PIN 52     // D-term toggle switch
#define SW4_PIN 53     // Desired position vs. GO_HOME toggle switch
#define LOOP_DELAY 75

#define printt(str, var, dlim) \
    Serial.print(str); \
    Serial.print(var); \
    Serial.print(dlim)
;

Adafruit_MPU6050 mpu;
LiquidCrystal_I2C lcd(0x27, 20, 4); // Set the LCD I2C address

// Maximum PID term values
const double max_P = 30.0, max_I = 1, max_D = 5.0;

// Global variables for PID control
double lastError = 0.0; // Last angle error
double integral = 0.0; // Integral of error
double P_term = 0.0, I_term = 0.0, D_term = 0.0; // PID terms
bool useP = false, useI = false, useD = false; // Flags for PID usage

// Maximum and minimum PWM values for thrust
const int maxPWM = 170;
const int minPWMThrust = 141;
const int minPWMIdle = 100;

const int numReadings = 10; // Number of readings for the rolling average
double readings[numReadings]; // Array to store the readings
int readIndex = 0; // Index of the current reading
double total = 0; // Running total of the readings

// Polling method for updating LCD
unsigned long currTime = millis();
unsigned long prevTime = currTime;
unsigned long diffTIme = 500; // millis

// Storage of previous desired angle for Windup
double prevDesiredAngle;

void checkPIDSettings() {
  useP = digitalRead(SW1_PIN) == HIGH;
  useI = digitalRead(SW2_PIN) == HIGH;
  useD = digitalRead(SW3_PIN) == HIGH;
}

void updatePIDTerms() {
  P_term = analogRead(POT1_PIN) / 1023.0 * max_P;
  I_term = analogRead(POT2_PIN) / 1023.0 * max_I;
  D_term = analogRead(POT3_PIN) / 1023.0 * max_D;
}

double getCurrentAngle() {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  double angle = atan2(a.acceleration.y, a.acceleration.z) * 180 / PI;

  // Subtract the oldest reading
  total -= readings[readIndex];

  // Add the new reading to the total
  readings[readIndex] = angle;
  total += readings[readIndex];

  // Advance to the next position in the array
  readIndex = (readIndex + 1) % numReadings;

  // Calculate the average
  double average = total / numReadings;

  return average;
}

double getDesiredAngle() {
  if (digitalRead(SW4_PIN) == HIGH) {
    return 0; // The MPU knows what 0 angle is without intervention
  } else {
    return map(analogRead(POT4_PIN), 0, 1023, -3, 8);
  }
}

double controlAngle(double error, bool windUp) {
  if (useI) {
    integral += error;
  } else {
    integral = 0;
  }

  if (windUp) integral = 0;

  double derivative = error - lastError;
  double pidOutput = 0;
  if (useP) pidOutput += P_term * error;
  if (useI) pidOutput += I_term * integral;
  if (useD) pidOutput += D_term * derivative;

  lastError = error;

  return pidOutput;
}

void updateLCD(double currentAngle, double desiredAngle, double pidOutput, int thrustR) {
  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("A: ");
  lcd.print(currentAngle);
  lcd.print(" D: ");
  lcd.print(desiredAngle);

  lcd.setCursor(0, 1);
  String controlModes = "";
  if (useP) controlModes += "P";
  if (useI) controlModes += "I";
  if (useD) controlModes += "D";
  controlModes += ": ";
  if (useP) controlModes += String(P_term, 1);
  if (useI) controlModes += "/" + String(I_term, 1);
  if (useD) controlModes += "/" + String(D_term, 1);
  lcd.print(controlModes);

  lcd.setCursor(0, 2);
  lcd.print("R:");
  lcd.print(thrustR);

  lcd.setCursor(0, 3);
  lcd.print("PID Out:");
  lcd.print(pidOutput, 1);
}

void setup() {
  Serial.begin(9600);
  pinMode(R_ESC_PIN, OUTPUT);
  pinMode(L_ESC_PIN, OUTPUT);

  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
    while (1) delay(10);
  }

  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  Serial.println("MPU6050 Found!");

  lcd.init();
  lcd.backlight();

  // Initialize the right prop to start spinning
  analogWrite(R_ESC_PIN, maxPWM);
  // Initialize the left prop to start spinning
  analogWrite(L_ESC_PIN, maxPWM);
  delay(2000); // Give the prop time to start spinning
}

void loop() {
  checkPIDSettings();
  updatePIDTerms();
  double currentAngle = getCurrentAngle();
  double desiredAngle = getDesiredAngle();
  double error = desiredAngle - currentAngle;
  printt("currentAngle: ", currentAngle, "\t");
  printt("Error: ", error, "\t");

  // Update PID output based on current control settings
  double pidOutput = controlAngle(error, prevDesiredAngle != desiredAngle);
  printt("pidOuput: ", pidOutput, "\t");

  // Determine ESC thrust based on PID output
  int thrustR = minPWMThrust;
  
  if (useP || useI || useD) {
    if (pidOutput > 0) {
      thrustR = minPWMThrust + pidOutput;
      // Ensure thrust value is within valid range (minPWMThrust-maxPWM)
      thrustR = constrain(thrustR, minPWMThrust, maxPWM);
    }
  } else {
    // If all PID terms are disabled, set the thrust to minPWMIdle
    thrustR = minPWMIdle;
  }

  printt("thrustR: ", thrustR, "\n");

  // Write the actual PWM to the ESC pin
  analogWrite(R_ESC_PIN, thrustR);
  analogWrite(L_ESC_PIN, thrustR);
  

  // Update LCD with the accurate commanded thrust value using polling method
  currTime = millis();
  if ( currTime - prevTime > diffTIme ) {
    updateLCD(currentAngle, desiredAngle, pidOutput, thrustR);
    prevTime = currTime;
  } 
  

  // Update previous desired Angle
  prevDesiredAngle = desiredAngle;

  delay(LOOP_DELAY);

}
