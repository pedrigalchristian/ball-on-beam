#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_MPU6050.h>
#include <LiquidCrystal_I2C.h>

// Sensor and actuator pins
#define L_FAN_PIN 12   // Left fan PWM pin
#define R_FAN_PIN 10   // Right fan PWM pin

// User Interface Pins
#define POT1_PIN A2    // P-term potentiometer
#define POT2_PIN A3    // I-term potentiometer
#define POT3_PIN A0    // D-term potentiometer
#define POT4_PIN A1    // Desired position potentiometer
#define SW1_PIN 50     // P-term toggle switch
#define SW2_PIN 51     // I-term toggle switch
#define SW3_PIN 52     // D-term toggle switch
#define SW4_PIN 53     // Desired position vs. GO_HOME toggle switch

Adafruit_MPU6050 mpu;
LiquidCrystal_I2C lcd(0x27, 20, 4); // Set the LCD I2C address

// Maximum PID term values
const double max_P = 30.0, max_I = 2, max_D = 5.0;

// Global variables for PID control
double lastError = 0.0; // Last angle error
double integral = 0.0; // Integral of error
double P_term = 0.0, I_term = 0.0, D_term = 0.0; // PID terms
bool useP = false, useI = false, useD = false; // Flags for PID usage

void setup() {
  Serial.begin(9600);
  pinMode(L_FAN_PIN, OUTPUT);
  pinMode(R_FAN_PIN, OUTPUT);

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
}

void loop() {
  checkPIDSettings();
  updatePIDTerms();
  double currentAngle = getCurrentAngle();
  double desiredAngle = getDesiredAngle();
  double error = desiredAngle - currentAngle;

  // Update PID output based on current control settings
  double pidOutput = controlAngle(error);

  // Determine fan activation based on PID output
  // int pwmValueL = 0, pwmValueR = 0;
  // if (pidOutput < 0) {
  //   pwmValueL = calculatePWM(-pidOutput);
  // } else if (pidOutput > 0) {
  //   pwmValueR = calculatePWM(pidOutput);
  // }
  int pwmOut = calculatePWM(pidOutput);

  // Calculate Differential RPM from pwmOut
  float* output = calculateDifferentialPWM(pidOutput, (5300 - 0)/2) 
  

  // Write the actual PWM to the fan pins
  analogWrite(L_FAN_PIN, output[1]);
  analogWrite(R_FAN_PIN, output[0]);

  // Calculate commanded RPM based on actual PWM values being used
  int commandedRPML = map(pwmValueL, 0, 255, 0, 5300);
  int commandedRPMR = map(pwmValueR, 0, 255, 0, 5300);

  // Update LCD with the accurate commanded RPM values
  updateLCD(currentAngle, desiredAngle, pidOutput, commandedRPML, commandedRPMR);

  delay(500);
}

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
  return atan2(a.acceleration.y, a.acceleration.z) * 180 / PI;
}

double getDesiredAngle() {
  if (digitalRead(SW4_PIN) == HIGH) {
    return 0; // The MPU knows what 0 angle is without intervention
  } else {
    return map(analogRead(POT4_PIN), 0, 1023, -4, 5);
  }
}

double controlAngle(double error) {
  if (useI) {
    integral += error;
  } else {
    integral = 0;
  }
  
  double derivative = error - lastError;
  double pidOutput = 0;
  if (useP) pidOutput += P_term * error;
  if (useI) pidOutput += I_term * integral;
  if (useD) pidOutput += D_term * derivative;
  
  lastError = error;

  return pidOutput;
}

int calculatePWM(double pidOutput) {
  // Ensure PWM value is within 0-255 range
  return constrain((int)(90 + pidOutput), 0, 255); // 90 = MIN_PWM to actuate
}

float* calculateDifferentialPWM(double pwmOutput, float basePwm) {
  float* output = malloc(sizeof(*float * 2)); // Dynamically allocate array of 2 integers
  output[0] = basePwm + pwmOutput/2;
  output[1] = basePwm - pwmOutput/2
  return output
}

void updateLCD(double currentAngle, double desiredAngle, double pidOutput, int commandedRPML, int commandedRPMR) {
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
  lcd.print("L:");
  lcd.print(commandedRPML);
  lcd.print(" R:");
  lcd.print(commandedRPMR);

  lcd.setCursor(0, 3);
  lcd.print("PID Out:");
  lcd.print(pidOutput, 1);
}