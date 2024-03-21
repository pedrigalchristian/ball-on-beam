#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_MPU6050.h>
#include <LiquidCrystal_I2C.h>
#include <vl53l4cd_class.h>

// Sensor and actuator pins
#define L_FAN_PIN 10   // Left fan PWM pin
#define R_FAN_PIN 12   // Right fan PWM pin

// User Interface Pins
#define POT1_PIN A2    // P-term potentiometer
#define POT2_PIN A3    // I-term potentiometer
#define POT3_PIN A0    // D-term potentiometer
#define POT4_PIN A1    // Desired position potentiometer
#define SW1_PIN 50     // P-term toggle switch
#define SW2_PIN 51     // I-term toggle switch
#define SW3_PIN 52     // D-term toggle switch
#define SW4_PIN 53     // GO_HOME toggle switch

#define printt(str, var, dlim) \
    Serial.print(str); \
    Serial.print(var); \
    Serial.print(dlim)
;

Adafruit_MPU6050 mpu;
LiquidCrystal_I2C lcd(0x27, 20, 4); // Set the LCD I2C address
VL53L4CD sensor_vl53l4cd_sat(&Wire, A1);

// Maximum PID term values
const double MAX_P = 2.0, MAX_I = 2.0, MAX_D = 2.0;
const double MAX_ANGLE_CAP = 2.0; // Maximum commanded angle cap in degrees

// Global variables for angle PID control
double lastError = 0.0; // Last angle error
double integral = 0.0; // Integral of error
double P_term = 0.0, I_term = 0.0, D_term = 0.0; // PID terms
bool useP = false, useI = false, useD = false; // Flags for PID usage

// Position PI control constants
const double POSITION_KP = (2.0/1000);
const double POSITION_KI = (0.1/1000);

// Position control variables
double positionIntegral = 0.0;
double lastPositionError = 0.0;

// Rolling average variables
const int NUM_READINGS = 10;
double readings[NUM_READINGS];
int readIndex = 0;
double total = 0;

// Position control variables
const int MIN_DISTANCE = 30; // Minimum distance from either side in mm
const int TOTAL_LENGTH = 290; // Total length of the beam in mm
const int HOME_POINT = TOTAL_LENGTH / 2; // Home point (zero distance) in the middle of the beam

//PWM output stuff
const int basePWM = 142;
const int idlePWM = 100; 
const int maxPWM = 150; 

int loopCounter = 0;

void initializePins() {
  pinMode(L_FAN_PIN, OUTPUT);
  pinMode(R_FAN_PIN, OUTPUT);
}

void initializeSensors() {
  Wire.begin();
  if (!mpu.begin()) {
    while (1) delay(10);
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  sensor_vl53l4cd_sat.begin();
  sensor_vl53l4cd_sat.VL53L4CD_Off();
  sensor_vl53l4cd_sat.InitSensor();
  sensor_vl53l4cd_sat.VL53L4CD_SetRangeTiming(200, 0);
  sensor_vl53l4cd_sat.VL53L4CD_StartRanging();
}

void initializeLCD() {
  lcd.init();
  lcd.backlight();
}

void initializeRollingAverage() {
  for (int i = 0; i < NUM_READINGS; i++) {
    readings[i] = 0;
  }
}

void updatePIDSettings() {
  useP = digitalRead(SW1_PIN) == HIGH;
  useI = digitalRead(SW2_PIN) == HIGH;
  useD = digitalRead(SW3_PIN) == HIGH;
  P_term = useP ? analogRead(POT1_PIN) / 1023.0 * MAX_P : 0;
  I_term = useI ? analogRead(POT2_PIN) / 1023.0 * MAX_I : 0;
  D_term = useD ? analogRead(POT3_PIN) / 1023.0 * MAX_D : 0;
}

double getCurrentAngle() {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  double angle = atan2(a.acceleration.y, a.acceleration.z) * 180 / PI;
  total -= readings[readIndex];
  readings[readIndex] = angle;
  total += readings[readIndex];
  readIndex = (readIndex + 1) % NUM_READINGS;
  double average = total / NUM_READINGS;
  return average;
}

double getDesiredPosition() {
 // if (digitalRead(SW4_PIN) == HIGH) {
    //return 0; // GO_HOME position
  //} else {
    return map(analogRead(POT4_PIN), 0, 1023, MIN_DISTANCE - HOME_POINT, TOTAL_LENGTH - MIN_DISTANCE - HOME_POINT);
 // }
}

double getCurrentPosition() { //modified to perform truncation
  uint8_t NewDataReady = 0; 
  VL53L4CD_Result_t results;
  uint8_t status;
  do {
    status = sensor_vl53l4cd_sat.VL53L4CD_CheckForDataReady(&NewDataReady);
  } while (!NewDataReady);
  if ((!status) && (NewDataReady != 0)) {
    sensor_vl53l4cd_sat.VL53L4CD_ClearInterrupt();
    sensor_vl53l4cd_sat.VL53L4CD_GetResult(&results);
    if (results.range_status == 0) {
      int distance_cm = floor(results.distance_mm / 10.0);
      return (distance_cm - HOME_POINT / 10)*10;
    }
  }
  return 0;
}

double calculateDesiredAngle(double positionPIDOutput) { //What if we scrap this function? 
  double desiredAngle = positionPIDOutput; // Adjust the gain as needed
  desiredAngle = constrain(desiredAngle, -MAX_ANGLE_CAP, MAX_ANGLE_CAP);
  return desiredAngle;
}

double controlAngle(double error) {
  integral += useI ? error : -integral;
  double derivative = error - lastError;
  double pidOutput = P_term * error + I_term * integral + D_term * derivative;
  lastError = error;
  return pidOutput;
}

double controlPosition(double error) {
  positionIntegral += error;
  double positionPIDOutput = POSITION_KP * error + POSITION_KI * positionIntegral;
  return positionPIDOutput;
}

int calculatePWM(double pidOutput) {
  return constrain((int)(128 + pidOutput), 0, 255);
}

void activateFans(double pidOutput) {
  int pwmValueL = pidOutput < 0 ? calculatePWM(-pidOutput+basePWM) : 0;
  int pwmValueR = pidOutput > 0 ? calculatePWM(pidOutput+basePWM) : 0;
  
pwmValueL = constrain(pwmValueL, idlePWM, maxPWM);
pwmValueR = constrain(pwmValueR, idlePWM, maxPWM);

  analogWrite(L_FAN_PIN, pwmValueL);
  analogWrite(R_FAN_PIN, pwmValueR);
}


void updateLCD(double currentPosition, double desiredPosition, double P_term, double I_term, double D_term,
               double currentAngle, double desiredAngle, double anglePIDOutput, double positionPIDOutput) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("CP:");
  lcd.print(currentPosition);
  lcd.print(" DP:");
  lcd.print(desiredPosition);

  lcd.setCursor(0, 1);
  lcd.print("P:");
  lcd.print(P_term, 1);
  lcd.print(" I:");
  lcd.print(I_term, 1);
  lcd.print(" D:");
  lcd.print(D_term, 1);

  lcd.setCursor(0, 2);
  lcd.print("CA:");
  lcd.print(currentAngle, 1);
  lcd.print(" DA:");
  lcd.print(desiredAngle, 1);

  lcd.setCursor(0, 3);
  lcd.print("APID:");
  lcd.print(anglePIDOutput, 1);
  lcd.print(" PPID:");
  lcd.print(positionPIDOutput, 1);
}

void outputDataToSerial(double currentAngle, double desiredAngle, double currentPosition, double desiredPosition,
  double P_term, double I_term, double D_term, double positionKP, double positionKI) {
  
  printt("desireAngle: ", desiredAngle, "\t");
  printt("currentAngle: ", currentAngle, "\t");
  printt("desiredPosition: ", desiredPosition, "\t");
  printt("P_term: ", P_term, "\t");
  printt("I_term: ", I_term, "\t");
  printt("D_term: ", D_term, "\t");
  printt("positionKP: ", positionKP, "\t");
  printt("poistionKI: ", positionKI, "\n");
}

void setup() {
  initializePins();
  initializeSensors();
  initializeLCD();
  initializeRollingAverage();
  Serial.begin(9600);
}

void loop() {
  updatePIDSettings();
  double currentAngle = getCurrentAngle();
  double desiredPosition = floor(getDesiredPosition()/10)*10;
  double currentPosition = getCurrentPosition();
  double positionError = desiredPosition - currentPosition;
  double positionPIDOutput = controlPosition(positionError);
 // double desiredAngle = calculateDesiredAngle(-positionError); //inverted to try and fix inversion
  double desiredAngle = calculateDesiredAngle(positionPIDOutput);
  double anglePIDOutput = controlAngle(currentAngle - desiredAngle); //desired position 
  activateFans(anglePIDOutput);

 loopCounter++;
  if (loopCounter >= 5) {
    updateLCD(currentPosition, desiredPosition, P_term, I_term, D_term, currentAngle, desiredAngle, anglePIDOutput, positionPIDOutput);
    outputDataToSerial(currentAngle, desiredAngle, currentPosition, desiredPosition, P_term, I_term, D_term, POSITION_KP, POSITION_KI);
    loopCounter = 0;
  }

}