#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_MPU6050.h>
#include <LiquidCrystal_I2C.h>

#define POT_READ A1
#define PMW_OUT 10
#define LOOP_DELAY 75
#define ANALOG_MIN 0.0
#define PWM_MIN 0.0
#define ANALOG_MAX 1023.0
#define PWM_MAX 255.0

#define printt(str, var, dlim) \
    Serial.print(str); \
    Serial.print(var); \
    Serial.print(dlim)

float reading, output;

void setup() {
    pinMode(PMW_OUT, OUTPUT);
    Serial.begin(9600);
}

void loop() {

    reading = map(analogRead(POT_READ), ANALOG_MIN, ANALOG_MAX, PWM_MIN, PWM_MAX);

    printt("PWM Out: ", reading, "\n");


    analogWrite(PMW_OUT, reading);


    delay(LOOP_DELAY);

}
