#include <Arduino.h>
#include <Wire.h>

#define BRAKE 26
#define ENC_A 35
#define ENC_B 33
#define PWM 32
#define DIR 4

#define MPU 0x68
#define SDA 21
#define SCL 22
#define INT 23

unsigned long CT_MS = 0;
unsigned long CT_US = 0;
unsigned long PT_MS = 0;
unsigned long PT_US = 0;
unsigned long dT = 10000;
int c = 0;

volatile long prevPos = 0;
volatile long encoderPos = 0;

long RPM = 0;
long PWMValue = 0;

float roll, pitch, yaw;
float GyroX_Error, GyroY_Error, GyroZ_Error;
float AccX_Error, AccY_Error, AccZ_Error;
int16_t AccX_16x, AccY_16x, AccZ_16x;
int16_t GyroX_16x, GyroY_16x, GyroZ_16x;
int16_t AccX, AccY, AccZ;

void IRAM_ATTR onEncA() {          // called on every change of A
  bool a = digitalRead(ENC_A);
  bool b = digitalRead(ENC_B);
  if (a != b) encoderPos++;
  else        encoderPos--;
}

void IRAM_ATTR onEncB() {          // called on every change of B
  bool a = digitalRead(ENC_A);
  bool b = digitalRead(ENC_B);
  if (a == b) encoderPos++;
  else        encoderPos--;
}

void GyroError() {
  while (c < 1000) {
    Wire.beginTransmission(MPU);
    Wire.write(0x43);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 6, true); 
    GyroX_16x = Wire.read() << 8 | Wire.read();
    GyroY_16x = Wire.read() << 8 | Wire.read();
    GyroZ_16x = Wire.read() << 8 | Wire.read();
    GyroX_Error =  GyroX_Error + GyroX_16x/131.0;
    GyroY_Error =  GyroY_Error + GyroY_16x/131.0;
    GyroZ_Error =  GyroZ_Error + GyroZ_16x/131.0;
    c++;
  }
  GyroX_Error = GyroX_Error / 1000.0;
  GyroY_Error = GyroY_Error / 1000.0;
  GyroZ_Error = GyroZ_Error / 1000.0;
  Serial.printf("GyroX_Error: %.2f, GyroY_Error: %.2f, GyroZ_Error: %.2f\n", GyroX_Error, GyroY_Error, GyroZ_Error);
}

void AccError() {
  while (c < 500) {
    Wire.beginTransmission(MPU);
    Wire.write(0x3B);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 6, true); 
    AccX_16x = (Wire.read() << 8 | Wire.read()) / 16384.0;
    AccY_16x = (Wire.read() << 8 | Wire.read()) / 16384.0;
    AccZ_16x = (Wire.read() << 8 | Wire.read()) / 16384.0;
    AccX_Error = AccX_Error + AccX_16x;
    AccY_Error = AccY_Error + AccY_16x;
    AccZ_Error = AccZ_Error + AccZ_16x;
    c++;
  }
  AccX_Error = AccX_Error + ((atan(AccX_16x / sqrt(AccY_16x * AccY_16x + AccZ_16x * AccZ_16x))) * 180.0 / PI) / 500.0;
  AccY_Error = AccY_Error + ((atan(-1 * (AccY_16x) / sqrt(AccY_16x * AccY_16x + AccZ_16x * AccZ_16x))) * 180.0 / PI) / 500.0;
  AccZ_Error = AccZ_Error + ((atan(AccZ_16x / sqrt(AccX_16x * AccX_16x + AccY_16x * AccY_16x))) * 180.0 / PI) / 500.0;

  Serial.printf("AccX_Error: %.2f, AccY_Error: %.2f, AccZ_Error: %.2f\n", AccX_Error, AccY_Error, AccZ_Error);
}

void setup() {
Serial.begin(115200);
pinMode(BRAKE, OUTPUT);
pinMode(ENC_A, INPUT);
pinMode(ENC_B, INPUT);
pinMode(DIR, OUTPUT);

Wire.begin(SDA, SCL);
Wire.beginTransmission(MPU);
Wire.write(0x6B); // PWR_MGMT_1 register
Wire.write(0x00); // set to zero (wakes up the MPU-6050)
Wire.endTransmission(true);

attachInterrupt(digitalPinToInterrupt(ENC_A), onEncA, CHANGE);
attachInterrupt(digitalPinToInterrupt(ENC_B), onEncB, CHANGE);
ledcAttach(PWM, 20000, 8);

digitalWrite(BRAKE, HIGH);
digitalWrite(DIR, HIGH);

GyroError();
AccError();
delay (1000);
}

 void loop() {
  CT_MS = millis();
  if (CT_MS - PT_MS >= 100) {

    RPM = (encoderPos - prevPos) * 600 / 400; // 400 pulses per revolution
    prevPos = encoderPos;
    /* Serial.print("Encoder Position: ");
    Serial.print(encoderPos);
    Serial.print ("Previous Position: ");
    Serial.print(prevPos); 
    Serial.print("PWM Value: ");
    Serial.print(PWMValue);
    Serial.print("RPM: ");
    Serial.println(RPM); */
    
    if (PWMValue > 0) {
        PWMValue--;
    } 
    else {
        PWMValue = 255;
    }


    PT_MS = CT_MS;
  }
ledcWrite(PWM, 255);

  CT_US = micros();
  if (CT_US - PT_US >= dT) {

    Wire.beginTransmission(MPU);
    Wire.write(0x43); // starting with register 0x43 (GYRO_XOUT_H)
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 6, true); // request 6 bytes (GYRO_XOUT_H to GYRO_ZOUT_L)

    GyroX_16x = (Wire.read() << 8 | Wire.read()) / 131.0; 
    GyroY_16x = (Wire.read() << 8 | Wire.read()) / 131.0; 
    GyroZ_16x = (Wire.read() << 8 | Wire.read()) / 131.0;

    Wire.beginTransmission(MPU);
    Wire.write(0x3B); // starting with register 0x3B (ACCEL_XOUT_H)
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 6, true); // request 6 bytes (ACCEL_XOUT_H to ACCEL_ZOUT_L)

    AccX_16x = (Wire.read() << 8 | Wire.read()) / 16384.0;
    AccY_16x = (Wire.read() << 8 | Wire.read()) / 16384.0;
    AccZ_16x = (Wire.read() << 8 | Wire.read()) / 16384.0;

    AccX = (atan((float)AccY_16x / sqrt(pow((float)AccX_16x, 2) + pow((float)AccZ_16x, 2))) * 180 / PI) * 100;
    AccY = (atan(-1 * (float)AccX_16x / sqrt(pow((float)AccY_16x, 2) + pow((float)AccZ_16x, 2))) * 180 / PI) * 100;
    AccZ = (atan((float)AccZ_16x / sqrt(pow((float)AccX_16x, 2) + pow((float)AccY_16x, 2))) * 180 / PI) * 100;

    Serial.printf("AccX: %.2f, AccY: %.2f, AccZ: %.2f\n", AccX / 100.0, AccY / 100.0, AccZ / 100.0);

    roll = roll + ((GyroX_16x - GyroX_Error) * (dT / 1000000.0)); 
    pitch = pitch + ((GyroY_16x - GyroY_Error) * (dT / 1000000.0)); 
    yaw = yaw + ((GyroZ_16x - GyroZ_Error) * (dT / 1000000.0));
    //Serial.printf("Roll: %.2f, Pitch: %.2f, Yaw: %.2f\n", roll, pitch, yaw);   

    PT_US = CT_US;
  }
}

