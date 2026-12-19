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
unsigned long dT = 10000; // 10ms
float dts;
int c = 0;
int b = 0;
float correction_factor = 0.98;

volatile long prevPos = 0;
volatile long encoderPos = 0;

long RPM = 0;
long PWMValue = 0;

float roll, pitch, yaw;

int16_t GyroX_raw, GyroY_raw, GyroZ_raw;
float GyroX_dps, GyroY_dps, GyroZ_dps;
float GyroX_error_dps, GyroY_error_dps, GyroZ_error_dps;
float GyroX, GyroY, GyroZ;

int16_t AccX_raw, AccY_raw, AccZ_raw;
float AccX_g, AccY_g, AccZ_g;
float AccX_error, AccY_error, AccZ_error;
float AccX, AccY, AccZ;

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
  while (c < 10000) {
    Wire.beginTransmission(MPU);
    Wire.write(0x43);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 6, true); 
    GyroX_raw = Wire.read() << 8 | Wire.read();
    GyroY_raw = Wire.read() << 8 | Wire.read();
    GyroZ_raw = Wire.read() << 8 | Wire.read();

    GyroX_dps = GyroX_raw / 131.0;
    GyroY_dps = GyroY_raw / 131.0;
    GyroZ_dps = GyroZ_raw / 131.0;

    GyroX_error_dps = GyroX_error_dps + GyroX_dps;
    GyroY_error_dps = GyroY_error_dps + GyroY_dps;
    GyroZ_error_dps = GyroZ_error_dps + GyroZ_dps;
    c++;
  }
    GyroX_error_dps = GyroX_error_dps /10000.0;
    GyroY_error_dps = GyroY_error_dps /10000.0;
    GyroZ_error_dps = GyroZ_error_dps /10000.0;

  Serial.printf("GyroX_error_dps: %.2f, GyroY_error_dps: %.2f, GyroZ_error_dps: %.2f\n", GyroX_error_dps, GyroY_error_dps, GyroZ_error_dps);
}

void AccError() {
  while (b < 10000) {
    Wire.beginTransmission(MPU);
    Wire.write(0x3B);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 6, true); 
    AccX_raw = (Wire.read() << 8 | Wire.read());
    AccY_raw = (Wire.read() << 8 | Wire.read());
    AccZ_raw = (Wire.read() << 8 | Wire.read());

    AccX_g = AccX_raw / 16384.0;
    AccY_g = AccY_raw / 16384.0;
    AccZ_g = AccZ_raw / 16384.0;

    AccX_error = AccX_error + AccX_g;
    AccY_error = AccY_error + AccY_g;
    AccZ_error = AccZ_error + AccZ_g - 1.0; // subtracting 1g for Z-axis to account for gravity
    b++;
  }

  AccX_error = AccX_error / 10000.0;
  AccY_error = AccY_error / 10000.0;
  AccZ_error = AccZ_error / 10000.0;

  Serial.printf("AccX_Error: %.2f, AccY_Error: %.2f, AccZ_Error: %.2f\n", AccX_error, AccY_error, AccZ_error);
}

void setup() {
  Serial.begin(115200);
  pinMode(BRAKE, OUTPUT);
  pinMode(ENC_A, INPUT);
  pinMode(ENC_B, INPUT);
  pinMode(DIR, OUTPUT);

  Wire.begin(SDA, SCL);
  Wire.setClock(400000);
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
  PT_US = micros();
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
  if (CT_US - PT_US >= dT) { // 10ms
    dts= (CT_US - PT_US) / 1000000.0; // convert microseconds to seconds
    Wire.beginTransmission(MPU);
    Wire.write(0x43); // starting with register 0x43 (GYRO_XOUT_H)
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 6, true); // request 6 bytes (GYRO_XOUT_H to GYRO_ZOUT_L)

    GyroX_raw = (Wire.read() << 8 | Wire.read()); 
    GyroY_raw = (Wire.read() << 8 | Wire.read()); 
    GyroZ_raw = (Wire.read() << 8 | Wire.read());

    GyroX_dps = GyroX_raw / 131.0;
    GyroY_dps = GyroY_raw / 131.0;
    GyroZ_dps = GyroZ_raw / 131.0;

    GyroX = GyroX_dps - GyroX_error_dps;
    GyroY = GyroY_dps - GyroY_error_dps;
    GyroZ = GyroZ_dps - GyroZ_error_dps;

    Wire.beginTransmission(MPU);
    Wire.write(0x3B); // starting with register 0x3B (ACCEL_XOUT_H)
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 6, true); // request 6 bytes (ACCEL_XOUT_H to ACCEL_ZOUT_L)

    AccX_raw = (Wire.read() << 8 | Wire.read());
    AccY_raw = (Wire.read() << 8 | Wire.read());
    AccZ_raw = (Wire.read() << 8 | Wire.read());

    AccX_g = (AccX_raw / 16384.0) - AccX_error;
    AccY_g = (AccY_raw / 16384.0) - AccY_error;
    AccZ_g = (AccZ_raw / 16384.0) - AccZ_error;

    AccX = (atan2 (AccY_g, AccZ_g)) * (180.0 / PI);
    AccY = (atan2 (-AccX_g, sqrt (AccY_g * AccY_g + AccZ_g * AccZ_g))) * (180.0 / PI);
    
    //Serial.printf("AccX: %.2f, AccY: %.2f\n", AccX, AccY);

    roll =  correction_factor * (roll + GyroX * dts) + (1 - correction_factor) * AccX; 
    pitch = correction_factor * (pitch + GyroY * dts) + (1 - correction_factor) * AccY; 
    yaw = yaw + GyroZ * dts; // Yaw is only integrated from gyroscope data
    Serial.printf("Roll: %.2f, Pitch: %.2f, Yaw: %.2f\n", roll, pitch, yaw);   
  
    PT_US = CT_US;
  }
}

