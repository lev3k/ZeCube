#include <Arduino.h>
#define BRAKE 26
#define ENC_A 35
#define ENC_B 33
#define PWM 32
#define DIR 4
volatile long prevPos = 0;
volatile long encoderPos = 0;
unsigned long CT = 0;
unsigned long PT = 0;
unsigned long PT2 = 0;
long RPM = 0;
long minRPM = 999999;
long minPWM = 0;
long PWMValue = 0;

void IRAM_ATTR handleEncoder() {
  int b = digitalRead(ENC_B);
if (b == HIGH) {
    encoderPos--;
  } else {
    encoderPos++;
  }

}
void setup() {
pinMode(BRAKE, OUTPUT);
pinMode(ENC_A, INPUT);
pinMode(ENC_B, INPUT);
pinMode(DIR, OUTPUT);

Serial.begin(115200);


attachInterrupt(digitalPinToInterrupt(ENC_A), handleEncoder, RISING);
ledcAttach(PWM, 20000, 8);

digitalWrite(BRAKE, HIGH);
digitalWrite(DIR, HIGH);
}

void loop() {

CT = millis();
if (CT - PT >= 100) {
  RPM = ((abs(encoderPos) - abs(prevPos)) * 600) / 100;
  /*Serial.print("Encoder Position: ");
  Serial.print(encoderPos);
  Serial.print ("Previous Position: ");
  Serial.print(prevPos);*/
  Serial.print("RPM: ");
  Serial.println(RPM);

  if (PWMValue > 0) {
    PWMValue--;
  } else {
    PWMValue = 255;
  }
  prevPos = encoderPos;
  PT = CT;

}
ledcWrite(PWM, PWMValue);

/*
***Min RPM and PWM Calculation

if (CT - PT2 >= 100) {
  if (RPM < minRPM && RPM > 0) {
    minRPM = RPM;
    minPWM = PWMValue;
  }
  Serial.print("RPM: ");
  Serial.print(RPM);
  Serial.print(" ");
  Serial.print("Min RPM: ");
  Serial.print(minRPM);
  Serial.print("Min PWM: ");
  Serial.println(minPWM);
  PT2 = CT;
}

*/
}


