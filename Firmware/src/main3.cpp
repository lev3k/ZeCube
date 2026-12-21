// MPU6050 Gyroscope and Accelerometer Tests

#include <Arduino.h>
#include <Wire.h>

#define MPU 0x68
#define SDA 21
#define SCL 22
#define INT 23

unsigned long CT_MS = 0;
unsigned long CT_US = 0;
unsigned long PT_MS = 0;
unsigned long PT_US = 0;
float correction_factor = 0.98;
int counter = 0;
unsigned long dt = 0;

volatile bool dataReady = false;

int16_t AccX_raw, AccY_raw, AccZ_raw; 
int16_t Temp_raw;
int16_t GyroX_raw, GyroY_raw, GyroZ_raw;

float AccX_g, AccY_g, AccZ_g;
float Temp_deg;
float GyroX_dps, GyroY_dps, GyroZ_dps; 

float AccX_error_g, AccY_error_g, AccZ_error_g;
float GyroX_error_dps, GyroY_error_dps, GyroZ_error_dps;

float AccX_corr_g, AccY_corr_g, AccZ_corr_g; 
float GyroX_corr_dps, GyroY_corr_dps, GyroZ_corr_dps;

float Roll_Acc_deg, Pitch_Acc_deg;
float Roll_Gyro_deg, Pitch_Gyro_deg, Yaw_Gyro_deg;

float Roll, Pitch, Yaw;

void IRAM_ATTR Measurement() {
    dataReady = true;
}

void Calibrate (){
int i = 0;
    while (i < 1000) {
        if (dataReady){

            dataReady = false;
            Wire.beginTransmission(MPU);
            Wire.write(0x3B);
            Wire.endTransmission(false);
            Wire.requestFrom(MPU, 14);

            AccX_raw = (Wire.read() << 8 | Wire.read());
            AccY_raw = (Wire.read() << 8 | Wire.read());
            AccZ_raw = (Wire.read() << 8 | Wire.read());

            Temp_raw = (Wire.read() << 8 | Wire.read());

            GyroX_raw = (Wire.read() << 8 | Wire.read()); 
            GyroY_raw = (Wire.read() << 8 | Wire.read()); 
            GyroZ_raw = (Wire.read() << 8 | Wire.read());
            
            AccX_g = AccX_raw / 16384.0;
            AccY_g = AccY_raw / 16384.0;
            AccZ_g = AccZ_raw / 16384.0;

            AccX_error_g = AccX_error_g + AccX_g;
            AccY_error_g = AccY_error_g + AccY_g;
            AccZ_error_g = AccZ_error_g + AccZ_g - 1;

            GyroX_dps = GyroX_raw / 65.5;
            GyroY_dps = GyroY_raw / 65.5;
            GyroZ_dps = GyroZ_raw / 65.5;

            GyroX_error_dps = GyroX_error_dps + GyroX_dps;
            GyroY_error_dps = GyroY_error_dps + GyroY_dps;
            GyroZ_error_dps = GyroZ_error_dps + GyroZ_dps;

            i++;
    }
}
    AccX_error_g = AccX_error_g / 1000;
    AccY_error_g = AccY_error_g / 1000;
    AccZ_error_g = AccZ_error_g / 1000;

    GyroX_error_dps = GyroX_error_dps / 1000;
    GyroY_error_dps = GyroY_error_dps / 1000;
    GyroZ_error_dps = GyroZ_error_dps / 1000;

    Serial.printf ("AccX_error_g: %.3f, AccY_error_g: %.3f, AccZ_error_g: %.3f, GyroX_error_dps: %.3f, GyroY_error_dps: %.3f, GyroZ_error_dps: %.3f\n", AccX_error_g, AccY_error_g, AccZ_error_g, GyroX_error_dps, GyroY_error_dps, GyroZ_error_dps);
}

void setup() {
    Serial.begin(115200);
    Wire.begin(SDA, SCL);
    Wire.setClock(400000);
    Serial.println("");

// Checking the registry - Address
    Wire.beginTransmission(MPU);
    Wire.write(0x75);                   // WHO_AM_I register
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 1);
    uint8_t who_am_i = Wire.read();
    Serial.print("WHO_AM_I:0x"); 
    Serial.println(who_am_i, HEX);
    delay(100); 


// Reset the chip
    Wire.beginTransmission(MPU);
    Wire.write(0x6B);                   // PWR_MGMT_1 register
    Wire.write(0x80);                   // writing 1000 0000
    Wire.endTransmission(true);
    delay(100);
    // Wake up and set CLKSEL to use gyro X ar clock reference
    Wire.beginTransmission(MPU);
    Wire.write(0x6B);
    Wire.write(0x01);
    Wire.endTransmission(true);
    // Checking the registry - PWR_MGMT
    Wire.beginTransmission(MPU);
    Wire.write(0x6B);                    // pointing back at 0x6B
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 1);
    uint8_t pwr_mgmt_1 = Wire.read();
    Serial.print("PWR_MGMT_1:0x"); 
    Serial.println(pwr_mgmt_1, HEX);     // shoud become 0x01 (0000 0001) - normal wake up state 


// Setting the sample rate to 200Hz
    Wire.beginTransmission(MPU);
    Wire.write(0x19);
    Wire.write(0x04);                    // 0x00 -> 1kHz 
    Wire.endTransmission(true);
    // Checking the registry - sample rate
    Wire.beginTransmission(MPU);
    Wire.write(0x19);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 1);
    uint8_t SMPLRT_DIV = Wire.read();
    Serial.print("SMPLRT_DIV:0x");
    Serial.println(SMPLRT_DIV, HEX);


// Adding a digital Low-Pass filter to the Gyro/Acc
    Wire.beginTransmission(MPU);
    Wire.write(0x1A); 
    Wire.write(0x02);                   // 94Hz Bandwidth with 3ms delay
    Wire.endTransmission(true);
    // Checking the registry - los pass filer config
    Wire.beginTransmission(MPU);
    Wire.write(0x1A);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU,1);
    uint8_t DLPF_CFG = Wire.read();
    Serial.print("DLPF_CFG:0x");
    Serial.println(DLPF_CFG, HEX);

/*
Setting the Gyro to a worse resolution to prevent clipping above 32768 when fast falling.
32768 will get a value of ± 500 °/s, so fast rotation will still land under the word limit. */
    Wire.beginTransmission(MPU);
    Wire.write(0x1B);
    Wire.write(0x08);
    Wire.endTransmission(true);
    // Checking the registry - Gyro Config
    Wire.beginTransmission(MPU);
    Wire.write(0x1B);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 1);
    uint8_t FS_SEL = Wire.read();
    Serial.print("FS_SEL:0x");
    Serial.println(FS_SEL, HEX);

    // Setting the Acc to the most persize resolution (2gs for 32768);
    Wire.beginTransmission(MPU);
    Wire.write(0x1C);
    Wire.write(0x00);
    Wire.endTransmission(true);
    // Checking the registry - Acc Config
    Wire.beginTransmission(MPU);
    Wire.write(28);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU,1);
    uint8_t AFS_SEL = Wire.read();
    Serial.print("AFS_SEL:0x");
    Serial.println(AFS_SEL, HEX);

// Setting up the hardware interrupt 
    Wire.beginTransmission(MPU);
    Wire.write(0x37);
    Wire.write(0x10);                   // cleares the interrupt after a read 
    Wire.endTransmission(true);
    
    Wire.beginTransmission(MPU);
    Wire.write(0x38);                   // sets the intrerrupt after a measurement
    Wire.write(0x01); 
    Wire.endTransmission(true);

    Wire.beginTransmission(MPU);
    Wire.write(0x37);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU,2);
    uint8_t INT_RD_CLEAR = Wire.read();
    uint8_t DATA_RDY_EN = Wire.read();
    Serial.printf("INT_RD_CLEAR: %#X, DATA_RDY_EN: %#X\n", INT_RD_CLEAR, DATA_RDY_EN);


pinMode(INT, INPUT);
attachInterrupt(digitalPinToInterrupt(INT), Measurement, RISING);

Calibrate();
}   


void loop() { 
    CT_US = micros();
    if (dataReady) {
        dataReady = false;
        dt = CT_US - PT_US;

    // Read out the data
        Wire.beginTransmission(MPU);
        Wire.write(0x3B);
        Wire.endTransmission(false);
        Wire.requestFrom(MPU, 14);

        AccX_raw = (Wire.read() << 8 | Wire.read());
        AccY_raw = (Wire.read() << 8 | Wire.read());
        AccZ_raw = (Wire.read() << 8 | Wire.read());

        Temp_raw = (Wire.read() << 8 | Wire.read());

        GyroX_raw = (Wire.read() << 8 | Wire.read()); 
        GyroY_raw = (Wire.read() << 8 | Wire.read()); 
        GyroZ_raw = (Wire.read() << 8 | Wire.read());

    // Convert the values to units
        AccX_g = AccX_raw / 16384.0;
        AccY_g = AccY_raw / 16384.0;
        AccZ_g = AccZ_raw / 16384.0;
        //Serial.printf ("AccX_g: %.2f, AccY_g: %.2f, AccZ_g: %.2f", AccX_g, AccY_g, AccZ_g);

        Temp_deg = Temp_raw / 340.0 + 36.53; 
        //Serial.printf("Temp_deg: %.2f", Temp_deg);

        GyroX_dps = GyroX_raw / 65.5;
        GyroY_dps = GyroY_raw / 65.5;
        GyroZ_dps = GyroZ_raw / 65.5;
        //Serial.printf ("GyroX_dps: %.2f, GyroY_dps: %.2f, GyroZ_dps: %.2f\n", GyroX_dps, GyroY_dps, GyroZ_dps);

    // Calibrate
        AccX_corr_g = AccX_g - AccX_error_g;
        AccY_corr_g = AccY_g - AccY_error_g;
        AccZ_corr_g = AccZ_g - AccZ_error_g; 

        GyroX_corr_dps = GyroX_dps - GyroX_error_dps;
        GyroY_corr_dps = GyroY_dps - GyroY_error_dps;
        GyroZ_corr_dps = GyroZ_dps - GyroZ_error_dps;
        
        /* counter++;
        if (counter % 10 == 0){
        Serial.printf ("AccX_corr_g: %+2.2f, AccY_corr_g: %+2.2f, AccZ_corr_g: %+2.2f   ", AccX_corr_g, AccY_corr_g, AccZ_corr_g);
        Serial.printf ("GyroX_corr_dps: %+2.2f, GyroY_corr_dps: %+2.2f, GyroZ_corr_dps: %+2.2f\n", GyroX_corr_dps, GyroY_corr_dps, GyroZ_corr_dps);
        } */

    // Calculate the position
        Roll_Acc_deg = atan2(AccY_corr_g, AccZ_corr_g) * (180.0/PI);
        Pitch_Acc_deg = atan2(-AccX_corr_g, sqrt(AccY_corr_g*AccY_corr_g + AccZ_corr_g*AccZ_corr_g)) * (180.0/PI);

        /* counter++;
         if (counter % 10 == 0){
            Serial.printf ("Roll_Acc_deg: %+2.2f, Pitch_Acc_deg: %+2.2f\n", Roll_Acc_deg, Pitch_Acc_deg);
        } */ 

        Roll_Gyro_deg = Roll_Gyro_deg + (GyroX_corr_dps * dt/1000000);
        Pitch_Gyro_deg = Pitch_Gyro_deg + (GyroY_corr_dps * dt/1000000);
        Yaw_Gyro_deg = Yaw_Gyro_deg + (GyroZ_corr_dps * dt/1000000);

        counter++;
        if (counter % 10 == 0){
        Serial.printf ("Roll_Gyro_deg %+2.2f, Pitch_Gyro_deg: %+2.2f, Yaw_Gyro_deg: %+2.2f\n", Roll_Gyro_deg, Pitch_Gyro_deg, Yaw_Gyro_deg);
        }
        PT_US = CT_US;
    }
    
    
        
    
}