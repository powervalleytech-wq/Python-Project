#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include <Wire.h>

// MPL3115A2 Register Addresses
#define STATUS     0x00
#define OUT_P_MSB  0x01
#define OUT_P_CSB  0x02
#define OUT_P_LSB  0x03
#define OUT_T_MSB  0x04
#define OUT_T_LSB  0x05
#define DR_STATUS  0x06
#define OUT_P_DELTA_MSB  0x07
#define OUT_P_DELTA_CSB  0x08
#define OUT_P_DELTA_LSB  0x09
#define OUT_T_DELTA_MSB  0x0A
#define OUT_T_DELTA_LSB  0x0B
#define WHO_AM_I   0x0C
#define F_STATUS   0x0D
#define F_DATA     0x0E
#define F_SETUP    0x0F
#define TIME_DLY   0x10
#define SYSMOD     0x11
#define INT_SOURCE 0x12
#define PT_DATA_CFG 0x13
#define BAR_IN_MSB 0x14
#define BAR_IN_LSB 0x15
#define P_TGT_MSB  0x16
#define P_TGT_LSB  0x17
#define T_TGT      0x18
#define P_WND_MSB  0x19
#define P_WND_LSB  0x1A
#define T_WND      0x1B
#define P_MIN_MSB  0x1C
#define P_MIN_CSB  0x1D
#define P_MIN_LSB  0x1E
#define T_MIN_MSB  0x1F
#define T_MIN_LSB  0x20
#define P_MAX_MSB  0x21
#define P_MAX_CSB  0x22
#define P_MAX_LSB  0x23
#define T_MAX_MSB  0x24
#define T_MAX_LSB  0x25
#define CTRL_REG1  0x26
#define CTRL_REG2  0x27
#define CTRL_REG3  0x28
#define CTRL_REG4  0x29
#define CTRL_REG5  0x2A
#define OFF_P      0x2B
#define OFF_T      0x2C
#define OFF_H      0x2D

#define MPL3115A2_ADDRESS 0x60 // I2C address

// Calibration parameters - SET THESE FOR YOUR LOCATION
const float SEA_LEVEL_PRESSURE = 100925.0; // Pa - adjust to your local pressure
const float KNOWN_ALTITUDE = 54.0; // meters - your known altitude

MPU6050 mpu;
Quaternion q;
bool DMPReady = false;
uint8_t devStatus;
uint16_t packetSize;
uint8_t FIFOBuffer[64];

void setup() {
  Wire.begin();
  Wire.setClock(400000);
  Serial.begin(115200);
  
  // Initialize MPL3115A2
  Serial.println("Initializing MPL3115A2...");
  if(IIC_Read(WHO_AM_I) != 0xC4) {
    Serial.println("MPL3115A2 not found!");
    while(1);
  }
  
  // Configure pressure sensor
  setModeStandby();
  setModeBarometer(); // Measure pressure in Pascals
  setOversampleRate(3); // Set oversample to 128 (maximum)
  enableEventFlags();
  setModeActive();
  
  // Initialize MPU6050
  Serial.println("Initializing MPU6050...");
  mpu.initialize();
  devStatus = mpu.dmpInitialize();
  
  if (devStatus == 0) {
    mpu.CalibrateAccel(6);
    mpu.CalibrateGyro(6);
    mpu.setDMPEnabled(true);
    DMPReady = true;
    packetSize = mpu.dmpGetFIFOPacketSize();
  } else {
    Serial.println("MPU6050 DMP initialization failed!");
  }
}

void loop() {
  // Read and output sensor data
  float temperature = readTemp();
  float pressure = readPressure();
  float altitude = pressureToAltitude(pressure, SEA_LEVEL_PRESSURE);
  
  // Read MPU6050 data if available
  if (DMPReady && mpu.dmpGetCurrentFIFOPacket(FIFOBuffer)) {
    mpu.dmpGetQuaternion(&q, FIFOBuffer);
    
    Serial.print(q.w); Serial.print(",");
    Serial.print(q.x); Serial.print(",");
    Serial.print(q.y); Serial.print(",");
    Serial.print(q.z); Serial.print(",");
    Serial.print(temperature, 2); Serial.print(",");
    Serial.print(altitude, 2); Serial.print(",");
    Serial.println(pressure/100, 2);
  }
  
  //delay(100); // Adjust sampling rate as needed
}

// Improved pressure reading function
float readPressure() {
  toggleOneShot();
  
  // Wait for new data
  uint8_t status;
  unsigned long start = millis();
  while (((status = IIC_Read(STATUS)) & (1<<2)) == 0) {
    if (millis() - start > 100) return -999;
    delay(1);
  }
  
  Wire.beginTransmission(MPL3115A2_ADDRESS);
  Wire.write(OUT_P_MSB);
  Wire.endTransmission(false);
  Wire.requestFrom(MPL3115A2_ADDRESS, 3);
  
  uint32_t pressure_raw = ((uint32_t)Wire.read() << 16) | ((uint32_t)Wire.read() << 8) | Wire.read();
  pressure_raw >>= 6; // 18-bit value
  
  float pressure = (float)pressure_raw;
  pressure += (float)(Wire.read() & 0x30) / 64.0; // Add fractional part
  
  return pressure;
}

// Convert pressure to altitude using hypsometric formula
float pressureToAltitude(float pressure, float seaLevelPressure) {
  return 44330.0 * (1.0 - pow(pressure / seaLevelPressure, 1.0/5.255));
}

// Temperature reading (unchanged from your original)
float readTemp() {
  toggleOneShot();
  
  int counter = 0;
  while((IIC_Read(STATUS) & (1<<1)) == 0) {
    if(++counter > 100) return -999;
    delay(1);
  }
  
  Wire.beginTransmission(MPL3115A2_ADDRESS);
  Wire.write(OUT_T_MSB);
  Wire.endTransmission(false);
  Wire.requestFrom(MPL3115A2_ADDRESS, 2);
  
  byte msb = Wire.read();
  byte lsb = Wire.read();
  float temp = (float)msb + (float)(lsb>>4)/16.0;
  
  return temp;
}

// I2C functions and sensor control functions (unchanged from your original)
byte IIC_Read(byte regAddr) {
  Wire.beginTransmission(MPL3115A2_ADDRESS);
  Wire.write(regAddr);
  Wire.endTransmission(false);
  Wire.requestFrom(MPL3115A2_ADDRESS, 1);
  return Wire.read();
}

void IIC_Write(byte regAddr, byte value) {
  Wire.beginTransmission(MPL3115A2_ADDRESS);
  Wire.write(regAddr);
  Wire.write(value);
  Wire.endTransmission(true);
}

void setModeBarometer() {
  byte tempSetting = IIC_Read(CTRL_REG1);
  tempSetting &= ~(1<<7);
  IIC_Write(CTRL_REG1, tempSetting);
}

void setModeAltimeter() {
  byte tempSetting = IIC_Read(CTRL_REG1);
  tempSetting |= (1<<7);
  IIC_Write(CTRL_REG1, tempSetting);
}

void setModeStandby() {
  byte tempSetting = IIC_Read(CTRL_REG1);
  tempSetting &= ~(1<<0);
  IIC_Write(CTRL_REG1, tempSetting);
}

void setModeActive() {
  byte tempSetting = IIC_Read(CTRL_REG1);
  tempSetting |= (1<<0);
  IIC_Write(CTRL_REG1, tempSetting);
}

void setOversampleRate(byte sampleRate) {
  if(sampleRate > 7) sampleRate = 7;
  sampleRate <<= 3;
  byte tempSetting = IIC_Read(CTRL_REG1);
  tempSetting &= 0b11000111;
  tempSetting |= sampleRate;
  IIC_Write(CTRL_REG1, tempSetting);
}

void toggleOneShot() {
  byte tempSetting = IIC_Read(CTRL_REG1);
  tempSetting &= ~(1<<1);
  IIC_Write(CTRL_REG1, tempSetting);
  tempSetting = IIC_Read(CTRL_REG1);
  tempSetting |= (1<<1);
  IIC_Write(CTRL_REG1, tempSetting);
}

void enableEventFlags() {
  IIC_Write(PT_DATA_CFG, 0x07);
}