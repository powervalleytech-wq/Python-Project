// Waveshare 10-DOF ROS IMU (A) reader for the LattePanda 3 Delta's onboard Arduino
// (ATmega32U4, "LattePanda Leonardo"). The Arduino talks to the IMU itself, decodes
// its packets and prints the readings to the Serial Monitor. No Python needed.
//
// Product: https://www.waveshare.com/10-dof-ros-imu-a.htm
// Wiki:    https://www.waveshare.com/wiki/10_DOF_ROS_IMU_(A)
//
// Arduino IDE: Tools -> Board -> Arduino Leonardo, Tools -> Port -> the Leonardo's
// COM port (e.g. COM3). Upload, then open Tools -> Serial Monitor at 115200 baud.
//
// Wiring (IMU cable colours; tested on hardware: yellow carries the IMU's data.
// The wiki labels yellow "RXD" and blue "TXD": the pin each wire goes TO):
//   IMU yellow (the IMU's output) -> RXD1 (D0)
//   IMU blue   (the IMU's input)  <- TXD1 (D1) through a divider: TXD1 -[1k]- blue -[2k]- GND
//                       (TXD1 outputs 5 V; the IMU's input expects ~3.3 V)
//   IMU black  (GND) -- GND
//   IMU red    (VCC) -- 5 V
// Without the blue wire the IMU still reports with its saved settings, but the
// settings below (rate, fields, yaw zeroing) cannot reach it.
// Never connect the IMU to the LattePanda's RS232 header (COM1): it uses RS-232 voltages.
//
// Serial Monitor commands: z = zero the yaw angle, r = re-send the start-up settings.
//
// Protocol (Waveshare IMU serial library V1.04), 115200 8N1:
//   [0x49] [address] [length] [data body ...] [checksum] [0x4D]
//   checksum = (address + length + sum(data body)) & 0xFF

// ---------------- Settings ----------------
const long IMU_BAUD = 115200;
const uint8_t REPORT_HZ = 50;                  // IMU report rate, 1-250 Hz (0 = 0.5 Hz)
const bool USE_COMPASS = false;                // fuse the magnetometer into the heading
const unsigned long PRINT_INTERVAL_MS = 100;   // print at most 10 lines per second
const unsigned long NO_DATA_TIMEOUT_MS = 3000; // warn and re-send settings after this

// ---------------- Protocol constants ----------------
const uint8_t PKT_BEGIN = 0x49;
const uint8_t PKT_END = 0x4D;
const uint8_t BROADCAST_ADDR = 0xFF;
const uint8_t MAX_RX_BODY = 73;

// Subscription tag bits: which fields a 0x11 report contains
const uint16_t TAG_ACCEL = 0x0001;          // acceleration without gravity
const uint16_t TAG_ACCEL_GRAVITY = 0x0002;  // acceleration with gravity
const uint16_t TAG_GYRO = 0x0004;
const uint16_t TAG_MAG = 0x0008;
const uint16_t TAG_TEMP_PRESS_ALT = 0x0010;
const uint16_t TAG_QUATERNION = 0x0020;
const uint16_t TAG_EULER = 0x0040;
const uint16_t TAG_ALL = 0x007F;

// Scale factors for the raw values
const float SCALE_ACCEL = 9.8f * 16 / 32768;     // m/s^2, range +-16 g
const float SCALE_GYRO = 2000.0f / 32768;        // deg/s, range +-2000
const float SCALE_MAG = 4950.0f / 32768;         // uT
const float SCALE_TEMP = 0.01f;                  // degC
const float SCALE_PRESSURE = 2000.0f / 8388608;  // hPa
const float SCALE_HEIGHT = 9000.0f / 8388608;    // m
const float SCALE_QUAT = 1.0f / 32768;
const float SCALE_ANGLE = 180.0f / 32768;        // deg

// ---------------- Latest reading ----------------
struct ImuData {
  uint32_t imuMs;      // IMU time since power-on, ms
  uint16_t tag;        // which fields below are valid
  float accel[3];      // m/s^2, gravity removed
  float accelGrav[3];  // m/s^2, includes gravity
  float gyro[3];       // deg/s
  float mag[3];        // uT
  float temperature;   // degC
  float pressure;      // hPa
  float altitude;      // m
  float quat[4];       // w, x, y, z
  float euler[3];      // roll, pitch, yaw, deg
};

ImuData imu;
bool imuFresh = false;
unsigned long packetCount = 0;
unsigned long lastPacketMs = 0;
unsigned long lastPrintMs = 0;

// ---------------- Sending commands ----------------
void sendCommand(const uint8_t *body, uint8_t len) {
  // 50-byte preamble wakes a sleeping module: 47 x 0x00, then FF 00 FF
  for (uint8_t i = 0; i < 47; i++) Serial1.write((uint8_t)0x00);
  Serial1.write((uint8_t)0xFF);
  Serial1.write((uint8_t)0x00);
  Serial1.write((uint8_t)0xFF);

  uint8_t sum = BROADCAST_ADDR + len;
  Serial1.write(PKT_BEGIN);
  Serial1.write(BROADCAST_ADDR);
  Serial1.write(len);
  for (uint8_t i = 0; i < len; i++) {
    Serial1.write(body[i]);
    sum += body[i];
  }
  Serial1.write(sum);
  Serial1.write(PKT_END);
  Serial1.flush();
  delay(50);
}

void sendSimple(uint8_t cmd) {
  sendCommand(&cmd, 1);
}

// Same start-up sequence as Waveshare's ROS driver
void configureImu() {
  const uint8_t baroFilter = 2, gyroFilter = 1, accFilter = 3, compassFilter = 5;
  uint8_t body[11] = {
    0x12,                                          // set parameters
    5,                                             // stationary acceleration threshold
    255,                                           // static zero-return speed
    0,                                             // dynamic zero-return speed
    (uint8_t)(((baroFilter & 3) << 1) | (USE_COMPASS ? 1 : 0)),
    REPORT_HZ,
    gyroFilter,
    accFilter,
    compassFilter,
    (uint8_t)(TAG_ALL & 0xFF),
    (uint8_t)(TAG_ALL >> 8)
  };
  sendCommand(body, sizeof(body));
  sendSimple(0x03);  // wake up sensor
  sendSimple(0x19);  // enable automatic reporting
  sendSimple(0x05);  // zero the Z-axis (yaw) angle
}

// ---------------- Receiving packets ----------------
uint8_t rxBuf[MAX_RX_BODY + 5];  // bytes of the packet being assembled
uint8_t rxCount = 0;
uint8_t rxBody[MAX_RX_BODY];      // body of the last valid packet
uint8_t rxLen = 0;

void dropBytes(uint8_t n) {
  memmove(rxBuf, rxBuf + n, rxCount - n);
  rxCount -= n;
}

// Feed one received byte; returns true when rxBody holds a complete, valid body.
// On a bad packet it drops only the first byte and re-scans, so a stray 0x49 in
// the stream cannot swallow the real packet that follows it.
bool feedByte(uint8_t b) {
  if (rxCount < sizeof(rxBuf)) rxBuf[rxCount++] = b;
  while (rxCount > 0) {
    if (rxBuf[0] != PKT_BEGIN) {
      dropBytes(1);
      continue;
    }
    if (rxCount < 3) return false;
    uint8_t addr = rxBuf[1], len = rxBuf[2];
    // The module never uses 255 (the broadcast address) as its own address
    if (addr == BROADCAST_ADDR || len == 0 || len > MAX_RX_BODY) {
      dropBytes(1);
      continue;
    }
    if (rxCount < len + 5) return false;
    uint8_t sum = addr + len;
    for (uint8_t i = 0; i < len; i++) sum += rxBuf[3 + i];
    if (rxBuf[3 + len] == sum && rxBuf[4 + len] == PKT_END) {
      memcpy(rxBody, rxBuf + 3, len);
      rxLen = len;
      dropBytes(len + 5);
      return true;
    }
    dropBytes(1);
  }
  return false;
}

int16_t readS16(const uint8_t *p) {
  return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

int32_t readS24(const uint8_t *p) {
  int32_t v = (int32_t)p[0] | ((int32_t)p[1] << 8) | ((int32_t)p[2] << 16);
  if (v & 0x800000L) v -= 0x1000000L;
  return v;
}

// Decode n little-endian int16 values at body[pos], advancing pos.
// Returns false if the body is too short.
bool readVector(const uint8_t *body, uint8_t len, uint8_t &pos, float *out, uint8_t n, float scale) {
  if (pos + 2 * n > len) return false;
  for (uint8_t i = 0; i < n; i++) out[i] = readS16(&body[pos + 2 * i]) * scale;
  pos += 2 * n;
  return true;
}

// Decode a 0x11 report (subscribed data) into imu
bool parseReport(const uint8_t *body, uint8_t len) {
  if (len < 7) return false;
  imu.tag = (uint16_t)body[1] | ((uint16_t)body[2] << 8);
  imu.imuMs = (uint32_t)body[3] | ((uint32_t)body[4] << 8) |
              ((uint32_t)body[5] << 16) | ((uint32_t)body[6] << 24);
  uint8_t pos = 7;

  if ((imu.tag & TAG_ACCEL) && !readVector(body, len, pos, imu.accel, 3, SCALE_ACCEL)) return false;
  if ((imu.tag & TAG_ACCEL_GRAVITY) && !readVector(body, len, pos, imu.accelGrav, 3, SCALE_ACCEL)) return false;
  if ((imu.tag & TAG_GYRO) && !readVector(body, len, pos, imu.gyro, 3, SCALE_GYRO)) return false;
  if ((imu.tag & TAG_MAG) && !readVector(body, len, pos, imu.mag, 3, SCALE_MAG)) return false;
  if (imu.tag & TAG_TEMP_PRESS_ALT) {
    if (pos + 8 > len) return false;
    imu.temperature = readS16(&body[pos]) * SCALE_TEMP;
    imu.pressure = readS24(&body[pos + 2]) * SCALE_PRESSURE;
    imu.altitude = readS24(&body[pos + 5]) * SCALE_HEIGHT;
    pos += 8;
  }
  if ((imu.tag & TAG_QUATERNION) && !readVector(body, len, pos, imu.quat, 4, SCALE_QUAT)) return false;
  if ((imu.tag & TAG_EULER) && !readVector(body, len, pos, imu.euler, 3, SCALE_ANGLE)) return false;
  return true;
}

// ---------------- Printing ----------------
void printVector(const __FlashStringHelper *label, const float *v, uint8_t n, uint8_t digits) {
  Serial.print(label);
  for (uint8_t i = 0; i < n; i++) {
    if (i) Serial.print(',');
    Serial.print(v[i], digits);
  }
}

void printReading() {
  Serial.print(F("t="));
  Serial.print(imu.imuMs);
  Serial.print(F("ms"));
  if (imu.tag & TAG_ACCEL_GRAVITY) printVector(F(" | Acc[m/s2] "), imu.accelGrav, 3, 2);
  if (imu.tag & TAG_GYRO) printVector(F(" | Gyro[deg/s] "), imu.gyro, 3, 2);
  if (imu.tag & TAG_MAG) printVector(F(" | Mag[uT] "), imu.mag, 3, 1);
  if (imu.tag & TAG_EULER) printVector(F(" | Roll,Pitch,Yaw[deg] "), imu.euler, 3, 2);
  if (imu.tag & TAG_TEMP_PRESS_ALT) {
    Serial.print(F(" | T[C] "));
    Serial.print(imu.temperature, 2);
    Serial.print(F(" P[hPa] "));
    Serial.print(imu.pressure, 2);
    Serial.print(F(" Alt[m] "));
    Serial.print(imu.altitude, 2);
  }
  Serial.println();
}

// ---------------- Main ----------------
void setup() {
  Serial.begin(115200);  // USB to the PC (speed is ignored on USB)
  Serial1.begin(IMU_BAUD);
  unsigned long start = millis();
  while (!Serial && millis() - start < 3000) {}  // give the Serial Monitor a moment

  Serial.println(F("Waveshare 10-DOF ROS IMU (A) reader. Commands: z = zero yaw, r = re-send settings"));
  configureImu();
  lastPacketMs = millis();
}

void loop() {
  while (Serial1.available()) {
    if (feedByte((uint8_t)Serial1.read())) {
      lastPacketMs = millis();
      packetCount++;
      if (rxBody[0] == 0x11 && parseReport(rxBody, rxLen)) imuFresh = true;
    }
  }

  if (imuFresh && millis() - lastPrintMs >= PRINT_INTERVAL_MS) {
    lastPrintMs = millis();
    imuFresh = false;
    printReading();
  }

  if (millis() - lastPacketMs > NO_DATA_TIMEOUT_MS) {
    Serial.println(F("No valid packets from the IMU. Check: yellow (IMU output) -> RXD1, "
                     "black (GND) -> GND, red (VCC) -> 5 V, LED on. Re-sending settings..."));
    configureImu();
    lastPacketMs = millis();
  }

  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'z') {
      sendSimple(0x05);
      Serial.println(F("Yaw zeroed."));
    } else if (c == 'r') {
      configureImu();
      Serial.println(F("Settings re-sent."));
    }
  }
}
