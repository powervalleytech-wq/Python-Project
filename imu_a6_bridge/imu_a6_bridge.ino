// IMU + analog input A6 at the same time: imu_bridge.ino plus A6 readings.
//
// USB <-> UART bridge for the Waveshare 10-DOF ROS IMU (A) on the LattePanda 3 Delta's
// onboard Arduino (ATmega32U4, shows up in Windows as "LattePanda Leonardo", e.g. COM3).
//
// Arduino IDE: Tools -> Board -> Arduino Leonardo, Tools -> Port -> the Leonardo's COM port.
// Then read the IMU with:  python waveshare_10dof_imu.py --port COM3
//
// Wiring (IMU cable colours; tested on hardware: yellow carries the IMU's data.
// The wiki labels yellow "RXD" and blue "TXD": the pin each wire goes TO):
//   IMU yellow (the IMU's output) -> RXD1 (D0)
//   IMU blue   (the IMU's input)  <- TXD1 (D1) through a divider: TXD1 -[1k]- blue -[2k]- GND
//                       (TXD1 outputs 5 V; the IMU's input expects ~3.3 V)
//   IMU black  (GND) -- GND
//   IMU red    (VCC) -- 5 V
//
// Analog input: signal -> A6, which is the pin marked D4 on a Leonardo (0-5 V only, GND shared).
//   Sent to the PC 10 times a second as a text line, e.g. "A6=512" (raw 0-1023;
//   volts = raw * 5.0 / 1023). Lines are only inserted between IMU packets, and contain
//   no 0x49 byte (the packet start code), so waveshare_10dof_imu.py can tell them apart.
//
// Never connect the IMU to the LattePanda's RS232 header (COM1): it uses RS-232 voltages.

const long IMU_BAUD = 115200;  // the IMU's UART speed

const int ANALOG_PIN = A6;                      // = digital pin 4
const unsigned long ANALOG_INTERVAL_MS = 100;   // 10 readings per second

// IMU packet: [0x49] [address] [length] [body: length bytes] [checksum] [0x4D]
const byte PKT_BEGIN = 0x49;
const byte MAX_BODY = 73;
const unsigned long PKT_TIMEOUT_MS = 20;        // give up on a packet that stops half-way

byte pktPos = 0;    // bytes of the current packet seen so far (0 = between packets)
byte pktTotal = 0;  // its full size, known once the length byte has arrived
unsigned long lastImuByteMs = 0;
unsigned long lastAnalogMs = 0;

// Follow the IMU's packets so we know when we are between two of them.
void trackPacket(byte b) {
  lastImuByteMs = millis();
  if (pktPos == 0) {
    if (b == PKT_BEGIN) pktPos = 1;
  } else if (pktPos == 1) {
    pktPos = (b == 0xFF) ? 0 : 2;               // 0xFF is never the IMU's own address
  } else if (pktPos == 2) {
    pktTotal = b + 5;
    pktPos = (b == 0 || b > MAX_BODY) ? 0 : 3;  // impossible length: not a real packet
  } else if (++pktPos >= pktTotal) {
    pktPos = 0;                                 // packet complete
  }
}

void sendAnalogIfDue() {
  if (millis() - lastAnalogMs < ANALOG_INTERVAL_MS) return;
  if (pktPos != 0) {
    if (millis() - lastImuByteMs < PKT_TIMEOUT_MS) return;  // mid-packet: wait
    pktPos = 0;
  }
  if (Serial.availableForWrite() < 10) return;  // never block the IMU data
  lastAnalogMs = millis();
  Serial.print("A6=");
  Serial.println(analogRead(ANALOG_PIN));
}

void setup() {
  Serial.begin(115200);    // USB link to the PC (speed is ignored on USB)
  Serial1.begin(IMU_BAUD); // IMU on RXD1 / TXD1
}

void loop() {
  while (Serial1.available()) {                              // IMU -> PC
    byte b = Serial1.read();
    Serial.write(b);
    trackPacket(b);
    sendAnalogIfDue();
  }
  while (Serial.available()) Serial1.write(Serial.read());   // PC -> IMU
  sendAnalogIfDue();
}
