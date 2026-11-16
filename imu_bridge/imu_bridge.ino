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
// Never connect the IMU to the LattePanda's RS232 header (COM1): it uses RS-232 voltages.

const long IMU_BAUD = 115200;  // the IMU's UART speed

void setup() {
  Serial.begin(115200);    // USB link to the PC (speed is ignored on USB)
  Serial1.begin(IMU_BAUD); // IMU on RXD1 / TXD1
}

void loop() {
  while (Serial1.available()) Serial.write(Serial1.read());  // IMU -> PC
  while (Serial.available()) Serial1.write(Serial.read());   // PC -> IMU
}
