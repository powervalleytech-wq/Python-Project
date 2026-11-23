// USB <-> RS485 bridge for the LattePanda 3 Delta's onboard Arduino (ATmega32U4,
// shows up in Windows as "LattePanda Leonardo", e.g. COM3) with the RS485 Connector
// Expansion Shield (V1) plugged onto it.
//
// Arduino IDE: Tools -> Board -> Arduino Leonardo, Tools -> Port -> the Leonardo's COM port.
// Upload, close the Arduino IDE (it holds the port), then read the sensor with:
//   python rs485_temp_humidity.py --port COM3
//
// Sensor wiring (DFRobot Industrial RS485 Temperature & Humidity Sensor):
//   sensor A+  -> shield A
//   sensor B-  -> shield B
//   sensor V+  -> shield 12V
//   sensor GND -> shield GND
//
// The shield's RS485 transceiver talks to the 32U4 on Serial1 (RX = D0, TX = D1).
// The RS485 baud rate follows the baud rate the PC opens the USB port with, so
// `--baud 4800` in the Python script really changes the RS485 speed.
//
// Direction control: if your shield has a DE/RE (transmit-enable) pin, it is set
// HIGH while sending and LOW while listening. DFRobot shields use D2 for this.
// If your shield switches direction automatically, this pin is harmless.
// Set DE_PIN to -1 to disable it.
//
// Onboard LED (D13): blinks 3 times at start-up (sketch is running), then lights
// up whenever bytes arrive FROM the RS485 bus. If it never lights while the
// Python script is polling, nothing is coming back from the sensor.

const int  DE_PIN       = 2;
const long DEFAULT_BAUD = 9600;

const int  LED_PIN      = 13;

long currentBaud = 0;
unsigned long lastRxMs = 0;

void setRs485Baud(long baud) {
  if (baud < 1200 || baud > 115200) baud = DEFAULT_BAUD;  // ignore odd USB settings
  if (baud == currentBaud) return;
  Serial1.end();
  Serial1.begin(baud);  // 8 data bits, no parity, 1 stop bit
  currentBaud = baud;
}

void setup() {
  if (DE_PIN >= 0) {
    pinMode(DE_PIN, OUTPUT);
    digitalWrite(DE_PIN, LOW);  // listen
  }
  pinMode(LED_PIN, OUTPUT);
  for (int i = 0; i < 3; i++) {   // "I am alive"
    digitalWrite(LED_PIN, HIGH); delay(150);
    digitalWrite(LED_PIN, LOW);  delay(150);
  }
  Serial.begin(115200);  // USB link to the PC (speed is ignored on USB)
  setRs485Baud(DEFAULT_BAUD);
}

void loop() {
  setRs485Baud(Serial.baud());  // follow the baud the PC chose

  // PC -> RS485: send everything that is waiting as one burst.
  if (Serial.available()) {
    if (DE_PIN >= 0) digitalWrite(DE_PIN, HIGH);  // transmit
    while (Serial.available()) Serial1.write(Serial.read());
    Serial1.flush();                              // wait until the last bit is out
    if (DE_PIN >= 0) digitalWrite(DE_PIN, LOW);   // back to listening for the reply
  }

  // RS485 -> PC
  while (Serial1.available()) {
    Serial.write(Serial1.read());
    lastRxMs = millis();
  }
  digitalWrite(LED_PIN, (lastRxMs != 0 && millis() - lastRxMs < 200) ? HIGH : LOW);
}
