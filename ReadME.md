Instruction:

IMU:
1) Run imu_bridge.ino first. Close Arduino.
2) Run: python waveshare_10dof_imu.py --port COM3

IMU and Arduino analog input A6 at the same time (A6 = pin marked D4, 0-5 V):
1) Upload imu_a6_bridge/imu_a6_bridge.ino instead of imu_bridge.ino. Close Arduino.
2) Run: python imu_a6_reader.py --port COM3   (instead of waveshare_10dof_imu.py, not next to it)
   (CSV log: python imu_a6_reader.py --port COM3 --csv imu_a6_log.csv)

Arduino analog input A6 only, without the IMU:
1) Disconnect the IMU's yellow wire from D0.
2) Upload the Arduino IDE example File > Examples > Firmata > StandardFirmata (Board: Arduino Leonardo). Close Arduino.
3) Run: python read_a6.py --port COM3
   (CSV log: python read_a6.py --port COM3 --csv a6_log.csv)
Note: this replaces imu_bridge.ino. To use the IMU again, upload imu_bridge.ino, then reconnect the yellow wire.

NI-DAQ (3 channels - AI0, AI1, AI2):
1) Run this command: python ni_usb6000_read_ai.py --csv ai_log.csv

RS485 Temperature & Humidity sensor (DFRobot SEN0438 on the DFR0779 RS485 shield, COM4, address 2):
1) Run: python rs485_temp_humidity.py
   (CSV log: python rs485_temp_humidity.py --csv th_log.csv)

Endoscope_Camera;
1) Run python endoscope_camera.py
