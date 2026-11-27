Instruction:

IMU:
1) Run imu_bridge.ino first. Close Arduino.
2) Run: python waveshare_10dof_imu.py --port COM3

NI-DAQ (3 channels - AI0, AI1, AI2):
1) Run this command: python ni_usb6000_read_ai.py --csv ai_log.csv
RS485 Temperature & Humidity sensor (DFRobot, via RS485 shield on the onboard Leonardo):
1) Upload rs485_bridge/rs485_bridge.ino (Board: Arduino Leonardo). Close Arduino.
2) Run: python rs485_temp_humidity.py --port COM3   (DFR0779 shield: skip step 1, use --port COM1)
   (no reply? run: python rs485_temp_humidity.py --port COM3 --scan)
