Instruction:

IMU:
1) Run imu_bridge.ino first. Close Arduino.
2) Run: python waveshare_10dof_imu.py --port COM3

NI-DAQ (3 channels - AI0, AI1, AI2):
1) Run this command: python ni_usb6000_read_ai.py --csv ai_log.csv

RS485 Temperature & Humidity sensor (DFRobot SEN0438 on the DFR0779 RS485 shield, COM4, address 2):
1) Run: python rs485_temp_humidity.py
   (CSV log: python rs485_temp_humidity.py --csv th_log.csv)

RS485 Temperature & Humidit Sensor:
1) Run: python rs485_temp_humidity.py
   (CSV log: python rs485_temp_humidity.py --csv th_log.csv)
