Instruction:

IMU:
1) Run imu_bridge.ino first. Close Arduino.
2) Run: python waveshare_10dof_imu.py --port COM3

NI-DAQ (3 channels - AI0, AI1, AI2):
1) Run this command: python ni_usb6000_read_ai.py --csv ai_log.csv