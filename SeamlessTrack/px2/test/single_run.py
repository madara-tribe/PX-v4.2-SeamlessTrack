# pip install telemetrix
from telemetrix import telemetrix
import time

SERVO_PIN = 9

board = telemetrix.Telemetrix(com_port="/dev/ttyACM0")          # auto-detects your Arduino/port
board.set_pin_mode_servo(SERVO_PIN)      # attach servo to D9
time.sleep(0.5)

for a in (0, 90, 180, 90):
    board.servo_write(SERVO_PIN, a)      # move to angle (0–180)
    print("moved to", a)
    time.sleep(1.0)

board.shutdown()

