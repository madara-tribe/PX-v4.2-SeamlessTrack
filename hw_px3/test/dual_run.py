# pip install telemetrix
from telemetrix import telemetrix
import time

# --- Settings ---
COM_PORT      = "/dev/ttyACM0"  # Change to your actual port (e.g., COM3 on Windows)
SERVO_A_PIN   = 9               # Servo A signal
SERVO_B_PIN   = 10              # Servo B signal
INVERT_A      = False           # Set True if A moves opposite of what you expect
INVERT_B      = False           # Set True if B moves opposite of what you expect

def clamp_angle(a):
    return max(0, min(180, int(round(a))))

def maybe_invert(a, invert):
    return 180 - a if invert else a

def write_both(board, a_deg, b_deg):
    a_out = clamp_angle(maybe_invert(a_deg, INVERT_A))
    b_out = clamp_angle(maybe_invert(b_deg, INVERT_B))
    # Two writes back-to-back are effectively simultaneous for hobby servos
    board.servo_write(SERVO_A_PIN, a_out)
    board.servo_write(SERVO_B_PIN, b_out)

def main():
    board = telemetrix.Telemetrix(com_port=COM_PORT)

    # Attach both servos
    board.set_pin_mode_servo(SERVO_A_PIN)
    board.set_pin_mode_servo(SERVO_B_PIN)
    time.sleep(0.5)

    # Center both
    write_both(board, 90, 90)
    print("Centered both at 90°")
    time.sleep(1.0)

    # --- Demo 1: move both together ---
    for a in (0, 45, 90, 135, 180, 90):
        write_both(board, a, a)
        print(f"Sync move → {a}°")
        time.sleep(0.8)

    # --- Demo 2: opposite directions (cross pattern) ---
    for a in (0, 45, 90, 135, 180, 90):
        b = 180 - a
        write_both(board, a, b)
        print(f"Cross move → A:{a}°, B:{b}°")
        time.sleep(0.8)

    # Park & shutdown
    write_both(board, 90, 90)
    time.sleep(0.5)
    board.shutdown()
    print("Done.")

if __name__ == "__main__":
    main()

