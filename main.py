import sys
import uselect
import time
import machine
from servo import Servo, servo2040

#--- Initialize servos ---#
OPEN_SERVO_PINS = 16  # Number of servo channels to initialize (up to servo2040.NUM_SERVOS = 18)
servos = []
for i in range(OPEN_SERVO_PINS):
    servos.append(Servo(i))  # i=0 is SERVO_1, i=1 is SERVO_2, etc.

#--- Per-channel hardware calibration & safety limits (index matches servo channel 0..17)
#    Stores final logical angles; trim is applied at output to offset mounting variation. 45 Deg is 45 degrees IRL ---#
SERVO_CONFIG = [
    (-90.0, 90, 0, True, 0),  # Servo 0 (min deg, max deg, trim offset, inverted, home deg)
    (-90.0, 90, 0, True, 0),
]

def clamp_single_angle(servo_id, requested_deg):
    min_d, max_d, _, _, _ = SERVO_CONFIG[servo_id]
    return max(min_d, min(max_d, requested_deg))

def final_move_servo_request(servo_id, requested_deg):
    _, _, trim, inverted, _ = SERVO_CONFIG[servo_id]
    clamped_angle = clamp_single_angle(servo_id, requested_deg)
    servos[servo_id].value(-clamped_angle + trim if inverted else clamped_angle + trim)
    return clamped_angle

def serial_communication_error(error):
    print("Serial Communication Error", error)

def serial_communication_message(message):
    print("Serial Communication Message", message)

# 2. Set up non-blocking USB serial listener
poller = uselect.poll()
poller.register(sys.stdin, uselect.POLLIN)
running = True

try:
    while running:
        if poller.poll(0):
            line = sys.stdin.readline().strip()
            if line == "EXIT":
                print("Shutting down cleanly...")
                running = False
            elif line:
                # Handle servo angles / commands here
                print("ACK:", line)
                try:
                    parts = line.split(",")
                    cmd = parts[0].upper()

                    if cmd == "S" and len(parts) >= 3:
                        idx = int(parts[1])
                        angle = float(parts[2])
                        if 0 <= idx < len(SERVO_CONFIG):
                            angle_actual = final_move_servo_request(idx, angle)
                            serial_communication_message(f"Servo move request succesfull: Servo_index:{idx},Requested_Angle:{angle}, Actual_Angle:{angle_actual}")
                        else:
                            serial_communication_error("Command invalid: {}".format(cmd) + " Servo index out of range")

                    elif cmd == "SET":
                        # Expects pairs after "SET": e.g. SET,0,30,1,-15 (so len(parts) - 1 must be even and >= 2)
                        arg_count = len(parts) - 1
                        if arg_count >= 2 and arg_count % 2 == 0:
                            moves = []
                            # 1. Validate & convert every (servo_id, angle) pair BEFORE moving anything
                            for i in range(1, len(parts), 2):
                                idx = int(parts[i])
                                angle = float(parts[i + 1])
                                if not (0 <= idx < len(SERVO_CONFIG)):
                                    raise IndexError(f"Servo index {idx} out of range")
                                moves.append((idx, angle))
                            # 2. Execute all validated moves together
                            for idx, angle in moves:
                                final_move_servo_request(idx, angle)
                            serial_communication_message(f"SET executed ({len(moves)} servos)")

                        else:
                            serial_communication_error(f"SET requires id,angle pairs: {line}")

                    elif cmd == "ALL":
                        if len(parts) == len(SERVO_CONFIG) + 1:
                            requested = [float(parts[i + 1]) for i in range(len(SERVO_CONFIG))]
                            for i in range(len(SERVO_CONFIG)):
                                final_move_servo_request(i, requested[i])
                            serial_communication_message(f"ALL move executed ({len(SERVO_CONFIG)} servos)")
                        else:
                            serial_communication_error(
                                f"ALL length mismatch: expected {len(SERVO_CONFIG)} angles, got {len(parts) - 1}"
                            )

                    elif cmd == "HOME":
                        for i in range(len(SERVO_CONFIG)):
                            _, _, _, _, home = SERVO_CONFIG[i]
                            final_move_servo_request(i, home)

                except ValueError:
                    serial_communication_error(f"Bad number format in command: {line}")
                except Exception as e:
                    serial_communication_error(f"Unexpected parser error ({e}) on: {line}")


finally:
    # Always runs when the loop exits—even on an error or Ctrl+C
    for s in servos:
        s.disable()
    print("Servos disabled safely.")

