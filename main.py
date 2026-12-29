import sys
import uselect
from servo import Servo, servo2040

# --- Per-channel hardware calibration & safety limits (index matches servo channel 0..17)
#     Format: (min_deg, max_deg, trim_offset, inverted, home_deg)
#     Stores logical angles (0° = neutral); trim & inversion apply right before hardware output. ---#
SERVO_CONFIG = [
    (-90.0, 90.0, 0.0, True, 0.0),   # Channel 0
    (-90.0, 90.0, 0.0, True, 0.0),   # Channel 1
]

if len(SERVO_CONFIG) > servo2040.NUM_SERVOS:
    raise ValueError(f"SERVO_CONFIG exceeds max channels ({servo2040.NUM_SERVOS})")

# Initialize only the servo channels defined in SERVO_CONFIG
servos = [Servo(i) for i in range(len(SERVO_CONFIG))]

# --- Serial response configuration ---#
verbose = True  # Toggle info messages via VERBOSE,1 or VERBOSE,0 (errors always print)

def send_ok(msg):
    if verbose:
        print(f"OK,{msg}")

def send_err(msg):
    print(f"ERR,{msg}")

def clamp_single_angle(servo_id, requested_deg):
    min_d, max_d, _, _, _ = SERVO_CONFIG[servo_id]
    return max(min_d, min(max_d, requested_deg))

def final_move_servo_request(servo_id, requested_deg):
    _, _, trim, inverted, _ = SERVO_CONFIG[servo_id]
    clamped_angle = clamp_single_angle(servo_id, requested_deg)
    output_angle = (-clamped_angle if inverted else clamped_angle) + trim
    servos[servo_id].value(output_angle)
    return clamped_angle

# --- Non-blocking USB serial listener ---#
poller = uselect.poll()
poller.register(sys.stdin, uselect.POLLIN)
running = True

try:
    while running:
        if poller.poll(0):
            line = sys.stdin.readline().strip()
            if not line:
                continue

            parts = [p.strip() for p in line.split(",")]
            cmd = parts[0].upper()

            try:
                if cmd == "EXIT":
                    print("OK,Shutting down")
                    running = False

                elif cmd == "VERBOSE":
                    if len(parts) == 2 and parts[1] in ("0", "1"):
                        verbose = (parts[1] == "1")
                        print(f"OK,VERBOSE={int(verbose)}")
                    else:
                        send_err("VERBOSE expects 0 or 1")

                elif cmd == "SET":
                    arg_count = len(parts) - 1
                    if arg_count >= 2 and arg_count % 2 == 0:
                        moves = []
                        for i in range(1, len(parts), 2):
                            idx = int(parts[i])
                            angle = float(parts[i + 1])
                            if not (0 <= idx < len(SERVO_CONFIG)):
                                raise IndexError(f"Servo index {idx} out of range (0..{len(SERVO_CONFIG) - 1})")
                            moves.append((idx, angle))
                        for idx, angle in moves:
                            final_move_servo_request(idx, angle)
                        send_ok(f"SET,{len(moves)} servos")
                    else:
                        send_err("SET expects id,angle pairs")

                elif cmd == "ALL":
                    if len(parts) == len(SERVO_CONFIG) + 1:
                        requested = [float(parts[i + 1]) for i in range(len(SERVO_CONFIG))]
                        for i, angle in enumerate(requested):
                            final_move_servo_request(i, angle)
                        send_ok(f"ALL,{len(SERVO_CONFIG)} servos")
                    else:
                        send_err(f"ALL expected {len(SERVO_CONFIG)} angles, got {len(parts) - 1}")

                elif cmd == "HOME":
                    for i, (_, _, _, _, home) in enumerate(SERVO_CONFIG):
                        final_move_servo_request(i, home)
                    send_ok("HOME")

                else:
                    send_err(f"Unknown command: {cmd}")

            except ValueError:
                send_err(f"Invalid number format in: {line}")
            except IndexError as e:
                send_err(str(e))
            except Exception as e:
                send_err(f"Parser error ({e}) on: {line}")

finally:
    for s in servos:
        s.disable()
    print("OK,Servos disabled safely")
