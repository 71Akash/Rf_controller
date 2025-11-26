import serial
import struct
import socket
import time

SERIAL_PORT = '/dev/ttyTHS1'
BAUD_RATE = 115200

ESP32_IP   = '192.168.0.159'   # <-- your ESP32 IP
ESP32_PORT = 5005
SEND_HZ    = 20

def valid_checksum(frame):
    if len(frame) != 32:
        return False
    data = frame[:30]
    recv_chksum = struct.unpack('<H', frame[30:32])[0]
    s = sum(data) & 0xFFFF
    return ((s + recv_chksum) & 0xFFFF) == 0xFFFF

def in_low_band(v):
    # ~1000–1100
    return 900 <= v <= 1150

def in_high_band(v):
    # ~1900–2000
    return 1850 <= v <= 2100

def main():
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.02)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    buffer = bytearray()

    last_send = 0
    period = 1.0 / SEND_HZ

    print("Jetson: CH3->F/B, CH4->L/R, CH5->conveyor ON/OFF")

    try:
        while True:
            buffer.extend(ser.read(64))

            while len(buffer) >= 32:
                # find frame header
                start = None
                for i in range(len(buffer) - 1):
                    if buffer[i] == 0x20 and buffer[i+1] == 0x40:
                        start = i
                        break

                if start is None:
                    buffer = buffer[-1:]
                    break

                if len(buffer) - start < 32:
                    buffer = buffer[start:]
                    break

                frame = buffer[start:start+32]
                buffer = buffer[start+32:]

                if not valid_checksum(frame):
                    continue

                # CH3: bytes 6–7, CH4: 8–9, CH5: 10–11
                ch3 = struct.unpack('<H', frame[6:8])[0]   # forward/reverse
                ch4 = struct.unpack('<H', frame[8:10])[0]  # left/right
                ch5 = struct.unpack('<H', frame[10:12])[0] # conveyor switch

                if not (800 <= ch3 <= 2200 and 800 <= ch4 <= 2200 and 800 <= ch5 <= 2200):
                    continue

                # ---- MAP TO MOTION ----
                # Priority: CH3 (F/B) > CH4 (L/R) > Stop
                if in_high_band(ch3):
                    motor_cmd = 'F'
                elif in_low_band(ch3):
                    motor_cmd = 'B'
                else:
                    # CH3 neutral -> use CH4 for turning
                    if in_high_band(ch4):
                        motor_cmd = 'R'
                    elif in_low_band(ch4):
                        motor_cmd = 'L'
                    else:
                        motor_cmd = 'S'

                # Conveyor
                conveyor = 1 if ch5 > 1500 else 0

                now = time.time()
                if now - last_send >= period:
                    last_send = now
                    msg = f"M:{motor_cmd},C:{conveyor}\n"
                    sock.sendto(msg.encode('ascii'), (ESP32_IP, ESP32_PORT))
                    # Debug if needed:
                    # print("TX:", msg.strip(), "CH3:", ch3, "CH4:", ch4, "CH5:", ch5)

    except KeyboardInterrupt:
        print("Exiting...")
    finally:
        ser.close()
        sock.close()

if __name__ == "__main__":
    main()
