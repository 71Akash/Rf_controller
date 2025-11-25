import serial
import struct
import socket
import time

# ====== CONFIG ======
SERIAL_PORT = '/dev/ttyTHS1'
BAUD_RATE = 115200

ESP32_IP   = '192.168.1.50'   # TODO: put your ESP32 IP here
ESP32_PORT = 5005
SEND_HZ    = 30               # send 30 times per second
# ====================

def valid_checksum(frame):
    if len(frame) != 32:
        return False
    data = frame[:30]
    recv_chksum = struct.unpack('<H', frame[30:32])[0]
    s = sum(data) & 0xFFFF
    return ((s + recv_chksum) & 0xFFFF) == 0xFFFF

def in_low_band(v):
    return 900 <= v <= 1150   # a bit relaxed around 1000–1100

def in_high_band(v):
    return 1850 <= v <= 2100  # a bit relaxed around 1900–2000

def main():
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.02)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    buffer = bytearray()
    last_send = 0
    period = 1.0 / SEND_HZ

    print("Jetson: reading iBUS and sending discrete commands over UDP...")

    try:
        while True:
            buffer.extend(ser.read(64))

            while len(buffer) >= 32:
                # search for header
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

                # decode needed channels
                ch1 = struct.unpack('<H', frame[2:4])[0]   # CH1
                ch2 = struct.unpack('<H', frame[4:6])[0]   # CH2
                ch5 = struct.unpack('<H', frame[10:12])[0] # CH5

                # sanity check
                if not (800 <= ch1 <= 2200 and 800 <= ch2 <= 2200 and 800 <= ch5 <= 2200):
                    continue

                # ----- MAP TO COMMANDS -----
                motor_cmd = 'S'  # default: stop

                # Forward / reverse from CH1
                if in_high_band(ch1):
                    motor_cmd = 'F'
                elif in_low_band(ch1):
                    motor_cmd = 'B'
                else:
                    # if CH1 neutral, use CH2 for turning
                    if in_high_band(ch2):
                        motor_cmd = 'R'
                    elif in_low_band(ch2):
                        motor_cmd = 'L'
                    else:
                        motor_cmd = 'S'

                # Conveyor switch from CH5
                conveyor = 1 if ch5 > 1500 else 0

                now = time.time()
                if now - last_send >= period:
                    last_send = now
                    msg = f"M:{motor_cmd},C:{conveyor}\n"
                    sock.sendto(msg.encode('ascii'), (ESP32_IP, ESP32_PORT))
                    # debug if needed:
                    # print("TX:", msg.strip(), "CH1:", ch1, "CH2:", ch2, "CH5:", ch5)

    except KeyboardInterrupt:
        print("Exiting...")
    finally:
        ser.close()
        sock.close()

if __name__ == "__main__":
    main()
