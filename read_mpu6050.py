#!/usr/bin/env python3
import struct, sys

scan_dir = "/sys/bus/iio/devices/iio:device0/scan_elements"
accel_en = int(open(f"{scan_dir}/in_accel_x_en").read())
temp_en = int(open(f"{scan_dir}/in_temp_en").read())
gyro_en = int(open(f"{scan_dir}/in_anglvel_x_en").read())

sensor_size = 0
if accel_en: sensor_size += 6
if temp_en: sensor_size += 2
if gyro_en: sensor_size += 6

padding = (8 - (sensor_size % 8)) % 8
total_size = sensor_size + padding + 8

print(f"Buffer size: {total_size} bytes")
offset = 0
if accel_en:
    print(f"  Accel:   bytes {offset}-{offset+5}")
    offset += 6
if temp_en:
    print(f"  Temp:    bytes {offset}-{offset+1}")
    offset += 2
if gyro_en:
    print(f"  Gyro:    bytes {offset}-{offset+5}")
    offset += 6
if padding > 0:
    print(f"  Padding: bytes {offset}-{offset+padding-1}")
    offset += padding
print(f"  Timestamp: bytes {offset}-{offset+7}")
print("")

with open("/dev/iio:device0", "rb") as f:
    while True:
        b = f.read(total_size)
        if len(b) == total_size:
            offset = 0
            output = []
            if accel_en:
                ax, ay, az = struct.unpack(">hhh", b[offset:offset+6])
                output.append(f"ACCEL -> X:{ax:<6} Y:{ay:<6} Z:{az:<6}")
                offset += 6
            if temp_en:
                raw_t = struct.unpack(">h", b[offset:offset+2])[0]
                celsius = (float(raw_t) + 12420.0) * 2.941176 / 1000.0
                output.append(f"TEMP: {celsius:<5.2f}°C")
                offset += 2
            if gyro_en:
                gx, gy, gz = struct.unpack(">hhh", b[offset:offset+6])
                output.append(f"GYRO -> X:{gx:<6} Y:{gy:<6} Z:{gz:<6}")
                offset += 6
            offset += padding
            ts = struct.unpack("<Q", b[offset:offset+8])[0]
            output.append(f"TS: {ts}")
            print(" | ".join(output))
            sys.stdout.flush()
