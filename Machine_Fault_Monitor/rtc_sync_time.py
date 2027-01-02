import serial
from datetime import datetime, timezone, timedelta
import time

ist = timezone(timedelta(hours=5, minutes=30))

with serial.Serial("COM7", 115200, timeout=1) as ser:

    ser.reset_input_buffer()

    print("Connected to STM32")
    print("Please reset the STM32 board...")

    deadline = time.monotonic() + 30

    while time.monotonic() < deadline:
        data = ser.readline().decode("utf-8", errors="replace").strip()

        if data == "RTC_READY":
            current_time = datetime.now(ist)

            timestamp = current_time.strftime("T,%Y-%m-%d,%H:%M:%S")
            timestamp += f",{current_time.isoweekday()}\n"

            ser.write(timestamp.encode("ascii"))
            ser.flush()

            print("Timestamp sent:", timestamp.strip())

            response = ser.readline().decode("utf-8").strip()

            if response == "RTC_SYNC_OK":
                print("RTC synchronized successfully!")
            else:
                print("RTC synchronization failed:", response)

            break
    else:
        print("RTC_READY not received.")