import serial
import time

ser = serial.Serial("COM7", 115200, timeout=1)  # open UART communication

print("Connected to STM32")

time.sleep(2)
# Clear old UART data
ser.reset_input_buffer()

# Request stored fault records from STM32
ser.write(b'D')
ser.flush()

fault_number = 0

print("\n" + "=" * 70)
print("                 MACHINE FAULT HISTORY")
print("=" * 70)
print("FAULT NO    TIMESTAMP     VIBRATION (mm/s)    TEMP (°C)")
print("-" * 70)

# Continuously read data from the STM32 and print it to the console
while True:
    data = ser.readline().decode("utf-8").strip()  # read until newLine character and decode to string

    if data.startswith("FAULT,"):
        fields = data.split(",")
        if len(fields) == 7:
            fault_number += 1
        print(f"{fault_number:4d}    {fields[1]}    {fields[2]}    {fields[3]}")   # Print the received data to the console