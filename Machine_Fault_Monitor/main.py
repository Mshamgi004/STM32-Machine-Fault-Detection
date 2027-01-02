import serial
import time
import csv

# Setup UART communication with STM32
with serial.Serial("COM7", 115200, timeout=1) as ser:  # open UART communication

    print("Connected to STM32")

    time.sleep(2)
    # Clear old UART data
    ser.reset_input_buffer()

    # Request stored fault records from STM32
    ser.write(b'D')
    ser.flush()
    last_fault_time = time.monotonic()

    # Initialize fault number counter
    fault_number = 0

    print("\n" + "=" * 70)
    print("                 MACHINE FAULT HISTORY")
    print("=" * 70) 
    print("FAULT NO    TIMESTAMP     VIBRATION (mm/s)    TEMP (°C)")
    print("-" * 70)

    # Create CSV file
    with open("fault_history.csv", "w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        # Write CSV header
        writer.writerow(["Fault No", "Timestamp", "Vibration (mm/s)",
                        "Temperature (C)", "Machine Status"])
        
        # Continuously read data from the STM32 and print it to the console
        while time.monotonic() - last_fault_time < 5:
            data = ser.readline().decode("utf-8", errors="replace").strip()  # read until newLine character and decode to string
            # Filter out the fault records and print them to the console
            fields = data.split(",")
            if len(fields) == 7 and fields[6] in ("1", "2"):
                fault_number += 1
                last_fault_time = time.monotonic()
                status = "WARNING" if fields[6] == "1" else "CRITICAL"
                print(f"{fault_number:4d}    {fields[1]}    "
                    f"{fields[2]:>8}    {fields[3]:>6}    {status}")
                writer.writerow([fault_number, fields[1], fields[2], fields[3], fields[6]])

                file.flush()

print("-" * 80)
print(f"Total fault records received: {fault_number}")
print("CSV export finished.")