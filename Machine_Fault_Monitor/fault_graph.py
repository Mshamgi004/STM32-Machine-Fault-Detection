import csv
import matplotlib.pyplot as plt

timestamp = []
vibration = []
temperature = []

# Vibration thresholds (verify with current firmware)
VIBRATION_ABNORMAL = 4.5
VIBRATION_CRITICAL = 7.1

# Temperature thresholds
TEMP_ABNORMAL = 35.0
TEMP_CRITICAL = 50.0

# Read fault records from CSV
with open("fault_history.csv", "r") as file:

    reader = csv.reader(file)

    next(reader)

    for row in reader:

        timestamp.append(row[1].split(" ")[1])
        vibration.append(float(row[2]))
        temperature.append(float(row[3]))

# Create graph window
plt.figure(figsize=(16, 8))

# Vibration graph
plt.subplot(2, 1, 1)

plt.plot(timestamp, vibration, color="blue", marker="o",
         label="Vibration")

plt.axhline(y=VIBRATION_ABNORMAL, color="orange",
            linestyle="--", label="Abnormal Threshold")

plt.axhline(y=VIBRATION_CRITICAL, color="red",
            linestyle="--", label="Critical Threshold")

plt.title("Machine Vibration Analysis")
plt.xlabel("Timestamp (HH:MM:SS)")
plt.ylabel("Velocity RMS (mm/s)")
plt.xticks(rotation=0, fontsize=9)
plt.grid(True)
plt.legend()

# Temperature graph
plt.subplot(2, 1, 2)

plt.plot(timestamp, temperature, color="blue", marker="o",
         label="Temperature")

plt.axhline(y=TEMP_ABNORMAL, color="orange",
            linestyle="--", label="Abnormal Threshold")

plt.axhline(y=TEMP_CRITICAL, color="red",
            linestyle="--", label="Critical Threshold")

plt.title("Machine Temperature Analysis")
plt.xlabel("Timestamp (HH:MM:SS)")
plt.ylabel("Temperature (°C)")
plt.xticks(rotation=0, fontsize=9)
plt.grid(True)
plt.legend()

plt.tight_layout()
plt.show()