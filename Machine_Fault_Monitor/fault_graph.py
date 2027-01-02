import csv
import matplotlib.pyplot as plt

# Number of recent fault records to display
MAX_RECORDS = 10

# Vibration thresholds
VIBRATION_WARNING = 4.5
VIBRATION_CRITICAL = 7.0

# Temperature thresholds
TEMP_WARNING = 35.0
TEMP_CRITICAL = 50.0

# Read fault history
with open("fault_history.csv", "r", encoding="utf-8") as file:

    reader = csv.DictReader(file)

    records = list(reader)

# Select the last 10 stored fault records
records = records[-MAX_RECORDS:]

if not records:
    print("No fault records available.")
    raise SystemExit

timestamp = []
vibration = []
temperature = []

for row in records:

    timestamp.append(row["Timestamp"].replace(" ", "\n", 1))
    vibration.append(float(row["Vibration (mm/s)"]))
    temperature.append(float(row["Temperature (C)"]))

# Unique position for each fault record
x = range(len(records))

# Create graph window
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(14, 8), sharex=True)

fig.suptitle(f"Machine Fault History - Last {len(records)} Records",
             fontsize=16)

# Vibration graph
ax1.plot(x, vibration, color="blue", marker="o",
         label="Vibration")

ax1.axhline(y=VIBRATION_WARNING, color="orange",
            linestyle="--", label="Warning Threshold")

ax1.axhline(y=VIBRATION_CRITICAL, color="red",
            linestyle="--", label="Critical Threshold")

ax1.set_title("Machine Vibration Analysis")
ax1.set_ylabel("Velocity RMS (mm/s)")
ax1.grid(True, alpha=0.3)
ax1.legend()

# Temperature graph
ax2.plot(x, temperature, color="blue", marker="o",
         label="Temperature")

ax2.axhline(y=TEMP_WARNING, color="orange",
            linestyle="--", label="Warning Threshold")

ax2.axhline(y=TEMP_CRITICAL, color="red",
            linestyle="--", label="Critical Threshold")

ax2.set_title("Machine Temperature Analysis")
ax2.set_ylabel("Temperature (°C)")
ax2.set_xlabel("Timestamp (Stored Record Order)")
ax2.grid(True, alpha=0.3)
ax2.legend()

# Display horizontal timestamps
ax2.set_xticks(list(x))
ax2.set_xticklabels(timestamp, rotation=0, fontsize=9)

plt.tight_layout()
plt.show()