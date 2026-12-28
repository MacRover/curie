import os
import sys
import random
from datetime import datetime

# 1. Verify Imports
try:
    import matplotlib
    import matplotlib.pyplot as plt
    import keyboard
    import serial
    import serial.tools.list_ports
    import openpyxl
except ImportError as e:
    print(f"[FAIL] Missing library: {e}")
    print("Make sure you are running this inside the activated 'venv'.")
    sys.exit(1)


def run_diagnostics():
    print(f"Python Executable: {sys.executable}\n")
    status = {}

    # 2. Test pySerial (Port enumeration + virtual loopback read/write)
    try:
        ports = list(serial.tools.list_ports.comports())
        port_names = [p.device for p in ports] if ports else ["None detected"]

        with serial.serial_for_url("loop://", baudrate=9600, timeout=1) as ser:
            ser.write(b"PING\n")
            response = ser.readline().decode("utf-8").strip()

        status["pyserial"] = (
            f"OK (Ports: {', '.join(port_names)} | Loopback echo: '{response}')"
        )
    except Exception as e:
        status["pyserial"] = f"FAIL ({e})"

    # 3. Test openpyxl (File system write permissions)
    excel_file = "testbench_output.xlsx"
    timestamps = []
    voltages = []
    try:
        wb = openpyxl.Workbook()
        ws = wb.active
        ws.title = "Sensor Data"
        ws.append(["Timestamp", "Sample Index", "Simulated Voltage (V)"])

        for i in range(1, 11):
            ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
            val = round(random.uniform(3.1, 3.5), 3)
            ws.append([ts, i, val])
            timestamps.append(i)
            voltages.append(val)

        wb.save(excel_file)
        status["openpyxl"] = f"OK (Wrote {os.path.abspath(excel_file)})"
    except Exception as e:
        status["openpyxl"] = f"FAIL ({e})"

    # 4. Test keyboard (OS-level input hook permissions)
    try:
        is_pressed = keyboard.is_pressed("shift")
        status["keyboard"] = f"OK (Hook active; Shift pressed={is_pressed})"
    except Exception as e:
        status["keyboard"] = f"FAIL ({e})"

    # 5. Test matplotlib (GUI backend & rendering)
    try:
        if not timestamps:
            timestamps = list(range(1, 11))
            voltages = [round(random.uniform(3.1, 3.5), 3) for _ in timestamps]

        plt.figure(figsize=(6, 4))
        plt.plot(timestamps, voltages, marker="o", linestyle="-", color="b")
        plt.title("Science Testbench - Diagnostic Plot")
        plt.xlabel("Sample")
        plt.ylabel("Voltage (V)")
        plt.grid(True)
        plt.tight_layout()
        status["matplotlib"] = f"OK (Backend: {matplotlib.get_backend()})"
    except Exception as e:
        status["matplotlib"] = f"FAIL ({e})"

    # Print Report
    print("--- DIAGNOSTIC RESULTS ---")
    for lib, result in status.items():
        print(f"{lib:<12}: {result}")
    print("--------------------------")

    # Show the plot window if matplotlib succeeded
    if status["matplotlib"].startswith("OK"):
        print("\nClose the plot window (or press Ctrl+C in terminal) to exit.")
        plt.show()


if __name__ == "__main__":
    run_diagnostics()