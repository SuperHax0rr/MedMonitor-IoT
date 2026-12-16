# MedMonitor-IoT

An ESP32-based IoT multi-parameter health and environmental monitoring system that collects physiological and environmental data using multiple sensors and displays the readings through a live Python web dashboard.

<p align="center">
  <img src="images/circuit_design.png" width="700">
</p>

## Overview

MedMonitor-IoT is an electronics and IoT project designed to monitor multiple physiological and environmental parameters simultaneously using an ESP32 microcontroller.

The system integrates ECG signal acquisition, optical heart-rate and blood oxygen saturation estimation, skin-contact temperature measurement, and environmental monitoring.

Sensor readings are acquired and processed by the ESP32 before being transmitted over USB serial to a Python Flask dashboard for real-time visualization.

The dashboard provides a centralized interface for observing sensor measurements, monitoring ECG waveforms, and viewing environmental conditions.

## Features

- **ECG Monitoring:** Acquires ECG-related electrical signals using the AD8232 module and displays the waveform in real time.
- **Heart Rate Monitoring:** Estimates heart rate using the MAX30102 optical sensor.
- **SpO₂ Monitoring:** Estimates peripheral blood oxygen saturation using the MAX30102.
- **Skin Temperature:** Measures local skin-contact temperature using a calibrated 10kΩ NTC thermistor.
- **Ambient Temperature:** Measures surrounding temperature using the BMP280.
- **Atmospheric Pressure:** Measures atmospheric pressure using the BMP280.
- **Live Dashboard:** Displays sensor readings, connection status and ECG waveform through a Python Flask web interface.
- **Temperature History:** Visualizes NTC and ambient temperature readings over time.
- **Reference Ranges:** Displays general reference information beneath relevant measurement cards.
- **Signal Processing:** Uses moving-average filtering for ECG acquisition and median filtering with exponential smoothing for heart-rate readings.
- **Serial Communication:** Transmits sensor measurements and ECG samples from the ESP32 to the Python application.

## Hardware Components

| Component | Purpose |
|---|---|
| ESP32 DevKit | Main microcontroller and processing unit |
| AD8232 ECG Module | ECG signal acquisition |
| MAX30102 | Heart-rate and SpO₂ estimation |
| BMP280 | Ambient temperature and atmospheric pressure |
| 10kΩ NTC Thermistor | Skin-contact temperature measurement |
| 10kΩ Resistor | NTC voltage divider |
| ECG Electrodes | ECG signal acquisition |
| Breadboard / Perfboard | Circuit assembly |
| Jumper Wires | Electrical connections |

## Circuit Diagram

The system uses an ESP32 as the central controller. The MAX30102 and BMP280 share the I²C communication bus, while the AD8232 and NTC thermistor use separate ESP32 input pins.

<p align="center">
  <img src="images/circuit_design.png" width="800">
  <br>
  <em>MedMonitor-IoT hardware connection diagram</em>
</p>

## Pin Configuration

### AD8232

| AD8232 Pin | ESP32 GPIO |
|---|---|
| OUTPUT | GPIO 34 |
| LO+ | GPIO 26 |
| LO- | GPIO 27 |
| GND | GND |
| 3.3V | 3.3V |

### MAX30102

| MAX30102 Pin | ESP32 GPIO |
|---|---|
| SDA | GPIO 21 |
| SCL | GPIO 22 |
| VIN | 3.3V* |
| GND | GND |

### BMP280

The BMP280 shares the I²C bus with the MAX30102.

| BMP280 Pin | ESP32 GPIO |
|---|---|
| SDA | GPIO 21 |
| SCL | GPIO 22 |
| VIN | 3.3V* |
| GND | GND |

### NTC Thermistor

The NTC thermistor is connected through a voltage-divider circuit.

| Connection | ESP32 |
|---|---|
| Measurement junction | GPIO 35 |
| Supply | 3.3V |
| Fixed resistor | 10kΩ |
| Ground | GND |

Voltage divider configuration:

`3.3V → NTC → GPIO 35 → 10kΩ resistor → GND`

*Verify the voltage requirements of the specific sensor breakout boards before powering them.*

## Software and Technologies

- **Arduino IDE** – ESP32 firmware development.
- **C/C++** – Sensor interfacing and embedded data processing.
- **Python** – Serial data acquisition and dashboard backend.
- **Flask** – Local web dashboard.
- **HTML, CSS and JavaScript** – Dashboard interface and live visualization.
- **PySerial** – ESP32 serial communication.

## Project Architecture

```text
       AD8232 ECG Module
               |
          MAX30102
               |
            BMP280
               |
         NTC Thermistor
               |
               v
          ESP32 DevKit
               |
          USB Serial
               |
               v
        Python / PySerial
               |
               v
          Flask Server
               |
               v
        Web Dashboard
               |
       Live Sensor Readings
       ECG Waveform Display
       Environmental Monitoring
```

## Getting Started

### 1. Clone the Repository

```bash
git clone https://github.com/SuperHax0rr/MedMonitor-IoT.git
cd MedMonitor-IoT
```

### 2. Install Python Dependencies

Install the required Python packages:

```bash
py -m pip install flask pyserial
```

### 3. Upload ESP32 Firmware

1. Open `medmonitor_v3.ino` in Arduino IDE.
2. Install the required libraries:
   - Adafruit BMP280 Library
   - Adafruit Unified Sensor
   - Adafruit BusIO
   - SparkFun MAX3010x Pulse and Proximity Sensor Library
3. Select the appropriate ESP32 board and COM port.
4. Upload the firmware to the ESP32.

### 4. Configure the Dashboard

Open `medmonitor_dbv3.py` and configure the serial port if necessary.

```python
COM_PORT = "COM5"
BAUD_RATE = 115200
```

Make sure the selected COM port matches the ESP32 connection.

### 5. Run the Dashboard

Close Arduino IDE Serial Monitor before starting the Python application, as the serial port is generally accessed by one application at a time.

Run:

```bash
py medmonitor_dbv3.py
```

Open the following address in a web browser:

```text
http://127.0.0.1:5000
```

The dashboard should display the live measurements and sensor connection status.

## Data Communication

The ESP32 transmits sensor measurements through USB serial communication at 115200 baud.

The firmware uses two primary message formats:

- `ECG,<value>` – Continuous ECG samples acquired at a nominal rate of 125 Hz.
- `DATA,<values>` – Periodic sensor measurements, including NTC voltage and temperature, BMP280 temperature and pressure, MAX30102 optical readings, heart rate and SpO₂ estimates.

The Python application receives and parses these messages using PySerial. The Flask backend makes the latest measurements available to the browser interface, which updates the displayed values and waveform.

## Dashboard

The Python-based dashboard provides a live overview of the connected sensors and their measurements.

Its main interface includes:

- Sensor connection indicators for the ESP32, MAX30102, BMP280 and ECG acquisition.
- Heart-rate measurement card.
- SpO₂ estimation card.
- Skin-contact temperature card.
- Ambient temperature card.
- Atmospheric pressure card.
- Live ECG waveform visualization.
- Temperature history graph.
- System status and serial communication log.
- General reference information beneath relevant measurement cards.

## Limitations and Safety

- MedMonitor-IoT is an educational monitoring prototype, not a certified medical device.
- MAX30102 heart-rate and SpO₂ readings are algorithmic estimates and may vary with movement, sensor placement, contact pressure and other factors.
- NTC measurements represent local skin-contact temperature, not core body temperature.
- NTC accuracy depends on thermistor specifications, calibration and physical contact.
- ECG signals can be affected by electrode placement, movement and electrical interference.
- Atmospheric pressure readings represent local environmental pressure and are not corrected to sea-level pressure.
- Displayed measurements must not be used independently for medical diagnosis or treatment decisions.
- Human ECG testing requires appropriate electrical isolation. Do not attach electrodes to a person while the ESP32 is connected to a non-isolated, mains-powered USB computer or charger.

## Project Status

**Completed Prototype**

MedMonitor-IoT integrates the ESP32, AD8232 ECG module, MAX30102 optical sensor, calibrated NTC thermistor and BMP280 environmental sensor into a multi-parameter monitoring system.

The embedded firmware handles sensor acquisition and preliminary processing, while the Python Flask application provides live data visualization through a browser-based dashboard.

The completed prototype supports simultaneous physiological and environmental monitoring through a centralized interface.

The project is intended for educational and experimental monitoring purposes and does not provide automated medical diagnosis or clinical assessment.
