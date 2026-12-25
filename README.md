vitalResque: Dual-Radar Differential Life-Detection & Off-Grid Rescue Node

An ESP32-based, real-time Urban Search and Rescue (USAR) edge node that locates unconscious survivors trapped beneath collapsed concrete and rubble—using Dual-Radar Differential Clutter Cancellation and a Sliding-Window FFT to strip out heavy rescue-machinery noise without requiring site silence periods.

1. Problem Statement

During earthquakes, building collapses, and landslides, rescue teams face a critical "golden window" to find trapped victims. Existing rescue methods fail under real collapse-zone chaos:
• Acoustic & Seismic Detectors: Completely blinded by heavy excavators, hydraulic breakers, shouting, and aftershocks—forcing teams to halt rescue operations for risky "all-stop" silence periods—and unable to detect unconscious victims.
• Single-Radar Prototypes: Suffer from severe false-positive rates triggered by nearby rescue personnel, moving cranes, and shifting concrete slabs.
• Commercial UWB Rescue Radars (e.g., NASA FINDER, LEADER SCAN): Cost between ₹2.2 Lakh and ₹65 Lakh+ per unit, limiting deployment to elite national battalions rather than local first responders.
• Zero Infrastructure: Collapsed structures lack grid power, GPS, and cellular/Wi-Fi coverage.
vitalResque brings active machinery-noise cancellation and involuntary vital-sign detection down to a battery-powered, sub-₹3,000 edge node.

2. Core Technical Innovations

• Dual-Radar Differential Clutter Cancellation: Pairs a downward-facing Probe Radar (penetrating rubble voids) with an upward-facing Reference Radar + 6-Axis IMU isolated by a grounded metallic RF shield plate. An Adaptive Least Mean Squares (LMS) Filter continuously subtracts surface machinery motion and chassis shake from the subsurface signal.
• Cardiopulmonary Frequency Locking (Sliding-Window FFT): Processes the cleaned signal through a Hamming-windowed 128-point sliding FFT (12.8s window updated every 1.0s), isolating strictly the human respiratory band (0.15–0.45 Hz / 9–27 BPM) and cardiac harmonics to verify life with a real-time confidence score (0–99%).
• Gloved-Hand Rapid Sector Workflow: Engineered for low-visibility, high-stress field use with a single tactile pushbutton triggering a deterministic 30-second locked scan and an unambiguous Go/No-Go OLED + LED alert.
• Off-Grid Telemetry Ready: Partitioned across both ESP32 cores to support infrastructure-free ESP-NOW / LoRa peer-to-peer alert relaying to a surface command unit.

3. System Architecture & Hardware Mapping


Subsystem	Component	Interface	Role in System
Microcontroller
	ESP32-WROOM-32 (Dual-Core, 240 MHz)	—	Runs FreeRTOS 10 Hz DSP (Core 1) & Rescuer UI/Comms (Core 0)
Subsurface Sensor
	Probe Radar (24 GHz FMCW / Simulated)	Hardware UART1 / ADC	Captures micro-Doppler chest wall motion through rubble voids
Interference Reference
	Reference Radar + RF Shield Plate	Hardware UART2 / ADC	Captures surface machinery & rescuer movement for cancellation
Chassis Motion Sensor
	MPU6050 (6-Axis Accelerometer + Gyro)	I2C (GPIO 21/22)	Detects physical probe vibration and settling rubble tilt
Rescuer Interface
	0.96" SSD1306 OLED + Button + Alert LED	I2C + GPIO (GPIO 26/27)	Single-button 30s scan trigger with live confidence & BPM readout
Off-Grid Comms
	ESP-NOW / SX1278 LoRa Module	Wireless / SPI	Relays survivor depth & confidence packets without cellular/Wi-Fi

3. System Architecture & Hardware MappingExport to Sheets

4. Dual-Core FreeRTOS Firmware Design

The firmware separates deterministic signal processing from user interface and networking tasks using FreeRTOS Mutexes (xSemaphoreCreateMutex):
• Core 1 — TaskRadarDSP (High Priority, Deterministic 10 Hz Loop):
	• Samples Probe Radar, Reference Radar, and IMU signals at exact intervals via vTaskDelayUntil().
	• Executes a 4-tap Adaptive LMS Filter (w[n+1] = w[n] + μ * e[n] * x[n]) to cancel ambient rescue-site clutter in real time.
	• Maintains a 128-sample sliding circular buffer (12.8s) and computes a 128-point FFT every 1.0 second to extract breathing rate (BPM) and SNR confidence.
• Core 0 — TaskRescuerUI (Normal Priority, 4 Hz Refresh):
	• Manages the debounced 30-second sector countdown timer, drives the LIFE DETECTED alert LED, and renders status, breathing rate, and a dynamic confidence bar (0–100%) on the OLED.

5. Wokwi Simulation & Verification

Validated in real time using Wokwi (diagram.json + sketch.ino) by injecting synthetic physiological chest waves (0.25 Hz breathing + 1.2 Hz cardiac harmonic) alongside severe site interference (1.7 Hz / 2.9 Hz machinery + 2.3 Hz rubble shake):

Test Case	Victim Input	Machinery & Shake Input	System Output	Status
1. Quiet Rubble Baseline
	0%	0%	NO VITAL LOCK (0% confidence)	Verified
2. Heavy Chaos, No Victim
	0%	100% (Max)	NO VITAL LOCK (< 25% confidence, zero false alarm)	Verified
3. Trapped Victim Amid Chaos
	70%	100% (Max)	LIFE DETECTED! 14.1 BPM (> 75% confidence in ~10s)	Verified
4. Sector Scan Reset
	70%	50%	Resets countdown cleanly to 30s without DSP jitter	Verified

5. Wokwi Simulation & VerificationExport to Sheets

Required Libraries

• Adafruit SSD1306
• Adafruit GFX Library
• arduinoFFT

6. Repository Structure

Show Code
Download diagram SVG
