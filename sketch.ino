#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <arduinoFFT.h>

// Hardware Pin Definitions
#define PIN_BREATH_POT     34  // Simulated Victim Breathing Signal (0.25 Hz = 15 BPM)
#define PIN_MACHINERY_POT  35  // Simulated Surface Excavator/Machinery Clutter
#define PIN_SHAKE_POT      32  // Simulated Chassis Shake / IMU Disturbance
#define PIN_SCAN_BTN       27  // Rugged One-Button 30s Scan Trigger
#define PIN_ALERT_LED      26  // Life Confirmed Indicator

// DSP & Sliding FFT Configuration
#define SAMPLE_RATE_HZ     10.0   // 10 Hz sampling -> 128 samples = 12.8s sliding window
#define FFT_SAMPLES        128    // Power of 2 for fast FFT
#define LMS_TAPS           4      // Adaptive filter taps for clutter cancellation
#define LMS_MU             0.05   // Adaptive step size

Adafruit_SSD1306 display(128, 64, &Wire, -1);
ArduinoFFT<double> FFT = ArduinoFFT<double>();

// Shared Telemetry Protected by Mutex
SemaphoreHandle_t dataMutex;
struct RescueTelemetry {
  float rawProbeSignal;
  float referenceNoise;
  float cleanedSignal;
  float detectedBPM;
  float confidencePct;
  bool lifeConfirmed;
  bool scanActive;
  int scanSecondsLeft;
} telemetry = {0, 0, 0, 0, 0, false, true, 30};

// Sliding Circular Buffer for FFT
double vReal[FFT_SAMPLES];
double vImag[FFT_SAMPLES];
double signalWindow[FFT_SAMPLES];

// Adaptive LMS Filter Weights (Cancels Reference Radar + Chassis Shake)
float lmsWeights[LMS_TAPS] = {0.5, 0.2, 0.1, 0.05};
float refHistory[LMS_TAPS] = {0};

// =========================================================================
// CORE 1 TASK: Deterministic 10Hz Dual-Radar Sampling + LMS + Sliding FFT
// =========================================================================
void TaskRadarDSP(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(100); // 10 Hz (100 ms period)
  uint32_t sampleTick = 0;

  for (;;) {
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
    float t = sampleTick * 0.1f;

    // 1. Read Simulated Physical Inputs (Potentiometers)
    float breathAmp   = analogRead(PIN_BREATH_POT) / 4095.0f;     // 0.0 to 1.0
    float machineAmp  = analogRead(PIN_MACHINERY_POT) / 4095.0f;  // 0.0 to 1.0
    float shakeAmp    = analogRead(PIN_SHAKE_POT) / 4095.0f;      // 0.0 to 1.0

    // 2. Synthesize Real-World Signals:
    // Victim breathing at 0.25 Hz (15 Breaths/Min) + subtle 1.2 Hz heartbeat harmonic
    float victimChest = breathAmp * (1.2f * sin(2.0f * PI * 0.25f * t) + 0.25f * sin(2.0f * PI * 1.2f * t));

    // Heavy rescue excavator vibration (1.7 Hz + 2.9 Hz broadband interference)
    float machineryClutter = machineAmp * (2.5f * sin(2.0f * PI * 1.7f * t) + 1.4f * cos(2.0f * PI * 2.9f * t));
    float chassisShake     = shakeAmp * (1.8f * sin(2.0f * PI * 2.3f * t));

    // Probe Radar (Downward) sees Victim + Machinery Clutter + Chassis Shake
    float probeRadarRaw = victimChest + 0.85f * machineryClutter + 0.75f * chassisShake;

    // Reference Radar (Upward) + IMU sees Machinery Clutter + Chassis Shake ONLY
    float referenceCombined = machineryClutter + chassisShake;

    // 3. Adaptive LMS Differential Clutter Cancellation
    for (int i = LMS_TAPS - 1; i > 0; i--) {
      refHistory[i] = refHistory[i - 1];
    }
    refHistory[0] = referenceCombined;

    float estimatedClutter = 0.0f;
    for (int i = 0; i < LMS_TAPS; i++) {
      estimatedClutter += lmsWeights[i] * refHistory[i];
    }

    // Subtract estimated clutter from Probe Radar
    float cleaned = probeRadarRaw - estimatedClutter;

    // Update LMS filter weights in real time
    for (int i = 0; i < LMS_TAPS; i++) {
      lmsWeights[i] += LMS_MU * cleaned * refHistory[i];
    }

    // 4. Push cleaned sample into Sliding Window Buffer
    for (int i = 0; i < FFT_SAMPLES - 1; i++) {
      signalWindow[i] = signalWindow[i + 1];
    }
    signalWindow[FFT_SAMPLES - 1] = cleaned;

    // 5. Run Sliding 128-Point FFT every 1.0 second (every 10 samples)
    float peakFreq = 0.0f;
    float confidence = 0.0f;
    bool confirmed = false;

    if (sampleTick % 10 == 0 && sampleTick >= 30) {
      for (int i = 0; i < FFT_SAMPLES; i++) {
        vReal[i] = signalWindow[i];
        vImag[i] = 0.0;
      }

      FFT.windowing(vReal, FFT_SAMPLES, FFT_WIN_TYP_HAMMING, FFT_FORWARD);
      FFT.compute(vReal, vImag, FFT_SAMPLES, FFT_FORWARD);
      FFT.complexToMagnitude(vReal, vImag, FFT_SAMPLES);

      // Search strictly inside Human Respiratory Band: 0.15 Hz to 0.45 Hz (9 - 27 BPM)
      // Bin resolution = 10 Hz / 128 = 0.078125 Hz per bin -> Bins 2 to 6
      double maxRespMag = 0.0;
      int bestBin = 2;
      double totalBandEnergy = 0.001;

      for (int bin = 1; bin < FFT_SAMPLES / 2; bin++) {
        totalBandEnergy += vReal[bin];
        if (bin >= 2 && bin <= 6) {
          if (vReal[bin] > maxRespMag) {
            maxRespMag = vReal[bin];
            bestBin = bin;
          }
        }
      }

      peakFreq = bestBin * (SAMPLE_RATE_HZ / FFT_SAMPLES);
      // Calculate confidence based on respiratory peak prominence & amplitude
      float snrRatio = (maxRespMag / totalBandEnergy) * 100.0f;
      if (maxRespMag > 8.0) {
        confidence = constrain(snrRatio * 2.2f, 0.0f, 99.0f);
      } else {
        confidence = constrain(maxRespMag * 3.0f, 0.0f, 35.0f);
      }
      confirmed = (confidence >= 65.0f);
    }

    // 6. Update Shared Telemetry Struct Safely
    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      telemetry.rawProbeSignal = probeRadarRaw;
      telemetry.referenceNoise = referenceCombined;
      telemetry.cleanedSignal  = cleaned;
      if (sampleTick % 10 == 0 && sampleTick >= 30) {
        telemetry.detectedBPM   = peakFreq * 60.0f;
        telemetry.confidencePct = confidence;
        telemetry.lifeConfirmed = confirmed;
      }
      xSemaphoreGive(dataMutex);
    }

    // Print Plotter-Friendly Stream to Serial Monitor
    Serial.printf("RawProbe:%.2f,RefNoise:%.2f,CleanedVital:%.2f\n",
                  probeRadarRaw, referenceCombined, cleaned);

    sampleTick++;
  }
}

// =========================================================================
// CORE 0 TASK: Rescuer OLED UI, 30s Scan Timer & Go/No-Go Alert Control
// =========================================================================
void TaskRescuerUI(void *pvParameters) {
  unsigned long scanStartMillis = millis();
  bool isScanning = true;

  for (;;) {
    // Check Rugged Scan Pushbutton (Active LOW)
    if (digitalRead(PIN_SCAN_BTN) == LOW) {
      isScanning = true;
      scanStartMillis = millis();
    }

    int elapsedSec = (millis() - scanStartMillis) / 1000;
    int remainingSec = max(0, 30 - elapsedSec);
    if (remainingSec == 0) isScanning = false;

    RescueTelemetry localCopy;
    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
      telemetry.scanActive = isScanning;
      telemetry.scanSecondsLeft = remainingSec;
      localCopy = telemetry;
      xSemaphoreGive(dataMutex);
    }

    // Drive Alert LED
    digitalWrite(PIN_ALERT_LED, localCopy.lifeConfirmed ? HIGH : LOW);

    // Render High-Contrast OLED Display
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 0);

    if (localCopy.scanActive) {
      display.printf("SCANNING... [%02ds]", localCopy.scanSecondsLeft);
    } else {
      display.print("SCAN LOCKED [BTN=RST]");
    }

    display.drawLine(0, 10, 128, 10, SSD1306_WHITE);

    display.setCursor(0, 16);
    if (localCopy.lifeConfirmed) {
      display.setTextSize(1);
      display.println("STATUS: LIFE DETECTED!");
      display.setCursor(0, 28);
      display.printf("BREATH: %.1f BPM", localCopy.detectedBPM);
    } else {
      display.println("STATUS: NO VITAL LOCK");
      display.setCursor(0, 28);
      display.println("CLUTTER FILTERED: OK");
    }

    // Confidence Bar
    display.setCursor(0, 42);
    display.printf("CONFIDENCE: %.0f%%", localCopy.confidencePct);
    display.drawRect(0, 53, 128, 10, SSD1306_WHITE);
    int barWidth = map((int)localCopy.confidencePct, 0, 100, 0, 124);
    display.fillRect(2, 55, barWidth, 6, SSD1306_WHITE);

    display.display();
    vTaskDelay(pdMS_TO_TICKS(250)); // Refresh OLED at 4 Hz
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_SCAN_BTN, INPUT_PULLUP);
  pinMode(PIN_ALERT_LED, OUTPUT);

  Wire.begin(21, 22);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED Init Failed");
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(10, 25);
  display.println("DUAL-RADAR RESCUE");
  display.display();
  delay(1000);

  dataMutex = xSemaphoreCreateMutex();

  // Pin DSP to Core 1 (High Priority) and UI/Comms to Core 0
  xTaskCreatePinnedToCore(TaskRadarDSP, "RadarDSP", 8192, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(TaskRescuerUI, "RescuerUI", 4096, NULL, 1, NULL, 0);
}

void loop() {
  vTaskDelete(NULL); // FreeRTOS tasks handle everything
}
