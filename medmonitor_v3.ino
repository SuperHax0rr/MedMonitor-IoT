#include <Wire.h>
#include <Adafruit_BMP280.h>
#include "MAX30105.h"
#include "spo2_algorithm.h"
#include <math.h>

static const int SDA_PIN = 21;
static const int SCL_PIN = 22;
static const int ECG_PIN = 34;
static const int ECG_LO_PLUS_PIN = 26;
static const int ECG_LO_MINUS_PIN = 27;
static const int NTC_PIN = 35;

#define NTC_ON_TOP true

static const float R_FIXED = 10000.0f;
static const float R_NTC_25 = 10000.0f;
static const float NTC_BETA = 3950.0f; 
static const float ADC_SUPPLY_MV = 3300.0f;

Adafruit_BMP280 bmp;
MAX30105 maxSensor;
bool bmpOK = false;
bool maxOK = false;

static const uint32_t ECG_PERIOD_US = 8000; // 125 Hz
static const int ECG_FILTER_SIZE = 3;

int ecgFilter[ECG_FILTER_SIZE] = {0};
int ecgFilterIndex = 0;
long ecgFilterSum = 0;
uint32_t nextEcgSampleUs = 0;
bool previousLeadOff = true;

static const int32_t SPO2_BUFFER_SIZE = 100;

uint32_t irBuffer[SPO2_BUFFER_SIZE];
uint32_t redBuffer[SPO2_BUFFER_SIZE];

int spo2BufferCount = 0;
int samplesSinceCalculation = 0;

int32_t spo2Value = 0;
int32_t rawHeartRate = 0;
int8_t spo2Valid = 0;
int8_t heartRateValid = 0;
uint32_t latestIR = 0;
uint32_t latestRed = 0;

bool fingerPresent = false;

static const uint32_t FINGER_THRESHOLD = 50000;

static const int HR_FS = 25;
static const int HR_BUF_SIZE = 200;    
static const int HR_MIN_SAMPLES = 125;  
static const int HR_SKIP_SAMPLES = 50;   
static const int HR_LAG_MIN = 8;        
static const int HR_LAG_MAX = 37;        
static const int HR_HISTORY_SIZE = 5;
static const int HR_START = 60;        
static const int HR_SLEW = 2;            

float hrBuf[HR_BUF_SIZE];
int hrBufCount = 0;
int hrSkipped = 0;
int hrSinceCalc = 0;
int hrFailures = 0;

int hrHistory[HR_HISTORY_SIZE] = {0};
int hrHistoryCount = 0;
int hrHistoryIndex = 0;
int displayedHeartRate = 0;
int heartRateStatus = 0;  

unsigned long lastDataOutputMs = 0;

float readNTC(float &millivolts, float &resistance) {
  const int sampleCount = 32;
  uint32_t total = 0;

  for (int i = 0; i < sampleCount; i++) {
    total += analogReadMilliVolts(NTC_PIN);
    delayMicroseconds(150);
  }

  millivolts = total / (float)sampleCount;

  if (millivolts <= 20.0f ||
      millivolts >= ADC_SUPPLY_MV - 20.0f) {
    resistance = NAN;
    return NAN;
  }

  if (NTC_ON_TOP) {
    resistance = R_FIXED * (ADC_SUPPLY_MV - millivolts) / millivolts;
  } else {
    resistance = R_FIXED * millivolts / (ADC_SUPPLY_MV - millivolts);
  }

  if (!isfinite(resistance) || resistance <= 0.0f) {
    return NAN;
  }

  const float referenceKelvin = 298.15f;
  float inverseTemperature =
      (1.0f / referenceKelvin) +
      (log(resistance / R_NTC_25) / NTC_BETA);

  return (1.0f / inverseTemperature) - 273.15f;
}

void resetHeartRate() {
  hrBufCount = 0;
  hrSkipped = 0;
  hrSinceCalc = 0;
  hrFailures = 0;
  hrHistoryCount = 0;
  hrHistoryIndex = 0;
  displayedHeartRate = 0;
  heartRateStatus = 0;
}

int estimateHeartRate() {
  static float x[HR_BUF_SIZE];
  const int n = hrBufCount;

  for (int i = 0; i < n; i++) {
    int from = max(0, i - 12);
    int to = min(n - 1, i + 12);
    float sum = 0;
    for (int j = from; j <= to; j++) sum += hrBuf[j];
    x[i] = hrBuf[i] - sum / (to - from + 1);
  }

  float previous = x[0];
  for (int i = 1; i < n - 1; i++) {
    float current = x[i];
    x[i] = (previous + current + x[i + 1]) / 3.0f;
    previous = current;
  }

  float r[HR_LAG_MAX + 2];
  for (int lag = HR_LAG_MIN - 1; lag <= HR_LAG_MAX + 1; lag++) {
    float ab = 0, aa = 0, bb = 0;
    for (int i = 0; i + lag < n; i++) {
      ab += x[i] * x[i + lag];
      aa += x[i] * x[i];
      bb += x[i + lag] * x[i + lag];
    }
    r[lag] = (aa > 0 && bb > 0) ? ab / sqrtf(aa * bb) : 0;
  }

  float best = 0;
  for (int lag = HR_LAG_MIN; lag <= HR_LAG_MAX; lag++) {
    if (r[lag] > r[lag - 1] && r[lag] >= r[lag + 1] && r[lag] > best) {
      best = r[lag];
    }
  }
  if (best < 0.5f) return 0;   // too noisy, finger moving

  for (int lag = HR_LAG_MIN; lag <= HR_LAG_MAX; lag++) {
    if (r[lag] > r[lag - 1] && r[lag] >= r[lag + 1] && r[lag] >= 0.85f * best) {
      float curve = r[lag - 1] - 2 * r[lag] + r[lag + 1];
      float offset = (curve != 0) ? 0.5f * (r[lag - 1] - r[lag + 1]) / curve : 0;
      return (int)lroundf(60.0f * HR_FS / (lag + offset));
    }
  }
  return 0;
}

int medianOfHistory() {
  int sorted[HR_HISTORY_SIZE];
  for (int i = 0; i < hrHistoryCount; i++) sorted[i] = hrHistory[i];

  for (int i = 0; i < hrHistoryCount - 1; i++) {
    for (int j = i + 1; j < hrHistoryCount; j++) {
      if (sorted[j] < sorted[i]) {
        int temp = sorted[i];
        sorted[i] = sorted[j];
        sorted[j] = temp;
      }
    }
  }
  return sorted[hrHistoryCount / 2];
}

void updateHeartRate(uint32_t ir) {
  if (hrSkipped < HR_SKIP_SAMPLES) {
    hrSkipped++;
    return;
  }

  if (hrBufCount < HR_BUF_SIZE) {
    hrBuf[hrBufCount++] = ir;
  } else {
    memmove(hrBuf, hrBuf + 1, (HR_BUF_SIZE - 1) * sizeof(float));
    hrBuf[HR_BUF_SIZE - 1] = ir;
  }

  if (++hrSinceCalc < HR_FS || hrBufCount < HR_MIN_SAMPLES) return;
  hrSinceCalc = 0;   // recalculate once per second

  int bpm = estimateHeartRate();
  if (bpm == 0) {
    if (++hrFailures >= 5) {   // signal lost for 5 s
      hrHistoryCount = 0;
      hrHistoryIndex = 0;
      displayedHeartRate = 0;
      heartRateStatus = 0;
    }
    return;
  }
  hrFailures = 0;

  hrHistory[hrHistoryIndex] = bpm;
  hrHistoryIndex = (hrHistoryIndex + 1) % HR_HISTORY_SIZE;
  if (hrHistoryCount < HR_HISTORY_SIZE) hrHistoryCount++;

  int target = medianOfHistory();
  if (displayedHeartRate == 0) displayedHeartRate = min(HR_START, target);
  displayedHeartRate += constrain(target - displayedHeartRate, -HR_SLEW, HR_SLEW);
  heartRateStatus = (abs(target - displayedHeartRate) <= 3) ? 1 : 2;
}

void serviceMAX30102() {
  if (!maxOK) {
    return;
  }

  maxSensor.check();

  while (maxSensor.available()) {
    uint32_t red = maxSensor.getFIFORed();
    uint32_t ir = maxSensor.getFIFOIR();
    maxSensor.nextSample();

    latestRed = red;
    latestIR = ir;
    fingerPresent = (latestIR > FINGER_THRESHOLD);

    if (!fingerPresent) {
      spo2BufferCount = 0;
      samplesSinceCalculation = 0;
      spo2Valid = 0;
      resetHeartRate();
      continue;
    }

    updateHeartRate(ir);

    if (spo2BufferCount < SPO2_BUFFER_SIZE) {
      redBuffer[spo2BufferCount] = red;
      irBuffer[spo2BufferCount] = ir;
      spo2BufferCount++;

      if (spo2BufferCount == SPO2_BUFFER_SIZE) {
        maxim_heart_rate_and_oxygen_saturation(
          irBuffer, SPO2_BUFFER_SIZE, redBuffer,
          &spo2Value, &spo2Valid,
          &rawHeartRate, &heartRateValid
        );
      }
    } else {
      memmove(irBuffer, irBuffer + 1,
              (SPO2_BUFFER_SIZE - 1) * sizeof(uint32_t));
      memmove(redBuffer, redBuffer + 1,
              (SPO2_BUFFER_SIZE - 1) * sizeof(uint32_t));

      irBuffer[SPO2_BUFFER_SIZE - 1] = ir;
      redBuffer[SPO2_BUFFER_SIZE - 1] = red;

      samplesSinceCalculation++;

      if (samplesSinceCalculation >= 25) {
        samplesSinceCalculation = 0;

        maxim_heart_rate_and_oxygen_saturation(
          irBuffer, SPO2_BUFFER_SIZE, redBuffer,
          &spo2Value, &spo2Valid,
          &rawHeartRate, &heartRateValid
        );
      }
    }
  }
}

// ---------------- ECG SERVICE ----------------
void serviceECG() {
  uint32_t nowUs = micros();

  if ((int32_t)(nowUs - nextEcgSampleUs) < 0) {
    return;
  }

  nextEcgSampleUs = nowUs + ECG_PERIOD_US;

  bool leadOff =
      (digitalRead(ECG_LO_PLUS_PIN) == HIGH) ||
      (digitalRead(ECG_LO_MINUS_PIN) == HIGH);

  if (leadOff) {
    if (!previousLeadOff) {
      Serial.println("ECG,LEADOFF");
    }
    previousLeadOff = true;
    return;
  }

  previousLeadOff = false;

  int rawECG = analogRead(ECG_PIN);

  ecgFilterSum -= ecgFilter[ecgFilterIndex];
  ecgFilter[ecgFilterIndex] = rawECG;
  ecgFilterSum += rawECG;
  ecgFilterIndex = (ecgFilterIndex + 1) % ECG_FILTER_SIZE;

  int filteredECG = ecgFilterSum / ECG_FILTER_SIZE;

  Serial.print("ECG,");
  Serial.println(filteredECG);
}

void initializeBMP280() {
  bmpOK = bmp.begin(0x76);

  if (!bmpOK) {
    delay(30);
    bmpOK = bmp.begin(0x77);
  }

  if (bmpOK) {
    bmp.setSampling(
      Adafruit_BMP280::MODE_NORMAL,
      Adafruit_BMP280::SAMPLING_X2,
      Adafruit_BMP280::SAMPLING_X16,
      Adafruit_BMP280::FILTER_X16,
      Adafruit_BMP280::STANDBY_MS_500
    );
  }

  Serial.println(bmpOK ? "#BMP280:OK" : "#BMP280:NOT_FOUND");
}

void initializeMAX30102() {
  maxOK = maxSensor.begin(Wire, I2C_SPEED_STANDARD);

  if (maxOK) {
    maxSensor.setup(60, 4, 2, 100, 411, 4096);
    maxSensor.setPulseAmplitudeRed(0x3F);
    maxSensor.setPulseAmplitudeIR(0x3F);
    maxSensor.setPulseAmplitudeGreen(0);
  }

  Serial.println(maxOK ? "#MAX30102:OK" : "#MAX30102:NOT_FOUND");
}

void setup() {
  Serial.begin(115200);
  delay(800);

  analogReadResolution(12);
  analogSetPinAttenuation(ECG_PIN, ADC_11db);
  analogSetPinAttenuation(NTC_PIN, ADC_11db);

  pinMode(ECG_LO_PLUS_PIN, INPUT);
  pinMode(ECG_LO_MINUS_PIN, INPUT);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  Serial.println("#MEDMONITOR_START");

  initializeBMP280();

  initializeMAX30102();

  for (int i = 0; i < ECG_FILTER_SIZE; i++) {
    ecgFilter[i] = analogRead(ECG_PIN);
    ecgFilterSum += ecgFilter[i];
  }

  nextEcgSampleUs = micros();

  Serial.println(
    "#FORMAT:DATA,ntc_mV,ntc_ohms,ntc_C,bmp_C,pressure_hPa,IR,RED,finger,HR,HR_valid,SpO2,SpO2_valid"
  );
}

void loop() {
  serviceMAX30102();

  serviceECG();

  if (millis() - lastDataOutputMs >= 1000) {
    lastDataOutputMs = millis();

    float ntcMv = NAN;
    float ntcOhms = NAN;
    float ntcC = readNTC(ntcMv, ntcOhms);
    float bmpC = NAN;
    float pressureHpa = NAN;

    if (bmpOK) {
      bmpC = bmp.readTemperature();
      pressureHpa = bmp.readPressure() / 100.0f;

      if (!isfinite(bmpC) || !isfinite(pressureHpa) ||
          bmpC < -40.0f || bmpC > 85.0f ||
          pressureHpa < 300.0f || pressureHpa > 1100.0f) {
        bmpC = NAN;
        pressureHpa = NAN;
      }
    }

    Serial.print("DATA,");
    Serial.print(isfinite(ntcMv) ? ntcMv : -999.0f, 1); Serial.print(",");
    Serial.print(isfinite(ntcOhms) ? ntcOhms : -999.0f, 1); Serial.print(",");
    Serial.print(isfinite(ntcC) ? ntcC : -999.0f, 2); Serial.print(",");
    Serial.print(isfinite(bmpC) ? bmpC : -999.0f, 2); Serial.print(",");
    Serial.print(isfinite(pressureHpa) ? pressureHpa : -999.0f, 2); Serial.print(",");
    Serial.print(latestIR); Serial.print(",");
    Serial.print(latestRed); Serial.print(",");
    Serial.print(fingerPresent ? 1 : 0); Serial.print(",");
    Serial.print(displayedHeartRate); Serial.print(",");
    Serial.print(fingerPresent ? heartRateStatus : 0); Serial.print(",");
    Serial.print(spo2Value); Serial.print(",");
    Serial.println((fingerPresent && spo2Valid) ? 1 : 0);
  }
}
