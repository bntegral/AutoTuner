#include <WiFi.h>
#include <WebServer.h>
#include <driver/i2s.h>
#include <arduinoFFT.h>
#include <driver/adc.h>
#include <AccelStepper.h>

const char* ssid = "AutoTuner";
const char* password = "12345678";

WebServer server(80);

#define MOTOR_INTERFACE_TYPE 1
#define STEP_PIN 14
#define DIR_PIN 12
#define STEPS_PER_REVOLUTION 200

float motorSpeed = 1500.0;
AccelStepper stepper(MOTOR_INTERFACE_TYPE, STEP_PIN, DIR_PIN);

bool motorActive = false;
float targetMotorSteps = 0;
const float motorDeadZone = 5.0;

#define STEP_DELAY 1200
#define PULSE_MULTIPLIER 3
#define HOLD_DELAY 5000
#define HOLD_CURRENT_PERCENT 70

#define I2S_WS 25
#define I2S_SD 33
#define I2S_SCK 32
#define I2S_PORT I2S_NUM_0

#define SAMPLE_RATE 16384
#define SAMPLES 2048
#define TOGGLE_PIN 15

const int BATTERY_PIN = 35;
const float R_DIV = 3.0;
const float VREF = 3.3;
const int ADC_RESOLUTION = 4095;
const float BATTERY_MAX = 9.3;
const float BATTERY_MIN = 6.0;
float batteryCharge = 0.0;

int32_t i2sBuffer[SAMPLES];
float vReal[SAMPLES];
float vImag[SAMPLES];

ArduinoFFT<float> FFT = ArduinoFFT<float>(vReal, vImag, SAMPLES, SAMPLE_RATE);

struct StringData {
  String name;
  float targetFrequency;
  String note;
  float coefficient;
};

StringData guitarStrings[6] = {
  {"1-я струна", 329.6, "E4", 12.0},
  {"2-я струна", 246.9, "B3", 13.6},
  {"3-я струна", 196.0, "G3", 13.6},
  {"4-я струна", 146.8, "D3", 15.0},
  {"5-я струна", 110.0, "A2", 10.7},
  {"6-я струна", 82.4, "E2", 9.4}
};

int selectedString = -1;
float currentFrequency = 0.0;

float previousFrequencies[7] = {0};
float previousAmplitudes[7] = {0};
int freqIndex = 0;
int ampIndex = 0;
float stableFrequency = 0.0;
float stableAmplitude = 0.0;
unsigned long lastStableDetection = 0;
bool signalValid = false;

bool sleepMode = false;
bool pendingSleepTransition = false;
unsigned long sleepTransitionStart = 0;
const unsigned long sleepTransitionDelay = 2000;
unsigned long lastToggleCheck = 0;
const unsigned long toggleCheckInterval = 50;

bool i2sInitialized = false;
bool adcInitialized = false;

const char* tuner_html = R"rawliteral(
<!DOCTYPE html>
<html lang="ru">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>AutoTuner</title>
  <style>
    :root{
      --bg:#0a0f1a; --fg:#ffffff; --muted:#a0a0a0; --line:#1a2a3a;
      --accent:#20B2AA; --neon:#20B2AA; --warn:#ffaa00; --bad:#ff3333;
      --card:#111827; --btn-bg:#0f141a; --btn-active:#1a2a3a;
      --sleep-bg:#1a1a2a; --sleep-fg:#888888;
      --transition-bg:#2a2a1a; --transition-fg:#ffaa00;
      --motor-active:#ff3333;
    }
    *{
      box-sizing:border-box;
    }
    body{
      margin:0; padding:24px;
      background:var(--bg); color:var(--fg);
      font:16px/1.45 system-ui,-apple-system,Segoe UI,Roboto,Ubuntu,Cantarell,Arial,sans-serif;
    }
    .container{
      max-width:560px; margin:0 auto;
    }
    header{
      margin-bottom:20px; padding:12px 0;
      border-bottom:1px solid var(--line);
    }
    header h1{
      margin:0 0 4px 0; font-size:20px; font-weight:600; color:var(--fg);
    }
    header p{
      margin:0; color:var(--muted); font-size:14px;
    }
    .device-status {
      padding:12px 16px;
      margin-bottom:20px;
      border-radius:8px;
      font-size:14px;
      background:var(--card);
      border:1px solid var(--line);
      display:flex;
      align-items:center;
      gap:10px;
    }
    .device-status.active {
      background:#0f1a0f;
      border-color:#20B2AA;
      color:#20B2AA;
    }
    .device-status.sleep {
      background:#1a1a2a;
      border-color:#555555;
      color:#888888;
    }
    .device-status.transition {
      background:var(--transition-bg);
      border-color:var(--warn);
      color:var(--warn);
    }
    .device-status.motor-active {
      background:#1a0f0f;
      border-color:var(--motor-active);
      color:var(--motor-active);
      animation: pulse 1s infinite;
    }
    .status-indicator {
      width:10px;
      height:10px;
      border-radius:50%;
      display:inline-block;
    }
    .status-indicator.active {
      background:#20B2AA;
      box-shadow:0 0 8px #20B2AA;
    }
    .status-indicator.sleep {
      background:#555555;
    }
    .status-indicator.transition {
      background:#ffaa00;
      box-shadow:0 0 8px #ffaa00;
    }
    .status-indicator.motor-active {
      background:#ff3333;
      box-shadow:0 0 8px #ff3333;
    }
    .grid{
      display:grid; gap:10px; grid-template-columns:1fr 1fr 1fr; margin:18px 0 20px;
    }
    @media (max-width:480px){ 
      .grid{
        grid-template-columns:1fr 1fr;
      }
    }
    button.string{
      appearance:none; border:1px solid var(--line); background:var(--btn-bg);
      padding:12px; border-radius:10px; text-align:left; cursor:pointer;
      transition:all 0.3s ease; color:var(--fg);
    }
    button.string:focus{
      outline:2px solid var(--neon); outline-offset:2px;
    }
    button.string:hover{
      border-color:var(--neon);
    }
    button.string.active{
      background:var(--btn-active); border-color:var(--neon);
    }
    .string .note{
      font-weight:600; color:#ffffff; font-size:18px;
    }
    .string small{
      display:block; color:var(--muted); font-size:12px; margin-top:4px;
    }
    .card{
      border:1px solid var(--line); border-radius:12px; padding:20px; 
      background:var(--card); text-align:center;
    }
    .status{
      font-size:14px; color:var(--muted);
    }
    .cur-note{
      font-size:24px; font-weight:600; margin-top:10px; color:#ffffff;
    }
    .cur-freq{
      font-size:48px; letter-spacing:1px; margin:10px 0; font-weight:bold;
      color:var(--fg); transition:color 0.3s ease;
    }
    .target{
      font-size:14px; color:var(--muted); margin-bottom:10px;
    }
    .hint{
      margin-top:15px; font-size:16px; font-weight:500;
    }
    .ok{
      color:var(--neon) !important;
    }
    .warn{
      color:var(--warn);
    }
    .bad{
      color:var(--bad);
    }
    .tuned{
      animation: pulse 1.5s infinite;
    }
    @keyframes pulse {
      0% { opacity: 1; }
      50% { opacity: 0.7; }
      100% { opacity: 1; }
    }
    .sleep-message {
      text-align:center;
      padding:40px 20px;
      color:var(--muted);
    }
  </style>
</head>
<body>
  <div class="container">
    <header>
      <h1>AutoTuner</h1>
      <p id="headerDescription">Выберите струну для настройки</p>
    </header>

    <div class="device-status" id="deviceStatus">
      <span class="status-indicator active" id="statusIndicator"></span>
      <span id="statusText">Устройство активно</span>
    </div>

    <div id="tunerContent">
      <div class="grid" id="strings"></div>

      <div class="card">
        <div class="status" id="status">Струна не выбрана</div>
        <div class="cur-note" id="currentNote">—</div>
        <div class="cur-freq" id="currentFrequency">—</div>
        <div class="target" id="targetFrequency">Целевая частота: —</div>
        <div class="hint" id="tuningStatus"></div>
      </div>
    </div>

    <div id="sleepContent" style="display:none;">
      <div class="sleep-message">
        <h2>Устройство в спящем режиме</h2>
        <p>Переключите тумблер для активации</p>
      </div>
    </div>
  </div>

  <script>
    const STRINGS = [
      {note:'E4', name:'1-я струна', hz:329.63},
      {note:'B3', name:'2-я струна', hz:246.94},
      {note:'G3', name:'3-я струна', hz:196.00},
      {note:'D3', name:'4-я струна', hz:146.83},
      {note:'A2', name:'5-я струна', hz:110.00},
      {note:'E2', name:'6-я струна', hz:82.41}
    ];
    
    const $grid = document.getElementById('strings');
    const $status = document.getElementById('status');
    const $note = document.getElementById('currentNote');
    const $freq = document.getElementById('currentFrequency');
    const $target = document.getElementById('targetFrequency');
    const $hint = document.getElementById('tuningStatus');
    const $deviceStatus = document.getElementById('deviceStatus');
    const $statusText = document.getElementById('statusText');
    const $statusIndicator = document.getElementById('statusIndicator');
    const $tunerContent = document.getElementById('tunerContent');
    const $sleepContent = document.getElementById('sleepContent');
    const $headerDescription = document.getElementById('headerDescription');

    let current = -1;
    let timer = null;
    let lastData = {};
    let isSleepMode = false;
    let isTransitioning = false;

    STRINGS.forEach((s, idx) => {
      const btn = document.createElement('button');
      btn.className = 'string';
      btn.innerHTML = `
        <div class="note">${s.note}</div>
        <small>${s.name}</small>
        <small>${s.hz.toFixed(2)} Гц</small>
      `;
      btn.onclick = () => selectString(idx);
      $grid.appendChild(btn);
    });

    function markActive() {
      [...document.querySelectorAll('.string')].forEach((b, i) => 
        b.classList.toggle('active', i === current)
      );
    }

    function updateDeviceStatus(mode, batteryCharge = null, motorActive = false) {
      if (mode === 'sleep') {
        $deviceStatus.className = 'device-status sleep';
        $statusIndicator.className = 'status-indicator sleep';
        $statusText.textContent = 'Спящий режим';
        $headerDescription.style.display = 'none';
        $tunerContent.style.display = 'none';
        $sleepContent.style.display = 'block';
        isSleepMode = true;
        isTransitioning = false;
        
        if (timer) {
          clearInterval(timer);
          timer = null;
        }
      } 
      else if (mode === 'active') {
        if (motorActive) {
          $deviceStatus.className = 'device-status motor-active';
          $statusIndicator.className = 'status-indicator motor-active';
          $statusText.textContent = 'Двигатель активен';
        } else {
          $deviceStatus.className = 'device-status active';
          $statusIndicator.className = 'status-indicator active';
          let statusText = 'Устройство активно';
          if (batteryCharge !== null) {
            statusText += ` (заряд: ${Math.round(batteryCharge)}%)`;
          }
          $statusText.textContent = statusText;
        }
        $headerDescription.style.display = 'block';
        $tunerContent.style.display = 'block';
        $sleepContent.style.display = 'none';
        isSleepMode = false;
        isTransitioning = false;
        
        if (current !== -1 && !timer) {
          timer = setInterval(fetchData, 400);
        }
      } 
      else if (mode === 'transition') {
        $deviceStatus.className = 'device-status transition';
        $statusIndicator.className = 'status-indicator transition';
        $statusText.textContent = 'Переход в спящий режим';
        isSleepMode = false;
        isTransitioning = true;
      }
    }

    function shouldUpdateDOM(newData) {
      const criticalChanges = [
        Math.abs((lastData.currentFrequency || 0) - (newData.currentFrequency || 0)) > 0.5,
        lastData.note !== newData.note,
        lastData.status !== newData.status,
        lastData.tuningStatus !== newData.tuningStatus,
        lastData.sleepMode !== newData.sleepMode,
        lastData.pendingSleep !== newData.pendingSleep,
        Math.abs((lastData.batteryCharge || 0) - (newData.batteryCharge || 0)) > 1
      ];
      
      return criticalChanges.some(change => change);
    }

    function selectString(idx) {
      if (isSleepMode || isTransitioning) return;
      
      current = idx;
      markActive();
      
      fetch(`/selectString?string=${idx}`)
        .then(r => r.json())
        .then(data => {
          updateUI(data);
          if (!data.sleepMode && !data.pendingSleep && data.batteryCharge !== undefined) {
            let statusText = 'Устройство активно';
            if (!data.motorActive) {
              statusText += ` (заряд: ${Math.round(data.batteryCharge)}%)`;
            }
            $statusText.textContent = statusText;
          }
        });
        
      if (timer) clearInterval(timer);
      timer = setInterval(fetchData, 400);
    }

    function fetchData() {
      if (isSleepMode) return;
      
      fetch('/getFrequency')
        .then(r => r.json())
        .then(updateUI)
        .catch(err => {
          console.error('Ошибка получения данных:', err);
          if (!isSleepMode) {
            updateDeviceStatus('sleep');
          }
        });
    }

    function updateUI(data) {
      if (data.sleepMode && !isSleepMode) {
        updateDeviceStatus('sleep');
        return;
      }
      
      if (data.pendingSleep && !isTransitioning) {
        updateDeviceStatus('transition');
      }
      
      if (!data.sleepMode && !data.pendingSleep && isSleepMode) {
        updateDeviceStatus('active', data.batteryCharge, data.motorActive);
      }
      
      if (!isSleepMode && !isTransitioning) {
        if (data.motorActive) {
          updateDeviceStatus('active', null, true);
        } else if (data.batteryCharge !== undefined) {
          updateDeviceStatus('active', data.batteryCharge, false);
        }
      }
      
      if (!shouldUpdateDOM(data) && !isSleepMode && !isTransitioning) {
        return;
      }
      
      lastData = {...data};
      
      if (data.currentFrequency > 0) {
        $freq.textContent = data.currentFrequency.toFixed(2) + ' Гц';
      } else {
        $freq.textContent = '—';
      }
      
      $note.textContent = data.note || '—';
      $target.textContent = 'Целевая частота: ' + (data.targetFrequency || 0).toFixed(2) + ' Гц';
      $status.textContent = data.status || '—';
      $hint.textContent = data.tuningStatus || '';
      
      $freq.classList.remove('ok', 'warn', 'bad', 'tuned');
      if ((data.tuningStatus || '').toLowerCase().includes('настроена')) {
        $freq.classList.add('ok', 'tuned');
      } else if (data.currentFrequency > 0) {
        $freq.classList.add('warn');
      }
    }

    updateDeviceStatus('active');
    
    fetchData();
    
    setInterval(() => {
      if (!isSleepMode && !isTransitioning) {
        fetch('/checkStatus')
          .then(r => r.json())
          .then(data => {
            if (data.sleepMode && !isSleepMode) {
              updateDeviceStatus('sleep');
            }
          })
          .catch(() => {
            if (!isSleepMode) {
              updateDeviceStatus('sleep');
            }
          });
      }
    }, 1000);

    window.addEventListener('beforeunload', () => {
      if (timer) clearInterval(timer);
    });
  </script>
</body>
</html>
)rawliteral";

void initMotor() {
  delay(100);
  
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, HIGH);
  
  stepper.disableOutputs();
  
  Serial.println("Мотор инициализирован");
  Serial.print("Задержка: ");
  Serial.print(STEP_DELAY);
  Serial.println(" мкс");
  Serial.print("Множитель импульса: ");
  Serial.println(PULSE_MULTIPLIER);
}

void makeStep(bool direction) {
  digitalWrite(DIR_PIN, direction ? HIGH : LOW);
  
  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(STEP_DELAY * PULSE_MULTIPLIER);
  digitalWrite(STEP_PIN, LOW);
  delayMicroseconds(STEP_DELAY);
}


void updateMotorControl() {
  static unsigned long lastMotorActivity = 0;
  static bool isHoldingPosition = false;
  
  if (sleepMode || pendingSleepTransition || selectedString < 0 || !signalValid) {
    motorActive = false;
    return;
  }
  
  if (isnan(currentFrequency) || isinf(currentFrequency) || currentFrequency <= 0) {
    return;
  }
  
  float targetFreq = guitarStrings[selectedString].targetFrequency;
  float diff = currentFrequency - targetFreq;
  
  if (fabs(diff) > 100.0) {
    return;
  }
  
  unsigned long currentTime = millis();
  if (motorActive && currentTime - lastMotorActivity > HOLD_DELAY) {
    isHoldingPosition = true;
    motorActive = false;
  }
  
  if (fabs(diff) > 1.5) {
    if (isHoldingPosition) {
      isHoldingPosition = false;
    }
    
    lastMotorActivity = currentTime;
    
    float coefficient = guitarStrings[selectedString].coefficient;
    float angleSteps = coefficient * diff * STEPS_PER_REVOLUTION / 360.0;
    
    float maxAngleSteps = 45.0;
    maxAngleSteps = maxAngleSteps * STEPS_PER_REVOLUTION / 360.0;
    
    if (angleSteps > maxAngleSteps) angleSteps = maxAngleSteps;
    if (angleSteps < -maxAngleSteps) angleSteps = -maxAngleSteps;
    
    int steps = round(angleSteps);
    
    if (steps != 0) {
      motorActive = true;
      
      Serial.print("Коррекция ");
      Serial.print(guitarStrings[selectedString].name);
      Serial.print(": ");
      Serial.print(steps);
      Serial.print(" шагов, коэф: ");
      Serial.print(coefficient);
      Serial.println();
      
      for (int i = 0; i < abs(steps); i++) {
        makeStep(steps > 0);
        
        if (i < abs(steps) - 1) {
          delayMicroseconds(500);
        }
        
        if (sleepMode || pendingSleepTransition) {
          break;
        }
      }
      
      lastMotorActivity = millis();
    }
  }
}

void processMotor() {
}

void initBatteryADC() {
  if (!adcInitialized) {
    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(ADC1_CHANNEL_7, ADC_ATTEN_DB_11);
    adcInitialized = true;
  }
}

void updateBatteryCharge() {
  if (!adcInitialized) {
    initBatteryADC();
  }
  
  int adcValue = adc1_get_raw(ADC1_CHANNEL_7);
  float voltagePin = (adcValue * VREF) / ADC_RESOLUTION;
  float voltageBattery = voltagePin * R_DIV;
  float chargePercent = 100.0 * (voltageBattery - BATTERY_MIN) / (BATTERY_MAX - BATTERY_MIN);
  chargePercent = constrain(chargePercent, 0, 100);
  batteryCharge = chargePercent;
  
  Serial.print("Батарея: ");
  Serial.print(voltageBattery, 2);
  Serial.print("V (");
  Serial.print(chargePercent, 1);
  Serial.println("%)");
}

void setupI2S() {
  if (i2sInitialized) {
    i2s_stop(I2S_PORT);
    i2s_driver_uninstall(I2S_PORT);
    i2sInitialized = false;
  }
  
  const i2s_config_t i2s_config = {
    .mode = i2s_mode_t(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
    .communication_format = I2S_COMM_FORMAT_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 4,
    .dma_buf_len = 512,
    .use_apll = true,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };

  const i2s_pin_config_t pin_config = {
    .bck_io_num = I2S_SCK,
    .ws_io_num = I2S_WS,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = I2S_SD
  };

  i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_PORT, &pin_config);
  i2s_zero_dma_buffer(I2S_PORT);
  i2sInitialized = true;
}

void startI2S() {
  if (i2sInitialized) {
    i2s_start(I2S_PORT);
  }
}

void stopI2S() {
  if (i2sInitialized) {
    i2s_stop(I2S_PORT);
  }
}

float parabolicInterpolation(float* magnitudes, int peakIndex, int sampleRate, int samples) {
  if (peakIndex <= 1 || peakIndex >= samples - 2) {
    return (peakIndex * sampleRate) / (float)samples;
  }
  
  float alpha = magnitudes[peakIndex - 1];
  float beta = magnitudes[peakIndex];
  float gamma = magnitudes[peakIndex + 1];
  
  float p = 0.5 * (alpha - gamma) / (alpha - 2 * beta + gamma);
  float interpolatedIndex = peakIndex + p;
  
  return (interpolatedIndex * sampleRate) / (float)samples;
}

float medianFilter(float newValue, float* buffer, int bufferSize, int& index) {
  buffer[index] = newValue;
  index = (index + 1) % bufferSize;
  
  static float temp[7];
  
  int validCount = 0;
  for (int i = 0; i < bufferSize; i++) {
    if (buffer[i] != 0.0f) {
      temp[validCount++] = buffer[i];
    }
  }
  
  if (validCount == 0) return newValue;
  if (validCount == 1) return temp[0];
  
  for (int i = 0; i < validCount - 1; i++) {
    for (int j = i + 1; j < validCount; j++) {
      if (temp[i] > temp[j]) {
        float swap = temp[i];
        temp[i] = temp[j];
        temp[j] = swap;
      }
    }
  }
  
  return temp[validCount / 2];
}

bool areSignalsStable(float newFreq, float newAmp, float targetFreq) {
  if (newFreq <= 0 || newAmp <= 0) return false;
  
  if (targetFreq > 0) {
    float minFreq = targetFreq * 0.7;
    float maxFreq = targetFreq * 1.3;
    if (newFreq < minFreq || newFreq > maxFreq) {
      return false;
    }
  }
  
  float freqSum = 0;
  int freqCount = 0;
  for (int i = 0; i < 7; i++) {
    if (previousFrequencies[i] > 0) {
      freqSum += previousFrequencies[i];
      freqCount++;
    }
  }
  
  float ampSum = 0;
  int ampCount = 0;
  for (int i = 0; i < 7; i++) {
    if (previousAmplitudes[i] > 0) {
      ampSum += previousAmplitudes[i];
      ampCount++;
    }
  }
  
  if (freqCount >= 4 && ampCount >= 4) {
    float freqAverage = freqSum / freqCount;
    float freqDeviation = abs(newFreq - freqAverage) / freqAverage;
    
    float ampAverage = ampSum / ampCount;
    float ampDeviation = abs(newAmp - ampAverage) / ampAverage;
    
    return freqDeviation <= 0.05 && ampDeviation <= 0.3;
  }
  
  return false;
}

float detectFrequency() {
  if (sleepMode) return 0.0;
  
  size_t bytesRead;
  
  if (i2s_read(I2S_PORT, &i2sBuffer, sizeof(i2sBuffer), &bytesRead, 150 / portTICK_PERIOD_MS) != ESP_OK) {
    signalValid = false;
    return 0.0;
  }
  
  int sampleCount = min((int)(bytesRead / sizeof(int32_t)), SAMPLES);
  
  int32_t minVal = INT32_MAX;
  int32_t maxVal = INT32_MIN;
  
  for (int i = 0; i < sampleCount; i++) {
    int32_t val = i2sBuffer[i] >> 12;
    if (val < minVal) minVal = val;
    if (val > maxVal) maxVal = val;
  }
  
  int32_t peakToPeak = maxVal - minVal;
  float currentAmplitude = (float)peakToPeak;
  
  int amplitudeThreshold = 3500;
  float thresholdMag = 500;
  
  if (peakToPeak < amplitudeThreshold) {
    signalValid = false;
    return 0.0;
  }
  
  float filteredAmplitude = medianFilter(currentAmplitude, previousAmplitudes, 7, ampIndex);
  
  for (int i = 0; i < SAMPLES; i++) {
    vReal[i] = (float)(i2sBuffer[i] >> 12);
    vImag[i] = 0.0;
  }
  
  FFT.windowing(FFTWindow::Blackman, FFTDirection::Forward);
  FFT.compute(FFTDirection::Forward);
  FFT.complexToMagnitude();
  
  int minBin, maxBin;
  float targetFreq = (selectedString >= 0) ? guitarStrings[selectedString].targetFrequency : 0;
  
  if (selectedString >= 0) {
    if (selectedString == 5) {
      minBin = (40 * SAMPLES) / SAMPLE_RATE;
      maxBin = (180 * SAMPLES) / SAMPLE_RATE;
    } else {
      minBin = (int)((targetFreq * 0.7 * SAMPLES) / SAMPLE_RATE);
      maxBin = (int)((targetFreq * 1.3 * SAMPLES) / SAMPLE_RATE);
    }
  } else {
    minBin = (50 * SAMPLES) / SAMPLE_RATE;
    maxBin = (500 * SAMPLES) / SAMPLE_RATE;
  }
  
  if (minBin < 2) minBin = 2;
  if (maxBin >= SAMPLES/2) maxBin = SAMPLES/2 - 1;
  
  float maxMag = 0;
  int maxIndex = minBin;
  
  for (int i = 0; i < minBin; i++) {
    vReal[i] = 0;
  }
  
  for (int i = minBin; i < maxBin; i++) {
    if (vReal[i] > maxMag) {
      maxMag = vReal[i];
      maxIndex = i;
    }
  }
  
  if (maxMag < thresholdMag) {
    signalValid = false;
    return 0.0;
  }
  
  float refinedFrequency = parabolicInterpolation(vReal, maxIndex, SAMPLE_RATE, SAMPLES);
  
  if (selectedString == 5) {
    if (refinedFrequency > 150 && refinedFrequency < 170) {
      refinedFrequency /= 2.0;
    } else if (refinedFrequency > 115 && refinedFrequency < 130) {
      refinedFrequency = refinedFrequency / 1.5;
    }
  }
  
  float filteredFreq = medianFilter(refinedFrequency, previousFrequencies, 7, freqIndex);
  
  if (areSignalsStable(filteredFreq, filteredAmplitude, targetFreq)) {
    stableFrequency = filteredFreq;
    stableAmplitude = filteredAmplitude;
    lastStableDetection = millis();
    signalValid = true;
  } else if (millis() - lastStableDetection > 500) {
    signalValid = false;
    for(int i = 0; i < 4; i++) {
      previousFrequencies[(freqIndex + i) % 7] = 0;
      previousAmplitudes[(ampIndex + i) % 7] = 0;
    }
    return 0.0;
  }
  
  return signalValid ? stableFrequency : 0.0;
}

void sendStringData() {
  String json = "{";
  
  if (sleepMode) {
    json += "\"sleepMode\":true";
  } else if (pendingSleepTransition) {
    json += "\"pendingSleep\":true,";
    json += "\"sleepTransitionEnd\":" + String(sleepTransitionStart + sleepTransitionDelay) + ",";
    json += "\"currentFrequency\":0,";
    json += "\"targetFrequency\":0,";
    json += "\"note\":\"-\",";
    json += "\"status\":\"Переход в спящий режим\",";
    json += "\"tuningStatus\":\"\",";
    json += "\"motorActive\":false,";
    json += "\"batteryCharge\":" + String(batteryCharge, 1);
  } else if (selectedString >= 0) {
    float targetFreq = guitarStrings[selectedString].targetFrequency;
    float diff = currentFrequency > 0 ? abs(currentFrequency - targetFreq) : 999;
    
    json += "\"sleepMode\":false,";
    json += "\"pendingSleep\":false,";
    json += "\"currentFrequency\":" + String(currentFrequency, 2) + ",";
    json += "\"targetFrequency\":" + String(targetFreq, 2) + ",";
    json += "\"note\":\"" + guitarStrings[selectedString].note + "\",";
    json += "\"status\":\"Настройка " + guitarStrings[selectedString].name + "\",";
    json += "\"batteryCharge\":" + String(batteryCharge, 1) + ",";
    json += "\"motorActive\":" + String(motorActive ? "true" : "false") + ",";
    
    if (currentFrequency > 0) {
      float percentDiff = (diff / targetFreq) * 100;
      if (percentDiff < 1.5) {
        json += "\"tuningStatus\":\"Струна настроена\"";
      } else {
        String direction = currentFrequency < targetFreq ? "подтяните выше" : "ослабьте ниже";
        json += "\"tuningStatus\":\"" + direction + "\"";
      }
    } else {
      json += "\"tuningStatus\":\"Играйте на струне\"";
    }
  } else {
    json += "\"sleepMode\":false,";
    json += "\"pendingSleep\":false,";
    json += "\"currentFrequency\":0,";
    json += "\"targetFrequency\":0,";
    json += "\"note\":\"-\",";
    json += "\"status\":\"Выберите струну для настройки\",";
    json += "\"tuningStatus\":\"\",";
    json += "\"motorActive\":false,";
    json += "\"batteryCharge\":" + String(batteryCharge, 1);
  }
  
  json += "}";
  
  server.send(200, "application/json", json);
}

void enterSleepMode() {
  Serial.println("Активация спящего режима...");
  
  motorActive = false;
  stepper.disableOutputs();
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, LOW);
  
  server.stop();
  
  WiFi.softAPdisconnect(true);
  WiFi.disconnect(true);
  delay(100);
  WiFi.mode(WIFI_OFF);
  
  setCpuFrequencyMhz(80);
  
  stopI2S();
  
  Serial.println("Спящий режим активирован");
}

void exitSleepMode() {
  Serial.println("Выход из спящего режима...");
  
  setCpuFrequencyMhz(240);
  
  WiFi.mode(WIFI_AP);
  delay(100);
  
  if (!WiFi.softAP(ssid, password)) {
    Serial.println("Ошибка запуска Wi-Fi");
  } else {
    IPAddress myIP = WiFi.softAPIP();
    Serial.print("Wi-Fi запущен. IP: ");
    Serial.println(myIP);
  }
  
  startI2S();
  
  stepper.enableOutputs();
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, HIGH);
  
  server.begin();
  delay(500);
  
  selectedString = -1;
  currentFrequency = 0.0;
  signalValid = false;
  motorActive = false;
  for(int i = 0; i < 7; i++) {
    previousFrequencies[i] = 0;
    previousAmplitudes[i] = 0;
  }
  
  Serial.println("Устройство готово к работе");
}

void setup() {
  Serial.begin(115200);
  delay(2000);
  
  Serial.println("\n=== AutoTuner запускается ===");
  Serial.print("Задержка: ");
  Serial.print(STEP_DELAY);
  Serial.println(" мкс");
  Serial.print("Множитель импульса: ");
  Serial.println(PULSE_MULTIPLIER);
  Serial.print("Задержка удержания: ");
  Serial.print(HOLD_DELAY);
  Serial.println(" мкс");
  Serial.printf("Свободная память при старте: %d байт\n", esp_get_free_heap_size());
  
  initBatteryADC();
  
  pinMode(TOGGLE_PIN, INPUT_PULLUP);
  
  sleepMode = digitalRead(TOGGLE_PIN) == LOW;
  
  initMotor();
  
  if (!sleepMode) {
    setupI2S();
    
    updateBatteryCharge();
    
    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP(ssid, password)) {
      Serial.println("Ошибка создания точки доступа");
    } else {
      IPAddress myIP = WiFi.softAPIP();
      Serial.print("Подключитесь к сети: ");
      Serial.println(ssid);
      Serial.print("Пароль: ");
      Serial.println(password);
      Serial.print("Адрес в браузере: ");
      Serial.println(myIP);
    }
    
    server.on("/", []() {
      server.send(200, "text/html", tuner_html);
    });
    
    server.on("/selectString", []() {
      if (sleepMode || pendingSleepTransition) {
        server.send(200, "application/json", "{\"sleepMode\":true}");
        return;
      }
      
      if (server.hasArg("string")) {
        selectedString = server.arg("string").toInt();
        
        for(int i = 0; i < 7; i++) {
          previousFrequencies[i] = 0;
          previousAmplitudes[i] = 0;
        }
        freqIndex = 0;
        ampIndex = 0;
        stableFrequency = 0.0;
        stableAmplitude = 0.0;
        signalValid = false;
        motorActive = false;
        stepper.setCurrentPosition(0);
        
        Serial.print("Выбрана струна: ");
        Serial.println(guitarStrings[selectedString].name);
        Serial.print("Коэффициент: ");
        Serial.println(guitarStrings[selectedString].coefficient);
      }
      sendStringData();
    });
    
    server.on("/getFrequency", []() {
      if (sleepMode || pendingSleepTransition) {
        sendStringData();
        return;
      }
      currentFrequency = detectFrequency();
      sendStringData();
    });
    
    server.on("/checkStatus", []() {
      String json = "{\"sleepMode\":" + String(sleepMode ? "true" : "false") + "}";
      server.send(200, "application/json", json);
    });
    
    server.begin();
    Serial.println("HTTP сервер запущен");
  } else {
    Serial.println("Спящий режим активирован при запуске");
  }
  
  Serial.printf("Свободная память после инициализации: %d байт\n", esp_get_free_heap_size());
}

void loop() {
  static unsigned long lastToggleRead = 0;
  static bool lastToggleState = HIGH;
  static unsigned long lastFrequencyUpdate = 0;
  static unsigned long lastBatteryUpdate = 0;
  static unsigned long lastMotorUpdate = 0;
  
  unsigned long currentMillis = millis();
  
  if (currentMillis - lastToggleRead >= toggleCheckInterval) {
    lastToggleRead = currentMillis;
    
    bool currentToggleState = digitalRead(TOGGLE_PIN);
    
    if (currentToggleState != lastToggleState) {
      lastToggleState = currentToggleState;
      
      if (currentToggleState == LOW && !sleepMode && !pendingSleepTransition) {
        pendingSleepTransition = true;
        sleepTransitionStart = currentMillis;
        Serial.println("Начинается переход в спящий режим (2 секунды)");
      }
      
      if (currentToggleState == HIGH && sleepMode) {
        sleepMode = false;
        pendingSleepTransition = false;
        exitSleepMode();
        Serial.println("Выход из спящего режима");
      }
    }
  }
  
  if (pendingSleepTransition && !sleepMode) {
    if (currentMillis - sleepTransitionStart >= sleepTransitionDelay) {
      sleepMode = true;
      pendingSleepTransition = false;
      enterSleepMode();
      Serial.println("Переход в спящий режим завершен");
    }
  }
  
  if (!sleepMode) {
    server.handleClient();
  }
  
  if (!sleepMode && !pendingSleepTransition && currentMillis - lastFrequencyUpdate >= 300) {
    lastFrequencyUpdate = currentMillis;
    currentFrequency = detectFrequency();
  }
  
  if (!sleepMode && !pendingSleepTransition && currentMillis - lastMotorUpdate >= 100) {
    lastMotorUpdate = currentMillis;
    updateMotorControl();
  }
  
  if (!sleepMode && !pendingSleepTransition && currentMillis - lastBatteryUpdate >= 10000) {
    lastBatteryUpdate = currentMillis;
    updateBatteryCharge();
  }
  
  if (sleepMode) {
    delay(500);
  }
}