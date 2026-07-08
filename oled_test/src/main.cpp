#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <math.h>

// ======================== 硬件接口定义 ========================
constexpr uint8_t ULTRASONIC_TX_PIN = A0; // 预留：40 kHz 超声波发射
constexpr uint8_t ULTRASONIC_RX_PIN = A1; // 预留：超声波比较器输入
constexpr uint8_t PIR_PIN = A2;           // PIR 模拟信号输入
constexpr uint8_t ALARM_PIN = A3;         // 警示灯 / 蜂鸣器输出
constexpr uint8_t OLED_SDA_PIN = A4;      // Uno I2C SDA
constexpr uint8_t OLED_SCL_PIN = A5;      // Uno I2C SCL

constexpr uint8_t OLED_ADDRESS_PRIMARY = 0x3C;
constexpr uint8_t OLED_ADDRESS_FALLBACK = 0x3D;
constexpr int16_t SCREEN_WIDTH = 128;
constexpr int16_t SCREEN_HEIGHT = 64;
constexpr int8_t OLED_RESET_PIN = -1;

constexpr int PIR_MOTION_THRESHOLD = 600;
constexpr uint32_t DISPLAY_INTERVAL_MS = 200;
constexpr uint32_t DEMO_INTERVAL_MS = 1500;

Adafruit_SH1106G display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET_PIN);

// 后续主控逻辑只需更新这个状态，再调用 updateDisplay()。
struct RobotUIState
{
  char title[16];
  char mode[8];
  char status[18];
  float distanceCm;
  int pirRaw;
  bool motionDetected;
  bool alarmOn;
};

RobotUIState uiState;

uint32_t lastDisplayUpdateMs = 0;
uint32_t lastDemoChangeMs = 0;
uint8_t nextDemoState = 0;

void copyText(char *destination, size_t capacity, const char *text)
{
  if (capacity == 0)
  {
    return;
  }

  if (text == nullptr)
  {
    text = "";
  }

  strncpy(destination, text, capacity - 1);
  destination[capacity - 1] = '\0';
}

// ======================== 主控可调用的 UI 接口 ========================
void setTitleText(const char *text)
{
  copyText(uiState.title, sizeof(uiState.title), text);
}

void setModeText(const char *text)
{
  copyText(uiState.mode, sizeof(uiState.mode), text);
}

void setStatusText(const char *text)
{
  copyText(uiState.status, sizeof(uiState.status), text);
}

void setDistanceCm(float distanceCm)
{
  // 传入 NAN 表示当前没有有效距离数据。
  uiState.distanceCm = distanceCm;
}

void setPIRRaw(int pirRaw)
{
  uiState.pirRaw = constrain(pirRaw, 0, 1023);
}

void setMotionDetected(bool detected)
{
  uiState.motionDetected = detected;
}

void setAlarm(bool enabled)
{
  uiState.alarmOn = enabled;
  digitalWrite(ALARM_PIN, enabled ? HIGH : LOW);
}

// ======================== OLED 绘制逻辑 ========================
void drawHeader(const RobotUIState &state)
{
  display.fillRect(0, 0, SCREEN_WIDTH, 12, SH110X_WHITE);
  display.setTextColor(SH110X_BLACK);
  display.setTextSize(1);

  display.setCursor(2, 2);
  display.print(state.title);

  // 根据字符实际宽度将模式文字右对齐。
  int16_t x1 = 0;
  int16_t y1 = 0;
  uint16_t textWidth = 0;
  uint16_t textHeight = 0;
  display.getTextBounds(state.mode, 0, 0, &x1, &y1, &textWidth, &textHeight);
  const int16_t rightAlignedX = SCREEN_WIDTH - 2 - static_cast<int16_t>(textWidth);
  const int16_t modeX = rightAlignedX < 64 ? 64 : rightAlignedX;
  display.setCursor(modeX, 2);
  display.print(state.mode);
}

void drawBody(const RobotUIState &state)
{
  display.setTextColor(SH110X_WHITE);
  display.setTextSize(1);

  display.setCursor(0, 14);
  display.print(F("Status: "));
  display.print(state.status);

  display.setCursor(0, 26);
  display.print(F("Dist:   "));
  if (isnan(state.distanceCm))
  {
    display.print(F("--.-"));
  }
  else
  {
    display.print(state.distanceCm, 1);
  }
  display.print(F(" cm"));

  display.setCursor(0, 38);
  display.print(F("PIR:    "));
  display.print(state.pirRaw);

  display.setCursor(0, 50);
  display.print(F("Motion: "));
  display.print(state.motionDetected ? F("YES") : F("NO"));

  display.setCursor(80, 50);
  display.print(F("ALM: "));
  display.print(state.alarmOn ? F("ON") : F("OFF"));
}

void updateDisplay()
{
  display.clearDisplay();
  drawHeader(uiState);
  drawBody(uiState);
  display.display();
}

// ======================== 传感器与演示逻辑 ========================
float readDistanceCmStub()
{
  // 占位接口：后续在此接入真实超声波测距结果。
  return NAN;
}

void readPIRSensor()
{
  const int pirRaw = analogRead(PIR_PIN);
  setPIRRaw(pirRaw);
  setMotionDetected(pirRaw > PIR_MOTION_THRESHOLD);
}

void applyDemoState(uint8_t demoState)
{
  switch (demoState)
  {
    case 0:
      setModeText("IDLE");
      setStatusText("Waiting");
      setDistanceCm(readDistanceCmStub());
      setAlarm(false);
      break;

    case 1:
      setModeText("SENSE");
      setStatusText("Measuring");
      setDistanceCm(42.5F);
      setAlarm(false);
      break;

    case 2:
      setModeText("NEAR");
      setStatusText("Obstacle");
      setDistanceCm(18.3F);
      setAlarm(true);
      break;

    default:
      setModeText("SAFE");
      setStatusText("Normal");
      setDistanceCm(76.8F);
      setAlarm(false);
      break;
  }
}

bool i2cDeviceResponds(uint8_t address)
{
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

[[noreturn]] void signalOLEDInitializationFailure()
{
  Serial.println(F("ERROR: SH1106 OLED initialization failed."));

  bool alarmLevel = false;
  uint32_t lastToggleMs = millis();

  while (true)
  {
    const uint32_t nowMs = millis();
    if (static_cast<uint32_t>(nowMs - lastToggleMs) >= 250)
    {
      lastToggleMs = nowMs;
      alarmLevel = !alarmLevel;
      digitalWrite(ALARM_PIN, alarmLevel ? HIGH : LOW);
    }
  }
}

void setup()
{
  Serial.begin(115200);

  // 本调试程序不使用 A0/A1，仅将它们保持为高阻输入。
  pinMode(ULTRASONIC_TX_PIN, INPUT);
  pinMode(ULTRASONIC_RX_PIN, INPUT);
  pinMode(PIR_PIN, INPUT);
  pinMode(ALARM_PIN, OUTPUT);
  digitalWrite(ALARM_PIN, LOW);

  Wire.begin(); // Arduino Uno 固定使用 A4(SDA) 和 A5(SCL)

  uint8_t oledAddress = 0;
  if (i2cDeviceResponds(OLED_ADDRESS_PRIMARY))
  {
    oledAddress = OLED_ADDRESS_PRIMARY;
  }
  else if (i2cDeviceResponds(OLED_ADDRESS_FALLBACK))
  {
    oledAddress = OLED_ADDRESS_FALLBACK;
  }
  else
  {
    Serial.println(F("ERROR: No OLED response at I2C address 0x3C or 0x3D."));
    signalOLEDInitializationFailure();
  }

  if (!display.begin(oledAddress, true))
  {
    signalOLEDInitializationFailure();
  }

  display.setTextWrap(false);
  setTitleText("OLED DEBUG");
  setModeText("READY");
  setStatusText("OLED OK");
  setDistanceCm(readDistanceCmStub());
  readPIRSensor();
  setAlarm(false);
  updateDisplay();

  Serial.print(F("SH1106 OLED initialized at I2C address 0x"));
  Serial.println(oledAddress, HEX);

  lastDisplayUpdateMs = millis();
  lastDemoChangeMs = millis();
}

void loop()
{
  const uint32_t nowMs = millis();

  // 每 1.5 秒切换演示状态，不使用 delay() 阻塞主循环。
  if (static_cast<uint32_t>(nowMs - lastDemoChangeMs) >= DEMO_INTERVAL_MS)
  {
    lastDemoChangeMs = nowMs;
    applyDemoState(nextDemoState);
    nextDemoState = static_cast<uint8_t>((nextDemoState + 1U) % 4U);
  }

  // PIR 采样与 OLED 刷新保持独立，当前同为 200 ms 节拍。
  if (static_cast<uint32_t>(nowMs - lastDisplayUpdateMs) >= DISPLAY_INTERVAL_MS)
  {
    lastDisplayUpdateMs = nowMs;
    readPIRSensor();
    updateDisplay();
  }
}
