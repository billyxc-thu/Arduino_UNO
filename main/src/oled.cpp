#include <Arduino.h>
#include <Wire.h>
#include <avr/pgmspace.h>

#include "programs.h"

namespace
{
constexpr uint8_t OLED_PRIMARY_ADDRESS = 0x3C;
constexpr uint8_t OLED_FALLBACK_ADDRESS = 0x3D;
constexpr uint8_t SCREEN_PAGES = 8;
constexpr uint8_t SCREEN_COLUMNS = 128;
constexpr uint8_t SH1106_COLUMN_OFFSET = 2;
constexpr uint8_t FONT_WIDTH = 5;
constexpr uint8_t GLYPH_ADVANCE = 6;
constexpr uint8_t BIG_GLYPH_ADVANCE = GLYPH_ADVANCE * 2;
constexpr uint8_t SCREEN_HEIGHT_PIXELS = SCREEN_PAGES * 8;
constexpr uint8_t DATA_BLOCK_BYTES = 16;
constexpr uint32_t DISTANCE_DISPLAY_INTERVAL_MS = 300;
constexpr uint32_t OLED_I2C_CLOCK_HZ = 50000UL;
constexpr uint32_t OLED_I2C_TIMEOUT_US = 25000UL;
constexpr uint16_t OLED_POWER_ON_DELAY_MS = 300;
constexpr uint8_t OLED_ADDRESS_ATTEMPTS = 20;
constexpr uint16_t OLED_ADDRESS_RETRY_MS = 100;
constexpr uint8_t STATUS_PAGE = 0;
constexpr uint8_t STATUS_AREA_COLUMNS = 48;
constexpr uint8_t STATUS_AREA_START =
    SCREEN_COLUMNS - STATUS_AREA_COLUMNS;
constexpr uint8_t DISTANCE_PAGE = 3;
constexpr uint8_t DISTANCE_AREA_COLUMNS = 112;
constexpr uint8_t DISTANCE_AREA_START =
    (SCREEN_COLUMNS - DISTANCE_AREA_COLUMNS) / 2;

// 5x7 ASCII font, columns left-to-right, bits top-to-bottom.
const uint8_t FONT_5X7[] PROGMEM = {
    0x00, 0x00, 0x00, 0x00, 0x00, // 0x20
    0x00, 0x00, 0x5F, 0x00, 0x00,
    0x00, 0x07, 0x00, 0x07, 0x00,
    0x14, 0x7F, 0x14, 0x7F, 0x14,
    0x24, 0x2A, 0x7F, 0x2A, 0x12,
    0x23, 0x13, 0x08, 0x64, 0x62,
    0x36, 0x49, 0x55, 0x22, 0x50,
    0x00, 0x05, 0x03, 0x00, 0x00,
    0x00, 0x1C, 0x22, 0x41, 0x00,
    0x00, 0x41, 0x22, 0x1C, 0x00,
    0x14, 0x08, 0x3E, 0x08, 0x14,
    0x08, 0x08, 0x3E, 0x08, 0x08,
    0x00, 0x50, 0x30, 0x00, 0x00,
    0x08, 0x08, 0x08, 0x08, 0x08,
    0x00, 0x60, 0x60, 0x00, 0x00,
    0x20, 0x10, 0x08, 0x04, 0x02,
    0x3E, 0x51, 0x49, 0x45, 0x3E,
    0x00, 0x42, 0x7F, 0x40, 0x00,
    0x42, 0x61, 0x51, 0x49, 0x46,
    0x21, 0x41, 0x45, 0x4B, 0x31,
    0x18, 0x14, 0x12, 0x7F, 0x10,
    0x27, 0x45, 0x45, 0x45, 0x39,
    0x3C, 0x4A, 0x49, 0x49, 0x30,
    0x01, 0x71, 0x09, 0x05, 0x03,
    0x36, 0x49, 0x49, 0x49, 0x36,
    0x06, 0x49, 0x49, 0x29, 0x1E,
    0x00, 0x36, 0x36, 0x00, 0x00,
    0x00, 0x56, 0x36, 0x00, 0x00,
    0x08, 0x14, 0x22, 0x41, 0x00,
    0x14, 0x14, 0x14, 0x14, 0x14,
    0x00, 0x41, 0x22, 0x14, 0x08,
    0x02, 0x01, 0x51, 0x09, 0x06,
    0x32, 0x49, 0x79, 0x41, 0x3E,
    0x7E, 0x11, 0x11, 0x11, 0x7E,
    0x7F, 0x49, 0x49, 0x49, 0x36,
    0x3E, 0x41, 0x41, 0x41, 0x22,
    0x7F, 0x41, 0x41, 0x22, 0x1C,
    0x7F, 0x49, 0x49, 0x49, 0x41,
    0x7F, 0x09, 0x09, 0x09, 0x01,
    0x3E, 0x41, 0x49, 0x49, 0x7A,
    0x7F, 0x08, 0x08, 0x08, 0x7F,
    0x00, 0x41, 0x7F, 0x41, 0x00,
    0x20, 0x40, 0x41, 0x3F, 0x01,
    0x7F, 0x08, 0x14, 0x22, 0x41,
    0x7F, 0x40, 0x40, 0x40, 0x40,
    0x7F, 0x02, 0x0C, 0x02, 0x7F,
    0x7F, 0x04, 0x08, 0x10, 0x7F,
    0x3E, 0x41, 0x41, 0x41, 0x3E,
    0x7F, 0x09, 0x09, 0x09, 0x06,
    0x3E, 0x41, 0x51, 0x21, 0x5E,
    0x7F, 0x09, 0x19, 0x29, 0x46,
    0x46, 0x49, 0x49, 0x49, 0x31,
    0x01, 0x01, 0x7F, 0x01, 0x01,
    0x3F, 0x40, 0x40, 0x40, 0x3F,
    0x1F, 0x20, 0x40, 0x20, 0x1F,
    0x3F, 0x40, 0x38, 0x40, 0x3F,
    0x63, 0x14, 0x08, 0x14, 0x63,
    0x07, 0x08, 0x70, 0x08, 0x07,
    0x61, 0x51, 0x49, 0x45, 0x43,
    0x00, 0x7F, 0x41, 0x41, 0x00,
    0x02, 0x04, 0x08, 0x10, 0x20,
    0x00, 0x41, 0x41, 0x7F, 0x00,
    0x04, 0x02, 0x01, 0x02, 0x04,
    0x40, 0x40, 0x40, 0x40, 0x40,
};

const uint8_t SH1106_INIT[] PROGMEM = {
    0xAE,       // display off
    0xD5, 0x80, // display clock
    0xA8, 0x3F, // multiplex
    0xD3, 0x00, // display offset
    0x40,       // start line
    0xAD, 0x8B, // DC/DC on
    0xA1,       // segment remap
    0xC8,       // COM scan dec
    0xDA, 0x12, // COM pins
    0x81, 0xFF, // contrast
    0xD9, 0x1F, // precharge
    0xDB, 0x40, // VCOM
    0x33,       // VPP 9V
    0xA6,       // normal display
    0x20, 0x10, // page address mode
    0xA4,       // resume RAM display
};

bool displayReady = false;
uint8_t displayAddress = OLED_PRIMARY_ADDRESS;
uint8_t textRowPixels[SCREEN_COLUMNS] = {};
uint8_t textRowPixelsLower[SCREEN_COLUMNS] = {};
uint8_t dataBytesInBlock = 0;
bool dataBlockOpen = false;
bool dataInverted = false;
bool headerInverted = false;
bool statusAreaDrawn = false;
bool distanceAreaDrawn = false;
VehicleState displayedVehicleState = VehicleState::STARTUP_WAIT;
uint32_t lastDistanceDisplayMs = 0;

bool endTransmissionOk()
{
  const uint8_t result = Wire.endTransmission();
  return result == 0 && !Wire.getWireTimeoutFlag();
}

uint8_t probeDevice(uint8_t address)
{
  Wire.clearWireTimeoutFlag();
  Wire.beginTransmission(address);
  const uint8_t result = Wire.endTransmission();
  return Wire.getWireTimeoutFlag() ? 5 : result;
}

uint8_t waitForDisplayAddress()
{
  for (uint8_t attempt = 0; attempt < OLED_ADDRESS_ATTEMPTS; ++attempt)
  {
    if (probeDevice(OLED_PRIMARY_ADDRESS) == 0)
      return OLED_PRIMARY_ADDRESS;
    if (probeDevice(OLED_FALLBACK_ADDRESS) == 0)
      return OLED_FALLBACK_ADDRESS;
    delay(OLED_ADDRESS_RETRY_MS);
  }

  return 0;
}

void printProbeResult(uint8_t address, uint8_t result)
{
#if defined(ENABLE_OLED_SERIAL_OUTPUT)
  Serial.print(F("OLED final probe 0x"));
  Serial.print(address, HEX);
  Serial.print(F(": "));
  switch (result)
  {
  case 0: Serial.println(F("ACK")); break;
  case 2: Serial.println(F("address NACK")); break;
  case 3: Serial.println(F("data NACK")); break;
  case 4: Serial.println(F("other I2C error")); break;
  case 5: Serial.println(F("I2C timeout")); break;
  default: Serial.println(result); break;
  }
#else
  (void)address;
  (void)result;
#endif
}

bool writeCommand(uint8_t command)
{
  Wire.clearWireTimeoutFlag();
  Wire.beginTransmission(displayAddress);
  Wire.write(0x00);
  Wire.write(command);
  return endTransmissionOk();
}

bool writeCommandList(const uint8_t *commands, uint8_t count)
{
  Wire.clearWireTimeoutFlag();
  Wire.beginTransmission(displayAddress);
  Wire.write(0x00);
  for (uint8_t i = 0; i < count; ++i)
    Wire.write(pgm_read_byte(commands + i));
  return endTransmissionOk();
}

bool setPageColumn(uint8_t page, uint8_t column)
{
  const uint8_t memoryColumn = static_cast<uint8_t>(column + SH1106_COLUMN_OFFSET);
  return writeCommand(static_cast<uint8_t>(0xB0 | (page & 0x07))) &&
         writeCommand(static_cast<uint8_t>(0x10 | (memoryColumn >> 4))) &&
         writeCommand(static_cast<uint8_t>(memoryColumn & 0x0F));
}

bool flushDataBlock()
{
  if (!dataBlockOpen)
    return true;

  dataBlockOpen = false;
  dataBytesInBlock = 0;
  return endTransmissionOk();
}

bool beginDataBlock()
{
  Wire.clearWireTimeoutFlag();
  Wire.beginTransmission(displayAddress);
  Wire.write(0x40);
  dataBlockOpen = true;
  dataBytesInBlock = 0;
  return true;
}

bool writeDataByte(uint8_t value)
{
  if (!dataBlockOpen)
    beginDataBlock();
  if (dataBytesInBlock >= DATA_BLOCK_BYTES)
  {
    if (!flushDataBlock())
      return false;
    beginDataBlock();
  }

  Wire.write(dataInverted ? static_cast<uint8_t>(value ^ 0xFF) : value);
  ++dataBytesInBlock;
  return true;
}

bool clearPage(uint8_t page)
{
  if (!setPageColumn(page, 0))
    return false;
  for (uint8_t column = 0; column < SCREEN_COLUMNS; ++column)
  {
    if (!writeDataByte(0x00))
      return false;
  }
  return flushDataBlock();
}

bool clearDisplay()
{
  for (uint8_t page = 0; page < SCREEN_PAGES; ++page)
  {
    if (!clearPage(page))
      return false;
  }
  return true;
}

uint8_t fontIndexFor(char value)
{
  if (value < ' ' || value > '_')
    value = '?';
  return static_cast<uint8_t>(value - ' ');
}

bool beginTextRow(uint8_t y, bool inverted = false)
{
  if (y > SCREEN_HEIGHT_PIXELS - 8)
    return false;

  dataInverted = inverted;
  for (uint8_t column = 0; column < SCREEN_COLUMNS; ++column)
    textRowPixels[column] = 0;
  return true;
}

bool beginBigTextRow(uint8_t page)
{
  if (page >= SCREEN_PAGES - 1)
    return false;

  dataInverted = false;
  for (uint8_t column = 0; column < SCREEN_COLUMNS; ++column)
  {
    textRowPixels[column] = 0;
    textRowPixelsLower[column] = 0;
  }
  return true;
}

bool writeTextCharAt(char value, uint8_t columnOffset)
{
  if (columnOffset >= SCREEN_COLUMNS)
    return false;
  if (columnOffset + FONT_WIDTH > SCREEN_COLUMNS)
    return false;

  const uint16_t glyphOffset =
      static_cast<uint16_t>(fontIndexFor(value)) * FONT_WIDTH;
  for (uint8_t i = 0; i < FONT_WIDTH; ++i)
    textRowPixels[columnOffset + i] =
        pgm_read_byte(FONT_5X7 + glyphOffset + i);
  if (columnOffset + FONT_WIDTH < SCREEN_COLUMNS)
    textRowPixels[columnOffset + FONT_WIDTH] = 0;
  return true;
}

bool writeBigTextCharAt(char value, uint8_t columnOffset)
{
  if (columnOffset >= SCREEN_COLUMNS)
    return false;
  if (columnOffset + BIG_GLYPH_ADVANCE > SCREEN_COLUMNS)
    return false;

  const uint16_t glyphOffset =
      static_cast<uint16_t>(fontIndexFor(value)) * FONT_WIDTH;
  for (uint8_t glyphColumn = 0; glyphColumn < FONT_WIDTH; ++glyphColumn)
  {
    const uint8_t glyphBits =
        pgm_read_byte(FONT_5X7 + glyphOffset + glyphColumn);
    uint8_t upper = 0;
    uint8_t lower = 0;

    for (uint8_t sourceRow = 0; sourceRow < 7; ++sourceRow)
    {
      if ((glyphBits & (1U << sourceRow)) == 0)
        continue;

      const uint8_t targetRow = static_cast<uint8_t>(sourceRow * 2U);
      if (targetRow < 8)
      {
        upper |= static_cast<uint8_t>(1U << targetRow);
        upper |= static_cast<uint8_t>(1U << (targetRow + 1U));
      }
      else
      {
        const uint8_t lowerRow = static_cast<uint8_t>(targetRow - 8U);
        lower |= static_cast<uint8_t>(1U << lowerRow);
        lower |= static_cast<uint8_t>(1U << (lowerRow + 1U));
      }
    }

    const uint8_t scaledColumn =
        static_cast<uint8_t>(columnOffset + glyphColumn * 2U);
    textRowPixels[scaledColumn] = upper;
    textRowPixels[scaledColumn + 1U] = upper;
    textRowPixelsLower[scaledColumn] = lower;
    textRowPixelsLower[scaledColumn + 1U] = lower;
  }
  return true;
}

uint8_t writeFlashTextAt(const __FlashStringHelper *text, uint8_t column)
{
  const char *cursor = reinterpret_cast<const char *>(text);
  char value = static_cast<char>(pgm_read_byte(cursor));
  while (value != '\0' && column < SCREEN_COLUMNS)
  {
    if (!writeTextCharAt(value, column))
      return column;
    column = static_cast<uint8_t>(column + GLYPH_ADVANCE);
    ++cursor;
    value = static_cast<char>(pgm_read_byte(cursor));
  }
  return column;
}

uint8_t writeBigFlashTextAt(const __FlashStringHelper *text, uint8_t column)
{
  const char *cursor = reinterpret_cast<const char *>(text);
  char value = static_cast<char>(pgm_read_byte(cursor));
  while (value != '\0' && column < SCREEN_COLUMNS)
  {
    if (!writeBigTextCharAt(value, column))
      return column;
    column = static_cast<uint8_t>(column + BIG_GLYPH_ADVANCE);
    ++cursor;
    value = static_cast<char>(pgm_read_byte(cursor));
  }
  return column;
}

uint8_t decimalDigitCount(uint16_t value)
{
  if (value >= 100)
    return 3;
  if (value >= 10)
    return 2;
  return 1;
}

uint8_t writeBigUnsignedAt(uint16_t value, uint8_t column)
{
  char digits[5];
  uint8_t count = 0;
  do
  {
    digits[count++] = static_cast<char>('0' + (value % 10U));
    value /= 10U;
  } while (value > 0 && count < sizeof(digits));

  while (count > 0)
  {
    if (!writeBigTextCharAt(digits[--count], column))
      return column;
    column = static_cast<uint8_t>(column + BIG_GLYPH_ADVANCE);
  }
  return column;
}

bool writePixelWindow(uint8_t page,
                      uint8_t startColumn,
                      uint8_t columnCount,
                      bool inverted)
{
  if (!setPageColumn(page, startColumn))
    return false;

  dataInverted = inverted;
  const uint8_t endColumn =
      static_cast<uint8_t>(startColumn + columnCount);
  for (uint8_t column = startColumn; column < endColumn; ++column)
  {
    if (!writeDataByte(textRowPixels[column]))
      return false;
  }

  const bool ok = flushDataBlock();
  dataInverted = false;
  return ok;
}

bool writeBigPixelWindow(uint8_t page,
                         uint8_t startColumn,
                         uint8_t columnCount)
{
  if (!writePixelWindow(page, startColumn, columnCount, false))
    return false;

  for (uint8_t column = 0; column < SCREEN_COLUMNS; ++column)
    textRowPixels[column] = textRowPixelsLower[column];

  return writePixelWindow(static_cast<uint8_t>(page + 1U),
                          startColumn,
                          columnCount,
                          false);
}

uint8_t flashTextLength(const __FlashStringHelper *text)
{
  const char *cursor = reinterpret_cast<const char *>(text);
  uint8_t length = 0;
  while (pgm_read_byte(cursor) != 0)
  {
    ++length;
    ++cursor;
  }
  return length;
}

const __FlashStringHelper *vehicleStateText(VehicleState state)
{
  switch (state)
  {
  case VehicleState::STARTUP_WAIT: return F("STARTUP");
  case VehicleState::CRUISE_FORWARD: return F("CRUISE");
  case VehicleState::PEDESTRIAN_STOP: return F("STOP");
  case VehicleState::PEDESTRIAN_RETREAT: return F("RETREAT");
  case VehicleState::PARKED: return F("PARKED");
  case VehicleState::SENSOR_FAULT_STOP: return F("FAULT");
  default: return F("FAULT");
  }
}

bool drawStatusArea(VehicleState vehicleState, bool inverted)
{
  const __FlashStringHelper *stateText = vehicleStateText(vehicleState);
  const uint8_t stateLength = flashTextLength(stateText);
  const uint8_t stateWidth =
      static_cast<uint8_t>(stateLength * GLYPH_ADVANCE);
  const uint8_t textColumn = static_cast<uint8_t>(
      STATUS_AREA_START + STATUS_AREA_COLUMNS - stateWidth);

  if (!beginTextRow(static_cast<uint8_t>(STATUS_PAGE * 8U), inverted))
    return false;
  writeFlashTextAt(stateText, textColumn);

  const bool ok = writePixelWindow(STATUS_PAGE,
                                   STATUS_AREA_START,
                                   STATUS_AREA_COLUMNS,
                                   inverted);
  if (ok)
  {
    statusAreaDrawn = true;
    displayedVehicleState = vehicleState;
    headerInverted = inverted;
  }
  return ok;
}

bool drawCenteredDistanceArea(float distanceCm)
{
  if (!beginBigTextRow(DISTANCE_PAGE))
    return false;

  uint8_t textLength = 0;
  uint8_t textColumn = DISTANCE_AREA_START;
  if (distanceCm != distanceCm)
  {
    textLength = 7; // "NULL CM"
    textColumn = static_cast<uint8_t>(
        DISTANCE_AREA_START +
        (DISTANCE_AREA_COLUMNS - textLength * BIG_GLYPH_ADVANCE) / 2U);
    writeBigFlashTextAt(F("NULL CM"), textColumn);
  }
  else
  {
    if (distanceCm < 0.0F)
      distanceCm = 0.0F;
    if (distanceCm > 999.9F)
      distanceCm = 999.9F;

    const uint16_t tenths =
        static_cast<uint16_t>(distanceCm * 10.0F + 0.5F);
    const uint16_t whole = static_cast<uint16_t>(tenths / 10U);
    textLength = static_cast<uint8_t>(decimalDigitCount(whole) + 5U);
    textColumn = static_cast<uint8_t>(
        DISTANCE_AREA_START +
        (DISTANCE_AREA_COLUMNS - textLength * BIG_GLYPH_ADVANCE) / 2U);

    uint8_t column = writeBigUnsignedAt(whole, textColumn);
    writeBigTextCharAt('.', column);
    column = static_cast<uint8_t>(column + BIG_GLYPH_ADVANCE);
    writeBigTextCharAt(static_cast<char>('0' + (tenths % 10U)), column);
    column = static_cast<uint8_t>(column + BIG_GLYPH_ADVANCE);
    writeBigFlashTextAt(F(" CM"), column);
  }

  const bool ok = writeBigPixelWindow(DISTANCE_PAGE,
                                      DISTANCE_AREA_START,
                                      DISTANCE_AREA_COLUMNS);
  if (ok)
    distanceAreaDrawn = true;
  return ok;
}
} // namespace

bool oledBegin()
{
  displayReady = false;
  delay(OLED_POWER_ON_DELAY_MS);

  Wire.begin();
  Wire.setClock(OLED_I2C_CLOCK_HZ);
  Wire.setWireTimeout(OLED_I2C_TIMEOUT_US, true);

  const uint8_t address = waitForDisplayAddress();
  if (address == 0)
  {
    printProbeResult(OLED_PRIMARY_ADDRESS, probeDevice(OLED_PRIMARY_ADDRESS));
    printProbeResult(OLED_FALLBACK_ADDRESS, probeDevice(OLED_FALLBACK_ADDRESS));
#if defined(ENABLE_OLED_SERIAL_OUTPUT)
    Serial.println(F("OLED unavailable; display output disabled."));
#endif
    return false;
  }
  displayAddress = address;

#if defined(ENABLE_OLED_SERIAL_OUTPUT)
  Serial.print(F("OLED address selected: 0x"));
  Serial.println(address, HEX);
#endif

  if (!writeCommandList(SH1106_INIT, sizeof(SH1106_INIT)))
  {
#if defined(ENABLE_OLED_SERIAL_OUTPUT)
    Serial.println(F("OLED init command failed."));
    Serial.println(F("OLED unavailable; display output disabled."));
#endif
    return false;
  }
  delay(100);
  if (!writeCommand(0xAF) || !clearDisplay())
  {
#if defined(ENABLE_OLED_SERIAL_OUTPUT)
    Serial.println(F("OLED startup clear failed."));
    Serial.println(F("OLED unavailable; display output disabled."));
#endif
    return false;
  }

  displayReady = true;
  headerInverted = false;
  statusAreaDrawn = false;
  distanceAreaDrawn = false;
  const uint32_t nowMs = millis();
  if (!drawStatusArea(VehicleState::STARTUP_WAIT, false) ||
      !drawCenteredDistanceArea(NAN))
  {
    displayReady = false;
#if defined(ENABLE_OLED_SERIAL_OUTPUT)
    Serial.println(F("OLED startup draw failed; display output disabled."));
#endif
    return false;
  }
  lastDistanceDisplayMs = nowMs;

#if defined(ENABLE_OLED_SERIAL_OUTPUT)
  Serial.print(F("SH1106 OLED ready at 0x"));
  Serial.println(address, HEX);
#endif
  return true;
}

void oledShowStatus(const WaveMeasurement &measurement,
                    VehicleState vehicleState,
                    int pirRaw,
                    bool motionDetected,
                    bool alarmOn)
{
  if (!displayReady)
    return;

  (void)pirRaw;
  (void)motionDetected;

  const bool distanceValid = measurement.status == WaveStatus::VALID;
  const float displayDistance = distanceValid ? measurement.distanceCm : NAN;
  const uint32_t nowMs = millis();

  if (!statusAreaDrawn ||
      displayedVehicleState != vehicleState ||
      headerInverted != alarmOn)
  {
    if (!drawStatusArea(vehicleState, alarmOn))
    {
      displayReady = false;
#if defined(ENABLE_OLED_SERIAL_OUTPUT)
      Serial.println(F("OLED status update failed; display output disabled."));
#endif
      return;
    }
  }

  if (!distanceAreaDrawn ||
      static_cast<uint32_t>(nowMs - lastDistanceDisplayMs) >=
          DISTANCE_DISPLAY_INTERVAL_MS)
  {
    if (!drawCenteredDistanceArea(displayDistance))
    {
      displayReady = false;
#if defined(ENABLE_OLED_SERIAL_OUTPUT)
      Serial.println(F("OLED distance update failed; display output disabled."));
#endif
      return;
    }
    lastDistanceDisplayMs = nowMs;
  }
}
