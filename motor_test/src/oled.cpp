#include <Arduino.h>
#include <Wire.h>
#include <avr/pgmspace.h>

#include "gyro.h"
#include "oled.h"

namespace
{
constexpr uint8_t OLED_PRIMARY_ADDRESS = 0x3C;
constexpr uint8_t OLED_FALLBACK_ADDRESS = 0x3D;
constexpr uint8_t SCREEN_PAGES = 8;
constexpr uint8_t SCREEN_COLUMNS = 128;
constexpr uint8_t SH1106_COLUMN_OFFSET = 2;
constexpr uint8_t DATA_BLOCK_BYTES = 16;
constexpr uint32_t OLED_I2C_CLOCK_HZ = 50000UL;
constexpr uint32_t OLED_I2C_TIMEOUT_US = 25000UL;
constexpr uint16_t OLED_POWER_ON_DELAY_MS = 300;
constexpr uint8_t OLED_ADDRESS_ATTEMPTS = 20;
constexpr uint16_t OLED_ADDRESS_RETRY_MS = 100;
constexpr uint16_t OLED_UPDATE_INTERVAL_MS = 100;
constexpr float OLED_HEADING_DEADBAND_DEG = 1.5F;

constexpr uint8_t FONT_WIDTH = 5;
constexpr uint8_t FONT_SCALE = 2;
constexpr uint8_t GLYPH_ADVANCE = FONT_WIDTH + 1;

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
    0xA4        // resume RAM display
};

bool displayReady = false;
uint8_t displayAddress = OLED_PRIMARY_ADDRESS;
uint32_t lastDisplayMs = 0;
const char *lastWord = nullptr;

const uint8_t GLYPH_LEFT[][FONT_WIDTH] PROGMEM = {
    {0x7F, 0x40, 0x40, 0x40, 0x40}, // L
    {0x7F, 0x49, 0x49, 0x49, 0x41}, // E
    {0x7F, 0x09, 0x09, 0x09, 0x06}, // F
    {0x01, 0x01, 0x7F, 0x01, 0x01}  // T
};

const uint8_t GLYPH_RIGHT[][FONT_WIDTH] PROGMEM = {
    {0x7F, 0x09, 0x19, 0x29, 0x46}, // R
    {0x06, 0x49, 0x49, 0x49, 0x31}, // G
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, // H
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, // O
};

const uint8_t GLYPH_STRAIGHT[][FONT_WIDTH] PROGMEM = {
    {0x46, 0x49, 0x49, 0x49, 0x31}, // S
    {0x01, 0x01, 0x7F, 0x01, 0x01}, // T
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, // O (fallback)
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, // W (fallback)
};

const uint8_t GLYPH_EXTRA[][FONT_WIDTH] PROGMEM = {
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, // A
    {0x00, 0x41, 0x7F, 0x41, 0x00}, // I
};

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
  const uint8_t memoryColumn =
      static_cast<uint8_t>(column + SH1106_COLUMN_OFFSET);
  return writeCommand(static_cast<uint8_t>(0xB0 | (page & 0x07))) &&
         writeCommand(static_cast<uint8_t>(0x10 | (memoryColumn >> 4))) &&
         writeCommand(static_cast<uint8_t>(memoryColumn & 0x0F));
}

bool writePage(const uint8_t *pageData)
{
  for (uint8_t offset = 0; offset < SCREEN_COLUMNS;
       offset = static_cast<uint8_t>(offset + DATA_BLOCK_BYTES))
  {
    Wire.clearWireTimeoutFlag();
    Wire.beginTransmission(displayAddress);
    Wire.write(0x40);
    Wire.write(pageData + offset, DATA_BLOCK_BYTES);
    if (!endTransmissionOk())
      return false;
  }
  return true;
}

bool clearPage(uint8_t page)
{
  const uint8_t zeros[DATA_BLOCK_BYTES] = {};
  if (!setPageColumn(page, 0))
    return false;

  for (uint8_t offset = 0; offset < SCREEN_COLUMNS;
       offset = static_cast<uint8_t>(offset + DATA_BLOCK_BYTES))
  {
    Wire.clearWireTimeoutFlag();
    Wire.beginTransmission(displayAddress);
    Wire.write(0x40);
    Wire.write(zeros, DATA_BLOCK_BYTES);
    if (!endTransmissionOk())
      return false;
  }
  return true;
}

bool clearTextArea()
{
  return clearPage(3) && clearPage(4);
}

const uint8_t *glyphFor(char character)
{
  switch (character)
  {
  case 'L': return GLYPH_LEFT[0];
  case 'E': return GLYPH_LEFT[1];
  case 'F': return GLYPH_LEFT[2];
  case 'T': return GLYPH_LEFT[3];
  case 'R': return GLYPH_RIGHT[0];
  case 'I': return GLYPH_EXTRA[1];
  case 'G': return GLYPH_RIGHT[1];
  case 'H': return GLYPH_RIGHT[2];
  case 'S': return GLYPH_STRAIGHT[0];
  case 'A': return GLYPH_EXTRA[0];
  default: return GLYPH_STRAIGHT[2];
  }
}

uint8_t wordLength(const char *word)
{
  uint8_t length = 0;
  while (word[length] != '\0')
    ++length;
  return length;
}

bool drawWord(const char *word)
{
  constexpr uint8_t textTop = 24;
  const uint8_t length = wordLength(word);
  const uint8_t wordWidth = static_cast<uint8_t>(
      length * FONT_WIDTH * FONT_SCALE +
      (length > 0 ? (length - 1U) * FONT_SCALE : 0));
  const uint8_t left = static_cast<uint8_t>((SCREEN_COLUMNS - wordWidth) / 2U);
  uint8_t pageData[SCREEN_COLUMNS] = {};

  if (!clearTextArea())
    return false;

  for (uint8_t page = 3; page <= 4; ++page)
  {
    for (uint8_t x = 0; x < SCREEN_COLUMNS; ++x)
      pageData[x] = 0;

    uint8_t cursorX = left;
    for (uint8_t characterIndex = 0; characterIndex < length;
         ++characterIndex)
    {
      const uint8_t *glyph = glyphFor(word[characterIndex]);
      for (uint8_t sourceColumn = 0; sourceColumn < FONT_WIDTH;
           ++sourceColumn)
      {
        const uint8_t columnBits = pgm_read_byte(glyph + sourceColumn);
        for (uint8_t sourceRow = 0; sourceRow < 7; ++sourceRow)
        {
          if ((columnBits & (1U << sourceRow)) == 0)
            continue;

          for (uint8_t dx = 0; dx < FONT_SCALE; ++dx)
          {
            for (uint8_t dy = 0; dy < FONT_SCALE; ++dy)
            {
              const uint8_t y = static_cast<uint8_t>(
                  textTop + sourceRow * FONT_SCALE + dy);
              if (y / 8U == page)
              {
                const uint8_t x = static_cast<uint8_t>(
                    cursorX + sourceColumn * FONT_SCALE + dx);
                if (x < SCREEN_COLUMNS)
                  pageData[x] |= static_cast<uint8_t>(1U << (y & 0x07U));
              }
            }
          }
        }
      }
      cursorX = static_cast<uint8_t>(cursorX + FONT_WIDTH * FONT_SCALE +
                                     FONT_SCALE);
    }

    if (!setPageColumn(page, 0) || !writePage(pageData))
      return false;
  }
  return true;
}

const char *directionWord()
{
  if (!gyroReady() || !gyroDataValid() || !gyroHeadingHoldActive())
    return "STRAIGHT";

  const float headingErrorDeg = gyroGetHeadingErrorDeg();
  if (headingErrorDeg <= -OLED_HEADING_DEADBAND_DEG)
    return "LEFT";
  if (headingErrorDeg >= OLED_HEADING_DEADBAND_DEG)
    return "RIGHT";
  return "STRAIGHT";
}
} // namespace

bool oledBegin()
{
  displayReady = false;
  lastWord = nullptr;
  delay(OLED_POWER_ON_DELAY_MS);

  Wire.begin();
  Wire.setClock(OLED_I2C_CLOCK_HZ);
  Wire.setWireTimeout(OLED_I2C_TIMEOUT_US, true);

  const uint8_t address = waitForDisplayAddress();
  if (address == 0)
    return false;
  displayAddress = address;

  if (!writeCommandList(SH1106_INIT, sizeof(SH1106_INIT)) ||
      !writeCommand(0xAF))
    return false;

  for (uint8_t page = 0; page < SCREEN_PAGES; ++page)
  {
    if (!clearPage(page))
      return false;
  }

  displayReady = true;
  lastDisplayMs = 0;
  return true;
}

void oledUpdate()
{
  if (!displayReady)
    return;

  const uint32_t nowMs = millis();
  if (lastDisplayMs != 0 &&
      static_cast<uint32_t>(nowMs - lastDisplayMs) <
          OLED_UPDATE_INTERVAL_MS)
    return;

  const char *word = directionWord();
  if (word != lastWord)
  {
    if (!drawWord(word))
    {
      displayReady = false;
      return;
    }
    lastWord = word;
  }
  lastDisplayMs = nowMs;
}
