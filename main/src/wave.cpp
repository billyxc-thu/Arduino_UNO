#include <Arduino.h>
#include <avr/interrupt.h>

#include "programs.h"

namespace
{
constexpr uint8_t TRANSMIT_PIN = A0;
constexpr uint8_t RECEIVE_PIN = A1;

// Timer1 compare interrupt rate: 80 kHz, one interrupt every half-cycle.
constexpr uint32_t WAVE_FREQUENCY_HZ = 40000UL;
constexpr uint16_t TIMER1_COMPARE =
    static_cast<uint16_t>(F_CPU / (WAVE_FREQUENCY_HZ * 2UL) - 1UL);

struct ModeParameters
{
  uint8_t burstCycles;
  uint16_t blankingUs;
  uint32_t maximumEchoUs;
  uint32_t measurementPeriodUs;
};

constexpr ModeParameters LONG_RANGE_PARAMETERS = {10, 1458, 45000UL, 80000UL};
constexpr ModeParameters PARKING_PARAMETERS = {10, 1458, 45000UL, 80000UL};

volatile uint8_t halfCyclesRemaining = 0;
volatile bool burstRunning = false;

uint32_t previousMeasurementStartUs = 0;
uint32_t previousMeasurementPeriodUs = 0;
bool hasPreviousMeasurement = false;

const ModeParameters &parametersFor(WaveMode mode)
{
  return mode == WaveMode::PARKING ? PARKING_PARAMETERS : LONG_RANGE_PARAMETERS;
}

void waitUntilElapsed(uint32_t startUs, uint32_t intervalUs)
{
  while (static_cast<uint32_t>(micros() - startUs) < intervalUs)
  {
  }
}

// Service the 50 ms PIR sampler only during the inter-measurement pacing
// interval. ADC reads are therefore kept out of the ultrasonic burst and echo
// acquisition window.
void waitUntilElapsedServicingPir(uint32_t startUs, uint32_t intervalUs)
{
  while (static_cast<uint32_t>(micros() - startUs) < intervalUs)
  {
    pirUpdate();
  }
}

void transmitBurst(uint8_t cycles)
{
  noInterrupts();

  // Start at the leading edge. The ISR then accounts for all 2*N half-cycle
  // intervals and forces A0 low exactly at the end of the burst.
  PORTC |= _BV(PORTC0);
  halfCyclesRemaining = static_cast<uint8_t>(cycles * 2U);
  burstRunning = true;

  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  OCR1A = TIMER1_COMPARE;
  TIFR1 = _BV(OCF1A);
  TIMSK1 = _BV(OCIE1A);
  TCCR1B = _BV(WGM12) | _BV(CS10);

  interrupts();

  while (burstRunning)
  {
  }
}

bool waitForEcho(uint32_t transmitEndUs,
                 const ModeParameters &parameters,
                 uint32_t &echoTimeUs)
{
  waitUntilElapsed(transmitEndUs, parameters.blankingUs);

  // A1 is expected to be the receiver's conditioned, active-high digital
  // output. Distance is based on the first detected echo edge, not pulse width.
  while (true)
  {
    const uint32_t elapsedUs = static_cast<uint32_t>(micros() - transmitEndUs);
    if (elapsedUs > parameters.maximumEchoUs)
    {
      return false;
    }

    if (PINC & _BV(PINC1))
    {
      echoTimeUs = elapsedUs;
      return true;
    }
  }
}

WaveMeasurement performMeasurement(const ModeParameters &parameters)
{
  transmitBurst(parameters.burstCycles);
  const uint32_t transmitEndUs = micros();

  uint32_t echoTimeUs = 0;
  if (!waitForEcho(transmitEndUs, parameters, echoTimeUs))
  {
    return {WaveStatus::TIMEOUT, 0, 0.0F};
  }

  // At room temperature, round-trip ultrasonic travel is about 58.3 us/cm.
  return {WaveStatus::VALID, echoTimeUs, echoTimeUs / 58.3F};
}
} // namespace

ISR(TIMER1_COMPA_vect)
{
  --halfCyclesRemaining;

  if (halfCyclesRemaining == 0)
  {
    TCCR1B = 0;
    TIMSK1 &= ~_BV(OCIE1A);
    PORTC &= ~_BV(PORTC0);
    burstRunning = false;
    return;
  }

  PINC = _BV(PINC0);
}

void waveBegin()
{
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = 0;
  TIMSK1 = 0;
  TIFR1 = _BV(ICF1) | _BV(OCF1B) | _BV(OCF1A) | _BV(TOV1);
  burstRunning = false;
  interrupts();

  pinMode(TRANSMIT_PIN, OUTPUT);
  digitalWrite(TRANSMIT_PIN, LOW);
  pinMode(RECEIVE_PIN, INPUT);

  hasPreviousMeasurement = false;
}

WaveMeasurement measureDistance(WaveMode mode)
{
  const ModeParameters &parameters = parametersFor(mode);

  if (hasPreviousMeasurement)
  {
    waitUntilElapsedServicingPir(previousMeasurementStartUs,
                                 previousMeasurementPeriodUs);
  }

  previousMeasurementStartUs = micros();
  previousMeasurementPeriodUs = parameters.measurementPeriodUs;
  hasPreviousMeasurement = true;
  return performMeasurement(parameters);
}

WaveMeasurement measureDistanceWithoutPirService(WaveMode mode)
{
  const ModeParameters &parameters = parametersFor(mode);

  if (hasPreviousMeasurement)
  {
    waitUntilElapsed(previousMeasurementStartUs, previousMeasurementPeriodUs);
  }

  previousMeasurementStartUs = micros();
  previousMeasurementPeriodUs = parameters.measurementPeriodUs;
  hasPreviousMeasurement = true;
  return performMeasurement(parameters);
}
