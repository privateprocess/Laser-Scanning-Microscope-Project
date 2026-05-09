#include "Arduino.h"

#include <driver/dac.h>
#include <math.h>

const int dacPin = 25;      // GPIO25 = DAC1
const int samples = 128;     // Number of points per sine wave cycle
const int freqHz = 1000;    // Output sine wave frequency
uint8_t sineTable[64];      // Lookup table (0-255 for 8-bit DAC)

// Precompute the sine table
void makeSineTable() {
  for (int i = 0; i < samples; i++) {
    float angle = (2 * M_PI * i) / samples;
    sineTable[i] = (uint8_t)(127.5 + 127.5 * sin(angle)); // Map -1..1 to 0..255
  }
}

void setup() {
  dac_output_enable(DAC_CHANNEL_1); // Enable DAC on GPIO25
  makeSineTable();
}

void loop() {
  static int idx = 0;
  dac_output_voltage(DAC_CHANNEL_1, sineTable[idx]);
  idx = (idx + 1) % samples;
  
  // Delay to match desired frequency: 1 / (freq * samples) seconds
  delayMicroseconds(1000000UL / (freqHz * samples));
}


// #ifndef LED_BUILTIN
// #define LED_BUILTIN 2
// #endif

// void setup()
// {
//   // initialize LED digital pin as an output.
//   pinMode(LED_BUILTIN, OUTPUT);
//   Serial.end();
// }

// void loop()
// {
//   // turn the LED on (HIGH is the voltage level)
//   digitalWrite(LED_BUILTIN, HIGH);

//   // wait for a second
//   delay(1000);

//   // turn the LED off by making the voltage LOW
//   digitalWrite(LED_BUILTIN, LOW);

//    // wait for a second
//   delay(1000);
// }
