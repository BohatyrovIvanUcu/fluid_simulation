#include <Arduino.h>

// ==============================================================================
// DEBUG FIRMWARE: ALL 216 LEDs ON (STM32 Nucleo-L432KC Charlieplexing Matrix)
// ==============================================================================
// Простий тест плати: постійно сканує й засвічує всі 216 фізичних світлодіодів
// без фізики, без IMU та без зайвої логіки (зі збереженим захистом I2C-ліній).
// ==============================================================================

constexpr int NUM_LINES = 16;
constexpr int PHYSICAL_LEDS = 216;
constexpr uint8_t PULSE_US = 20; // Яскравість: 216 * ~24 мкс ≈ 5.2 мс (~190 Гц, без мерехтіння)

const int linePins[NUM_LINES] = {
    PB3,  // L[0]  (D13)
    PA4,  // L[1]  (A3)
    PA6,  // L[2]  (A5, паралельно PB6/D5 через SB16)
    PA8,  // L[3]  (D9)
    PA10, // L[4]  (D0)
    PB5,  // L[5]  (D11)
    PB0,  // L[6]  (D3)
    PB1,  // L[7]  (D6)
    PB4,  // L[8]  (D12)
    PA11, // L[9]  (D10)
    PA9,  // L[10] (D1)
    PA7,  // L[11] (A6)
    PA5,  // L[12] (A4, паралельно PB7/D4 через SB18)
    PA3,  // L[13] (A2)
    PA1,  // L[14] (A1)
    PA0   // L[15] (A0)
};

// Межі фізично присутніх світлодіодів у кожному з 15 рядків (кругла плата)
const uint8_t rowStart[15] = { 3,  2,  1,  0,  0,  0,  0,  0,  0,  0,  0,  0,  1,  2,  3};
const uint8_t rowEnd[15]   = {12, 13, 14, 15, 15, 15, 15, 15, 15, 15, 15, 15, 14, 13, 12};

struct LedPair {
    uint8_t anodePin;
    uint8_t cathodePin;
};

LedPair leds[PHYSICAL_LEDS];
uint16_t ledCount = 0;

inline void clearAll() {
    for (int i = 0; i < NUM_LINES; ++i) {
        pinMode(linePins[i], INPUT);
    }
    // Компенсація підтяжок I2C (SB16/SB18), щоб не було фантомних засвіток
    pinMode(PA6, INPUT_PULLDOWN);
    pinMode(PB6, INPUT_PULLDOWN);
    pinMode(PA5, INPUT_PULLDOWN);
    pinMode(PB7, INPUT_PULLDOWN);
}

inline void getLedPins(int x, int y, int &anodePin, int &cathodePin) {
    int aIdx, cIdx;
    if (((x + y) & 1) == 0) {
        cIdx = (((x + y) >> 1) - 1 + 16) & 15;
        aIdx = (cIdx - (y + 1) + 16) & 15;
    } else if (x == 15) {
        cIdx = ((y >> 1) + 7) & 15;
        aIdx = (cIdx - (y + 1) + 16) & 15;
    } else {
        aIdx = (((x + y - 1) >> 1) + 16) & 15;
        cIdx = (aIdx - (y + 1) + 16) & 15;
    }
    anodePin = linePins[aIdx];
    cathodePin = linePins[cIdx];
}

inline void pulseLedSafe(uint8_t aPin, uint8_t cPin, uint8_t us) {
    if (cPin == PA5) {
        // Захист від хибного I2C START на MPU6050, якщо він підключений на PB6/PB7
        digitalWrite(PB6, LOW);
        pinMode(PB6, OUTPUT);
        digitalWrite(cPin, LOW);
        pinMode(cPin, OUTPUT);
        pinMode(PB6, INPUT_PULLDOWN);

        digitalWrite(aPin, HIGH);
        pinMode(aPin, OUTPUT);

        delayMicroseconds(us);

        digitalWrite(aPin, LOW);
        pinMode(aPin, (aPin == PA5 || aPin == PA6) ? INPUT_PULLDOWN : INPUT);
        pinMode(cPin, INPUT_PULLDOWN);
    } else if (aPin == PA5) {
        digitalWrite(cPin, LOW);
        pinMode(cPin, OUTPUT);
        digitalWrite(aPin, HIGH);
        pinMode(aPin, OUTPUT);

        delayMicroseconds(us);

        pinMode(aPin, INPUT_PULLDOWN);
        digitalWrite(aPin, LOW);
        pinMode(cPin, (cPin == PA5 || cPin == PA6) ? INPUT_PULLDOWN : INPUT);
    } else {
        digitalWrite(cPin, LOW);
        pinMode(cPin, OUTPUT);
        digitalWrite(aPin, HIGH);
        pinMode(aPin, OUTPUT);

        delayMicroseconds(us);

        digitalWrite(aPin, LOW);
        pinMode(aPin, (aPin == PA5 || aPin == PA6) ? INPUT_PULLDOWN : INPUT);
        pinMode(cPin, (cPin == PA5 || cPin == PA6) ? INPUT_PULLDOWN : INPUT);
    }
}

void setup() {
    pinMode(PA12, INPUT);
    clearAll();

    ledCount = 0;
    for (int y = 0; y < 15; ++y) {
        for (int x = rowStart[y]; x <= rowEnd[y]; ++x) {
            if (ledCount < PHYSICAL_LEDS) {
                int aPin, cPin;
                getLedPins(x, y, aPin, cPin);
                leds[ledCount].anodePin = static_cast<uint8_t>(aPin);
                leds[ledCount].cathodePin = static_cast<uint8_t>(cPin);
                ++ledCount;
            }
        }
    }
}

void loop() {
    for (uint16_t i = 0; i < ledCount; ++i) {
        pulseLedSafe(leds[i].anodePin, leds[i].cathodePin, PULSE_US);
    }
}
