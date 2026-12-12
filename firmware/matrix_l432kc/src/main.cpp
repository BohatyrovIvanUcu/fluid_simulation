#include <Arduino.h>
#include <cmath>
#include <cstring>

// ==============================================================================
// AUTONOMOUS INTERACTIVE FLUID SIMULATION PENDANT — STM32 FIRMWARE
// ==============================================================================
// Залізо: Nucleo-L432KC (STM32L432, 80 МГц) + матриця p15x16 (216 LED, charlieplex на 16 лініях)
// + акселерометр MPU-6050 / MPU-6500 (модуль GY-521) на бітбенг-I2C. Лінії I2C спільні з матрицею
// через перемички Nucleo: SB16 (PB6 <-> PA6 = L[2]) і SB18 (PB7 <-> PA5 = L[12]).
//
// 1. Фізика рідини Position-Based Fluids + XSPH в'язкість (Macklin & Müller), без динамічної пам'яті.
// 2. POV-сканування: у кожен момент світиться рівно один LED, карта пінів бієктивна.
// 3. MPU читається без хибних I2C START під час сканування, а зависла шина відновлюється сама.
//    D81/D82 стоять між SDA і SCL, тож під час обміну з датчиком вони ледь жевріють — це обмеження
//    макета на Nucleo (усувається розпаюванням SB16/SB18), а не прошивки.
// 4. Енергозбереження: матриця гасне через 60 с без руху або 3 с екраном вниз. Поки темно,
//    ядро спить у режимі STOP1 і раз на 250–600 мс перевіряє акселерометр; будить кулон рух
//    або клавіша з Serial. Справжній MPU-6050 при цьому в циклічному режимі; у клонів MPU-6500
//    він несправний, тож у них лише вимикається гіроскоп.
// 5. Надійність: watchdog, автоматичне відновлення MPU, діагностика по Serial ('h' — довідка).
//
// Вода з реальним часом кадру: 60 FPS, підкроки фізики до 3 мс, швидке сканування через регістри
// GPIO і поверхневий натяг; 22 частинки, параметри підібрані на кулоні (WaterCfg).
// ==============================================================================

// ------------------------------------------------------------------------------
// 0. СОН І WATCHDOG
// ------------------------------------------------------------------------------
// Поки матриця погашена, ядро спить у режимі STOP1 (одиниці мкА). Байт із Serial будить ядро,
// і команда не губиться: для цього UART тактується від HSI.
// Незалежний watchdog перезапускає плату, якщо прошивка зависла на 4 с.

#include <STM32LowPower.h>
#include <IWatchdog.h>
constexpr uint32_t WATCHDOG_TIMEOUT_US = 4000000;

// ------------------------------------------------------------------------------
// 1. КОНФІГУРАЦІЯ МАТРИЦІ CHARLIEPLEXING (16 ЛІНІЙ -> 216 / 240 LED)
// ------------------------------------------------------------------------------
const int NUM_LINES = 16;
const int linePins[NUM_LINES] = {
    PB3,  // L[0]  (D13, на Nucleo тут же зелений LD3)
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

// Межі фізично присутніх світлодіодів у кожному з 15 рядків (кругла форма плати)
const uint8_t rowStart[15] = { 3,  2,  1,  0,  0,  0,  0,  0,  0,  0,  0,  0,  1,  2,  3};
const uint8_t rowEnd[15]   = {12, 13, 14, 15, 15, 15, 15, 15, 15, 15, 15, 15, 14, 13, 12};

// Переведення всіх ліній у Hi-Z + компенсація підтяжок I2C на PA5/PB7 та PA6/PB6
inline void clearAll() {
    for (int i = 0; i < NUM_LINES; i++) {
        pinMode(linePins[i], INPUT);
    }
    pinMode(PA6, INPUT_PULLDOWN);
    pinMode(PB6, INPUT_PULLDOWN);
    pinMode(PA5, INPUT_PULLDOWN);
    pinMode(PB7, INPUT_PULLDOWN);
}

// Точна бієктивна формула (X, Y) -> (індекс лінії анода, індекс лінії катода) для всіх 240 позицій
inline void getLedLines(int x, int y, int &aIdx, int &cIdx) {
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
}

inline void getLedPins(int x, int y, int &anodePin, int &cathodePin) {
    int aIdx, cIdx;
    getLedLines(x, y, aIdx, cIdx);
    anodePin = linePins[aIdx];
    cathodePin = linePins[cIdx];
}

// Піни шини I2C акселерометра MPU6050 (автоматично уточнюються при старті в detectAndInitImu)
namespace ImuPins {
    uint8_t sdaLine = PA5; // Лінія матриці, з'єднана з SDA (PA5 для D4/PB7, або PA6 для D5/PB6)
    uint8_t sclLine = PA6; // Лінія матриці, з'єднана з SCL (PA6 для D5/PB6, або PA5 для D4/PB7)
    uint8_t sdaMcu  = PB7; // Пін Nucleo SDA (D4 = PB7 або D5 = PB6)
    uint8_t sclMcu  = PB6; // Пін Nucleo SCL (D5 = PB6 або D4 = PB7)
}

// Визначена після ImuBus: звільняє шину, якщо MPU-6050 "завис" і тримає SDA в LOW
void releaseStuckI2c();

// ------------------------------------------------------------------------------
// 1a. ШВИДКЕ СКАНУВАННЯ: ІМПУЛЬС LED ПРЯМИМИ ЗАПИСАМИ В РЕГІСТРИ GPIO
// ------------------------------------------------------------------------------
// pinMode() у STM32duino займає кілька мікросекунд, а на один LED таких викликів сім.
// Записи в MODER/PUPDR/BSRR займають десятки наносекунд, тож LED світиться ~95% часу сканування
// замість ~45%. Шина I2C захищена від хибного START (спад SDA при SCL = 1), щоб MPU не затискав
// SDA: якщо катод LED — це SDA, спершу SCL притискається в 0 і робиться пауза 1 мкс.
namespace FastGpio {
    constexpr uint32_t PULL_NONE = 0u;
    constexpr uint32_t PULL_DOWN = 2u; // код PUPDR

    struct Pin {
        GPIO_TypeDef *port;
        uint32_t mask;     // 1 << n
        uint32_t sh2;      // 2 * n: зсув поля в MODER/PUPDR
        uint32_t idlePull; // стан спокою: PULL_DOWN для PA5/PA6 (лінії I2C), інакше PULL_NONE
    };

    Pin line[NUM_LINES];
    Pin sclMcu;               // PB6 або PB7 — пін Nucleo, що зараз працює як SCL
    Pin sdaMcu;               // PB7 або PB6 — пін Nucleo, що зараз працює як SDA
    uint8_t sdaLineIdx = 12;  // індекс лінії матриці, спареної з SDA

    inline Pin make(uint32_t pin) {
        Pin p;
        p.port = digitalPinToPort(pin);
        p.mask = digitalPinToBitMask(pin);
        p.sh2 = 2u * static_cast<uint32_t>(__builtin_ctz(p.mask));
        p.idlePull = (pin == PA5 || pin == PA6) ? PULL_DOWN : PULL_NONE;
        return p;
    }

    // Те саме, що digitalWrite(pin, level) + pinMode(pin, OUTPUT): спершу рівень, потім вихід
    inline void output(const Pin &p, bool high) {
        p.port->BSRR = high ? p.mask : (p.mask << 16);
        p.port->PUPDR &= ~(3u << p.sh2);
        p.port->MODER = (p.port->MODER & ~(3u << p.sh2)) | (1u << p.sh2);
    }
    inline void writeLow(const Pin &p) { p.port->BSRR = p.mask << 16; }
    // Те саме, що pinMode(pin, INPUT / INPUT_PULLDOWN): спершу відпускаємо лінію, потім підтяжка
    inline void input(const Pin &p, uint32_t pull) {
        p.port->MODER &= ~(3u << p.sh2);
        p.port->PUPDR = (p.port->PUPDR & ~(3u << p.sh2)) | (pull << p.sh2);
    }

    // Ролі SDA/SCL можуть помінятися після пошуку MPU-6050 (ImuBus::setPins)
    void syncI2cRoles() {
        sclMcu = make(ImuPins::sclMcu);
        sdaMcu = make(ImuPins::sdaMcu);
        for (int i = 0; i < NUM_LINES; ++i) {
            if (linePins[i] == ImuPins::sdaLine) sdaLineIdx = static_cast<uint8_t>(i);
        }
    }

    void begin() {
        for (int i = 0; i < NUM_LINES; ++i) line[i] = make(linePins[i]);
        syncI2cRoles();
    }

    inline void pulse(uint8_t aIdx, uint8_t cIdx, uint8_t us) {
        const Pin &A = line[aIdx];
        const Pin &C = line[cIdx];
        if (cIdx == sdaLineIdx) {
            output(sclMcu, false);        // SCL = 0 ...
            delayMicroseconds(1);         // ... і MPU-6050 встигає це побачити
            output(C, false);             // SDA падає при SCL = 0: це не START
            input(sclMcu, PULL_DOWN);
            output(A, true);
            delayMicroseconds(us);
            writeLow(A);                  // спершу гасимо анод (якщо це SCL — він падає першим)
            input(A, A.idlePull);
            input(C, PULL_DOWN);          // SDA відпускаємо останнім
        } else if (aIdx == sdaLineIdx) {
            // Анод на SDA: якщо MPU-6050 завис і тримає SDA в LOW, вихід HIGH боровся б із ним
            if ((sdaMcu.port->IDR & sdaMcu.mask) == 0) releaseStuckI2c();
            output(C, false);
            output(A, true);
            delayMicroseconds(us);
            input(A, PULL_DOWN);          // SDA не тягнемо в 0 (це був би START), лише відпускаємо
            writeLow(A);
            input(C, C.idlePull);
        } else {
            output(C, false);
            output(A, true);
            delayMicroseconds(us);
            writeLow(A);
            input(A, A.idlePull);
            input(C, C.idlePull);
        }
    }
}

// ------------------------------------------------------------------------------
// 2. МАТЕМАТИКА ТА ФІЗИЧНЕ ЯДРО СИМУЛЯЦІЇ РІДИНИ (Position-Based Fluids)
// ------------------------------------------------------------------------------
struct Vec2 {
    float x, y;
    constexpr Vec2() : x(0.0f), y(0.0f) {}
    constexpr Vec2(float x_, float y_) : x(x_), y(y_) {}

    constexpr Vec2 operator+(const Vec2& o) const { return Vec2(x + o.x, y + o.y); }
    constexpr Vec2 operator-(const Vec2& o) const { return Vec2(x - o.x, y - o.y); }
    constexpr Vec2 operator*(float s) const { return Vec2(x * s, y * s); }
    constexpr Vec2 operator/(float s) const { return Vec2(x / s, y / s); }

    Vec2& operator+=(const Vec2& o) { x += o.x; y += o.y; return *this; }
    Vec2& operator-=(const Vec2& o) { x -= o.x; y -= o.y; return *this; }
    Vec2& operator*=(float s) { x *= s; y *= s; return *this; }

    constexpr float length_sq() const { return x * x + y * y; }
    float length() const { return sqrtf(length_sq()); }
};

// true, якщо число скінченне (не NaN і не нескінченність); працює без <cmath>-макросів
inline bool isFiniteF(float v) { return (v - v) == 0.0f; }

struct FluidConfig {
    static constexpr uint16_t MAX_PARTICLES = 64;
    static constexpr uint16_t NOMINAL_PARTICLES = 22; // ~48% заповнення кола
    static constexpr float PARTICLE_RADIUS = 0.12f;
    static constexpr float DAMPING = 0.992f;          // Менше тертя для жвавого перетікання води
    static constexpr float REPULSION_STRENGTH = 0.92f;
    static constexpr uint16_t PHYSICAL_LEDS = 216; // 10+12+14 + 9*16 + 14+12+10 = 216 LED!
};

// Параметри води з реальним часом кадру. Одиниця симуляції: 1.0 = 8.5 кроку LED по X (8.2 по Y);
// крок LED на платі p15x16 = 3.5 мм, тож 1.0 ≈ 29.2 мм, а коло води має радіус ~28 мм.
namespace WaterCfg {
    constexpr float UNIT_M        = 0.0292f;               // метрів в одиниці симуляції
    constexpr float REALISM       = 0.207f;                // частка справжнього g; підібрано на кулоні (швидкість ~45% від справжньої)
    constexpr float G_UNITS       = 9.81f / UNIT_M * REALISM; // ~69.5 од/с² на 1 g (справжнє g було б ~336)
    constexpr uint32_t FRAME_US   = 16667;                 // 60 кадрів/с
    constexpr uint32_t MIN_DISPLAY_US = 4000;              // мінімум показу кадру, навіть якщо фізика затяглась
    constexpr float MAX_FRAME_DT  = 0.050f;                // після пауз (друк, сон) не "перестрибуємо"
    constexpr float MAX_SUBSTEP   = 0.003f;                // підкрок <= 3 мс: частинка проходить <= свого радіуса
    constexpr int   MAX_SUBSTEPS  = 17;                    // 50 мс / 3 мс
    constexpr int   ITERATIONS    = 2;                     // ітерацій обмежень на підкрок
    constexpr float DRAG          = 0.30f;                 // 1/с: згасання швидкості; менше = "важча" вода довше зберігає рух
    constexpr float XSPH_PER_S    = 0.18f;                 // XSPH в'язкість на секунду
    constexpr float MAX_SPEED     = 40.0f;                 // од/с (~1.2 м/с), захист від "вибуху"
    constexpr float IMU_TAU       = 0.012f;                // с: згладжування акселерометра
    constexpr uint32_t SCAN_GAP_US = 1200;                 // під час фізики матриця не гасне довше за це
    constexpr float KEY_G_SCALE   = G_UNITS / 18.5f;       // клавіші w/a/s/d: поштовх відносно g (база 18.5)
    constexpr float KEY_IMPULSE_SCALE = 1.94f;             // sqrt(KEY_G_SCALE): той самий "підкид"
}

struct Particle {
    Vec2 pos;
    Vec2 vel;
};

struct HardwareLed {
    Vec2 pos;            // Нормалізована фізична координата [-1.0, 1.0]
    uint8_t anodePin;    // Пін анода STM32
    uint8_t cathodePin;  // Пін катода STM32
    uint8_t anodeLine;   // Індекс лінії анода (0..15), для швидкого сканування
    uint8_t cathodeLine; // Індекс лінії катода (0..15)
    uint8_t pulseUs;     // Тривалість імпульсу свічення (0 = вимкнено, 5..18 мкс)
};

// Яскравість (команда 'b'): LED світиться лише частину свого імпульсу, решту імпульсу він темний.
// Тривалість проходу матриці не змінюється, тож темп кадрів той самий.
constexpr uint8_t MAX_PULSE_US = 18;
uint8_t brightnessPct = 100;
uint8_t pulseOnUs[MAX_PULSE_US + 1];  // імпульс us -> скільки з нього LED світиться
uint8_t pulsePadUs[MAX_PULSE_US + 1]; // ... і скільки темний

void setBrightness(uint8_t pct) {
    brightnessPct = pct;
    for (uint8_t us = 0; us <= MAX_PULSE_US; ++us) {
        uint8_t on = static_cast<uint8_t>((us * pct + 50) / 100);
        if (us > 0 && on == 0) on = 1;
        pulseOnUs[us] = on;
        pulsePadUs[us] = static_cast<uint8_t>(us - on);
    }
}

// Яскравість LED за густиною рідини: короткі імпульси 5/11/18 мкс
inline uint8_t densityToPulse(float density) {
    if (density <= 0.03f) return 0;
    if (density < 0.22f) return 5;   // Тонка кромка хвилі / бризки
    if (density < 0.50f) return 11;  // Середня глибина
    return 18;                       // Яскраве ядро рідини
}

// Те саме з гістерезисом: рівень LED змінюється, лише коли густина відходить від порогу
// densityToPulse (0.03 / 0.22 / 0.50) далі за запас (0.015 / 0.04 / 0.05, це ~0.5 мм руху
// частинки біля поверхні). Без нього LED на поверхні води у спокої блимали б до 20 разів/с
// від шуму акселерометра (~0.004 g) і дрібного тремтіння частинок.
inline uint8_t densityToPulseStable(float density, uint8_t prev) {
    switch (prev) {
        case 0:  if (density <= 0.03f + 0.015f) return 0; break;
        case 5:  if (density > 0.03f - 0.015f && density < 0.22f + 0.04f) return 5; break;
        case 11: if (density >= 0.22f - 0.04f && density < 0.50f + 0.05f) return 11; break;
        case 18: if (density >= 0.50f - 0.05f) return 18; break;
        default: break;
    }
    return densityToPulse(density);
}

// Поверхневий натяг: сусідні частинки на відстані між дотиком (2r) і 2.8r тягнуться одна до одної.
// Сила в частках g (WaterCfg::G_UNITS); стрілки вліво/вправо в терміналі її змінюють.
// Вода збирається в краплі, бризки відриваються й зливаються назад. 0 = без натягу.
constexpr float COHESION_STEPS_G[] = {0.0f, 0.15f, 0.3f, 0.5f, 0.75f, 1.0f, 1.5f, 2.0f, 3.0f};
constexpr int8_t COHESION_STEP_COUNT = sizeof(COHESION_STEPS_G) / sizeof(COHESION_STEPS_G[0]);
int8_t cohesionStep = 2;                       // 0.3 g
float cohesionG = COHESION_STEPS_G[2];
constexpr float COHESION_BREAK_SPEED = 2.0f;   // од/с: при такій швидкості розльоту натяг слабне вдвічі

class EmbeddedFluidSimulator {
public:
    void init() {
        led_count_ = 0;
        for (int y = 0; y < 15; ++y) {
            for (int x = 0; x < 16; ++x) ledAt_[y][x] = -1;
        }
        for (int y = 0; y < 15; ++y) {
            for (int x = rowStart[y]; x <= rowEnd[y]; ++x) {
                if (led_count_ < FluidConfig::PHYSICAL_LEDS) {
                    // Центруємо сітку 16x15 у колі радіуса 1.0 (включно з кутами R15 D228..D237)
                    float nx = (static_cast<float>(x) - 7.5f) / 8.5f;
                    float ny = (static_cast<float>(y) - 7.0f) / 8.2f;
                    int aIdx, cIdx;
                    getLedLines(x, y, aIdx, cIdx);

                    leds_[led_count_].pos = Vec2(nx, ny);
                    leds_[led_count_].anodePin = static_cast<uint8_t>(linePins[aIdx]);
                    leds_[led_count_].cathodePin = static_cast<uint8_t>(linePins[cIdx]);
                    leds_[led_count_].anodeLine = static_cast<uint8_t>(aIdx);
                    leds_[led_count_].cathodeLine = static_cast<uint8_t>(cIdx);
                    leds_[led_count_].pulseUs = 0;
                    ledAt_[y][x] = static_cast<int16_t>(led_count_);
                    ++led_count_;
                }
            }
        }
        resetParticles(FluidConfig::NOMINAL_PARTICLES);
    }

    void resetParticles(uint16_t target_count) {
        particle_count_ = 0;
        const float spacing = 0.135f;
        for (float y = 0.92f; y >= -0.92f && particle_count_ < target_count; y -= spacing) {
            for (int k = 0; k <= 14 && particle_count_ < target_count; ++k) {
                float x = (k == 0) ? 0.0f : ((k & 1) ? -((k + 1) / 2) * spacing : (k / 2) * spacing);
                if (x * x + y * y <= 0.92f) {
                    particles_[particle_count_].pos = Vec2(x, y);
                    particles_[particle_count_].vel = Vec2(0.0f, 0.0f);
                    ++particle_count_;
                }
            }
        }
        for (int i = 0; i < 20; ++i) {
            step(Vec2(0.0f, 9.8f), 0.025f, 0.0f, false);
        }
        for (uint16_t i = 0; i < particle_count_; ++i) {
            particles_[i].vel = Vec2(0.0f, 0.0f);
        }
        render();
    }

    void adjustParticleCount(int delta) {
        if (delta > 0) {
            const float spacing = FluidConfig::PARTICLE_RADIUS * 1.15f;
            for (float y = 0.2f; y >= -0.8f && delta > 0 && particle_count_ < FluidConfig::MAX_PARTICLES; y -= spacing) {
                for (float x = -0.7f; x <= 0.7f && delta > 0 && particle_count_ < FluidConfig::MAX_PARTICLES; x += spacing) {
                    if (x * x + y * y <= 0.75f) {
                        particles_[particle_count_].pos = Vec2(x, y);
                        particles_[particle_count_].vel = Vec2(0.0f, 0.0f);
                        ++particle_count_;
                        --delta;
                    }
                }
            }
        } else if (delta < 0) {
            int rem = -delta;
            if (particle_count_ > static_cast<uint16_t>(rem + 5)) {
                particle_count_ -= rem;
            }
        }
        render();
    }

    void addImpulse(Vec2 impulse) {
        for (uint16_t i = 0; i < particle_count_; ++i) {
            particles_[i].vel += impulse;
        }
    }

    void addRotationalImpulse(float omega) {
        if (fabsf(omega) < 1e-4f) return;
        for (uint16_t i = 0; i < particle_count_; ++i) {
            float r = particles_[i].pos.length();
            if (r > 0.25f) {
                Vec2 v_wall(omega * particles_[i].pos.y, -omega * particles_[i].pos.x);
                float coupling = ((r - 0.25f) / 0.72f) * 0.35f;
                if (coupling > 0.40f) coupling = 0.40f;
                particles_[i].vel += (v_wall - particles_[i].vel) * coupling;
            }
        }
    }

    // Один прохід POV-матриці: по черзі запалює кожен LED з ненульовим імпульсом
    inline void scanOnce() {
        // MPU-6050, що "завис" посеред байта (завада), тримає SDA, а з нею й лінію матриці, в LOW:
        // LED, чий анод має діод до цієї лінії, світили б "привидів", а LED з анодом на ній
        // боролися б із MPU. Звичайно SDA тут HIGH (підтяжка GY-521): одне читання піна на прохід.
        if (digitalRead(ImuPins::sdaMcu) == LOW) releaseStuckI2c();
        for (uint16_t k = 0; k < led_count_; ++k) {
            const uint8_t us = leds_[k].pulseUs;
            if (us == 0) continue;
            FastGpio::pulse(leds_[k].anodeLine, leds_[k].cathodeLine, pulseOnUs[us]);
            if (pulsePadUs[us]) delayMicroseconds(pulsePadUs[us]); // приглушено: решта імпульсу темна
        }
        lastScanEndUs_ = micros();
    }

    // Простий крок фізики з фіксованим dt: ним init() дає воді осісти перед стартом
    void step(Vec2 gravity, float dt, float angular_velocity = 0.0f, bool interleaveScan = true) {
        if (dt <= 0.0f) return;
        if (dt > 0.033f) dt = 0.033f;

        Vec2 old_pos[FluidConfig::MAX_PARTICLES];

        // 1. Передбачення позицій під дією гравітації та обертання кулона
        for (uint16_t i = 0; i < particle_count_; ++i) {
            old_pos[i] = particles_[i].pos;
            particles_[i].vel *= FluidConfig::DAMPING;
            particles_[i].vel += gravity * dt;

            if (fabsf(angular_velocity) > 0.01f) {
                float r = particles_[i].pos.length();
                if (r > 0.25f) {
                    Vec2 v_wall(angular_velocity * particles_[i].pos.y,
                               -angular_velocity * particles_[i].pos.x);
                    float coupling = ((r - 0.25f) / 0.72f) * 0.35f;
                    if (coupling > 0.40f) coupling = 0.40f;
                    particles_[i].vel += (v_wall - particles_[i].vel) * coupling;
                }
            }
            particles_[i].pos += particles_[i].vel * dt;
        }

        // 2. Ітеративне розв'язання геометричних обмежень нестисливості (PBF)
        for (int iter = 0; iter < 4; ++iter) {
            resolveCollisions();
            applyBoundary();
        }

        // Підтримуємо свічення матриці всередині фізичного кроку (нуль пауз = нуль мерехтіння!)
        if (interleaveScan) scanOnce();

        // 3. Оновлення швидкості з реального переміщення: v = (x_new - x_old) / dt
        float inv_dt = 1.0f / dt;
        for (uint16_t i = 0; i < particle_count_; ++i) {
            particles_[i].vel = (particles_[i].pos - old_pos[i]) * inv_dt;
            particles_[i].vel *= FluidConfig::DAMPING;
        }

        // 4. XSPH в'язкість (когезія поверхні та згладжування бризок)
        applyXsph(0.010f);

        // 5. Растеризація частинок на 216 фізичних світлодіодів (без sqrtf!)
        render();
        if (interleaveScan) scanOnce();
    }

    // Крок за реальний час: frameDt — справжній час кадру (с). Фізика ділиться на підкроки
    // <= MAX_SUBSTEP, щоб навіть при сильному g частинка за підкрок проходила не більше радіуса.
    void stepRealtime(Vec2 gravity, float frameDt, float angular_velocity) {
        if (!(frameDt > 0.0f)) return;
        if (frameDt > WaterCfg::MAX_FRAME_DT) frameDt = WaterCfg::MAX_FRAME_DT;
        int n = static_cast<int>(ceilf(frameDt / WaterCfg::MAX_SUBSTEP));
        if (n < 1) n = 1;
        if (n > WaterCfg::MAX_SUBSTEPS) n = WaterCfg::MAX_SUBSTEPS;
        const float h = frameDt / static_cast<float>(n);
        const float inv_h = 1.0f / h;
        const float keep = expf(-WaterCfg::DRAG * h);
        const float visc = WaterCfg::XSPH_PER_S * h;
        const float vmax_sq = WaterCfg::MAX_SPEED * WaterCfg::MAX_SPEED;
        const bool spin = fabsf(angular_velocity) > 0.01f;
        const float spinExp = h / 0.025f; // зчеплення зі стінкою задане на крок 25 мс

        const float cohesionDv = cohesionG * WaterCfg::G_UNITS * h;
        Vec2 old_pos[FluidConfig::MAX_PARTICLES];
        for (int s = 0; s < n; ++s) {
            if (cohesionDv > 0.0f) applyCohesion(cohesionDv);
            for (uint16_t i = 0; i < particle_count_; ++i) {
                Particle &p = particles_[i];
                old_pos[i] = p.pos;
                p.vel = p.vel * keep + gravity * h;
                if (spin) {
                    float r = p.pos.length();
                    if (r > 0.25f) {
                        Vec2 v_wall(angular_velocity * p.pos.y, -angular_velocity * p.pos.x);
                        float coupling = ((r - 0.25f) / 0.72f) * 0.35f;
                        if (coupling > 0.40f) coupling = 0.40f;
                        coupling = 1.0f - powf(1.0f - coupling, spinExp);
                        p.vel += (v_wall - p.vel) * coupling;
                    }
                }
                p.pos += p.vel * h;
            }
            for (int it = 0; it < WaterCfg::ITERATIONS; ++it) {
                resolveCollisions();
                applyBoundary();
            }
            for (uint16_t i = 0; i < particle_count_; ++i) {
                Particle &p = particles_[i];
                p.vel = (p.pos - old_pos[i]) * inv_h;
                const float v2 = p.vel.length_sq();
                if (v2 > vmax_sq) p.vel *= WaterCfg::MAX_SPEED / sqrtf(v2);
            }
            applyXsph(visc);
            // Матриця не гасне під час фізики: прохід сканування між підкроками
            if (micros() - lastScanEndUs_ >= WaterCfg::SCAN_GAP_US) scanOnce();
        }

        // Захист від NaN/нескінченностей (не мало б статися, але кулон не має "зависнути" темним)
        for (uint16_t i = 0; i < particle_count_; ++i) {
            const Particle &p = particles_[i];
            if (!isFiniteF(p.pos.x) || !isFiniteF(p.pos.y) || !isFiniteF(p.vel.x) || !isFiniteF(p.vel.y)) {
                resetParticles(particle_count_);
                return;
            }
        }
        render();
        scanOnce();
    }

    // Показ кадру до моменту deadlineUs (micros())
    void displayUntil(uint32_t deadlineUs) {
        bool first = true;
        while (static_cast<int32_t>(deadlineUs - micros()) > 0) {
            const uint32_t s0 = micros();
            scanOnce();
            if (first) {
                lastScanUs_ = micros() - s0; // для статистики ('t')
                first = false;
            }
        }
    }

    uint32_t lastScanUs() const { return lastScanUs_; }

    uint16_t litCount() const {
        uint16_t n = 0;
        for (uint16_t k = 0; k < led_count_; ++k) {
            if (leds_[k].pulseUs) ++n;
        }
        return n;
    }

private:
    void resolveCollisions() {
        const float min_dist = FluidConfig::PARTICLE_RADIUS * 2.0f;
        const float min_dist_sq = min_dist * min_dist;

        for (uint16_t i = 0; i < particle_count_; ++i) {
            for (uint16_t j = i + 1; j < particle_count_; ++j) {
                Vec2 delta = particles_[i].pos - particles_[j].pos;
                float dist_sq = delta.length_sq();
                if (dist_sq < min_dist_sq && dist_sq > 1e-6f) {
                    float dist = sqrtf(dist_sq);
                    float overlap = min_dist - dist;
                    Vec2 push = (delta / dist) * (0.5f * overlap * FluidConfig::REPULSION_STRENGTH);
                    particles_[i].pos += push;
                    particles_[j].pos -= push;
                }
            }
        }
    }

    void applyBoundary() {
        const float max_radius = 0.96f;
        for (uint16_t i = 0; i < particle_count_; ++i) {
            float dist_sq = particles_[i].pos.length_sq();
            if (dist_sq > max_radius * max_radius) {
                float dist = sqrtf(dist_sq);
                particles_[i].pos *= (max_radius / dist);
            }
        }
    }

    // XSPH в'язкість: c_visc — частка вирівнювання швидкостей сусідів за один крок
    void applyXsph(float c_visc) {
        const float visc_radius = FluidConfig::PARTICLE_RADIUS * 2.2f;
        const float visc_radius_sq = visc_radius * visc_radius;
        const float inv_visc_sq = 1.0f / visc_radius_sq;
        for (uint16_t i = 0; i < particle_count_; ++i) {
            for (uint16_t j = i + 1; j < particle_count_; ++j) {
                Vec2 delta = particles_[i].pos - particles_[j].pos;
                float dist_sq = delta.length_sq();
                if (dist_sq < visc_radius_sq && dist_sq > 1e-6f) {
                    float q = 1.0f - (dist_sq * inv_visc_sq);
                    Vec2 visc_impulse = (particles_[j].vel - particles_[i].vel) * (c_visc * q);
                    particles_[i].vel += visc_impulse;
                    particles_[j].vel -= visc_impulse;
                }
            }
        }
    }

    // Притягання сусідів (поверхневий натяг). dv — прискорення * h, од/с. Сила максимальна посередині
    // між дотиком і радіусом дії, нуль на краях: стиснуту воду не "мне", а далекі краплі не чіпає.
    // Попарно і симетрично, тож загальний імпульс води не змінюється.
    void applyCohesion(float dv) {
        const float dmin = FluidConfig::PARTICLE_RADIUS * 2.0f;
        const float rc = FluidConfig::PARTICLE_RADIUS * 2.8f;
        const float dmin_sq = dmin * dmin, rc_sq = rc * rc;
        const float inv_span = 1.0f / (rc - dmin);
        for (uint16_t i = 0; i < particle_count_; ++i) {
            for (uint16_t j = i + 1; j < particle_count_; ++j) {
                const Vec2 delta = particles_[j].pos - particles_[i].pos;
                const float d2 = delta.length_sq();
                if (d2 <= dmin_sq || d2 >= rc_sq) continue;
                const float d = sqrtf(d2);
                const float t = (d - dmin) * inv_span;
                // Частинки, що швидко розлітаються (бризки), натяг майже не тримає: спокійна вода
                // тримається купкою, а сильний хлюпіт розривається на краплі
                const Vec2 dvel = particles_[j].vel - particles_[i].vel;
                float sep = (dvel.x * delta.x + dvel.y * delta.y) / d; // >0 — розлітаються
                if (sep < 0.0f) sep = 0.0f;
                const float r = sep * (1.0f / COHESION_BREAK_SPEED);
                const float keep = 1.0f / (1.0f + r * r);
                const Vec2 pull = delta * (0.5f * dv * 4.0f * t * (1.0f - t) * keep / d);
                particles_[i].vel += pull;
                particles_[j].vel -= pull;
            }
        }
    }

    void render() {
        renderToLedsGrid();
    }

    // Те саме ядро, але кожна частинка перевіряє лише ~25 сусідніх LED (замість усіх 216).
    // Яскравість LED — сума внесків (1 - d^2 / R^2)^3 від частинок у радіусі впливу.
    void renderToLedsGrid() {
        const float influence_radius = FluidConfig::PARTICLE_RADIUS * 2.05f;
        const float influence_sq = influence_radius * influence_radius;
        const float inv_influence_sq = 1.0f / influence_sq;

        for (uint16_t k = 0; k < led_count_; ++k) density_[k] = 0.0f;
        for (uint16_t i = 0; i < particle_count_; ++i) {
            const float px = particles_[i].pos.x;
            const float py = particles_[i].pos.y;
            if (!isFiniteF(px) || !isFiniteF(py)) continue;
            int x0 = static_cast<int>(floorf((px - influence_radius) * 8.5f + 7.5f)) - 1;
            int x1 = static_cast<int>(ceilf((px + influence_radius) * 8.5f + 7.5f)) + 1;
            int y0 = static_cast<int>(floorf((py - influence_radius) * 8.2f + 7.0f)) - 1;
            int y1 = static_cast<int>(ceilf((py + influence_radius) * 8.2f + 7.0f)) + 1;
            if (x0 < 0) x0 = 0;
            if (x1 > 15) x1 = 15;
            if (y0 < 0) y0 = 0;
            if (y1 > 14) y1 = 14;
            for (int y = y0; y <= y1; ++y) {
                for (int x = x0; x <= x1; ++x) {
                    const int k = ledAt_[y][x];
                    if (k < 0) continue;
                    const float dx = leds_[k].pos.x - px;
                    const float dy = leds_[k].pos.y - py;
                    const float d2 = dx * dx + dy * dy;
                    if (d2 < influence_sq) {
                        const float q = 1.0f - d2 * inv_influence_sq;
                        density_[k] += q * q * q;
                    }
                }
            }
        }
        for (uint16_t k = 0; k < led_count_; ++k) leds_[k].pulseUs = densityToPulseStable(density_[k], leds_[k].pulseUs);
    }

    float density_[FluidConfig::PHYSICAL_LEDS];
    uint32_t lastScanEndUs_ = 0;

    Particle particles_[FluidConfig::MAX_PARTICLES];
    uint16_t particle_count_ = 0;
    HardwareLed leds_[FluidConfig::PHYSICAL_LEDS];
    uint16_t led_count_ = 0;
    int16_t ledAt_[15][16];  // (рядок, стовпець) -> індекс LED або -1
    uint32_t lastScanUs_ = 0; // тривалість першого проходу матриці в останньому кадрі
};

// ------------------------------------------------------------------------------
// 3. БЕЗКОНФЛІКТНИЙ OPEN-DRAIN ДРАЙВЕР MPU6050 НА D5 (PB6) ТА D4 (PB7)
// ------------------------------------------------------------------------------
// Щоб I2C не засвічував матрицю:
// 1. Під час транзакції всі 14 інших ліній матриці в INPUT (Hi-Z): інакше підтяжка на них подавала б
//    +3.3 В на аноди діагоналей, коли SCL (L[2]) або SDA (L[12]) опускаються в 0 В.
// 2. Лише чистий Open-Drain (INPUT_PULLUP, < 0.15 мА), ніколи OUTPUT HIGH: інакше через D81
//    (між D5 і D4) йшов би прямий струм ~25 мА.
// Шина працює бітбенгом через pinMode(), тож на біт іде кілька мікросекунд (порядку 50–100 кГц);
// точний час одного читання друкує команда 't'.
namespace ImuBus {
    int pinSda = PB7;     // D4
    int pinSdaPair = PA5; // парний пін через SB18
    int pinScl = PB6;     // D5
    int pinSclPair = PA6; // парний пін через SB16

    void setPins(int scl, int sda) {
        pinScl = scl;
        pinSclPair = (scl == PB6) ? PA6 : PA5;
        pinSda = sda;
        pinSdaPair = (sda == PB7) ? PA5 : PA6;

        ImuPins::sclMcu  = static_cast<uint8_t>(pinScl);
        ImuPins::sclLine = static_cast<uint8_t>(pinSclPair);
        ImuPins::sdaMcu  = static_cast<uint8_t>(pinSda);
        ImuPins::sdaLine = static_cast<uint8_t>(pinSdaPair);
        FastGpio::syncI2cRoles();
    }

    // Усі 14 не-I2C ліній матриці залишаються в INPUT (Hi-Z), щоб струм через діагоналі = 0!
    inline void beginBus() {
        pinMode(PA5, INPUT_PULLUP);
        pinMode(PA6, INPUT_PULLUP);
        pinMode(PB6, INPUT_PULLUP);
        pinMode(PB7, INPUT_PULLUP);
    }

    // Чистий Open-Drain: НІКОЛИ не вмикаємо OUTPUT HIGH між D5 і D4 (щоб D81/D82 не світилися!)
    inline void sdaHigh() {
        pinMode(pinSdaPair, INPUT_PULLUP);
        pinMode(pinSda, INPUT_PULLUP);
    }
    inline void sdaLow() {
        pinMode(pinSdaPair, INPUT);
        pinMode(pinSda, OUTPUT);
        digitalWrite(pinSda, LOW);
    }
    // Лінія піднімається лише через підтяжки, а на ній ще й десятки LED матриці (ємність):
    // чекаємо, поки вона справді стане HIGH, але не довше ~20 мкс (якщо шина зіпсована)
    inline void waitHigh(int pin) {
        for (int i = 0; i < 64 && digitalRead(pin) == LOW; ++i) {
        }
    }
    inline void sclHigh() {
        pinMode(pinSclPair, INPUT_PULLUP);
        pinMode(pinScl, INPUT_PULLUP);
        waitHigh(pinScl); // SCL веде лише Nucleo, тож тут він має піднятися завжди
    }
    inline void sclLow() {
        pinMode(pinSclPair, INPUT);
        pinMode(pinScl, OUTPUT);
        digitalWrite(pinScl, LOW);
    }
    inline void i2cDelay() { delayMicroseconds(1); }

    // Якщо MPU6050 утримує SDA в LOW (обірвана транзакція) — до 9 тактів SCL, потім STOP
    void recoverBusIfStuck() {
        sdaHigh();
        sclHigh();
        delayMicroseconds(2);
        waitHigh(pinSda);
        if (digitalRead(pinSda) == LOW) {
            for (int i = 0; i < 9; ++i) {
                sclLow(); i2cDelay();
                sclHigh(); i2cDelay();
                if (digitalRead(pinSda) == HIGH) break;
            }
            // STOP (SDA 0 -> 1 при SCL = 1) повертає MPU6050 у стан очікування
            sclLow(); i2cDelay();
            sdaLow(); i2cDelay();
            sclHigh(); i2cDelay();
            sdaHigh(); i2cDelay();
        }
    }

    void start() {
        sdaHigh(); sclHigh(); i2cDelay();
        sdaLow(); i2cDelay();
        sclLow(); i2cDelay();
    }

    void stop() {
        sdaLow(); i2cDelay();
        sclHigh(); i2cDelay();
        sdaHigh(); i2cDelay();
    }

    bool writeByte(uint8_t b) {
        for (int i = 7; i >= 0; --i) {
            if ((b >> i) & 1) sdaHigh(); else sdaLow();
            i2cDelay();
            sclHigh(); i2cDelay();
            sclLow(); i2cDelay();
        }
        sdaHigh(); i2cDelay();
        sclHigh(); i2cDelay();
        bool ack = (digitalRead(pinSda) == LOW);
        sclLow(); i2cDelay();
        return ack;
    }

    uint8_t readByte(bool sendAck) {
        uint8_t b = 0;
        sdaHigh();
        for (int i = 7; i >= 0; --i) {
            i2cDelay();
            sclHigh(); i2cDelay();
            if (digitalRead(pinSda)) b |= (1 << i);
            sclLow();
        }
        if (sendAck) sdaLow(); else sdaHigh();
        i2cDelay();
        sclHigh(); i2cDelay();
        sclLow(); i2cDelay();
        sdaHigh();
        return b;
    }

    bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
        beginBus();
        recoverBusIfStuck();
        start();
        if (!writeByte(addr << 1)) { stop(); clearAll(); return false; }
        if (!writeByte(reg)) { stop(); clearAll(); return false; }
        if (!writeByte(val)) { stop(); clearAll(); return false; }
        stop();
        clearAll();
        return true;
    }

    bool readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
        beginBus();
        recoverBusIfStuck();
        start();
        if (!writeByte(addr << 1)) { stop(); clearAll(); return false; }
        if (!writeByte(reg)) { stop(); clearAll(); return false; }
        start();
        if (!writeByte((addr << 1) | 1)) { stop(); clearAll(); return false; }
        for (uint8_t i = 0; i < len; ++i) {
            buf[i] = readByte(i + 1 < len);
        }
        stop();
        clearAll();
        return true;
    }
}

enum ImuType { IMU_NONE = 0, IMU_MPU6050, IMU_LSM6DS3 };
ImuType activeImu = IMU_NONE;
uint8_t imuAddr = 0;
uint8_t imuWhoAmI = 0; // 0x68 = MPU-6050; 0x70/0x71/0x73 = модулі-клони на MPU-6500/9250/9255

// Компенсація кута припаювання MPU6050 на платі (45 градусів = PI/4 рад за замовчуванням)
float imuAngleRad = 0.78539816f;
float lastRawAx = 0.70710678f;
float lastRawAy = 0.70710678f;
float lastRawAz = 0.0f;

void calibrateImuDown() {
    if (lastRawAx * lastRawAx + lastRawAy * lastRawAy > 0.09f) {
        // Повертаємо систему координат так, щоб поточний вектор (lastRawAx, lastRawAy) дивився строго вниз (0, +g)
        imuAngleRad = atan2f(lastRawAx, lastRawAy);
    }
}

void releaseStuckI2c() {
    if (activeImu == IMU_NONE) return;            // без модуля нема й підтяжок: SDA і так LOW
    ImuBus::waitHigh(ImuBus::pinSda);             // після імпульсу з катодом на SDA лінія ще піднімається
    if (digitalRead(ImuBus::pinSda) == HIGH) return;
    ImuBus::beginBus();
    ImuBus::recoverBusIfStuck();                  // до 9 тактів SCL і STOP
    clearAll();                                   // назад у стан спокою сканування
}

inline bool isMpu6500Family() {
    return imuWhoAmI == 0x70 || imuWhoAmI == 0x71 || imuWhoAmI == 0x73;
}

// Робоча конфігурація MPU-6050; true, якщо всі записи підтверджені (ACK)
bool initMpuRegs(uint8_t a) {
    bool ok = ImuBus::writeReg(a, 0x6B, 0x00);   // PWR_MGMT_1: прокинутися (без SLEEP і CYCLE)
    ok = ok && ImuBus::writeReg(a, 0x19, 0x07);  // SMPLRT_DIV = 7
    ok = ok && ImuBus::writeReg(a, 0x1A, 0x03);  // CONFIG: DLPF 44 Гц
    ok = ok && ImuBus::writeReg(a, 0x1B, 0x00);  // GYRO_CONFIG: +/-250 dps
    ok = ok && ImuBus::writeReg(a, 0x1C, 0x00);  // ACCEL_CONFIG: +/-2g
    ok = ok && ImuBus::writeReg(a, 0x6C, 0x07);  // PWR_MGMT_2: гіроскоп у standby (не читається, -~3 мА)
    return ok;
}

// Пошук MPU-6050: обидва порядки SDA/SCL і обидві адреси. Повертає true, якщо знайдено.
bool detectAndInitImu() {
    const int sclCandidates[2] = {PB6, PB7};
    const int sdaCandidates[2] = {PB7, PB6};
    const uint8_t mpuAddrs[2] = {0x68, 0x69};

    for (int p = 0; p < 2; ++p) {
        ImuBus::setPins(sclCandidates[p], sdaCandidates[p]);

        for (uint8_t a : mpuAddrs) {
            if (initMpuRegs(a)) {
                activeImu = IMU_MPU6050;
                imuAddr = a;
                uint8_t who = 0;
                imuWhoAmI = ImuBus::readRegs(a, 0x75, &who, 1) ? who : 0;
                if (isMpu6500Family()) {
                    ImuBus::writeReg(a, 0x1D, 0x03); // ACCEL_CONFIG2: у MPU-6500 фільтр акселерометра окремий, 44.8 Гц
                }
                Serial.print("MPU6050 OK addr=0x");
                Serial.print(a, HEX);
                Serial.print(" who=0x");
                Serial.println(imuWhoAmI, HEX);
                return true;
            }
        }
    }
    activeImu = IMU_NONE;
    ImuBus::setPins(PB6, PB7);
    return false;
}

// ---- Читання акселерометра і стан здоров'я IMU ----
uint8_t  imuFailStreak = 0;  // невдалих читань поспіль
uint32_t imuFailTotal = 0;
uint32_t imuRecoveries = 0;
uint32_t imuReadCount = 0;
uint32_t imuReadUsSum = 0;

bool readAccelRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
    if (activeImu != IMU_MPU6050) return false;
    const uint32_t t0 = micros();
    const bool ok = ImuBus::readRegs(imuAddr, reg, buf, len);
    imuReadUsSum += micros() - t0;
    ++imuReadCount;
    return ok;
}

inline void noteImuResult(bool ok) {
    if (ok) {
        imuFailStreak = 0;
        return;
    }
    if (imuFailStreak < 255) ++imuFailStreak;
    ++imuFailTotal;
}

// X, Y, Z (6 байтів)
bool readAccelG(float &ax, float &ay, float &az) {
    if (activeImu != IMU_MPU6050) return false;
    uint8_t b[6];
    bool ok = readAccelRegs(0x3B, b, 6);
    int16_t rx = 0, ry = 0, rz = 0;
    if (ok) {
        rx = (int16_t)((b[0] << 8) | b[1]);
        ry = (int16_t)((b[2] << 8) | b[3]);
        rz = (int16_t)((b[4] << 8) | b[5]);
        ok = !((rx == -1 && ry == -1 && rz == -1) || (rx == 0 && ry == 0 && rz == 0));
    }
    noteImuResult(ok);
    if (ok) {
        ax = rx / 16384.0f;
        ay = ry / 16384.0f;
        az = rz / 16384.0f;
    }
    return ok;
}

// Відновлення IMU: після 10 невдалих читань поспіль — повторна ініціалізація (раз на 1 с),
// після 3 невдалих спроб — повний пошук; якщо MPU нема, кулон працює як без нього
// (вода тече вниз, керування з клавіатури) і шукає MPU раз на 5 с.
constexpr uint8_t  IMU_FAILS_BEFORE_REINIT   = 10;
constexpr uint32_t IMU_REINIT_PERIOD_MS      = 1000;
constexpr uint8_t  IMU_REINITS_BEFORE_SEARCH = 3;
constexpr uint32_t IMU_SEARCH_PERIOD_MS      = 5000;
uint32_t imuLastServiceMs = 0;
uint8_t  imuReinitTries = 0;

void restartMotionTracking(); // розділ 3a

void serviceImuHealth() {
    const uint32_t now = millis();
    if (activeImu == IMU_NONE) {
        if (now - imuLastServiceMs >= IMU_SEARCH_PERIOD_MS) {
            imuLastServiceMs = now;
            if (detectAndInitImu()) {
                imuFailStreak = 0;
                ++imuRecoveries;
                restartMotionTracking(); // таймер згасання — з нуля, а не з часу до втрати IMU
            }
        }
        return;
    }
    if (imuFailStreak < IMU_FAILS_BEFORE_REINIT) {
        imuReinitTries = 0;
        return;
    }
    if (now - imuLastServiceMs < IMU_REINIT_PERIOD_MS) return;
    imuLastServiceMs = now;
    if (imuReinitTries < IMU_REINITS_BEFORE_SEARCH) {
        ++imuReinitTries;
        if (initMpuRegs(imuAddr)) {
            ++imuRecoveries;
            Serial.println("IMU: re-init");
        }
        return; // лічильник невдач обнулить лише вдале читання
    }
    imuReinitTries = 0;
    Serial.println("IMU: lost, searching");
    if (detectAndInitImu()) {
        imuFailStreak = 0;
        ++imuRecoveries;
        restartMotionTracking();
    } else {
        Serial.println("IMU: not found, keyboard mode");
    }
}

// ------------------------------------------------------------------------------
// 3a. ЕНЕРГОЗБЕРЕЖЕННЯ: ГАСІННЯ МАТРИЦІ, КОЛИ КУЛОН НЕ ВИКОРИСТОВУЮТЬ
// ------------------------------------------------------------------------------
// Матриця гасне, якщо кулон нерухомий IDLE_TO_DARK_MS або лежить екраном вниз
// FACEDOWN_TO_DARK_MS. Світиться знову, щойно кулон зрушили (зміна g > WAKE_THR_G),
// або від команди з Serial. Поки темно, фізика й сканування стоять.
// Ядро в STOP, прокидається раз на 250 мс (перші ~20 с), далі раз на 600 мс, читає акселерометр
// (MPU-6050 у циклічному режимі; клон MPU-6500 — у звичайному) і засинає знову. Ядро будить і
// байт із Serial. Якщо Serial використовували останні 5 хв, замість STOP працює легкий сон
// __WFI: команди виконуються одразу, а IMU опитується частіше.
// Справжнє "вимкнено" (0 мА) дає лише вимикач у розриві "+" акумулятора.
constexpr uint32_t IDLE_TO_DARK_MS     = 60000; // нерухомо 60 с -> темно
constexpr uint32_t FACEDOWN_TO_DARK_MS = 3000;  // екраном вниз 3 с -> темно
constexpr float    MOTION_THR_G   = 0.025f; // зміна g, яка вважається рухом
constexpr float    MOTION_FAST_ALPHA = 0.3f; // згладжування семплів перед порівнянням (шум MPU ~0.003-0.008 g)
constexpr float    WAKE_THR_G     = 0.12f;  // зміна g відносно моменту згасання, яка будить матрицю
constexpr float    FACE_DOWN_Z_G  = 0.85f;  // |az| понад це = кулон лежить пласко
// Знак az, коли кулон лежить ЕКРАНОМ ВНИЗ. На фото плану Б модуль GY-521 приклеєний до звороту
// матриці написами назовні, тобто вісь +Z дивиться від LED; екраном вниз це дає az ≈ +1 g.
// Перевірка: покласти кулон екраном вниз і надіслати 'i' — третє число має бути близько +1.
constexpr float    FACE_DOWN_SIGN = +1.0f;
constexpr uint32_t DARK_POLL_FAST_MS   = 250;   // глибокий сон: перші DARK_FAST_POLLS пробуджень
constexpr uint32_t DARK_POLL_SLOW_MS   = 600;   // глибокий сон: далі рідше
constexpr uint16_t DARK_FAST_POLLS     = 80;    // ~20 с
constexpr uint8_t  DARK_FAIL_WAKE      = 3;     // стільки невдалих читань у темряві -> світимо (краще світити, ніж "померти")
constexpr uint32_t SERIAL_KEEPAWAKE_MS = 300000;

enum DarkReason : uint8_t { DARK_IDLE, DARK_FACEDOWN, DARK_COMMAND };
enum WakeReason : uint8_t { WAKE_MOTION, WAKE_SERIAL, WAKE_IMU_FAIL };

bool ledsDark = false;
bool keepAwake = false;           // команда 'k': не гасити автоматично (демонстрація)
uint32_t lastMotionMs = 0;
bool faceDown = false;
uint32_t faceDownSinceMs = 0;
bool baseValid = false;
float baseAx = 0.0f, baseAy = 0.0f, baseAz = 0.0f; // повільна "база" для виявлення руху
float fastAx = 0.0f, fastAy = 0.0f, fastAz = 0.0f; // згладжений поточний семпл
bool darkRefValid = false;
bool darkRefFresh = false;        // опору ще не підтвердив другий семпл
float darkAx = 0.0f, darkAy = 0.0f, darkAz = 0.0f; // положення в момент згасання
bool darkPending = false;         // рух помічено, чекаємо на підтвердження
uint32_t darkCandMs = 0;
uint32_t darkCandSleeps = 0;      // deepSleeps на момент кандидата: у STOP millis() майже стоїть
float candAx = 0.0f, candAy = 0.0f, candAz = 0.0f;
// Поодинокий хибний семпл (напр. -0.15 0.19 0.31 замість 0.02 0.00 1.00, так поводиться клон MPU-6500
// одразу після зміни режиму) не повинен будити кулон. Тому будимо лише тоді, коли зсув підтвердив
// новий семпл щонайменше через DARK_CONFIRM_MS (довше за період семплів MPU: 200 мс у 6050, 128 мс у 6500)
// або після хоча б одного глибокого сну (він триває >= 250 мс, а millis() тоді майже не йде).
constexpr uint32_t DARK_CONFIRM_MS = 210;
uint16_t darkPolls = 0;
uint32_t deepSleeps = 0;
uint32_t lastSerialRxMs = 0;
bool serialUsed = false;
bool frameClockValid = false;     // після сну перший кадр починається "з нуля"

inline bool serialRecentlyUsed() {
    return serialUsed && (millis() - lastSerialRxMs < SERIAL_KEEPAWAKE_MS);
}

// Рух рахуємо заново, таймер згасання — з нуля (після пробудження або появи IMU)
void restartMotionTracking() {
    lastMotionMs = millis();
    faceDown = false;
    baseValid = false;
}

void goDark(DarkReason why) {
    ledsDark = true;
    darkRefValid = false; // опорне положення беремо з першого ж читання в темряві
    darkPending = false;
    darkPolls = 0;
    clearAll();
    // MPU у циклічний режим: лише акселерометр, сам прокидається кілька разів на секунду
    // (~20 мкА замість ~0.5 мА). Порядок важливий: спершу частота, потім CYCLE.
    // Модулі-клони на MPU-6500 (who=0x70) у циклічному режимі віддають сміття (перевірено на платі:
    // замерзлий хибний семпл або Z ≈ 0 замість 1 g), тож для них акселерометр лишається у звичайному
    // режимі з вимкненим гіроскопом (~0.45 мА). Справжній MPU-6050 іде в циклічний режим (~20 мкА).
    if (activeImu == IMU_MPU6050 && !isMpu6500Family()) {
        ImuBus::writeReg(imuAddr, 0x6C, 0x47);     // PWR_MGMT_2: LP_WAKE_CTRL=1 (5 Гц), гіроскоп standby
        ImuBus::writeReg(imuAddr, 0x6B, 0x28);     // PWR_MGMT_1: CYCLE=1, TEMP_DIS=1, SLEEP=0
    }
    Serial.println(why == DARK_FACEDOWN ? "LEDs off (face down)"
                 : why == DARK_COMMAND  ? "LEDs off (command)"
                                        : "LEDs off (idle)");
}

void wakeLeds(WakeReason why) {
    ledsDark = false;
    // MPU назад у звичайний режим (як у initMpuRegs)
    if (activeImu == IMU_MPU6050) {
        ImuBus::writeReg(imuAddr, 0x6B, 0x00);
        ImuBus::writeReg(imuAddr, 0x6C, 0x07);
    }
    restartMotionTracking();
    frameClockValid = false;
    Serial.println(why == WAKE_SERIAL   ? "LEDs on (serial)"
                 : why == WAKE_IMU_FAIL ? "LEDs on (IMU not responding)"
                                        : "LEDs on (motion)");
}

// Викликається на кожен новий семпл акселерометра (у g, без повороту на 45°)
void onAccelSample(float ax, float ay, float az) {
    const uint32_t now = millis();

    if (ledsDark) {
        if (!darkRefValid) {
            darkAx = ax; darkAy = ay; darkAz = az;
            darkRefValid = true;
            darkRefFresh = true;
            darkPending = false;
            return;
        }
        const float dx = ax - darkAx, dy = ay - darkAy, dz = az - darkAz;
        if (dx * dx + dy * dy + dz * dz <= WAKE_THR_G * WAKE_THR_G) {
            darkPending = false;   // на місці: попередній "рух" був хибним семплом
            darkRefFresh = false;
            return;
        }
        if (darkRefFresh) {
            // Перші два семпли не збіглися: хибною могла бути сама опора — беремо новішу (лише раз)
            darkAx = ax; darkAy = ay; darkAz = az;
            darkRefFresh = false;
            return;
        }
        if (darkPending) {
            const float cx = ax - candAx, cy = ay - candAy, cz = az - candAz;
            if (cx * cx + cy * cy + cz * cz <= WAKE_THR_G * WAKE_THR_G) {
                if (now - darkCandMs >= DARK_CONFIRM_MS || deepSleeps != darkCandSleeps) wakeLeds(WAKE_MOTION);
                return;            // той самий зсув, але ще замало часу: чекаємо новий семпл MPU
            }
        }
        darkPending = true;        // новий кандидат на рух
        darkCandMs = now;
        darkCandSleeps = deepSleeps;
        candAx = ax; candAy = ay; candAz = az;
        return;
    }

    if (!baseValid) {
        baseAx = fastAx = ax;
        baseAy = fastAy = ay;
        baseAz = fastAz = az;
        baseValid = true;
        lastMotionMs = now;
    }
    // Швидке згладжування прибирає шум датчика; повільна база запам'ятовує положення, в якому кулон лежить
    fastAx += (ax - fastAx) * MOTION_FAST_ALPHA;
    fastAy += (ay - fastAy) * MOTION_FAST_ALPHA;
    fastAz += (az - fastAz) * MOTION_FAST_ALPHA;
    const float dx = fastAx - baseAx, dy = fastAy - baseAy, dz = fastAz - baseAz;
    if (dx * dx + dy * dy + dz * dz > MOTION_THR_G * MOTION_THR_G) lastMotionMs = now;
    baseAx += dx * 0.05f;
    baseAy += dy * 0.05f;
    baseAz += dz * 0.05f;

    if (az * FACE_DOWN_SIGN > FACE_DOWN_Z_G) {
        if (!faceDown) { faceDown = true; faceDownSinceMs = now; }
    } else {
        faceDown = false;
    }
}

// Чи час гасити матрицю (лише з IMU: без нього кулон керується з клавіатури)
void updateLedPower() {
    if (activeImu == IMU_NONE || ledsDark || keepAwake || !baseValid) return;
    if (imuFailStreak >= DARK_FAIL_WAKE) return; // IMU зараз не відповідає: темрява одразу ж і скінчилася б
    const uint32_t now = millis();
    if (faceDown && now - faceDownSinceMs > FACEDOWN_TO_DARK_MS) {
        goDark(DARK_FACEDOWN);
    } else if (now - lastMotionMs > IDLE_TO_DARK_MS) {
        goDark(DARK_IDLE);
    }
}

// Перед STOP усі лінії матриці, I2C і вільний PA12 -> аналоговий режим: без підтяжок
// (на I2C вони боролися б із резисторами GY-521, ~0.27 мА) і без струму плаваючих входів.
// Шина I2C лишається в HIGH через резистори GY-521. Наступна транзакція I2C
// (beginBus/clearAll) сама повертає піни у звичайний стан.
void parkPinsForSleep() {
    for (int i = 0; i < NUM_LINES; ++i) pinMode(linePins[i], INPUT_ANALOG);
    pinMode(PB6, INPUT_ANALOG);
    pinMode(PB7, INPUT_ANALOG);
    pinMode(PA12, INPUT_ANALOG);
}

inline void feedWatchdog() {
    IWatchdog.reload();
}

// Один "тик" темного режиму: глянути на акселерометр (чи не зрушили кулон) і заснути
void sleepWhileDark() {
    float ax, ay, az;
    if (readAccelG(ax, ay, az)) {
        lastRawAx = ax;
        lastRawAy = ay;
        lastRawAz = az;
        onAccelSample(ax, ay, az); // зрушили -> wakeLeds()
    } else if (activeImu != IMU_NONE && imuFailStreak >= DARK_FAIL_WAKE) {
        wakeLeds(WAKE_IMU_FAIL);   // далі відновленням займається serviceImuHealth()
    }
    if (!ledsDark) return;

    // Без IMU (погасили командою 'z') глибокий сон не потрібен: будити було б нічим, крім Serial
    if (activeImu != IMU_NONE && !serialRecentlyUsed()) {
        parkPinsForSleep();
        Serial.flush(); // дописати повідомлення, поки UART має такт
        feedWatchdog();
        // Помічений рух перевіряємо швидко (наступний семпл через 250 мс), а не через 600 мс
        const uint32_t ms = (darkPending || darkPolls < DARK_FAST_POLLS) ? DARK_POLL_FAST_MS : DARK_POLL_SLOW_MS;
        if (darkPolls < 0xFFFF) ++darkPolls;
        // Байт, що прийшов, поки ядро не спало (читання IMU, HAL_Delay після STOP), уже в буфері
        // і нового переривання не дасть: без цієї перевірки команда чекала б наступного пробудження.
        if (Serial.available() > 0) return;
        LowPower.deepSleep(ms); // повертається за RTC або раніше, якщо прийшов байт із Serial
        ++deepSleeps;
        return;
    }
    // Легкий сон ~20 мс: SysTick будить щомілісекунди, UART приймає команди (байт обриває сон)
    for (int i = 0; i < 20 && Serial.available() == 0; ++i) __WFI();
}

// Бібліотека Low Power після кожного виходу зі STOP чекає HAL_Delay(10). Стандартний HAL_Delay
// крутить ядро на 80 МГц; ця версія чекає так само довго, але ядро між тиками SysTick спить.
extern "C" void HAL_Delay(uint32_t Delay) {
    const uint32_t start = HAL_GetTick();
    uint32_t wait = Delay;
    if (wait < HAL_MAX_DELAY) wait += static_cast<uint32_t>(HAL_GetTickFreq());
    while ((HAL_GetTick() - start) < wait) {
        __WFI();
    }
}

// ------------------------------------------------------------------------------
// 3b. РУХ КУЛОНА З MPU-6050 -> ГРАВІТАЦІЯ ДЛЯ ФІЗИКИ
// ------------------------------------------------------------------------------
// Зчитування для води з реальним часом: кожен кадр, 6 байтів. Показ акселерометра (разом
// з прискореннями від струшування) прямо стає силою тяжіння для води, як у справжній посудині.
bool readImuRealtime(float dt, Vec2 &gravity) {
    static Vec2 filtered_g(0.0f, WaterCfg::G_UNITS);
    static bool hasValidReading = false;
    if (activeImu == IMU_NONE) return false;

    float ax_g, ay_g, az_g;
    if (readAccelG(ax_g, ay_g, az_g)) {
        lastRawAx = ax_g;
        lastRawAy = ay_g;
        lastRawAz = az_g;
        onAccelSample(ax_g, ay_g, az_g);

        const float c = cosf(imuAngleRad);
        const float s = sinf(imuAngleRad);
        const Vec2 raw_g((ax_g * c - ay_g * s) * WaterCfg::G_UNITS,
                         (ax_g * s + ay_g * c) * WaterCfg::G_UNITS);
        if (!hasValidReading) {
            filtered_g = raw_g;
            hasValidReading = true;
        } else {
            const float alpha = 1.0f - expf(-dt / WaterCfg::IMU_TAU);
            filtered_g += (raw_g - filtered_g) * alpha;
        }
    }
    gravity = filtered_g;
    return hasValidReading;
}

// ------------------------------------------------------------------------------
// 4. ГОЛОВНИЙ ЦИКЛ ПРОШИВКИ + КЕРУВАННЯ З CLI / IMU
// ------------------------------------------------------------------------------
EmbeddedFluidSimulator fluidSim;
bool autoRotate = false;
float autoAngle = 0.0f;
float rotateSpeed = 0.12f;
Vec2 dynamicAcc(0.0f, 0.0f);

constexpr float IMPULSE_SCALE = WaterCfg::KEY_IMPULSE_SCALE;

// Статистика для команди 't' (вікно — від попереднього 't')
struct Stats {
    uint32_t sinceMs = 0;
    uint32_t frames = 0;
    uint32_t frameUsMax = 0;
    uint64_t frameUsSum = 0;
    uint64_t physUsSum = 0;
    uint64_t scanUsSum = 0;
    uint32_t scans = 0;
    uint32_t imuReadsAtStart = 0;
    uint32_t imuUsAtStart = 0;
};
Stats stats;
uint32_t statLastLoopUs = 0;
bool statLoopValid = false;

inline void noteFrame(uint32_t nowUs) {
    if (statLoopValid) {
        const uint32_t d = nowUs - statLastLoopUs;
        ++stats.frames;
        stats.frameUsSum += d;
        if (d > stats.frameUsMax) stats.frameUsMax = d;
    }
    statLastLoopUs = nowUs;
    statLoopValid = true;
}

void resetStats() {
    stats = Stats();
    stats.sinceMs = millis();
    stats.imuReadsAtStart = imuReadCount;
    stats.imuUsAtStart = imuReadUsSum;
}

void printStats() {
    const uint32_t now = millis();
    const float sec = (now - stats.sinceMs) / 1000.0f;
    Serial.print("fw=WATER");
    Serial.print(" fast_scan="); Serial.print(1);
    Serial.print(" deep_sleep="); Serial.print(1);
    Serial.print(" serial_wake="); Serial.print(1);
    Serial.print(" wdt="); Serial.println(1);
    Serial.print("frames: fps=");
    Serial.print(sec > 0.0f ? stats.frames / sec : 0.0f, 1);
    if (stats.frames) {
        Serial.print(" frame_avg_us="); Serial.print((uint32_t)(stats.frameUsSum / stats.frames));
        Serial.print(" frame_max_us="); Serial.print(stats.frameUsMax);
        Serial.print(" physics_us="); Serial.print((uint32_t)(stats.physUsSum / stats.frames));
    }
    if (stats.scans) {
        Serial.print(" scan_us="); Serial.print((uint32_t)(stats.scanUsSum / stats.scans));
    }
    Serial.print(" lit="); Serial.print(fluidSim.litCount());
    Serial.print(" bright="); Serial.print(brightnessPct); Serial.println("%");
    const uint32_t reads = imuReadCount - stats.imuReadsAtStart;
    Serial.print("imu: ");
    if (activeImu == IMU_NONE) {
        Serial.print("none");
    } else {
        Serial.print("addr=0x"); Serial.print(imuAddr, HEX);
        Serial.print(" who=0x"); Serial.print(imuWhoAmI, HEX);
    }
    Serial.print(" reads/s="); Serial.print(sec > 0.0f ? reads / sec : 0.0f, 1);
    if (reads) {
        Serial.print(" read_us="); Serial.print((imuReadUsSum - stats.imuUsAtStart) / reads);
    }
    Serial.print(" fails="); Serial.print(imuFailTotal);
    Serial.print(" recoveries="); Serial.println(imuRecoveries);
    Serial.print("power: dark="); Serial.print(ledsDark);
    Serial.print(" keep_awake="); Serial.print(keepAwake);
    Serial.print(" idle_s="); Serial.print((now - lastMotionMs) / 1000.0f, 1);
    Serial.print(" deep_sleeps="); Serial.println(deepSleeps);
    resetStats();
}

// Швидкість води стрілками вгору/вниз: кожен крок = +/-10% швидкості (гравітація x1.21 / :1.21,
// бо швидкість росте як корінь із g). Діє до перезавантаження.
int8_t speedStep = 0;
float gravityMul = 1.0f;
constexpr int8_t SPEED_STEP_MIN = -12; // ~32%
constexpr int8_t SPEED_STEP_MAX = 12;  // ~314%

void changeSpeed(int8_t delta) {
    int s = speedStep + delta;
    if (s < SPEED_STEP_MIN) s = SPEED_STEP_MIN;
    if (s > SPEED_STEP_MAX) s = SPEED_STEP_MAX;
    speedStep = static_cast<int8_t>(s);
    const float speed = powf(1.1f, static_cast<float>(speedStep));
    gravityMul = speed * speed;
    Serial.print("speed "); Serial.print(static_cast<int>(speed * 100.0f + 0.5f));
    Serial.print("% (gravity x"); Serial.print(gravityMul, 2); Serial.println(")");
}

void changeCohesion(int8_t delta) {
    int c = cohesionStep + delta;
    if (c < 0) c = 0;
    if (c >= COHESION_STEP_COUNT) c = COHESION_STEP_COUNT - 1;
    cohesionStep = static_cast<int8_t>(c);
    cohesionG = COHESION_STEPS_G[cohesionStep];
    Serial.print("cohesion "); Serial.print(cohesionG, 2); Serial.println(" g");
}

void printHelp() {
    Serial.println("keys: w/a/s/d push, e/r spin, space auto-rotate, f/v rotate speed, x shake,");
    Serial.println("      +/- particles, 1..5 water level, c calibrate 'down',");
    Serial.println("      z LEDs off, k keep awake (no auto-off), b brightness,");
    Serial.println("      arrows up/down water speed +/-10%, left/right surface tension -/+,");
    Serial.println("      i accel x y z, t stats, h help");
}

// Повертає false, якщо такої команди нема (\r, \n, шум на лінії)
bool handleSerialCommand(char c) {
    switch (c) {
        case ' ':
            autoRotate = !autoRotate;
            break;
        case 'f': case 'F':
            if (rotateSpeed < 0.35f) rotateSpeed += 0.03f;
            break;
        case 'v': case 'V':
            if (rotateSpeed > 0.03f) rotateSpeed -= 0.03f;
            break;
        case 'e': case 'E':
            autoRotate = false;
            fluidSim.addRotationalImpulse(6.0f * IMPULSE_SCALE);
            break;
        case 'r': case 'R':
            autoRotate = false;
            fluidSim.addRotationalImpulse(-6.0f * IMPULSE_SCALE);
            break;
        case 'a': case 'A':
            autoRotate = false;
            fluidSim.addImpulse(Vec2(-4.2f, -1.0f) * IMPULSE_SCALE);
            dynamicAcc.x -= 32.0f;
            break;
        case 'd': case 'D':
            autoRotate = false;
            fluidSim.addImpulse(Vec2(4.2f, -1.0f) * IMPULSE_SCALE);
            dynamicAcc.x += 32.0f;
            break;
        case 'w': case 'W':
            autoRotate = false;
            fluidSim.addImpulse(Vec2(0.0f, -5.5f) * IMPULSE_SCALE);
            dynamicAcc.y -= 35.0f;
            break;
        case 's': case 'S':
            autoRotate = false;
            fluidSim.addImpulse(Vec2(0.0f, 4.0f) * IMPULSE_SCALE);
            dynamicAcc.y += 24.0f;
            break;
        case 'x': case 'X': {
            autoRotate = false;
            float rx = ((millis() % 40) - 20) * 0.25f;
            float ry = (((millis() >> 3) % 40) - 20) * 0.25f;
            fluidSim.addImpulse(Vec2(rx, ry) * IMPULSE_SCALE);
            dynamicAcc.x += rx * 10.0f;
            dynamicAcc.y += ry * 10.0f;
            break;
        }
        case '+': case '=':
            fluidSim.adjustParticleCount(8);
            break;
        case '-': case '_':
            fluidSim.adjustParticleCount(-8);
            break;
        case '1':
            fluidSim.resetParticles(8);
            break;
        case '2':
            fluidSim.resetParticles(18);
            break;
        case '3':
            fluidSim.resetParticles(28);
            break;
        case '4':
            fluidSim.resetParticles(40);
            break;
        case '5':
            fluidSim.resetParticles(52);
            break;
        case 'c': case 'C':
            autoRotate = false;
            dynamicAcc = Vec2(0.0f, 0.0f);
            calibrateImuDown();
            fluidSim.resetParticles(FluidConfig::NOMINAL_PARTICLES);
            break;
        case 'z': case 'Z':
            goDark(DARK_COMMAND);
            break;
        case 'k': case 'K':
            keepAwake = !keepAwake;
            lastMotionMs = millis();
            Serial.println(keepAwake ? "keep awake: ON (no auto-off)" : "keep awake: OFF");
            break;
        case 'b': case 'B':
            setBrightness((brightnessPct >= 100) ? 60 : (brightnessPct >= 60) ? 35 : 100);
            Serial.print("brightness "); Serial.print(brightnessPct); Serial.println("%");
            break;
        case 'i': case 'I':
            // Сирі дані акселерометра в g: ax ay az (для перевірки FACE_DOWN_SIGN)
            Serial.print(lastRawAx, 3); Serial.print(' ');
            Serial.print(lastRawAy, 3); Serial.print(' ');
            Serial.println(lastRawAz, 3);
            break;
        case 't': case 'T':
            printStats();
            break;
        case 'h': case 'H': case '?':
            printHelp();
            break;
        default:
            return false;
    }
    return true;
}

// Команди з клавіатури (./build/fluid_sim_cli або Serial Monitor)
void pollSerial() {
    while (Serial.available() > 0) {
        const char c = static_cast<char>(Serial.read());
        // Стрілки термінала приходять як ESC [ A / ESC [ B (або ESC O A): ловимо їх до звичайних
        // команд, бо 'A' — це "вліво", а 'B' — яскравість. Решта послідовностей ковтається.
        static uint8_t escState = 0;      // 0 — звичайні байти, 1 — був ESC, 2 — був ESC [
        static uint32_t escMs = 0;
        if (escState != 0 && millis() - escMs > 100) escState = 0; // окремо натиснутий Esc
        if (c == 0x1B) { escState = 1; escMs = millis(); continue; }
        if (escState == 1) {
            escState = (c == '[' || c == 'O') ? 2 : 0;
            continue;
        }
        if (escState == 2) {
            if (c >= '0' && c <= '9') continue; // параметри (напр. ESC [ 1 ; 5 A) — чекаємо літеру
            if (c == ';') continue;
            escState = 0;
            if (c == 'A') changeSpeed(+1);
            else if (c == 'B') changeSpeed(-1);
            else if (c == 'C') changeCohesion(+1); // вправо: сильніший поверхневий натяг
            else if (c == 'D') changeCohesion(-1); // вліво: слабший
            else continue;                         // інші клавіші (Home, F1...) — ігноруємо
        } else
        // Невідомі байти (\r, \n, шум при під'єднанні USB) не вмикають матрицю і не заважають сну
        if (!handleSerialCommand(c)) continue;
        lastSerialRxMs = millis();
        serialUsed = true;
        // Діагностика ('i', 't', 'h') і 'z' матрицю не вмикають; решта команд вмикає
        // і рахується як активність (таймер згасання починається знову)
        const bool quiet = (c == 'i' || c == 'I' || c == 't' || c == 'T' || c == 'h' || c == 'H' ||
                            c == '?' || c == 'z' || c == 'Z');
        if (quiet) continue;
        if (ledsDark) wakeLeds(WAKE_SERIAL);
        else lastMotionMs = millis();
    }
}

void setup() {
    // Оскільки L[0] = PB3, піни UART (PA2/PA15) повністю вільні!
    setBrightness(100);
    Serial.begin(115200);
    pinMode(PA12, INPUT);
    clearAll();
    FastGpio::begin();
    delay(60); // Час на стабілізацію живлення MPU6050
    fluidSim.init();
    detectAndInitImu();
    lastMotionMs = millis();
    LowPower.begin();
    LowPower.enableWakeupFrom(&Serial, nullptr); // UART від HSI: байт будить ядро; сон — STOP1
    if (IWatchdog.isReset(true)) Serial.println("NOTE: restarted by watchdog");
    __HAL_DBGMCU_FREEZE_IWDG(); // поки програматор зупинив ядро, watchdog теж стоїть
    IWatchdog.begin(WATCHDOG_TIMEOUT_US);
    resetStats();
    Serial.println("Fluid pendant: WATER (realistic water). 'h' = help");
}

uint32_t lastPhysUs = 0;
uint32_t nextFrameUs = 0;

void loop() {
    feedWatchdog();

    // 1. Команди з клавіатури
    pollSerial();

    // 2. Енергозбереження: поки матриця погашена, фізика й сканування стоять
    if (ledsDark) {
        statLoopValid = false;
        sleepWhileDark();
        return;
    }
    serviceImuHealth();

    // 3. Справжній час кадру
    const uint32_t nowUs = micros();
    if (!frameClockValid) {
        lastPhysUs = nowUs - WaterCfg::FRAME_US;
        nextFrameUs = nowUs;
        frameClockValid = true;
        statLoopValid = false;
    }
    noteFrame(nowUs);
    float dt = static_cast<float>(nowUs - lastPhysUs) * 1e-6f;
    lastPhysUs = nowUs;
    if (dt > WaterCfg::MAX_FRAME_DT) dt = WaterCfg::MAX_FRAME_DT;

    // 4. Сила тяжіння з MPU-6050 (кожен кадр) або з клавіатури
    Vec2 total_g(0.0f, WaterCfg::G_UNITS);
    float current_omega = 0.0f;
    const bool imuOk = readImuRealtime(dt, total_g);
    updateLedPower();
    if (ledsDark) return;

    if (imuOk) {
        total_g += dynamicAcc * WaterCfg::KEY_G_SCALE;
    } else if (autoRotate) {
        autoAngle += rotateSpeed * (dt / 0.025f);
        current_omega = rotateSpeed / 0.025f;
        total_g = Vec2(sinf(autoAngle) * WaterCfg::G_UNITS, cosf(autoAngle) * WaterCfg::G_UNITS);
    } else {
        total_g = Vec2(dynamicAcc.x * WaterCfg::KEY_G_SCALE,
                       WaterCfg::G_UNITS + dynamicAcc.y * WaterCfg::KEY_G_SCALE);
    }
    const float decay = powf(0.93f, dt / 0.025f);
    dynamicAcc *= decay;
    if (fabsf(dynamicAcc.x) < 0.2f) dynamicAcc.x = 0.0f;
    if (fabsf(dynamicAcc.y) < 0.2f) dynamicAcc.y = 0.0f;

    // 5. Фізика за справжній час кадру
    const uint32_t p0 = micros();
    fluidSim.stepRealtime(total_g * gravityMul, dt, current_omega);
    stats.physUsSum += micros() - p0;

    // 6. Показ кадру до наступної межі 60 Гц (рівний темп кадрів)
    nextFrameUs += WaterCfg::FRAME_US;
    const uint32_t afterPhys = micros();
    if (static_cast<int32_t>(nextFrameUs - afterPhys) < static_cast<int32_t>(WaterCfg::MIN_DISPLAY_US)) {
        nextFrameUs = afterPhys + WaterCfg::MIN_DISPLAY_US; // фізика не встигла: не накопичуємо відставання
    }
    fluidSim.displayUntil(nextFrameUs);
    stats.scanUsSum += fluidSim.lastScanUs();
    ++stats.scans;
}
