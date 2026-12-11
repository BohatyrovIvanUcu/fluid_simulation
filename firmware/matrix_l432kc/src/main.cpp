#include <Arduino.h>
#include <dwt.h>
#include <cmath>
#include <cstring>

// ==============================================================================
// AUTONOMOUS INTERACTIVE FLUID SIMULATION PENDANT — STM32 FIRMWARE (WITH STOP2 SLEEP)
// ==============================================================================
// Повна інтеграція:
// 1. Фізичний рушій Position-Based Fluids (Macklin & Müller) + XSPH в'язкість
//    із вашого core/fluid_sim.cpp (нуль динамічних алокацій, O(1) пам'ять).
// 2. Драйвер круглої Charlieplexing-матриці 16x15 (216 фізичних LED з 240)
//    із точною бієктивною картою пінів та високочастотним POV без мерехтіння.
// 3. Безконфліктний драйвер MPU6050 на D5 (PB6) та D4 (PB7) із захистом від
//    хибних I2C START-умов під час сканування матриці (без засвітки D81/D82
//    та без фантомних діагоналей).
// 4. Апаратний режим глибокого сну STM32L4 STOP2 + RTC WakeUp + MPU6050
//    Low-Power Cycle Mode (20 Гц, гіроскоп вимкнено) із пробудженням від
//    сильного струшування (2-етапна перевірка без хибних спрацьовувань).
// ==============================================================================

// ------------------------------------------------------------------------------
// 1. КОНФІГУРАЦІЯ МАТРИЦІ CHARLIEPLEXING (16 ЛІНІЙ -> 216 / 240 LED)
// ------------------------------------------------------------------------------
const int NUM_LINES = 16;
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

// Точна бієктивна формула (X, Y) -> (Anode, Cathode) для всіх 240 позицій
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

// Піни шини I2C акселерометра MPU6050 (автоматично уточнюються при старті в detectAndInitImu)
namespace ImuPins {
    uint8_t sdaLine = PA5; // Лінія матриці, з'єднана з SDA (PA5 для D4/PB7, або PA6 для D5/PB6)
    uint8_t sclLine = PA6; // Лінія матриці, з'єднана з SCL (PA6 для D5/PB6, або PA5 для D4/PB7)
    uint8_t sdaMcu  = PB7; // Пін Nucleo SDA (D4 = PB7 або D5 = PB6)
    uint8_t sclMcu  = PB6; // Пін Nucleo SCL (D5 = PB6 або D4 = PB7)
}

// Безконфліктний імпульс одного світлодіода:
// Захищає шину I2C (SCL/SDA) від хибної умови START (переходу SDA HIGH->LOW при SCL == HIGH),
// щоб MPU6050 ніколи не затискав лінію SDA в нуль і не засвічував D81/D82 чи фантомні діагоналі!
inline void pulseLedSafe(uint8_t aPin, uint8_t cPin, uint8_t us) {
    const uint8_t sdaLine = ImuPins::sdaLine;
    const uint8_t sclMcu  = ImuPins::sclMcu;

    if (cPin == sdaLine) {
        // Перед тим як опустити SDA в LOW, коротко притискаємо SCL в LOW,
        // щоб спад SDA відбувся при SCL == 0 (це НЕ є умовою I2C START для MPU6050!)
        digitalWrite(sclMcu, LOW);
        pinMode(sclMcu, OUTPUT);
        digitalWrite(cPin, LOW);
        pinMode(cPin, OUTPUT);
        pinMode(sclMcu, INPUT_PULLDOWN);

        digitalWrite(aPin, HIGH);
        pinMode(aPin, OUTPUT);

        delayMicroseconds(us);

        // Спочатку гасимо анод (якщо це SCL — він падає в LOW першим), потім відпускаємо SDA
        digitalWrite(aPin, LOW);
        pinMode(aPin, (aPin == PA5 || aPin == PA6) ? INPUT_PULLDOWN : INPUT);
        pinMode(cPin, INPUT_PULLDOWN);
    } else if (aPin == sdaLine) {
        digitalWrite(cPin, LOW);
        pinMode(cPin, OUTPUT);
        digitalWrite(aPin, HIGH);
        pinMode(aPin, OUTPUT);

        delayMicroseconds(us);

        // Відключаємо драйвер 3.3V на PA5 (SDA) без вмикання PB6 (SCL) у LOW —
        // тоді між PA5 (анод D82) і PB6/PA6 (катод D82) ніколи не виникає напруга!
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

struct FluidConfig {
    static constexpr uint16_t MAX_PARTICLES = 64;
    static constexpr uint16_t NOMINAL_PARTICLES = 28; // 60% заповнення (як у CLI)
    static constexpr float PARTICLE_RADIUS = 0.12f;
    static constexpr float DAMPING = 0.992f;          // Менше тертя для жвавого перетікання води
    static constexpr float REPULSION_STRENGTH = 0.92f;
    static constexpr float GRAVITY_SCALE = 18.5f;     // Прискорений масштаб гравітації для малого кулона (~1.9g)
    static constexpr uint16_t PHYSICAL_LEDS = 216; // 10+12+14 + 9*16 + 14+12+10 = 216 LED!
};

// ------------------------------------------------------------------------------
// НАЛАШТУВАННЯ РЕЖИМУ СНУ (STM32L4 STOP2 + RTC + MPU6050 CYCLE MODE)
// ------------------------------------------------------------------------------
struct SleepConfig {
    static constexpr uint32_t BOOT_GRACE_MS          = 10000; // Перші 10 с після старту сон заблоковано (страховка)
    static constexpr uint32_t IDLE_TIMEOUT_MS        = 25000; // 25 с повної нерухомості -> перехід у сон
    static constexpr float    IDLE_MOTION_THRESH_G   = 0.08f; // Зміна прискорення > 0.08g в 3D скидає таймер сну
    static constexpr uint32_t FADE_OUT_MS            = 900;   // Плавне затухання матриці ~0.9 с перед сном

    static constexpr uint16_t SLEEP_POLL_MS          = 250;   // Інтервал патрулювання RTC у глибокому сні (4 Гц)
    static constexpr uint16_t CONFIRM_POLL_MS        = 50;    // Швидка перевірка після 1-го поштовху (20 Гц)
    static constexpr uint8_t  CONFIRM_WINDOW_TICKS   = 26;    // Вікно підтвердження: 26 * 50 мс = 1.3 с

    // 2-етапне пробудження по реальній зміні 3D-прискорення deltaG (X, Y, Z, ±4g):
    // Не прив'язуємось до абсолютного |a| == 1.0g, щоб заводський offset датчика не будив плату в спокої!
    static constexpr float    WAKE_FIRST_DELTA_G     = 0.55f; // 1-й поштовх: відкриває вікно підтвердження (LED вимкнені)
    static constexpr float    WAKE_CONFIRM_DELTA_G   = 0.75f; // Поріг сильного ривка у вікні підтвердження
    static constexpr uint8_t  WAKE_REQUIRED_PEAKS    = 2;     // Потрібно 2 сильні піки за 1.3 с
    static constexpr uint8_t  WAKE_PEAK_COOLDOWN     = 2;     // Мін. 100 мс (2 тики) між піками: 1 удар != 2 піки

    static constexpr uint8_t  MAX_I2C_FAILS_IN_SLEEP = 12;    // Аварійний вихід зі сну, якщо I2C не відповідає
};

struct Particle {
    Vec2 pos;
    Vec2 vel;
};

struct HardwareLed {
    Vec2 pos;          // Нормалізована фізична координата [-1.0, 1.0]
    uint8_t anodePin;  // Пін анода STM32
    uint8_t cathodePin;// Пін катода STM32
    uint8_t pulseUs;   // Тривалість імпульсу свічення (0 = вимкнено, 4..18 мкс)
};

class EmbeddedFluidSimulator {
public:
    void init() {
        led_count_ = 0;
        for (int y = 0; y < 15; ++y) {
            for (int x = rowStart[y]; x <= rowEnd[y]; ++x) {
                if (led_count_ < FluidConfig::PHYSICAL_LEDS) {
                    // Центруємо сітку 16x15 у колі радіуса 1.0 (включно з кутами R15 D228..D237)
                    float nx = (static_cast<float>(x) - 7.5f) / 8.5f;
                    float ny = (static_cast<float>(y) - 7.0f) / 8.2f;
                    int aPin, cPin;
                    getLedPins(x, y, aPin, cPin);

                    leds_[led_count_].pos = Vec2(nx, ny);
                    leds_[led_count_].anodePin = static_cast<uint8_t>(aPin);
                    leds_[led_count_].cathodePin = static_cast<uint8_t>(cPin);
                    leds_[led_count_].pulseUs = 0;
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
        renderToLeds();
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
        renderToLeds();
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

    // Один швидкий прохід POV-матриці (~1.1 мс) — викликається і в циклі, і між підкроками фізики
    inline void scanOnce() {
        for (uint16_t k = 0; k < led_count_; ++k) {
            uint8_t us = leds_[k].pulseUs;
            if (us == 0) continue;
            pulseLedSafe(leds_[k].anodePin, leds_[k].cathodePin, us);
        }
    }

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
        const float visc_radius = FluidConfig::PARTICLE_RADIUS * 2.2f;
        const float visc_radius_sq = visc_radius * visc_radius;
        const float inv_visc_sq = 1.0f / visc_radius_sq;
        const float c_visc = 0.010f;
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

        // 5. Швидка растеризація частинок на 216 фізичних світлодіодів (без sqrtf!)
        renderToLeds();
        if (interleaveScan) scanOnce();
    }

    // Високочастотне POV-відтворення поточного кадру (> 800 Гц, без мерехтіння)
    void displayFrame(uint32_t frame_ms) {
        uint32_t t0 = millis();
        while (millis() - t0 < frame_ms) {
            scanOnce();
        }
    }

    // Плавне затухання матриці перед переходом у STOP2 (візуальне підтвердження засинання)
    void playFadeOut(uint32_t duration_ms) {
        constexpr uint8_t STEPS = 9;
        const uint32_t step_ms = (duration_ms >= STEPS) ? (duration_ms / STEPS) : 1;
        for (uint8_t s = 0; s < STEPS; ++s) {
            const uint8_t keep = STEPS - s; // 9 -> 1
            const uint32_t t0 = millis();
            while (millis() - t0 < step_ms) {
                for (uint16_t k = 0; k < led_count_; ++k) {
                    uint8_t us = leds_[k].pulseUs;
                    if (us == 0) continue;
                    uint8_t scaled = (uint8_t)((us * keep) / STEPS);
                    if (scaled < 2) scaled = 2;
                    pulseLedSafe(leds_[k].anodePin, leds_[k].cathodePin, scaled);
                }
                delayMicroseconds((uint32_t)s * 900U);
            }
        }
        clearAll();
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

    // Надшвидка растеризація через поліноміальне ядро (1 - d^2 / R^2)^2 без жодного sqrtf()!
    void renderToLeds() {
        const float influence_radius = FluidConfig::PARTICLE_RADIUS * 2.05f;
        const float influence_sq = influence_radius * influence_radius;
        const float inv_influence_sq = 1.0f / influence_sq;

        for (uint16_t k = 0; k < led_count_; ++k) {
            float density = 0.0f;
            const float lx = leds_[k].pos.x;
            const float ly = leds_[k].pos.y;

            for (uint16_t i = 0; i < particle_count_; ++i) {
                float dx = lx - particles_[i].pos.x;
                float dy = ly - particles_[i].pos.y;
                float d2 = dx * dx + dy * dy;
                if (d2 < influence_sq) {
                    float q = 1.0f - d2 * inv_influence_sq;
                    density += q * q * q;
                }
            }

            // Короткі високочастотні імпульси (0..18 мкс): у 3 рази вища частота сканування без мерехтіння!
            if (density <= 0.03f) {
                leds_[k].pulseUs = 0;
            } else if (density < 0.22f) {
                leds_[k].pulseUs = 5;  // Тонка кромка хвилі / бризки
            } else if (density < 0.50f) {
                leds_[k].pulseUs = 11; // Середня глибина
            } else {
                leds_[k].pulseUs = 18; // Яскраве ядро рідини
            }
        }
    }

    Particle particles_[FluidConfig::MAX_PARTICLES];
    uint16_t particle_count_ = 0;
    HardwareLed leds_[FluidConfig::PHYSICAL_LEDS];
    uint16_t led_count_ = 0;
};

// ------------------------------------------------------------------------------
// 3. БЕЗКОНФЛІКТНИЙ OPEN-DRAIN ДРАЙВЕР MPU6050 НА D5 (PB6) ТА D4 (PB7)
// ------------------------------------------------------------------------------
// Чому в попередній версії засвічувалися D81/D82 та фантомні діагоналі:
// 1. Вмикання INPUT_PULLUP на всіх 16 лініях подавало +3.3V на аноди всіх діагоналей,
//    коли SCL (L[2]) або SDA (L[12]) опускалися в 0V під час транзакції I2C.
//    Тепер усі 14 інших ліній матриці залишаються в INPUT (Hi-Z, повністю розімкнені)!
// 2. Вмикання OUTPUT HIGH на SCL подавало прямий струм 25 мА через діод D81 (між D5 і D4).
//    Тепер використовується виключно чистий Open-Drain (INPUT_PULLUP, < 0.15 мА) та
//    швидкий обмін 400 кГц (лише 4 байти прискорення раз на 40 мс = < 110 мкс!).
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
    inline void sclHigh() {
        pinMode(pinSclPair, INPUT_PULLUP);
        pinMode(pinScl, INPUT_PULLUP);
    }
    inline void sclLow() {
        pinMode(pinSclPair, INPUT);
        pinMode(pinScl, OUTPUT);
        digitalWrite(pinScl, LOW);
    }
    inline void i2cDelay() { delayMicroseconds(1); }

    // Якщо MPU6050 випадково утримує SDA в LOW — звільняємо шину 9 тактами SCL + STOP
    void recoverBusIfStuck() {
        sdaHigh();
        sclHigh();
        delayMicroseconds(2);
        if (digitalRead(pinSda) == LOW) {
            for (int i = 0; i < 9; ++i) {
                sclLow();  i2cDelay();
                sclHigh(); i2cDelay();
                if (digitalRead(pinSda) == HIGH) break;
            }
        }
    }

    void start() {
        sdaHigh(); sclHigh(); i2cDelay();
        sdaLow();  i2cDelay();
        sclLow();  i2cDelay();
    }

    void stop() {
        sdaLow();  i2cDelay();
        sclHigh(); i2cDelay();
        sdaHigh(); i2cDelay();
    }

    bool writeByte(uint8_t b) {
        for (int i = 7; i >= 0; --i) {
            if ((b >> i) & 1) sdaHigh(); else sdaLow();
            i2cDelay();
            sclHigh(); i2cDelay();
            sclLow();  i2cDelay();
        }
        sdaHigh(); i2cDelay();
        sclHigh(); i2cDelay();
        bool ack = (digitalRead(pinSda) == LOW);
        sclLow();  i2cDelay();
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
        sclLow();  i2cDelay();
        sdaHigh();
        return b;
    }

    bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
        beginBus();
        recoverBusIfStuck();
        start();
        if (!writeByte(addr << 1)) { stop(); clearAll(); return false; }
        if (!writeByte(reg))       { stop(); clearAll(); return false; }
        if (!writeByte(val))       { stop(); clearAll(); return false; }
        stop();
        clearAll();
        return true;
    }

    bool readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
        beginBus();
        recoverBusIfStuck();
        start();
        if (!writeByte(addr << 1)) { stop(); clearAll(); return false; }
        if (!writeByte(reg))       { stop(); clearAll(); return false; }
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

// Компенсація кута припаювання MPU6050 на платі (45 градусів = PI/4 рад за замовчуванням)
float imuAngleRad = 0.78539816f;
float lastRawAx = 0.70710678f;
float lastRawAy = 0.70710678f;
float lastRawAz = 0.0f;

struct ImuFilterState {
    uint32_t lastReadMs = 0;
    Vec2 filteredG = Vec2(0.0f, FluidConfig::GRAVITY_SCALE);
    bool hasValidReading = false;

    // Опорний 3D-вектор для виявлення нерухомості (таймер сну)
    float idleRefAx = 0.0f;
    float idleRefAy = 0.0f;
    float idleRefAz = 1.0f;
    bool hasIdleRef = false;
};

ImuFilterState imuState;

void resetImuMotionState() {
    imuState.lastReadMs = 0;
    imuState.hasValidReading = false;
    imuState.hasIdleRef = false;
}

void calibrateImuDown() {
    if (lastRawAx * lastRawAx + lastRawAy * lastRawAy > 0.09f) {
        // Повертаємо систему координат так, щоб поточний вектор (lastRawAx, lastRawAy) дивився строго вниз (0, +g)
        imuAngleRad = atan2f(lastRawAx, lastRawAy);
    }
}

bool configureImuActive(uint8_t addr) {
    if (!ImuBus::writeReg(addr, 0x6B, 0x08)) return false; // PWR_MGMT_1: вихід зі сну/Cycle, TEMP_DIS=1, internal 8 MHz
    if (!ImuBus::writeReg(addr, 0x6C, 0x07)) return false; // PWR_MGMT_2: акселерометр ON, усі 3 осі гіроскопа OFF (-3.2 мА)
    ImuBus::writeReg(addr, 0x19, 0x07);                    // SMPLRT_DIV = 7
    ImuBus::writeReg(addr, 0x1A, 0x03);                    // CONFIG: DLPF 44 Hz
    ImuBus::writeReg(addr, 0x1C, 0x00);                    // ACCEL_CONFIG: +/-2g
    return true;
}

bool writeRegRetry(uint8_t addr, uint8_t reg, uint8_t val) {
    if (ImuBus::writeReg(addr, reg, val)) return true;
    delay(2);
    return ImuBus::writeReg(addr, reg, val);
}

bool enterImuLowPowerMode() {
    if (activeImu != IMU_MPU6050) return false;
    // Вимикаємо DLPF перед Cycle Mode (вимога даташиту MPU-6050 для точних одиночних замірів)
    if (!writeRegRetry(imuAddr, 0x1A, 0x00)) return false;
    // Діапазон ±4g (8192 LSB/g), щоб різке струшування не насичувалось на межі ±2g
    if (!writeRegRetry(imuAddr, 0x1C, 0x08)) return false;
    // PWR_MGMT_2: LP_WAKE_CTRL = 10 (20 Гц, ~70 мкА), усі 3 осі гіроскопа у STANDBY (0x07)
    if (!writeRegRetry(imuAddr, 0x6C, 0x87)) return false;
    // PWR_MGMT_1: CYCLE=1 (bit 5), TEMP_DIS=1 (bit 3), SLEEP=0, CLKSEL=0 (internal 8 MHz)
    if (!writeRegRetry(imuAddr, 0x6B, 0x28)) return false;
    return true;
}

// Зчитування 3D-прискорення в режимі сну (±4g, 8192 LSB/g) із 1 повтором при збої шини
bool readSleepAccel3D(float &ax, float &ay, float &az) {
    uint8_t buf[6];
    bool ok = ImuBus::readRegs(imuAddr, 0x3B, buf, 6);
    if (!ok) {
        ok = ImuBus::readRegs(imuAddr, 0x3B, buf, 6);
    }
    if (!ok) return false;

    int16_t raw_ax = (int16_t)((buf[0] << 8) | buf[1]);
    int16_t raw_ay = (int16_t)((buf[2] << 8) | buf[3]);
    int16_t raw_az = (int16_t)((buf[4] << 8) | buf[5]);

    if ((raw_ax == -1 && raw_ay == -1 && raw_az == -1) ||
        (raw_ax == 0  && raw_ay == 0  && raw_az == 0)) {
        return false;
    }

    ax = raw_ax / 8192.0f;
    ay = raw_ay / 8192.0f;
    az = raw_az / 8192.0f;
    return true;
}

void detectAndInitImu() {
    const int sclCandidates[2] = {PB6, PB7};
    const int sdaCandidates[2] = {PB7, PB6};
    const uint8_t mpuAddrs[2]  = {0x68, 0x69};

    for (int p = 0; p < 2; ++p) {
        ImuBus::setPins(sclCandidates[p], sdaCandidates[p]);

        for (uint8_t a : mpuAddrs) {
            if (configureImuActive(a)) {
                activeImu = IMU_MPU6050;
                imuAddr = a;
                resetImuMotionState();
                Serial.print("MPU6050 OK addr=0x");
                Serial.println(a, HEX);
                return;
            }
        }
    }
    activeImu = IMU_NONE;
    ImuBus::setPins(PB6, PB7);
}

// Швидке зчитування 3D-прискорення з MPU6050 (50 Гц = раз на 20 мс) + детекція руху для сну
bool readImuMotion(Vec2 &gravity, float &omega_z, Vec2 &jerkImpulse, bool &motionDetected) {
    motionDetected = false;
    if (activeImu == IMU_NONE) return false;

    jerkImpulse = Vec2(0.0f, 0.0f);
    omega_z = 0.0f;

    uint32_t now = millis();
    if (imuState.hasValidReading && (now - imuState.lastReadMs < 20)) {
        gravity = imuState.filteredG;
        return true;
    }
    imuState.lastReadMs = now;

    uint8_t buf[6];
    if (activeImu == IMU_MPU6050) {
        // Зчитуємо 6 байтів ACCEL_X/Y/Z (0x3B..0x40) за ~150 мкс
        if (ImuBus::readRegs(imuAddr, 0x3B, buf, 6)) {
            int16_t raw_ax = (int16_t)((buf[0] << 8) | buf[1]);
            int16_t raw_ay = (int16_t)((buf[2] << 8) | buf[3]);
            int16_t raw_az = (int16_t)((buf[4] << 8) | buf[5]);

            if (!((raw_ax == -1 && raw_ay == -1 && raw_az == -1) ||
                  (raw_ax == 0  && raw_ay == 0  && raw_az == 0))) {
                float ax_g = raw_ax / 16384.0f;
                float ay_g = raw_ay / 16384.0f;
                float az_g = raw_az / 16384.0f;
                lastRawAx = ax_g;
                lastRawAy = ay_g;
                lastRawAz = az_g;

                // Перевірка 3D-руху відносно опорного стану спокою
                if (!imuState.hasIdleRef) {
                    imuState.idleRefAx = ax_g;
                    imuState.idleRefAy = ay_g;
                    imuState.idleRefAz = az_g;
                    imuState.hasIdleRef = true;
                    motionDetected = true;
                } else {
                    float dx = ax_g - imuState.idleRefAx;
                    float dy = ay_g - imuState.idleRefAy;
                    float dz = az_g - imuState.idleRefAz;
                    float dsq = dx * dx + dy * dy + dz * dz;
                    if (dsq > (SleepConfig::IDLE_MOTION_THRESH_G * SleepConfig::IDLE_MOTION_THRESH_G)) {
                        imuState.idleRefAx = ax_g;
                        imuState.idleRefAy = ay_g;
                        imuState.idleRefAz = az_g;
                        motionDetected = true;
                    }
                }

                // Повертаємо вектор гравітації на кут припаювання MPU6050 (за замовчуванням 45 градусів):
                float c = cosf(imuAngleRad);
                float s = sinf(imuAngleRad);
                float rot_ax = ax_g * c - ay_g * s;
                float rot_ay = ax_g * s + ay_g * c;

                Vec2 raw_g(rot_ax * FluidConfig::GRAVITY_SCALE, rot_ay * FluidConfig::GRAVITY_SCALE);

                // Виявлення різкого струшування (shake impulse)
                Vec2 dg = raw_g - imuState.filteredG;
                if (imuState.hasValidReading && dg.length_sq() > 28.0f) {
                    jerkImpulse = dg * 0.20f;
                }

                // Швидкий відгук без затримки (85% нового значення, 15% згладжування)
                if (!imuState.hasValidReading) {
                    imuState.filteredG = raw_g;
                    imuState.hasValidReading = true;
                } else {
                    imuState.filteredG = imuState.filteredG * 0.15f + raw_g * 0.85f;
                }
            }
        }
    }

    gravity = imuState.filteredG;
    return imuState.hasValidReading;
}

// ------------------------------------------------------------------------------
// 4. ПІДСИСТЕМА ГЛИБОКОГО СНУ STM32L432KC (STOP2 + RTC WAKEUP + WAKE-ON-SHAKE)
// ------------------------------------------------------------------------------
namespace SleepPower {
    static RTC_HandleTypeDef hrtc = {};
    static bool rtcReady = false;
    static bool usingLse = true;
    static uint32_t wakeTickHz = 2048; // 32768 / 16 (LSE) або 32000 / 16 (LSI)

    // Усі 14 не-I2C ліній матриці + UART у чистий аналоговий Hi-Z,
    // а 4 піни I2C (PA5/PA6/PB6/PB7) у INPUT_PULLDOWN — гасить тьмяне жевріння D21/D191 через PB3 (LD3) у STOP2!
    inline void enterSleepPins() {
        for (int i = 0; i < NUM_LINES; ++i) {
            pinMode(linePins[i], INPUT_ANALOG);
        }
        pinMode(PA5, INPUT_PULLDOWN);
        pinMode(PA6, INPUT_PULLDOWN);
        pinMode(PB6, INPUT_PULLDOWN);
        pinMode(PB7, INPUT_PULLDOWN);
        pinMode(PA12, INPUT_ANALOG);
        pinMode(PA2, INPUT_ANALOG);
        pinMode(PA15, INPUT_ANALOG);
    }

    bool initRtc() {
        __HAL_RCC_PWR_CLK_ENABLE();
        HAL_PWR_EnableBkUpAccess();

        // Вимикаємо живлення дебаг-модуля у STOP2 для чесного струму ~2 мкА на батареї
        HAL_DBGMCU_DisableDBGStopMode();

        uint32_t curSrc = __HAL_RCC_GET_RTC_SOURCE();
        bool lseOk = (__HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) != RESET);

        if (curSrc == RCC_RTCCLKSOURCE_NONE) {
            RCC_PeriphCLKInitTypeDef periphClk = {};
            periphClk.PeriphClockSelection = RCC_PERIPHCLK_RTC;
            if (lseOk) {
                periphClk.RTCClockSelection = RCC_RTCCLKSOURCE_LSE;
                usingLse = true;
                wakeTickHz = 2048;
            } else {
                RCC_OscInitTypeDef osc = {};
                osc.OscillatorType = RCC_OSCILLATORTYPE_LSI;
                osc.LSIState = RCC_LSI_ON;
                if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
                    rtcReady = false;
                    return false;
                }
                periphClk.RTCClockSelection = RCC_RTCCLKSOURCE_LSI;
                usingLse = false;
                wakeTickHz = 2000;
            }
            if (HAL_RCCEx_PeriphCLKConfig(&periphClk) != HAL_OK) {
                rtcReady = false;
                return false;
            }
        } else if (curSrc == RCC_RTCCLKSOURCE_LSE && lseOk) {
            usingLse = true;
            wakeTickHz = 2048;
        } else {
            // Якщо після софт-ресету RTC вже на LSI — гарантуємо, що LSI увімкнений
            RCC_OscInitTypeDef osc = {};
            osc.OscillatorType = RCC_OSCILLATORTYPE_LSI;
            osc.LSIState = RCC_LSI_ON;
            if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
                rtcReady = false;
                return false;
            }
            usingLse = false;
            wakeTickHz = 2000;
        }

        __HAL_RCC_RTC_ENABLE();

        hrtc.Instance = RTC;
        hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
        hrtc.Init.AsynchPrediv = 127;
        hrtc.Init.SynchPrediv = usingLse ? 255 : 249;
        hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
        hrtc.Init.OutPutRemap = RTC_OUTPUT_REMAP_NONE;
        hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
        hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;

        if (HAL_RTC_Init(&hrtc) != HAL_OK) {
            rtcReady = false;
            return false;
        }

        HAL_RTCEx_DeactivateWakeUpTimer(&hrtc);
        HAL_NVIC_SetPriority(RTC_WKUP_IRQn, 2, 0);
        HAL_NVIC_EnableIRQ(RTC_WKUP_IRQn);

        rtcReady = true;
        return true;
    }

    // Відновлення 80 МГц PLL після виходу зі STOP2 (без повторного чіпання LSE)
    void restoreSystemClockAfterStop2() {
        RCC_OscInitTypeDef RCC_OscInitStruct = {};
        RCC_ClkInitTypeDef RCC_ClkInitStruct = {};

        RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_MSI;
        RCC_OscInitStruct.HSIState = RCC_HSI_ON;
        RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
        RCC_OscInitStruct.MSIState = RCC_MSI_ON;
        RCC_OscInitStruct.MSICalibrationValue = 0;
        RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6; // 4 МГц
        RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
        RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
        RCC_OscInitStruct.PLL.PLLM = 1;
        RCC_OscInitStruct.PLL.PLLN = 40;
        RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
        RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
        RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
        HAL_RCC_OscConfig(&RCC_OscInitStruct);

        RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                      | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
        RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
        RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
        RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
        RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
        HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4);

        if (__HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY) != RESET) {
            HAL_RCCEx_EnableMSIPLLMode();
        }
    }

    void sleepStop2Ms(uint16_t ms) {
        if (!rtcReady) {
            delay(ms);
            return;
        }

        uint32_t ticks = ((uint32_t)ms * wakeTickHz) / 1000U;
        uint32_t wut = (ticks > 1U) ? (ticks - 1U) : 1U;
        if (wut > 0xFFFFU) wut = 0xFFFFU;

        __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU);
        __HAL_RTC_WAKEUPTIMER_CLEAR_FLAG(&hrtc, RTC_FLAG_WUTF);
        __HAL_RTC_WAKEUPTIMER_EXTI_CLEAR_FLAG();
        NVIC_ClearPendingIRQ(RTC_WKUP_IRQn);

        if (HAL_RTCEx_SetWakeUpTimer_IT(&hrtc, wut, RTC_WAKEUPCLOCK_RTCCLK_DIV16) != HAL_OK) {
            HAL_RTCEx_DeactivateWakeUpTimer(&hrtc);
            if (HAL_RTCEx_SetWakeUpTimer_IT(&hrtc, wut, RTC_WAKEUPCLOCK_RTCCLK_DIV16) != HAL_OK) {
                delay(ms);
                return;
            }
        }

        // Обов'язково зупиняємо SysTick і скидаємо можливий відкладений прапор перед WFI
        HAL_SuspendTick();
        SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
        HAL_PWREx_EnterSTOP2Mode(PWR_STOPENTRY_WFI);
        HAL_ResumeTick();

        restoreSystemClockAfterStop2();
        // Обов'язково перезапускаємо DWT->CYCCNT після STOP2, щоб delayMicroseconds() не завис на батареї без ST-LINK
        dwt_init();
        HAL_RTCEx_DeactivateWakeUpTimer(&hrtc);
    }

    bool isReady() {
        return rtcReady;
    }

    bool isUsingLse() {
        return usingLse;
    }
}

extern "C" void RTC_WKUP_IRQHandler(void) {
    HAL_RTCEx_WakeUpTimerIRQHandler(&SleepPower::hrtc);
}

// ------------------------------------------------------------------------------
// 5. ГОЛОВНИЙ ЦИКЛ ПРОШИВКИ (60 FPS СИМУЛЯЦІЯ + КЕРУВАННЯ З CLI / IMU + СОН)
// ------------------------------------------------------------------------------
EmbeddedFluidSimulator fluidSim;
bool autoRotate = false;
float autoAngle = 0.0f;
float rotateSpeed = 0.12f;
Vec2 dynamicAcc(0.0f, 0.0f);

uint32_t bootTimeMs = 0;
uint32_t lastActivityMs = 0;
bool forceSleepRequested = false;

const char* lastWakeReason = "BOOT";

void runDeepSleepUntilShake() {
    // Без робочого MPU6050 або RTC у сон не заходимо, щоб гарантовано не "заснути назавжди"
    if (activeImu != IMU_MPU6050 || !SleepPower::isReady()) {
        lastWakeReason = (activeImu != IMU_MPU6050) ? "NO_IMU" : "NO_RTC";
        return;
    }

    Serial.println("SLEEP: fading out -> STOP2");
    Serial.flush();

    // 1. Плавне затухання матриці (користувач бачить перехід у сон)
    fluidSim.playFadeOut(SleepConfig::FADE_OUT_MS);

    // 2. Переводимо MPU6050 у Low-Power Cycle Mode (20 Гц, ±4g, гіроскоп вимкнено)
    if (!enterImuLowPowerMode()) {
        configureImuActive(imuAddr);
        lastActivityMs = millis();
        lastWakeReason = "IMU_ENTER_ERR";
        Serial.println("SLEEP: aborted (IMU error)");
        return;
    }

    // Чекаємо 2+ цикли вибірки 20 Гц (120 мс), щоб регістри гарантовано оновились у ±4g
    delay(120);
    float prevAx = 0.0f, prevAy = 0.0f, prevAz = 1.0f;
    bool hasBase = false; // Першу пробу після першого STOP2 беремо як чисту базу спокою

    // 3. Закриваємо UART і переводимо піни в режим сну
    Serial.end();
    SleepPower::enterSleepPins();

    // 4. Цикл глибокого сну STOP2 із 2-етапним виявленням сильного струшування (тільки по deltaG!)
    bool confirming = false;
    uint8_t confirmTicksLeft = 0;
    uint8_t shakePeaks = 0;
    uint8_t peakCooldown = 0;
    uint8_t consecutiveFails = 0;
    uint16_t pollMs = SleepConfig::SLEEP_POLL_MS;
    lastWakeReason = "SHAKE";

    while (true) {
        SleepPower::enterSleepPins();
        SleepPower::sleepStop2Ms(pollMs);

        float ax = 0.0f, ay = 0.0f, az = 1.0f;
        bool ok = readSleepAccel3D(ax, ay, az);
        SleepPower::enterSleepPins();

        if (!ok) {
            if (++consecutiveFails >= SleepConfig::MAX_I2C_FAILS_IN_SLEEP) {
                lastWakeReason = "I2C_FAIL";
                break; // Аварійний вихід, щоб переініціалізувати IMU
            }
            continue;
        }
        consecutiveFails = 0;

        if (!hasBase) {
            prevAx = ax;
            prevAy = ay;
            prevAz = az;
            hasBase = true;
            continue;
        }

        float dx = ax - prevAx;
        float dy = ay - prevAy;
        float dz = az - prevAz;
        float deltaG = sqrtf(dx * dx + dy * dy + dz * dz);

        prevAx = ax;
        prevAy = ay;
        prevAz = az;

        if (!confirming) {
            if (deltaG >= SleepConfig::WAKE_FIRST_DELTA_G) {
                confirming = true;
                confirmTicksLeft = SleepConfig::CONFIRM_WINDOW_TICKS;
                shakePeaks = 0;
                peakCooldown = SleepConfig::WAKE_PEAK_COOLDOWN;
                pollMs = SleepConfig::CONFIRM_POLL_MS;
            }
        } else {
            if (peakCooldown > 0) {
                --peakCooldown;
            } else if (deltaG >= SleepConfig::WAKE_CONFIRM_DELTA_G) {
                ++shakePeaks;
                peakCooldown = SleepConfig::WAKE_PEAK_COOLDOWN;
                if (shakePeaks >= SleepConfig::WAKE_REQUIRED_PEAKS) {
                    lastWakeReason = "SHAKE";
                    break; // Підтверджено сильне струшування -> прокидаємось!
                }
            }

            if (confirmTicksLeft > 0) {
                --confirmTicksLeft;
            }
            if (confirmTicksLeft == 0) {
                // Поодинокий поштовх без продовження -> назад у тихий патруль 250 мс
                confirming = false;
                shakePeaks = 0;
                pollMs = SleepConfig::SLEEP_POLL_MS;
            }
        }
    }

    // 5. Вихід зі сну: відновлюємо піни, MPU6050 (50 Гц, ±2g), UART і робимо сплеск води
    pinMode(PA12, INPUT);
    clearAll();
    Serial.begin(115200);

    if (!configureImuActive(imuAddr)) {
        detectAndInitImu();
    } else {
        resetImuMotionState();
    }
    delay(30); // Стабілізація акселерометра та DLPF після Cycle Mode

    dynamicAcc = Vec2(0.0f, 0.0f);
    fluidSim.addRotationalImpulse(5.0f);
    fluidSim.addImpulse(Vec2(0.0f, -3.5f));

    lastActivityMs = millis();
    Serial.print("WAKE: reason=");
    Serial.println(lastWakeReason);
}

void printSleepStatus() {
    uint32_t now = millis();
    uint32_t idleSec = (now - lastActivityMs) / 1000U;
    Serial.print("STATUS: CPU=");
    Serial.print(SystemCoreClock / 1000000U);
    Serial.print("MHz GYRO=OFF IMU=");
    if (activeImu == IMU_MPU6050) {
        Serial.print("0x");
        Serial.print(imuAddr, HEX);
    } else {
        Serial.print("NONE");
    }
    Serial.print(" RTC=");
    Serial.print(SleepPower::isReady() ? (SleepPower::isUsingLse() ? "LSE" : "LSI") : "ERR");
    Serial.print(" idle=");
    Serial.print(idleSec);
    Serial.print("s/");
    Serial.print(SleepConfig::IDLE_TIMEOUT_MS / 1000U);
    Serial.print("s wake=");
    Serial.print(lastWakeReason);
    Serial.print(" a=(");
    Serial.print(lastRawAx, 2);
    Serial.print(",");
    Serial.print(lastRawAy, 2);
    Serial.print(",");
    Serial.print(lastRawAz, 2);
    Serial.println(")g");
}

void handleSerialCommand(char c) {
    lastActivityMs = millis();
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
            fluidSim.addRotationalImpulse(6.0f);
            break;
        case 'r': case 'R':
            autoRotate = false;
            fluidSim.addRotationalImpulse(-6.0f);
            break;
        case 'a': case 'A':
            autoRotate = false;
            fluidSim.addImpulse(Vec2(-4.2f, -1.0f));
            dynamicAcc.x -= 32.0f;
            break;
        case 'd': case 'D':
            autoRotate = false;
            fluidSim.addImpulse(Vec2(4.2f, -1.0f));
            dynamicAcc.x += 32.0f;
            break;
        case 'w': case 'W':
            autoRotate = false;
            fluidSim.addImpulse(Vec2(0.0f, -5.5f));
            dynamicAcc.y -= 35.0f;
            break;
        case 's': case 'S':
            autoRotate = false;
            fluidSim.addImpulse(Vec2(0.0f, 4.0f));
            dynamicAcc.y += 24.0f;
            break;
        case 'x': case 'X': {
            autoRotate = false;
            float rx = ((millis() % 40) - 20) * 0.25f;
            float ry = (((millis() >> 3) % 40) - 20) * 0.25f;
            fluidSim.addImpulse(Vec2(rx, ry));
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
            fluidSim.resetParticles(28);
            break;
        case 'z': case 'Z':
            autoRotate = false;
            forceSleepRequested = true;
            break;
        case 'p': case 'P':
            printSleepStatus();
            break;
        default:
            break;
    }
}

void setup() {
    // Оскільки L[0] = PB3, піни UART (PA2/PA15) повністю вільні!
    Serial.begin(115200);
    pinMode(PA12, INPUT);
    clearAll();
    delay(60); // Час на стабілізацію живлення MPU6050
    fluidSim.init();
    detectAndInitImu();
    SleepPower::initRtc();

    bootTimeMs = millis();
    lastActivityMs = bootTimeMs;
    printSleepStatus();
}

void loop() {
    // 1. Зчитуємо всі команди з клавіатури (з ./build/fluid_sim_cli або Serial Monitor)
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        handleSerialCommand(c);
    }

    Vec2 total_g(0.0f, FluidConfig::GRAVITY_SCALE);
    float current_omega = 0.0f;
    Vec2 shakeImpulse(0.0f, 0.0f);
    bool imuMoved = false;

    // 2. Опитування MPU6050 (50 Гц = раз на 20 мс, 6 байтів X/Y/Z у чистому Open-Drain)
    if (readImuMotion(total_g, current_omega, shakeImpulse, imuMoved)) {
        if (imuMoved) {
            lastActivityMs = millis();
        }
        if (shakeImpulse.length_sq() > 0.01f) {
            fluidSim.addImpulse(shakeImpulse);
            lastActivityMs = millis();
        }
        total_g.x += dynamicAcc.x;
        total_g.y += dynamicAcc.y;
    } else if (autoRotate) {
        autoAngle += rotateSpeed;
        current_omega = rotateSpeed / 0.025f;
        total_g = Vec2(sinf(autoAngle) * FluidConfig::GRAVITY_SCALE, cosf(autoAngle) * FluidConfig::GRAVITY_SCALE);
    } else {
        total_g = Vec2(dynamicAcc.x, FluidConfig::GRAVITY_SCALE + dynamicAcc.y);
    }

    if (autoRotate) {
        lastActivityMs = millis();
    }

    // 3. Перевірка входу у глибокий сон STOP2
    uint32_t now = millis();
    bool bootGracePassed = (now - bootTimeMs) >= SleepConfig::BOOT_GRACE_MS;
    bool idleExpired = (now - lastActivityMs) >= SleepConfig::IDLE_TIMEOUT_MS;
    if (forceSleepRequested || (bootGracePassed && idleExpired)) {
        forceSleepRequested = false;
        runDeepSleepUntilShake();
        return;
    }

    dynamicAcc.x *= 0.93f;
    dynamicAcc.y *= 0.93f;
    if (fabsf(dynamicAcc.x) < 0.2f) dynamicAcc.x = 0.0f;
    if (fabsf(dynamicAcc.y) < 0.2f) dynamicAcc.y = 0.0f;

    // 4. Крок фізики Position-Based Fluids із вбудованим POV-скануванням (~60 Гц)
    fluidSim.step(total_g, 0.025f, current_omega, true);

    // 5. Високочастотне POV-відображення кадру (> 800 Гц, 14 мс між кроками фізики)
    fluidSim.displayFrame(14);
}
