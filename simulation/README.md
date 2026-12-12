# ПК-симуляція рідини

Ядро симуляції на C++17 і термінальна програма, щоб перевірити фізику й поміряти швидкодію на комп'ютері, без заліза.

| Файл | Що це |
| :--- | :--- |
| `core/fluid_sim.cpp`, `core/fluid_sim.hpp` | ядро: Position-Based Fluids + XSPH, без динамічної пам'яті |
| `core/config.hpp`, `core/vec2.hpp` | параметри й 2D-вектор |
| `cli/main_cli.cpp` | інтерактивна симуляція в терміналі, тести й бенчмарки |
| `Makefile` | збірка |

## Запуск

```bash
cd simulation
make                          # збірка -> build/fluid_sim_cli
./build/fluid_sim_cli         # інтерактивна симуляція в терміналі
./build/fluid_sim_cli --test  # автоматичні тести
make benchmark                # бенчмарки
```

Клавіші керування й результати бенчмарків — у [головному README](../README.md).
