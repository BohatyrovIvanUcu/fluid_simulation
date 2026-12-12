# Fluid-pendant: STM32F401 + charlieplex 216 LED, Ø42 мм (+ USB-C виступ 42×44 мм)

Порядок (KiCad 9.0.8; Python з модулем `pcbnew` — той, що йде з KiCad):

    python3 charlie_gen.py --out .        # leds.csv, charlie_map.h, led_matrix.* (окрема матриця)
    python3 pendant_design.py --out .     # pendant.kicad_sch, pendant_parts.json, cp_pins.h
    python3 verify_pendant.py             # нетлист KiCad == таблиця деталей і leds.csv
    python3 build_pendant_pcb.py          # початкове розміщення + мережі
    python3 check_pendant_pcb.py          # мережі/сторона/перекриття/контур

Шляхи до бібліотек за замовчуванням Linux (`/usr/share/kicad/...`). На macOS/Windows:
`--symlib` (charlie_gen), `SYM` у pendant_design.py, `--fproot` (build_pendant_pcb).

Файли: pendant.kicad_sch / pendant.kicad_pcb — основний 4-шаровий дизайн для JLCPCB (Lead-Free HASL, двосторонній PCBA).
charlie_map.h — LUT піксель -> (анод, катод); cp_pins.h — лінія CPn -> GPIO.

## Статус фіналізації
- 4-шарове розведення завершено (`In1.Cu`, `In2.Cu`, `B.Cu` мають заливку GND із відступом 0.30 мм від краю).
- KiCad ERC (`0` помилок, додано `PWR_FLAG`) та KiCad DRC (`0` порушень і `0` нерозведених ланцюгів при зазорі >= 0.127 мм).
- Усього 176 перехідних отворів: 168 × `0.42/0.20 мм` + 8 × `0.45/0.20 мм` (у т.ч. 4 під `U1.49` EP і 3 stitching GND).
