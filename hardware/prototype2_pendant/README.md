# Прототип 2: власна плата кулона

Наша плата кулона: 4 шари, Ø42 мм (+ виступ під USB-C, разом 42 × 44 мм). Спереду лише 216 LED, уся електроніка — на звороті. Виготовлення й монтаж замовлені на PCBWay.

![корпус](enclosure/preview/enclosure_3d.png)

## Склад

| Вузол | Що стоїть |
| :--- | :--- |
| MCU | STM32F401CCU6 (QFN-48, Cortex-M4F, 84 МГц) |
| Матриця | 216 LED 0603, charlieplexing на 16 лініях `CP0..CP15` |
| Акселерометр | LSM6DS3TR-C, I2C на окремих пінах (PB6/PB7), не спільних з матрицею |
| Живлення | Li-Po 402030, зарядка MCP73831 через USB-C, LDO XC6206 3.3 В, захист USBLC6 |

## Що де лежить

| Тека | Вміст |
| :--- | :--- |
| [`kicad/`](kicad/) | KiCad 9 проєкт (`pendant.kicad_sch`, `pendant.kicad_pcb`) і Python-генератори схеми, матриці й розміщення. Порядок запуску — у [`kicad/README.md`](kicad/README.md) |
| [`production/`](production/) | файли для виробництва (див. нижче) |
| [`preview/`](preview/) | `preview_board.html` — інтерактивне прев'ю плати в браузері; `generate_preview.py` генерує його з KiCad |
| [`enclosure/`](enclosure/) | корпус: генератор, перевірка проти плати з KiCad, STL для друку, рендери |
| [`../../firmware/pendant_f401/`](../../firmware/pendant_f401/) | прошивка цієї плати (порт прошивки прототипу 1) |

### `production/`

| Файл | Що це |
| :--- | :--- |
| `gerbers/` | gerber і свердлування (мін. доріжка 0.102 мм) — саме ці файли пішли на PCBWay |
| `pendant_PickAndPlace_PCBWay.csv` | координати компонентів для монтажу, у форматі PCBWay |
| `pendant_BOM.csv` | перелік компонентів з кодами LCSC |
| `pendant_CPL_kicad.csv` | координати компонентів у форматі експорту KiCad |
| `pendant_BOM_JLCPCB_assembly_order.xls` | BOM у форматі замовлення монтажу JLCPCB |
| `pendant_Assembly_Drawing.pdf` | складальне креслення |
| `pendant_DRC_report.rpt` | звіт KiCad DRC: 0 порушень, 0 нерозведених падів |
