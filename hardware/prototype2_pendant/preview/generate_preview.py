#!/usr/bin/env python3
"""
generate_preview.py
Generates an interactive HTML/SVG viewer for pendant.kicad_pcb
"""
import json
import math
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
BOARD_PCB = os.path.join(HERE, "..", "kicad", "pendant.kicad_pcb")
PARTS_JSON = os.path.join(HERE, "..", "kicad", "pendant_parts.json")
LEDS_CSV = os.path.join(HERE, "..", "kicad", "leds.csv")
OUT_HTML = os.path.join(HERE, "preview_board.html")

def parse_pcb():
    with open(BOARD_PCB, "r", encoding="utf-8") as f:
        content = f.read()

    # Extract all footprints using balanced parens
    components = []
    lines = content.splitlines()
    in_fp = False
    paren_depth = 0
    cur = []

    for l in lines:
        open_c = l.count("(")
        close_c = l.count(")")
        if "(footprint " in l and not in_fp:
            in_fp = True
            paren_depth = open_c - close_c
            cur = [l]
        elif in_fp:
            paren_depth += open_c - close_c
            cur.append(l)
            if paren_depth <= 0:
                in_fp = False
                text = "\n".join(cur)
                
                m_fp = re.search(r"\(footprint \"([^\"]+)\"", text)
                m_layer = re.search(r"\(layer \"([^\"]+)\"\)", text)
                m_at = re.search(r"\(at ([0-9.-]+) ([0-9.-]+)(?: ([0-9.-]+))?\)", text)
                m_ref = re.search(r"\(fp_text reference \"([^\"]+)\"", text)
                m_val = re.search(r"\(fp_text value \"([^\"]+)\"", text)
                
                fp_name = m_fp.group(1) if m_fp else ""
                layer = m_layer.group(1) if m_layer else ""
                x = float(m_at.group(1)) if m_at else 100.0
                y = float(m_at.group(2)) if m_at else 100.0
                rot = float(m_at.group(3)) if (m_at and m_at.group(3)) else 0.0
                ref = m_ref.group(1) if m_ref else ""
                val = m_val.group(1) if m_val else ""
                
                # Extract pads
                pads = []
                for pm in re.finditer(r"\(pad \"([^\"]+)\" ([^ ]+) ([^ ]+) \(at ([0-9.-]+) ([0-9.-]+)(?: ([0-9.-]+))?\) \(size ([0-9.-]+) ([0-9.-]+)\)(?: \(layers ([^\)]+)\))?(?:.*?\(net [0-9]+ \"([^\"]+)\"\))?", text):
                    p_num = pm.group(1)
                    p_type = pm.group(2)
                    p_shape = pm.group(3)
                    px = float(pm.group(4))
                    py = float(pm.group(5))
                    prot = float(pm.group(6)) if pm.group(6) else 0.0
                    sx = float(pm.group(7))
                    sy = float(pm.group(8))
                    net = pm.group(10) if pm.group(10) else ""
                    pads.append({
                        "num": p_num, "type": p_type, "shape": p_shape,
                        "x": px, "y": py, "rot": prot, "w": sx, "h": sy, "net": net
                    })

                # Extract fp_lines (silkscreen / fab outlines)
                lines_draw = []
                for lm in re.finditer(r"\(fp_line \(start ([0-9.-]+) ([0-9.-]+)\) \(end ([0-9.-]+) ([0-9.-]+)\) \(stroke \(width ([0-9.-]+)\)", text):
                    lines_draw.append({
                        "x1": float(lm.group(1)), "y1": float(lm.group(2)),
                        "x2": float(lm.group(3)), "y2": float(lm.group(4)),
                        "w": float(lm.group(5))
                    })

                components.append({
                    "ref": ref,
                    "val": val,
                    "fp": fp_name,
                    "layer": "B.Cu" if "B.Cu" in layer else "F.Cu",
                    "x": x,
                    "y": y,
                    "rot": rot,
                    "pads": pads,
                    "lines": lines_draw
                })

    tracks = []
    for tm in re.finditer(r"\(segment\s+\(start\s+([0-9.-]+)\s+([0-9.-]+)\)\s+\(end\s+([0-9.-]+)\s+([0-9.-]+)\)\s+\(width\s+([0-9.-]+)\)\s+\(layer\s+\"([^\"]+)\"\)", content):
        tracks.append({
            "x1": float(tm.group(1)), "y1": float(tm.group(2)),
            "x2": float(tm.group(3)), "y2": float(tm.group(4)),
            "w": float(tm.group(5)), "layer": tm.group(6)
        })

    vias = []
    for vm in re.finditer(r"\(via\s+\(at\s+([0-9.-]+)\s+([0-9.-]+)\)\s+\(size\s+([0-9.-]+)\)\s+\(drill\s+([0-9.-]+)\)", content):
        vias.append({
            "x": float(vm.group(1)), "y": float(vm.group(2)),
            "size": float(vm.group(3)), "drill": float(vm.group(4))
        })

    return components, tracks, vias

def rotate_pt(x, y, deg):
    rad = math.radians(deg)
    cos_a = math.cos(rad)
    sin_a = math.sin(rad)
    return x * cos_a - y * sin_a, x * sin_a + y * cos_a

def main():
    components, tracks, vias = parse_pcb()
    parts_meta = {}
    if os.path.exists(PARTS_JSON):
        with open(PARTS_JSON, "r") as f:
            for p in json.load(f):
                parts_meta[p["ref"]] = p

    html_content = """<!DOCTYPE html>
<html lang="uk">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Інтерактивний перегляд плати: Fluid-Pendant (KiCad)</title>
<style>
  :root {
    --bg: #0d1117;
    --card: #161b22;
    --border: #30363d;
    --text: #c9d1d9;
    --accent: #58a6ff;
    --accent2: #2ea043;
    --warning: #f0883e;
  }
  body {
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
    background: var(--bg);
    color: var(--text);
    margin: 0;
    padding: 20px;
    display: flex;
    flex-direction: column;
    align-items: center;
  }
  header {
    text-align: center;
    max-width: 900px;
    margin-bottom: 20px;
  }
  h1 { margin: 0 0 8px 0; color: #58a6ff; font-size: 26px; }
  p.sub { margin: 0; color: #8b949e; font-size: 14px; }
  .controls {
    display: flex;
    gap: 12px;
    margin: 16px 0;
    flex-wrap: wrap;
    justify-content: center;
  }
  button {
    background: var(--card);
    border: 1px solid var(--border);
    color: var(--text);
    padding: 8px 16px;
    border-radius: 6px;
    cursor: pointer;
    font-weight: 600;
    transition: all 0.2s;
  }
  button:hover {
    border-color: var(--accent);
    color: var(--accent);
  }
  button.active {
    background: #1f6feb;
    border-color: #388bfd;
    color: white;
  }
  .search-box {
    padding: 8px 12px;
    background: var(--card);
    border: 1px solid var(--border);
    color: var(--text);
    border-radius: 6px;
    font-size: 14px;
    width: 220px;
  }
  .boards-container {
    display: flex;
    gap: 24px;
    flex-wrap: wrap;
    justify-content: center;
    max-width: 1300px;
  }
  .board-card {
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: 12px;
    padding: 16px;
    box-shadow: 0 8px 24px rgba(0,0,0,0.4);
    display: flex;
    flex-direction: column;
    align-items: center;
  }
  .board-card h3 {
    margin: 0 0 12px 0;
    color: #e6edf3;
    font-size: 18px;
    display: flex;
    align-items: center;
    gap: 8px;
  }
  .badge {
    font-size: 11px;
    padding: 2px 8px;
    border-radius: 10px;
    background: #21262d;
    border: 1px solid var(--border);
  }
  svg {
    border-radius: 50%;
    cursor: crosshair;
  }
  .info-panel {
    margin-top: 24px;
    max-width: 900px;
    width: 100%;
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 16px;
  }
  .info-panel h4 { margin-top: 0; color: var(--accent); }
  .grid-info {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(200px, 1fr));
    gap: 12px;
    font-size: 14px;
  }
  .info-item {
    background: #0d1117;
    padding: 8px 12px;
    border-radius: 6px;
    border: 1px solid #21262d;
  }
  .info-item strong { color: #f0f6fc; display: block; font-size: 12px; margin-bottom: 4px; text-transform: uppercase; }
  .tooltip {
    position: fixed;
    background: rgba(22, 27, 34, 0.95);
    border: 1px solid #58a6ff;
    border-radius: 6px;
    padding: 10px 14px;
    font-size: 13px;
    color: #f0f6fc;
    pointer-events: none;
    z-index: 1000;
    box-shadow: 0 4px 12px rgba(0,0,0,0.6);
    display: none;
    max-width: 300px;
  }
  .highlight {
    stroke: #ff7b72 !important;
    stroke-width: 0.8 !important;
  }
</style>
</head>
<body>

<header>
  <h1>Плата "Fluid-Pendant" (KiCad 7 / STM32F401 + Charlieplex 216 LED)</h1>
  <p class="sub">Діаметр: Ø42 мм | Шари: 4 (F.Cu, In1.Cu, In2.Cu, B.Cu) | Лицьова сторона: 216 LED | Зворотна сторона: STM32, IMU, USB-C, живлення</p>
</header>

<div class="controls">
  <button id="btnBoth" class="active" onclick="setView('both')">Показати обидві сторони</button>
  <button id="btnFront" onclick="setView('front')">Тільки Лице (LED Матриця)</button>
  <button id="btnBack" onclick="setView('back')">Тільки Зворот (MCU + Живлення)</button>
  <input type="text" id="searchBox" class="search-box" placeholder="Швидкий пошук (U1, IMU, J1, C1...)" oninput="handleSearch(this.value)">
</div>

<div class="boards-container">
  <!-- FRONT BOARD -->
  <div class="board-card" id="cardFront">
    <h3>Лицьова сторона (Top / F.Cu) <span class="badge">216 LED 0603</span></h3>
    <svg id="svgFront" width="560" height="560" viewBox="76 76 48 48">
      <defs>
        <radialGradient id="pcbGradFront" cx="50%" cy="50%" r="50%">
          <stop offset="0%" stop-color="#141e28" />
          <stop offset="98%" stop-color="#0b1017" />
          <stop offset="100%" stop-color="#388bfd" />
        </radialGradient>
      </defs>
      <!-- Substrate -->
      <circle cx="100" cy="100" r="21" fill="url(#pcbGradFront)" stroke="#388bfd" stroke-width="0.3"/>
      <!-- Grid / Center marker -->
      <line x1="97" y1="100" x2="103" y2="100" stroke="#30363d" stroke-width="0.1"/>
      <line x1="100" y1="97" x2="100" y2="103" stroke="#30363d" stroke-width="0.1"/>
      <g id="groupFront"></g>
    </svg>
  </div>

  <!-- BACK BOARD -->
  <div class="board-card" id="cardBack">
    <h3>Зворотна сторона (Bottom / B.Cu) <span class="badge">MCU, IMU, USB, Charger</span></h3>
    <svg id="svgBack" width="560" height="560" viewBox="76 76 48 48">
      <defs>
        <radialGradient id="pcbGradBack" cx="50%" cy="50%" r="50%">
          <stop offset="0%" stop-color="#191f2a" />
          <stop offset="98%" stop-color="#0e131a" />
          <stop offset="100%" stop-color="#2ea043" />
        </radialGradient>
      </defs>
      <!-- Substrate -->
      <circle cx="100" cy="100" r="21" fill="url(#pcbGradBack)" stroke="#2ea043" stroke-width="0.3"/>
      <line x1="97" y1="100" x2="103" y2="100" stroke="#30363d" stroke-width="0.1"/>
      <line x1="100" y1="97" x2="100" y2="103" stroke="#30363d" stroke-width="0.1"/>
      <g id="groupBack"></g>
    </svg>
  </div>
</div>

<div class="info-panel">
  <h4>Архітектура та склад плати</h4>
  <div class="grid-info">
    <div class="info-item">
      <strong>Мікроконтролер (U1)</strong>
      STM32F401CCU6 (Arm Cortex-M4 @ 84MHz, 256KB Flash, QFN-48)
    </div>
    <div class="info-item">
      <strong>Датчик руху (U2)</strong>
      LSM6DS3TR-C 6-осьовий IMU (акселерометр + гіроскоп I2C)
    </div>
    <div class="info-item">
      <strong>Живлення (U3, U4)</strong>
      MCP73831T Li-Ion зарядка + XC6206 3.3V LDO регулятор
    </div>
    <div class="info-item">
      <strong>Інтерфейси (J1, J4)</strong>
      USB-C 16-pin (USB 2.0 FS) + Tag-Connect TC2030 SWD для прошивки
    </div>
  </div>
</div>

<div id="tooltip" class="tooltip"></div>

<script>
const components = """ + json.dumps(components) + """;
const tracks = """ + json.dumps(tracks) + """;
const vias = """ + json.dumps(vias) + """;

function render() {
  const gFront = document.getElementById("groupFront");
  const gBack = document.getElementById("groupBack");

  tracks.forEach(t => {
    const line = document.createElementNS("http://www.w3.org/2000/svg", "line");
    line.setAttribute("x1", t.x1);
    line.setAttribute("y1", t.y1);
    line.setAttribute("x2", t.x2);
    line.setAttribute("y2", t.y2);
    line.setAttribute("stroke-width", t.w);
    line.setAttribute("stroke-linecap", "round");
    if (t.layer === "F.Cu") {
      line.setAttribute("stroke", "#d97706");
      line.setAttribute("opacity", "0.85");
      gFront.appendChild(line);
    } else if (t.layer === "B.Cu") {
      line.setAttribute("stroke", "#10b981");
      line.setAttribute("opacity", "0.85");
      gBack.appendChild(line);
    } else {
      line.setAttribute("stroke", t.layer === "In1.Cu" ? "#3b82f6" : "#8b5cf6");
      line.setAttribute("opacity", "0.35");
      gBack.appendChild(line);
    }
  });

  vias.forEach(v => {
    [gFront, gBack].forEach(g => {
      const c = document.createElementNS("http://www.w3.org/2000/svg", "circle");
      c.setAttribute("cx", v.x);
      c.setAttribute("cy", v.y);
      c.setAttribute("r", v.size / 2);
      c.setAttribute("fill", "#9ca3af");
      c.setAttribute("stroke", "#1f2937");
      c.setAttribute("stroke-width", "0.04");
      g.appendChild(c);
    });
  });

  components.forEach(c => {
    const isBack = c.layer === "B.Cu";
    const targetGroup = isBack ? gBack : gFront;
    const compG = document.createElementNS("http://www.w3.org/2000/svg", "g");
    compG.setAttribute("class", "component " + (isBack ? "comp-back" : "comp-front"));
    compG.setAttribute("id", "comp-" + c.ref);
    compG.setAttribute("data-ref", c.ref);
    compG.setAttribute("data-val", c.val);
    compG.setAttribute("data-fp", c.fp);

    // Color by type
    let bodyColor = "#263238";
    let bodyStroke = "#455a64";
    let textFill = "#90a4ae";

    if (c.ref.startsWith("U1")) { bodyColor = "#1a365d"; bodyStroke = "#63b3ed"; }
    else if (c.ref.startsWith("U2")) { bodyColor = "#744210"; bodyStroke = "#f6ad55"; }
    else if (c.ref.startsWith("U")) { bodyColor = "#2d3748"; bodyStroke = "#cbd5e0"; }
    else if (c.ref.startsWith("J1")) { bodyColor = "#742a2a"; bodyStroke = "#fc8181"; }
    else if (c.ref.startsWith("J4")) { bodyColor = "#44337a"; bodyStroke = "#b794f4"; }
    else if (c.ref.startsWith("D")) { bodyColor = "#1e3a5f"; bodyStroke = "#60a5fa"; }
    else if (c.ref.startsWith("R")) { bodyColor = "#1c1917"; bodyStroke = "#78716c"; }
    else if (c.ref.startsWith("C")) { bodyColor = "#422006"; bodyStroke = "#b45309"; }

    // Silkscreen lines
    c.lines.forEach(l => {
      const line = document.createElementNS("http://www.w3.org/2000/svg", "line");
      // rotate line
      const rad = c.rot * Math.PI / 180;
      const cosA = Math.cos(rad), sinA = Math.sin(rad);
      const rx1 = l.x1 * cosA - l.y1 * sinA + c.x;
      const ry1 = l.x1 * sinA + l.y1 * cosA + c.y;
      const rx2 = l.x2 * cosA - l.y2 * sinA + c.x;
      const ry2 = l.x2 * sinA + l.y2 * cosA + c.y;
      line.setAttribute("x1", rx1);
      line.setAttribute("y1", ry1);
      line.setAttribute("x2", rx2);
      line.setAttribute("y2", ry2);
      line.setAttribute("stroke", bodyStroke);
      line.setAttribute("stroke-width", Math.max(0.08, l.w));
      compG.appendChild(line);
    });

    // Pads
    c.pads.forEach(p => {
      const rect = document.createElementNS("http://www.w3.org/2000/svg", "rect");
      const rad = (c.rot + p.rot) * Math.PI / 180;
      const cosA = Math.cos(c.rot * Math.PI / 180), sinA = Math.sin(c.rot * Math.PI / 180);
      const px = p.x * cosA - p.y * sinA + c.x;
      const py = p.x * sinA + p.y * cosA + c.y;
      
      rect.setAttribute("x", px - p.w/2);
      rect.setAttribute("y", py - p.h/2);
      rect.setAttribute("width", p.w);
      rect.setAttribute("height", p.h);
      if (p.rot || c.rot) {
        rect.setAttribute("transform", `rotate(${c.rot + p.rot} ${px} ${py})`);
      }
      // Pad color: copper / gold
      rect.setAttribute("fill", p.net ? (p.net.includes("GND") ? "#4a5568" : (p.net.includes("VBUS")||p.net.includes("3V3") ? "#e53e3e" : "#d69e2e")) : "#a0aec0");
      rect.setAttribute("stroke", "#ecc94b");
      rect.setAttribute("stroke-width", "0.04");
      compG.appendChild(rect);
    });

    // Label for larger components
    if (c.ref.startsWith("U") || c.ref.startsWith("J") || c.ref.startsWith("Y") || c.ref.startsWith("TP")) {
      const txt = document.createElementNS("http://www.w3.org/2000/svg", "text");
      txt.setAttribute("x", c.x);
      txt.setAttribute("y", c.y);
      txt.setAttribute("fill", "#ffffff");
      txt.setAttribute("font-size", c.ref.startsWith("U1") ? "1.6" : "0.9");
      txt.setAttribute("font-weight", "bold");
      txt.setAttribute("text-anchor", "middle");
      txt.setAttribute("dominant-baseline", "central");
      txt.textContent = c.ref;
      compG.appendChild(txt);
    }

    // Tooltip events
    compG.addEventListener("mouseenter", (e) => showTooltip(e, c));
    compG.addEventListener("mousemove", (e) => moveTooltip(e));
    compG.addEventListener("mouseleave", hideTooltip);

    targetGroup.appendChild(compG);
  });
}

const tooltip = document.getElementById("tooltip");
function showTooltip(e, c) {
  let netsSample = c.pads.map(p => p.num + ":" + (p.net || "NC")).slice(0, 8).join(", ");
  if (c.pads.length > 8) netsSample += "...";
  tooltip.innerHTML = `
    <div style="font-weight:bold; color:#58a6ff; font-size:14px; margin-bottom:4px;">${c.ref} (${c.val || '—'})</div>
    <div style="color:#8b949e; margin-bottom:4px;">Корпус: ${c.fp}</div>
    <div style="color:#8b949e; margin-bottom:4px;">Координати: X=${c.x.toFixed(2)}, Y=${c.y.toFixed(2)} мм</div>
    <div style="color:#e6edf3; font-size:12px;"><strong>Виводи:</strong> ${netsSample}</div>
  `;
  tooltip.style.display = "block";
  moveTooltip(e);
}
function moveTooltip(e) {
  tooltip.style.left = (e.clientX + 15) + "px";
  tooltip.style.top = (e.clientY + 15) + "px";
}
function hideTooltip() {
  tooltip.style.display = "none";
}

function setView(mode) {
  document.getElementById("btnBoth").classList.toggle("active", mode === "both");
  document.getElementById("btnFront").classList.toggle("active", mode === "front");
  document.getElementById("btnBack").classList.toggle("active", mode === "back");
  
  document.getElementById("cardFront").style.display = (mode === "both" || mode === "front") ? "flex" : "none";
  document.getElementById("cardBack").style.display = (mode === "both" || mode === "back") ? "flex" : "none";
}

function handleSearch(val) {
  const query = val.trim().toLowerCase();
  document.querySelectorAll(".component").forEach(el => {
    const ref = el.getAttribute("data-ref").toLowerCase();
    const cval = el.getAttribute("data-val").toLowerCase();
    const fp = el.getAttribute("data-fp").toLowerCase();
    if (query && (ref.includes(query) || cval.includes(query) || fp.includes(query))) {
      el.classList.add("highlight");
    } else {
      el.classList.remove("highlight");
    }
  });
}

render();
</script>
</body>
</html>
"""
    with open(OUT_HTML, "w", encoding="utf-8") as f:
        f.write(html_content)

    print(f"Generated {OUT_HTML} successfully with {len(components)} components.")

if __name__ == "__main__":
    main()
