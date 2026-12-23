// SPDX-License-Identifier: AGPL-3.0-only
// Interactive Material Simulator Web Lab — 1-to-1 mathematical mirror of C++26
// `MasonryWallSimulator`, `HydraulicPressSpecimenSolver`, and `BendingCrackForecast`.
// Strictly English-only source; localized strings loaded dynamically from `../l10n/ui/<lang>.json`.

(() => {
  "use strict";

  const G = 9.80665;
  const AMBIENT_K = 293.15;

  const MATERIALS = {
    clay_brick_common: {
      name: "Clay Brick", rho: 1920, E: 15e9, nu: 0.20, sy: 1.5e6, sut: 2.0e6, sc: 20e6, Gc: 40, cp: 840, jc: null,
    },
    concrete_c30_37: {
      name: "Concrete C30/37", rho: 2400, E: 33e9, nu: 0.20, sy: 2.9e6, sut: 3.2e6, sc: 38e6, Gc: 140, cp: 880, jc: null,
    },
    glass_soda_lime: {
      name: "Soda-Lime Glass", rho: 2500, E: 72e9, nu: 0.22, sy: 45e6, sut: 50e6, sc: 800e6, Gc: 8.5, cp: 840, jc: null,
    },
    timber_pine_c24: {
      name: "Pine Timber C24", rho: 420, E: 11e9, nu: 0.35, sy: 14e6, sut: 24e6, sc: 21e6, Gc: 250, cp: 1600, jc: null,
    },
    al_6061_t6: {
      name: "Al 6061-T6", rho: 2700, E: 68.9e9, nu: 0.33, sy: 324e6, sut: 350e6, sc: 360e6, Gc: 15000, cp: 896,
      jc: { A: 324e6, B: 114e6, n: 0.42, C: 0.002, m: 1.34, Tref: 293.15, Tmelt: 925, D1: -0.77, D2: 1.45, D3: -0.47, D4: 0.0, D5: 1.60 },
    },
    steel_4340_drivetrain: {
      name: "AISI 4340 Steel", rho: 7850, E: 205e9, nu: 0.29, sy: 792e6, sut: 1110e6, sc: 1150e6, Gc: 52000, cp: 475,
      jc: { A: 792e6, B: 510e6, n: 0.26, C: 0.014, m: 1.03, Tref: 293.15, Tmelt: 1793, D1: 0.05, D2: 3.44, D3: -2.12, D4: 0.002, D5: 0.61 },
    },
  };

  let i18n = {};
  let activeTab = "masonry";
  let highPrecision = false;
  let running = true;

  const canvas = document.getElementById("sim-canvas");
  const ctx = canvas.getContext("2d");
  const telemetryEl = document.getElementById("telemetry-grid");
  const statusEl = document.getElementById("status-banner");

  function t(key, fallback) {
    return i18n[key] || fallback || key;
  }

  async function loadLocale(lang) {
    const safeLang = (lang === "ru") ? "ru" : "en";
    try {
      const resp = await fetch(`../l10n/ui/${safeLang}.json`);
      if (resp.ok) {
        i18n = await resp.json();
      }
    } catch (_e) {
      i18n = {};
    }
    document.documentElement.lang = safeLang;
    document.getElementById("locale-select").value = safeLang;
    document.querySelectorAll("[data-i18n]").forEach((el) => {
      const k = el.getAttribute("data-i18n");
      if (i18n[k]) el.textContent = i18n[k];
    });
  }

  // --- Masonry Wall State ---
  let masonry = null;
  function resetMasonry() {
    const cols = 8;
    const rows = 9;
    const bw = 0.25;
    const bh = 0.065;
    const bd = 0.12;
    const mat = MATERIALS.clay_brick_common;
    const mass = bw * bh * bd * mat.rho;
    const bricks = [];
    for (let r = 0; r < rows; r++) {
      const stagger = (r % 2 === 1) ? 0.5 * bw : 0;
      for (let c = 0; c < cols; c++) {
        const y = (r + 0.5) * bh;
        bricks.push({
          c, r,
          x: (c + 0.5) * bw + stagger,
          y, y0: y, vx: 0, vy: 0,
          mass, sigmaC: 0, sf: 100, damage: 0,
          grounded: r === 0, crushed: false,
        });
      }
    }
    const idx = (c, r) => r * cols + c;
    const bonds = [];
    const headArea = bh * bd;
    const bedArea = bw * bd;
    for (let r = 0; r < rows; r++) {
      for (let c = 0; c < cols; c++) {
        if (c + 1 < cols) {
          bonds.push({ a: idx(c, r), b: idx(c + 1, r), bed: false, area: headArea, damage: 0, broken: false });
        }
        if (r + 1 < rows) {
          bonds.push({ a: idx(c, r), b: idx(c, r + 1), bed: true, area: 0.5 * bedArea, damage: 0, broken: false });
          const nc = (r % 2 === 0) ? (c - 1) : (c + 1);
          if (nc >= 0 && nc < cols) {
            bonds.push({ a: idx(c, r), b: idx(nc, r + 1), bed: true, area: 0.5 * bedArea, damage: 0, broken: false });
          }
        }
      }
    }
    masonry = { cols, rows, bw, bh, bd, mat, bricks, bonds, minSF: 100, maxComp: 0, brokenCount: 0, crushedCount: 0 };
  }

  function stepMasonry(dt) {
    const m = masonry;
    const topLoadPa = parseFloat(document.getElementById("inp-top-load").value) * 1e6;
    const latA = parseFloat(document.getElementById("inp-lateral-g").value);
    const bedArea = m.bw * m.bd;
    const n = m.bricks.length;
    const fv = new Float64Array(n);
    const fl = new Float64Array(n);

    for (let i = 0; i < n; i++) {
      const br = m.bricks[i];
      if (br.crushed) continue;
      fv[i] = br.mass * G + (br.r === m.rows - 1 ? topLoadPa * bedArea : 0);
      fl[i] = br.mass * latA;
    }

    for (let r = m.rows - 1; r >= 1; r--) {
      for (let i = 0; i < n; i++) {
        const br = m.bricks[i];
        if (br.r !== r || br.crushed) continue;
        let areaSum = 0;
        for (const bd of m.bonds) {
          if (!bd.broken && bd.bed && bd.b === i && !m.bricks[bd.a].crushed) areaSum += bd.area;
        }
        if (areaSum <= 0) continue;
        for (const bd of m.bonds) {
          if (!bd.broken && bd.bed && bd.b === i && !m.bricks[bd.a].crushed) {
            const w = bd.area / areaSum;
            fv[bd.a] += fv[i] * w;
            fl[bd.a] += fl[i] * w;
          }
        }
      }
    }

    let minSF = 999;
    let maxComp = 0;
    let crushedCount = 0;
    for (let i = 0; i < n; i++) {
      const br = m.bricks[i];
      if (br.crushed) { br.sf = 0; crushedCount++; continue; }
      br.sigmaC = fv[i] / bedArea;
      const tau = Math.abs(fl[i]) / bedArea;
      maxComp = Math.max(maxComp, br.sigmaC);
      const sfC = br.sigmaC > 0 ? m.mat.sc / br.sigmaC : 999;
      const sfS = tau > 0 ? m.mat.sut / tau : 999;
      br.sf = Math.min(sfC, sfS);
      minSF = Math.min(minSF, br.sf);
      if (br.sf < 1.0) {
        br.damage = Math.min(1, br.damage + Math.max(0.35, 1 / Math.max(1e-4, br.sf) - 1));
        if (br.damage >= 1) { br.crushed = true; crushedCount++; }
      }
    }

    let brokenCount = 0;
    for (const bd of m.bonds) {
      if (bd.broken) { brokenCount++; continue; }
      const a = m.bricks[bd.a];
      const b = m.bricks[bd.b];
      if (a.crushed || b.crushed) { bd.broken = true; bd.damage = 1; brokenCount++; continue; }
      const sigmaN = bd.bed ? 0.5 * (a.sigmaC + b.sigmaC) : 0;
      const tau = bd.bed ? Math.abs(fl[bd.b]) / bd.area : Math.abs(fv[bd.a] - fv[bd.b]) / (4 * bd.area);
      const limit = 0.45e6 + 0.65 * Math.max(0, sigmaN);
      if (tau > limit) {
        bd.damage = Math.min(1, bd.damage + 0.65);
        if (bd.damage >= 1) { bd.broken = true; brokenCount++; }
      }
    }

    const supported = new Uint8Array(n);
    for (let i = 0; i < n; i++) if (m.bricks[i].grounded && !m.bricks[i].crushed) supported[i] = 1;
    let changed = true;
    while (changed) {
      changed = false;
      for (const bd of m.bonds) {
        if (bd.broken) continue;
        if (supported[bd.a] && !supported[bd.b] && !m.bricks[bd.b].crushed) { supported[bd.b] = 1; changed = true; }
        else if (supported[bd.b] && !supported[bd.a] && !m.bricks[bd.a].crushed) { supported[bd.a] = 1; changed = true; }
      }
    }

    const subIters = highPrecision ? 24 : 6;
    const sdt = dt / subIters;
    const floorY = 0.5 * m.bh;
    for (let it = 0; it < subIters; it++) {
      for (let i = 0; i < n; i++) {
        if (supported[i]) continue;
        const br = m.bricks[i];
        br.vy -= G * sdt;
        br.vx += latA * sdt;
        br.y += br.vy * sdt;
        br.x += br.vx * sdt;
        if (br.y < floorY) {
          br.y = floorY;
          if (br.vy < 0) br.vy = -0.15 * br.vy;
          br.vx *= 0.85;
        }
      }
    }
    m.minSF = minSF;
    m.maxComp = maxComp;
    m.brokenCount = brokenCount;
    m.crushedCount = crushedCount;
  }

  function sfColor(sf, crushed) {
    if (crushed) return "#484f58";
    if (sf <= 1.0) return "#f85149";
    if (sf <= 2.0) return "#d29922";
    if (sf <= 4.0) return "#3fb950";
    return "#238636";
  }

  function renderMasonry() {
    const m = masonry;
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    const scale = 280;
    const ox = 120;
    const oy = canvas.height - 48;

    // Ground slab
    ctx.fillStyle = "#21262d";
    ctx.fillRect(0, oy, canvas.width, 48);
    ctx.strokeStyle = "#58a6ff";
    ctx.beginPath(); ctx.moveTo(0, oy); ctx.lineTo(canvas.width, oy); ctx.stroke();

    // Draw bricks
    for (const br of m.bricks) {
      const px = ox + (br.x - 0.5 * m.bw) * scale;
      const py = oy - (br.y + 0.5 * m.bh) * scale;
      const pw = m.bw * scale - 2;
      const ph = m.bh * scale - 2;
      ctx.fillStyle = sfColor(br.sf, br.crushed);
      ctx.fillRect(px, py, pw, ph);
      ctx.strokeStyle = "#0d1117";
      ctx.lineWidth = 1.5;
      ctx.strokeRect(px, py, pw, ph);
      if (!br.crushed && ph > 12) {
        ctx.fillStyle = "#ffffff";
        ctx.font = "10px monospace";
        ctx.fillText(br.sf > 99 ? ">99" : br.sf.toFixed(1), px + 4, py + ph - 4);
      }
    }

    // Highlight broken bonds as red cracks
    ctx.strokeStyle = "#ff7b72";
    ctx.lineWidth = 2;
    for (const bd of m.bonds) {
      if (!bd.broken) continue;
      const a = m.bricks[bd.a];
      const b = m.bricks[bd.b];
      ctx.beginPath();
      ctx.moveTo(ox + a.x * scale, oy - a.y * scale);
      ctx.lineTo(ox + b.x * scale, oy - b.y * scale);
      ctx.stroke();
    }

    updateTelemetry([
      [t("ui.safety_factor", "Safety Factor"), m.minSF > 99 ? ">99" : m.minSF.toFixed(2)],
      [t("ui.stress_mpa", "Stress (MPa)"), (m.maxComp * 1e-6).toFixed(2)],
      ["Crushed Bricks", `${m.crushedCount} / ${m.bricks.length}`],
      ["Broken Bonds", `${m.brokenCount} / ${m.bonds.length}`],
    ], m.crushedCount > 0 || m.brokenCount > 0 ? "danger" : (m.minSF < 2.0 ? "warn" : "safe"));
  }

  // --- Hydraulic Press State ---
  let press = null;
  function resetPress() {
    const matKey = document.getElementById("inp-press-mat").value;
    press = {
      mat: MATERIALS[matKey],
      h0: 0.10, r0: 0.03,
      disp: 0, epsEng: 0, epsP: 0,
      rCur: 0.03, forceN: 0, stressPa: 0,
      tempK: AMBIENT_K, damage: 0,
      yielded: false, shattered: false, stalled: false,
      history: [{ d: 0, f: 0 }],
    };
  }

  function jcFlow(jc, ep, edot, T) {
    const sTerm = jc.A + jc.B * Math.pow(Math.max(0, ep), jc.n);
    const rTerm = 1 + jc.C * Math.log(Math.max(1, edot));
    const tStar = Math.min(1, Math.max(0, (T - jc.Tref) / (jc.Tmelt - jc.Tref)));
    return Math.max(0, sTerm * rTerm * (1 - Math.pow(tStar, jc.m)));
  }

  function jcEpsF(jc, sStar, edot, T) {
    const tStar = Math.min(1, Math.max(0, (T - jc.Tref) / (jc.Tmelt - jc.Tref)));
    return Math.max(1e-4, (jc.D1 + jc.D2 * Math.exp(jc.D3 * sStar)) * (1 + jc.D4 * Math.log(Math.max(1, edot))) * (1 + jc.D5 * tStar));
  }

  function stepPress(dt) {
    const p = press;
    const maxForceN = parseFloat(document.getElementById("inp-tonnage").value) * 9806.65;
    const speed = parseFloat(document.getElementById("inp-speed").value) * 1e-3;
    const sub = highPrecision ? 20 : 4;
    const sdt = dt / sub;

    for (let s = 0; s < sub; s++) {
      if (p.disp >= 0.85 * p.h0 || p.stalled) break;
      const nextDisp = Math.min(0.85 * p.h0, p.disp + speed * sdt);
      const eng = nextDisp / p.h0;
      const hCur = Math.max(1e-4, p.h0 - nextDisp);
      const edot = speed / hCur;
      const rCur = p.yielded ? p.r0 * Math.sqrt(p.h0 / hCur) : p.r0 * (1 + p.mat.nu * eng);
      const area = Math.PI * rCur * rCur;

      if (p.shattered) {
        p.disp = nextDisp; p.epsEng = eng; p.rCur = rCur;
        p.stressPa = 0.03 * p.mat.sc; p.forceN = p.stressPa * area;
        continue;
      }

      const trial = p.mat.E * eng;
      if (p.mat.jc) {
        const flow = jcFlow(p.mat.jc, p.epsP, edot, p.tempK);
        let sigma = trial;
        let dep = 0;
        if (trial >= flow) {
          p.yielded = true;
          sigma = flow;
          const targetEp = Math.max(0, -Math.log(hCur / p.h0) - flow / p.mat.E);
          dep = Math.max(0, targetEp - p.epsP);
        }
        const reqF = sigma * area;
        if (reqF > maxForceN) {
          p.forceN = maxForceN; p.stressPa = maxForceN / area; p.stalled = true; break;
        }
        p.disp = nextDisp; p.epsEng = eng; p.epsP += dep; p.rCur = rCur;
        p.stressPa = sigma; p.forceN = reqF;
        if (dep > 0) {
          p.tempK = Math.min(p.mat.jc.Tmelt, p.tempK + (0.9 * sigma * dep) / (p.mat.rho * p.mat.cp));
          const ef = jcEpsF(p.mat.jc, -1 / 3, edot, p.tempK);
          p.damage = Math.min(1, p.damage + dep / Math.max(1e-3, ef));
          if (p.damage >= 1) p.shattered = true;
        }
      } else {
        const reqF = trial * area;
        if (reqF > maxForceN && trial < p.mat.sc) {
          p.forceN = maxForceN; p.stressPa = maxForceN / area; p.stalled = true; break;
        }
        p.disp = nextDisp; p.epsEng = eng; p.rCur = rCur;
        if (trial >= p.mat.sc) {
          p.damage = 1; p.shattered = true; p.stressPa = 0.03 * p.mat.sc; p.forceN = p.stressPa * area;
        } else {
          p.damage = Math.min(0.99, Math.pow(trial / p.mat.sc, 4));
          p.stressPa = trial; p.forceN = reqF;
        }
      }
    }
    if (p.history.length < 300) {
      p.history.push({ d: p.disp * 1000, f: p.forceN / 9806.65 });
    }
  }

  function renderPress() {
    const p = press;
    ctx.clearRect(0, 0, canvas.width, canvas.height);

    // Left half: Schematic analytical press platens + barreling/shattering specimen
    const cx = 230;
    const anvilY = 470;
    const scaleY = 2600;
    const scaleR = 2600;
    const hPx = (p.h0 - p.disp) * scaleY;
    const rPx = p.rCur * scaleR;
    const topY = anvilY - hPx;

    // Lower anvil
    ctx.fillStyle = "#30363d";
    ctx.fillRect(cx - 140, anvilY, 280, 36);
    // Upper hydraulic platen + ram
    ctx.fillStyle = "#484f58";
    ctx.fillRect(cx - 140, topY - 34, 280, 34);
    ctx.fillStyle = "#6e7681";
    ctx.fillRect(cx - 42, 40, 84, Math.max(10, topY - 74));

    // Specimen color encodes adiabatic temperature rise or shatter state
    const heatFrac = Math.min(1, Math.max(0, (p.tempK - AMBIENT_K) / 400));
    const fill = p.shattered
      ? "#6e7681"
      : `rgb(${Math.round(90 + 165 * heatFrac)}, ${Math.round(150 - 70 * heatFrac)}, ${Math.round(220 - 160 * heatFrac)})`;
    ctx.fillStyle = fill;
    ctx.beginPath();
    ctx.ellipse(cx, anvilY - hPx / 2, rPx, hPx / 2, 0, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = p.shattered ? "#f85149" : "#e6edf3";
    ctx.lineWidth = 2;
    ctx.stroke();

    if (p.shattered) {
      // Deterministic fracture crack lines
      ctx.strokeStyle = "#f85149";
      for (let k = -2; k <= 2; k++) {
        ctx.beginPath();
        ctx.moveTo(cx + k * 14, topY + 6);
        ctx.lineTo(cx + k * 24 + 12, anvilY - 6);
        ctx.stroke();
      }
    }

    // Right half: Live Force (tons) vs Displacement (mm) engineering chart
    const gx = 460, gy = 70, gw = 400, gh = 400;
    ctx.strokeStyle = "#30363d";
    ctx.strokeRect(gx, gy, gw, gh);
    ctx.fillStyle = "#8b949e";
    ctx.font = "12px monospace";
    ctx.fillText("Force (metric tons) vs Displacement (mm)", gx + 8, gy - 12);

    const maxF = Math.max(20, parseFloat(document.getElementById("inp-tonnage").value));
    const maxD = 85;
    ctx.strokeStyle = "#58a6ff";
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    p.history.forEach((pt, idx) => {
      const x = gx + (pt.d / maxD) * gw;
      const y = gy + gh - Math.min(1, pt.f / maxF) * gh;
      if (idx === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();

    const statusKind = p.shattered ? "danger" : (p.stalled ? "warn" : "safe");
    const statusTxt = p.shattered
      ? t("ui.status_crack", "CRACK / COLLAPSE PREDICTED")
      : (p.stalled ? t("ui.status_stalled", "PLATEN STALLED AT TONNAGE LIMIT") : t("ui.status_safe", "INTACT / SAFE"));

    updateTelemetry([
      [t("ui.press_force_tons", "Press Force (t)"), (p.forceN / 9806.65).toFixed(1)],
      [t("ui.stress_mpa", "Stress (MPa)"), (p.stressPa * 1e-6).toFixed(1)],
      [t("ui.temperature_k", "Temperature (K)"), `${p.tempK.toFixed(1)} K`],
      [t("ui.damage", "Damage Index"), `${(p.damage * 100).toFixed(1)} %`],
    ], statusKind, statusTxt);
  }

  // --- Cantilever Balcony / Bending Crack Forecast ---
  function renderBending() {
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    const mat = MATERIALS[document.getElementById("inp-bend-mat").value];
    const L = parseFloat(document.getElementById("inp-span").value);
    const h = parseFloat(document.getElementById("inp-thick").value) * 1e-3;
    const b = 1.0;
    const surfP = parseFloat(document.getElementById("inp-surf-load").value) * 1e3;
    const selfP = mat.rho * G * h;
    const q = (surfP + selfP) * b;
    const A = b * h;
    const I = (b * h * h * h) / 12;
    const Gmod = mat.E / (2 * (1 + mat.nu));

    const wTip = (q * Math.pow(L, 4)) / (8 * mat.E * I) + (q * L * L) / (2 * (5 / 6) * Gmod * A);
    const sigmaMax = (3 * q * L * L) / (b * h * h);
    const ePrime = mat.E / (1 - mat.nu * mat.nu);
    const kIc = Math.sqrt(ePrime * mat.Gc);
    const sigmaG = Math.min(mat.sut, kIc / (1.12 * Math.sqrt(Math.PI * 200e-6)));
    const crackRisk = sigmaMax / Math.max(1, sigmaG);
    const sfCrack = sigmaG / Math.max(1, sigmaMax);

    // Draw wall anchor + deflected cantilever slab
    const wallX = 150;
    const baseY = 230;
    ctx.fillStyle = "#30363d";
    ctx.fillRect(60, 80, wallX - 60, 380);

    const pxL = 560 * (L / 3.0);
    const pxH = Math.max(12, h * 360);
    const exag = 600;
    const segs = 28;
    for (let i = 0; i < segs; i++) {
      const u0 = i / segs;
      const u1 = (i + 1) / segs;
      const y0 = baseY + Math.min(180, wTip * exag * (u0 * u0 * (6 - 4 * u0 + u0 * u0) / 3));
      const y1 = baseY + Math.min(180, wTip * exag * (u1 * u1 * (6 - 4 * u1 + u1 * u1) / 3));
      const localStressRatio = crackRisk * Math.pow(1 - u0, 2);
      ctx.fillStyle = localStressRatio >= 1.0 ? "#f85149" : (localStressRatio >= 0.5 ? "#d29922" : "#2ea043");
      ctx.beginPath();
      ctx.moveTo(wallX + u0 * pxL, y0);
      ctx.lineTo(wallX + u1 * pxL, y1);
      ctx.lineTo(wallX + u1 * pxL, y1 + pxH);
      ctx.lineTo(wallX + u0 * pxL, y0 + pxH);
      ctx.closePath();
      ctx.fill();
    }

    if (crackRisk >= 1.0) {
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(wallX + 6, baseY);
      ctx.lineTo(wallX + 18, baseY + pxH * 0.72);
      ctx.stroke();
    }

    updateTelemetry([
      [t("ui.bending_deflection_mm", "Bending Deflection (mm)"), (wTip * 1000).toFixed(2)],
      [t("ui.stress_mpa", "Stress (MPa)"), (sigmaMax * 1e-6).toFixed(2)],
      [t("ui.safety_factor", "Safety Factor"), sfCrack > 99 ? ">99" : sfCrack.toFixed(2)],
      [t("ui.crack_risk", "Crack Initiation Risk"), crackRisk.toFixed(2)],
    ], crackRisk >= 1.0 ? "danger" : (crackRisk >= 0.65 ? "warn" : "safe"));
  }

  function updateTelemetry(pairs, statusKind, customText) {
    telemetryEl.innerHTML = pairs.map(([k, v]) =>
      `<div class="metric"><div class="k">${k}</div><div class="v">${v}</div></div>`
    ).join("");
    statusEl.className = `status-banner ${statusKind}`;
    statusEl.textContent = customText || (statusKind === "danger"
      ? t("ui.status_crack", "CRACK / COLLAPSE PREDICTED")
      : t("ui.status_safe", "INTACT / SAFE"));
  }

  // Click/tap brick knockout in Masonry mode
  canvas.addEventListener("pointerdown", (ev) => {
    if (activeTab !== "masonry" || !masonry) return;
    const rect = canvas.getBoundingClientRect();
    const cx = ((ev.clientX - rect.left) / rect.width) * canvas.width;
    const cy = ((ev.clientY - rect.top) / rect.height) * canvas.height;
    const scale = 280;
    const ox = 120;
    const oy = canvas.height - 48;
    for (let i = 0; i < masonry.bricks.length; i++) {
      const br = masonry.bricks[i];
      if (br.crushed) continue;
      const px = ox + (br.x - 0.5 * masonry.bw) * scale;
      const py = oy - (br.y + 0.5 * masonry.bh) * scale;
      if (cx >= px && cx <= px + masonry.bw * scale && cy >= py && cy <= py + masonry.bh * scale) {
        br.crushed = true;
        br.damage = 1;
        br.grounded = false;
        for (const bd of masonry.bonds) {
          if (bd.a === i || bd.b === i) { bd.broken = true; bd.damage = 1; }
        }
        break;
      }
    }
  });

  // UI wiring
  document.querySelectorAll(".tab").forEach((btn) => {
    btn.addEventListener("click", () => {
      document.querySelectorAll(".tab").forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
      activeTab = btn.dataset.tab;
      document.getElementById("panel-masonry").classList.toggle("hidden", activeTab !== "masonry");
      document.getElementById("panel-press").classList.toggle("hidden", activeTab !== "press");
      document.getElementById("panel-bending").classList.toggle("hidden", activeTab !== "bending");
      document.getElementById("canvas-hint").classList.toggle("hidden", activeTab !== "masonry");
    });
  });

  document.getElementById("btn-mode-rt").addEventListener("click", () => {
    highPrecision = false;
    document.getElementById("btn-mode-rt").classList.add("active");
    document.getElementById("btn-mode-hp").classList.remove("active");
  });
  document.getElementById("btn-mode-hp").addEventListener("click", () => {
    highPrecision = true;
    document.getElementById("btn-mode-hp").classList.add("active");
    document.getElementById("btn-mode-rt").classList.remove("active");
  });
  document.getElementById("btn-play").addEventListener("click", () => { running = !running; });
  document.getElementById("btn-reset").addEventListener("click", () => {
    resetMasonry();
    resetPress();
  });
  document.getElementById("locale-select").addEventListener("change", (e) => loadLocale(e.target.value));
  document.getElementById("inp-press-mat").addEventListener("change", resetPress);

  const bindVal = (id, outId, digits) => {
    const inp = document.getElementById(id);
    const out = document.getElementById(outId);
    inp.addEventListener("input", () => { out.textContent = parseFloat(inp.value).toFixed(digits); });
  };
  bindVal("inp-top-load", "val-top-load", 1);
  bindVal("inp-lateral-g", "val-lateral-g", 1);
  bindVal("inp-tonnage", "val-tonnage", 0);
  bindVal("inp-speed", "val-speed", 0);
  bindVal("inp-span", "val-span", 2);
  bindVal("inp-thick", "val-thick", 0);
  bindVal("inp-surf-load", "val-surf-load", 1);

  // Detect browser locale automatically
  const langs = navigator.languages || [navigator.language || "en"];
  const autoLocale = langs.some((l) => String(l).toLowerCase().startsWith("ru")) ? "ru" : "en";
  loadLocale(autoLocale);

  resetMasonry();
  resetPress();

  function tick() {
    if (running) {
      if (activeTab === "masonry") stepMasonry(0.016);
      else if (activeTab === "press") stepPress(0.016);
    }
    if (activeTab === "masonry") renderMasonry();
    else if (activeTab === "press") renderPress();
    else renderBending();
    requestAnimationFrame(tick);
  }
  requestAnimationFrame(tick);
})();
