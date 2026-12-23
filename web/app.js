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

  // --- Ballistics & Armor Lab (1-to-1 mirror of ballistics_armor_solver.cpp) ---
  const PROJECTILES = {
    "9x19_fmj":        { type: "fmj",    d: 0.009,  L: 0.015, m: 0.0080, rho: 11340, v0: 360,  cd: 0.28, he: 0 },
    "762x51_m993_ap":  { type: "ap",     d: 0.0056, L: 0.026, m: 0.0082, rho: 15200, v0: 910,  cd: 0.24, he: 0 },
    "127x99_m2_ap":    { type: "ap",     d: 0.0108, L: 0.048, m: 0.0459, rho: 7850,  v0: 890,  cd: 0.23, he: 0 },
    "30x173_apds":     { type: "apfsds", d: 0.016,  L: 0.095, m: 0.230,  rho: 17600, v0: 1385, cd: 0.19, he: 0 },
    "120mm_apfsds_wha":{ type: "apfsds", d: 0.024,  L: 0.672, m: 4.60,   rho: 17600, v0: 1680, cd: 0.14, he: 0 },
    "120mm_heat_mp":   { type: "heat",   d: 0.105,  L: 0.420, m: 13.5,   rho: 8930,  v0: 1140, cd: 0.30, he: 1.8 },
    "155mm_he_m107":   { type: "he",     d: 0.155,  L: 0.605, m: 43.2,   rho: 7850,  v0: 827,  cd: 0.27, he: 6.86 },
  };

  const ARMOR_PRESETS = {
    tank_rha_400: [
      { name: "RHA Steel", t: 0.40, rho: 7850, s: 950e6, color: "#4e5d6c" },
    ],
    tank_chobham_era: [
      { name: "ERA Tile", t: 0.05, rho: 4200, s: 600e6, era: true, eff: 0.65, color: "#9e6a03" },
      { name: "SiC Ceramic", t: 0.06, rho: 3160, s: 3900e6, ceramic: true, color: "#388bfd" },
      { name: "RHA Hull", t: 0.35, rho: 7850, s: 950e6, color: "#4e5d6c" },
    ],
    apc_rha_45: [
      { name: "RHA 45mm", t: 0.045, rho: 7850, s: 950e6, color: "#4e5d6c" },
    ],
    body_lvl4: [
      { name: "SiC Plate", t: 0.010, rho: 3160, s: 3900e6, ceramic: true, color: "#388bfd" },
      { name: "UHMWPE", t: 0.012, rho: 970, s: 2600e6, color: "#2ea043" },
    ],
    body_soft: [
      { name: "Kevlar", t: 0.014, rho: 1440, s: 2900e6, color: "#d29922" },
    ],
  };

  let balAnim = 0;

  function evalBallisticsWeb() {
    const p = PROJECTILES[document.getElementById("inp-proj").value];
    const stack = ARMOR_PRESETS[document.getElementById("inp-armor").value];
    const rangeM = parseFloat(document.getElementById("inp-range").value);
    const obliq = parseFloat(document.getElementById("inp-obliq").value);
    const cosT = Math.max(0.12, Math.cos(obliq * Math.PI / 180));

    // Exterior drag integration
    const area = 0.25 * Math.PI * p.d * p.d;
    const dt = highPrecision ? 0.001 : 0.004;
    let x = 0, vx = p.v0, vy = 0, tm = 0;
    while (x < rangeM && tm < 25 && vx > 15) {
      const v = Math.hypot(vx, vy);
      const M = v / 340.29;
      const mult = M < 0.75 ? 1 : (M < 1.15 ? 1 + 1.35 * Math.sin(0.5 * Math.PI * (M - 0.75) / 0.4) : 1.25 + 1.1 / Math.sqrt(M));
      const aDrag = (0.5 * 1.225 * v * v * p.cd * mult * area) / p.m;
      vx -= aDrag * (vx / v) * dt;
      vy -= (G + aDrag * (vy / v)) * dt;
      x += vx * dt;
      tm += dt;
    }
    const vImp = Math.hypot(vx, vy);
    const ke = 0.5 * p.m * vImp * vImp;

    let los = 0, rhaEq = 0, eraMult = 1.0, hasCer = false;
    for (const ly of stack) {
      const l = ly.t / cosT;
      los += l;
      if (ly.era) {
        if (p.type === "heat") eraMult *= (1 - ly.eff);
        else if (p.type === "apfsds") eraMult *= (1 - 0.35 * ly.eff);
        rhaEq += 0.15 * l;
        continue;
      }
      let me = Math.sqrt(ly.rho / 7850) * Math.sqrt(ly.s / 950e6);
      if (ly.ceramic) { hasCer = true; me *= (p.type === "apfsds" ? 1.35 : 1.85); }
      rhaEq += l * me;
    }

    const critRico = p.type === "apfsds" ? 78 : (p.type === "heat" ? 80 : (p.type === "ap" ? 72 : 65));
    const rico = obliq >= critRico && p.type !== "he";
    let penM = 0, v50 = 9999;
    if (!rico) {
      if (p.type === "apfsds") {
        const ld = Math.max(4, p.L / p.d);
        const ldF = 1 / Math.tanh(0.283 + 0.0656 * ld);
        const cTerm = 9.2e5 * (17600 / Math.max(4000, p.rho));
        const coeff = 0.994 * ldF * Math.sqrt(p.rho / 7850) * eraMult;
        penM = p.L * coeff * Math.exp(-cTerm / (vImp * vImp));
        const tr = rhaEq / Math.max(1e-5, p.L * coeff);
        v50 = (tr > 0 && tr < 0.99) ? Math.sqrt(-cTerm / Math.log(tr)) : vImp * 3;
      } else if (p.type === "heat") {
        penM = 5.5 * p.d * eraMult;
        v50 = 0;
      } else if (p.type === "he") {
        penM = 0.035 * Math.cbrt(Math.max(0.01, p.he));
        v50 = 1500;
      } else {
        const bonus = p.type === "ap" ? 1.45 : 0.62;
        penM = bonus * 0.0022 * Math.pow(ke, 0.72) / Math.pow(p.d * 1000, 1.08) * 1e-3;
        v50 = penM > 1e-6 ? vImp * Math.pow(rhaEq / penM, 1 / 1.44) : 0;
      }
    }
    const perf = !rico && penM > rhaEq;
    const vRes = perf ? (p.type === "heat" ? 4500 * Math.sqrt(Math.max(0, 1 - rhaEq / Math.max(1e-5, penM))) : 0.92 * Math.sqrt(Math.max(0, vImp * vImp - v50 * v50))) : 0;
    const frags = p.type === "he" ? Math.round((p.m - p.he) / 0.012) : (perf ? Math.round(Math.min(260, 12 + 1800 * los)) : 0);
    return { p, stack, obliq, vImp, ke, los, rhaEq, penM, v50, vRes, rico, perf, hasCer, frags };
  }

  function renderBallistics() {
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    if (running) balAnim = (balAnim + 0.014) % 1.0;
    const res = evalBallisticsWeb();
    const cx = 470, cy = 280;
    const rad = res.obliq * Math.PI / 180;

    // Draw sloped multi-layer armor stack
    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate(rad);
    const totalVisW = 130;
    const sumT = res.stack.reduce((s, l) => s + l.t, 0);
    let xOff = -totalVisW / 2;
    for (const ly of res.stack) {
      const lw = Math.max(16, (ly.t / Math.max(1e-4, sumT)) * totalVisW);
      ctx.fillStyle = ly.color;
      ctx.fillRect(xOff, -170, lw - 2, 340);
      ctx.strokeStyle = "#0d1117";
      ctx.strokeRect(xOff, -170, lw - 2, 340);
      xOff += lw;
    }
    ctx.restore();

    // Draw incoming projectile trajectory & terminal outcome
    const impactX = cx - 45;
    if (balAnim < 0.45) {
      const u = balAnim / 0.45;
      const px = 60 + u * (impactX - 60);
      ctx.strokeStyle = "#f0883e";
      ctx.lineWidth = 4;
      ctx.beginPath(); ctx.moveTo(px - 44, cy); ctx.lineTo(px, cy); ctx.stroke();
    } else {
      const u = (balAnim - 0.45) / 0.55;
      // Impact flash & sparks
      ctx.fillStyle = `rgba(255, 190, 60, ${Math.max(0, 1 - u * 1.4)})`;
      ctx.beginPath(); ctx.arc(impactX, cy, 12 + u * 35, 0, Math.PI * 2); ctx.fill();

      if (res.rico) {
        const rx = impactX + Math.cos(-2 * rad) * u * 260;
        const ry = cy - Math.abs(Math.sin(rad)) * u * 260 - 40 * u;
        ctx.strokeStyle = "#e3b341";
        ctx.lineWidth = 3;
        ctx.beginPath(); ctx.moveTo(impactX, cy); ctx.lineTo(rx, ry); ctx.stroke();
      } else if (res.perf) {
        // Perforation jet + behind-armor spall cone & fragments
        const exitX = cx + 65;
        ctx.strokeStyle = "#ff7b72";
        ctx.lineWidth = 3;
        ctx.beginPath(); ctx.moveTo(impactX, cy); ctx.lineTo(exitX + u * 260, cy); ctx.stroke();
        for (let k = -6; k <= 6; k++) {
          const ang = k * 0.065;
          const dist = u * (210 + (Math.abs(k) % 3) * 35);
          ctx.fillStyle = k % 2 === 0 ? "#ff7b72" : "#ffa657";
          ctx.fillRect(exitX + Math.cos(ang) * dist, cy + Math.sin(ang) * dist, 4, 4);
        }
      } else {
        // Stopped / ceramic dwell radial shatter cloud backward
        for (let k = -5; k <= 5; k++) {
          const ang = Math.PI + k * 0.16;
          const dist = u * 110;
          ctx.fillStyle = res.hasCer ? "#79c0ff" : "#ffa657";
          ctx.fillRect(impactX + Math.cos(ang) * dist, cy + Math.sin(ang) * dist, 4, 4);
        }
      }
    }

    const stKind = res.perf ? "danger" : (res.rico ? "warn" : "safe");
    const stText = res.perf
      ? t("ui.status_perforated", "ARMOR PERFORATED — SPALL CONE ACTIVE")
      : (res.rico ? t("ui.status_ricochet", "RICOCHET AT OBLIQUE ANGLE") : t("ui.status_stopped", "PROJECTILE STOPPED / DEFEATED"));

    updateTelemetry([
      ["Impact Vel (m/s)", res.vImp.toFixed(0)],
      ["Penetration / LOS (mm)", `${(res.penM * 1000).toFixed(0)} / ${(res.rhaEq * 1000).toFixed(0)}`],
      ["Residual Vel (m/s)", res.vRes.toFixed(0)],
      ["Spall / Mott Frags", `${res.frags}`],
    ], stKind, stText);
  }

  // --- Automotive Differential / Gear Wear Lab (1-to-1 mirror of drivetrain_gear_solver.cpp) ---
  let gearAngle = 0;

  function renderDrivetrain() {
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    const mat = MATERIALS.steel_4340_drivetrain;
    const T = parseFloat(document.getElementById("inp-torque").value);
    const rpm = parseFloat(document.getElementById("inp-rpm").value);
    const mu = parseFloat(document.getElementById("inp-fric").value);
    const mN = parseFloat(document.getElementById("inp-mod").value) * 1e-3;

    const z1 = 17, z2 = 41, u = z2 / z1, b = 0.032;
    const alpha = 20 * Math.PI / 180, beta = 15 * Math.PI / 180;
    const d1 = (mN / Math.cos(beta)) * z1;
    const r1 = 0.5 * d1;
    const ft = (T / r1) * 1.25;
    const vPitch = (rpm * 2 * Math.PI / 60) * r1;
    const eStar = mat.E / (2 * (1 - mat.nu * mat.nu));
    const rho1 = r1 * Math.sin(alpha) / Math.cos(beta);
    const rEq = (rho1 * rho1 * u) / (rho1 * (1 + u));
    const fn = ft / (Math.cos(alpha) * Math.cos(beta));
    const wn = fn / b;
    const aH = Math.sqrt((4 * wn * rEq) / (Math.PI * eStar));
    const pH = (2 * wn) / (Math.PI * aH);
    const sigmaF = (ft / (b * mN)) * (2.15 + 14 / z1) * (1 - 15 / 120);
    const bM = Math.sqrt(44.5 * mat.rho * mat.cp);
    const flashDT = (0.78 * mu * wn * 0.25 * vPitch) / (bM * Math.sqrt(Math.max(1e-9, 2 * aH * Math.max(0.05, vPitch * Math.sin(alpha)))));
    const peakTempK = 353.15 + flashDT;
    const wearUm = ((1.5e-5 * fn * 0.15 * mN * 1e6) / 3.5e9) / (b * 2.2 * mN) * 1e6;
    const sfBend = mat.sy / Math.max(1, sigmaF);
    const scuff = peakTempK > 473.15;
    const rootFail = sfBend < 1.0;

    if (running) gearAngle += (rpm / 60) * 0.012;

    const drawGear = (cx, cy, radPx, teeth, ang, color) => {
      ctx.save();
      ctx.translate(cx, cy);
      ctx.rotate(ang);
      ctx.fillStyle = color;
      ctx.beginPath();
      for (let i = 0; i < teeth * 2; i++) {
        const a = (i / (teeth * 2)) * Math.PI * 2;
        const r = i % 2 === 0 ? radPx + 10 : radPx - 6;
        if (i === 0) ctx.moveTo(Math.cos(a) * r, Math.sin(a) * r);
        else ctx.lineTo(Math.cos(a) * r, Math.sin(a) * r);
      }
      ctx.closePath();
      ctx.fill();
      ctx.strokeStyle = "#8b949e";
      ctx.lineWidth = 1.5;
      ctx.stroke();
      ctx.fillStyle = "#0d1117";
      ctx.beginPath(); ctx.arc(0, 0, radPx * 0.28, 0, Math.PI * 2); ctx.fill();
      ctx.restore();
    };

    const r1Px = 88, r2Px = 178;
    const gx1 = 300, gx2 = gx1 + r1Px + r2Px + 2, gy = 280;
    drawGear(gx1, gy, r1Px, 17, gearAngle, rootFail ? "#8e2a2a" : "#30363d");
    drawGear(gx2, gy, r2Px, 34, -gearAngle * 0.5 + 0.09, "#21262d");

    // Glowing Hertzian mesh contact & Blok flash-temperature zone
    const meshX = gx1 + r1Px + 1;
    const hotFrac = Math.min(1, flashDT / 160);
    const grad = ctx.createRadialGradient(meshX, gy, 3, meshX, gy, 34 + hotFrac * 24);
    grad.addColorStop(0, `rgba(255, ${Math.round(230 - 180 * hotFrac)}, 60, 0.95)`);
    grad.addColorStop(1, "rgba(255, 80, 30, 0)");
    ctx.fillStyle = grad;
    ctx.beginPath(); ctx.arc(meshX, gy, 34 + hotFrac * 24, 0, Math.PI * 2); ctx.fill();

    const stKind = (scuff || rootFail) ? "danger" : (sfBend < 1.5 ? "warn" : "safe");
    const stTxt = (scuff || rootFail)
      ? t("ui.status_gear_fail", "SCUFFING OR TOOTH ROOT FRACTURE RISK")
      : t("ui.status_safe", "INTACT / SAFE");

    updateTelemetry([
      ["Hertz p_H (MPa)", (pH * 1e-6).toFixed(0)],
      ["Root Bending (MPa)", (sigmaF * 1e-6).toFixed(0)],
      [t("ui.temperature_k", "Temperature (K)"), `${peakTempK.toFixed(1)} K`],
      ["Wear / 1M cyc (um)", wearUm.toFixed(1)],
    ], stKind, stTxt);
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
      document.getElementById("panel-ballistics").classList.toggle("hidden", activeTab !== "ballistics");
      document.getElementById("panel-drivetrain").classList.toggle("hidden", activeTab !== "drivetrain");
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
  bindVal("inp-range", "val-range", 0);
  bindVal("inp-obliq", "val-obliq", 0);
  bindVal("inp-torque", "val-torque", 0);
  bindVal("inp-rpm", "val-rpm", 0);
  bindVal("inp-fric", "val-fric", 2);
  bindVal("inp-mod", "val-mod", 1);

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
    else if (activeTab === "bending") renderBending();
    else if (activeTab === "ballistics") renderBallistics();
    else renderDrivetrain();
    requestAnimationFrame(tick);
  }
  requestAnimationFrame(tick);
})();
