// SPDX-License-Identifier: AGPL-3.0-only
// Procedural FEM Modal Physics Audio Synthesizer 2.0 (WebAudio API, zero external audio assets).
// Synthesizes real material acoustics from C++26 FEM eigenfrequencies (f_k), damping ratios (zeta_k),
// and fracture impulse bursts: glass shatter, metallic steel ring, wood snap, concrete crunch,
// ballistic ricochet whiz, transformer/motor magnetostriction hum, press fracture AE, and CRT degauss.

(function (global) {
  "use strict";

  class ModalPhysicsAudioEngine {
    constructor() {
      this.ctx = null;
      this.enabled = false;
      this.masterVolume = 0.65;
      this.lastImpulseTs = 0;
    }

    setMasterVolume(vol) {
      this.masterVolume = Math.max(0.0, Math.min(1.0, Number(vol) || 0.0));
    }

    ensureContext() {
      if (typeof window === "undefined") return null;
      const AC = window.AudioContext || window.webkitAudioContext;
      if (!AC) return null;
      if (!this.ctx) this.ctx = new AC();
      if (this.ctx.state === "suspended") this.ctx.resume().catch(() => {});
      return this.ctx;
    }

    setEnabled(flag) {
      this.enabled = !!flag;
      if (this.enabled) this.ensureContext();
    }

    toggle() {
      this.setEnabled(!this.enabled);
      return this.enabled;
    }

    // Play damped sinusoidal bank computed by C++26 AcousticsModalNdtSolver::modalSpectrumJson()
    playModalSpectrum(spectrumJson, gainScale = 0.22) {
      if (!this.enabled) return;
      const ctx = this.ensureContext();
      if (!ctx) return;
      let spec = null;
      try {
        spec = typeof spectrumJson === "string" ? JSON.parse(spectrumJson) : spectrumJson;
      } catch (_e) {
        return;
      }
      if (!spec || !Array.isArray(spec.modes) || spec.modes.length === 0) return;

      const now = ctx.currentTime;
      const master = ctx.createGain();
      master.gain.setValueAtTime(Math.min(0.45, Math.max(0.02, gainScale)), now);
      master.connect(ctx.destination);

      for (const m of spec.modes.slice(0, 10)) {
        const freq = Math.max(60, Math.min(12000, Number(m.f) || 440));
        const zeta = Math.max(0.0003, Math.min(0.15, Number(m.z) || 0.004));
        const amp = Math.max(0.02, Math.min(1.0, Number(m.a) || 0.4));
        const tau = Math.max(0.05, Math.min(2.2, 1.0 / (2.0 * Math.PI * freq * zeta)));

        const osc = ctx.createOscillator();
        const g = ctx.createGain();
        osc.type = "sine";
        osc.frequency.setValueAtTime(freq, now);
        g.gain.setValueAtTime(0.0001, now);
        g.gain.linearRampToValueAtTime(amp * 0.28, now + 0.004);
        g.gain.exponentialRampToValueAtTime(0.0001, now + tau * 3.2);
        osc.connect(g);
        g.connect(master);
        osc.start(now);
        osc.stop(now + tau * 3.4);
      }
    }

    // Physical modal impact & fracture burst synthesis ("metal_ring", "glass_shatter", "wood_crack",
    // "concrete_crunch", "ricochet", "transformer_hum", "press_burst")
    playImpactPreset(kind, intensity = 0.7) {
      if (!this.enabled) return;
      const ctx = this.ensureContext();
      if (!ctx) return;
      const now = ctx.currentTime;
      const lvl = Math.min(0.45, Math.max(0.05, intensity * 0.35));

      const playNoiseBurst = (dur, hpHz, lpHz, gainVal, offset = 0) => {
        const len = Math.max(64, Math.floor(ctx.sampleRate * dur));
        const buf = ctx.createBuffer(1, len, ctx.sampleRate);
        const ch = buf.getChannelData(0);
        for (let i = 0; i < len; i++) {
          ch[i] = (Math.random() * 2 - 1) * Math.exp(-i / (len * 0.28));
        }
        const src = ctx.createBufferSource();
        src.buffer = buf;
        const filt = ctx.createBiquadFilter();
        filt.type = "bandpass";
        filt.frequency.setValueAtTime((hpHz + lpHz) * 0.5, now + offset);
        filt.Q.setValueAtTime(1.4, now + offset);
        const g = ctx.createGain();
        g.gain.setValueAtTime(gainVal, now + offset);
        g.gain.exponentialRampToValueAtTime(0.0001, now + offset + dur);
        src.connect(filt);
        filt.connect(g);
        g.connect(ctx.destination);
        src.start(now + offset);
      };

      if (kind === "glass_shatter") {
        // High-Q silicate shards (2.8..9.4 kHz) + micro-tinkle cascade
        playNoiseBurst(0.18, 2600, 9600, lvl * 0.9, 0.0);
        const freqs = [2940, 3810, 4690, 5820, 7140, 8420];
        freqs.forEach((f, i) => {
          const osc = ctx.createOscillator();
          const g = ctx.createGain();
          osc.type = "sine";
          osc.frequency.setValueAtTime(f + Math.random() * 180, now + i * 0.018);
          g.gain.setValueAtTime(lvl * 0.22, now + i * 0.018);
          g.gain.exponentialRampToValueAtTime(0.0001, now + i * 0.018 + 0.28);
          osc.connect(g);
          g.connect(ctx.destination);
          osc.start(now + i * 0.018);
          osc.stop(now + i * 0.018 + 0.30);
        });
      } else if (kind === "wood_crack") {
        // Anisotropic spruce/pine fiber snap + hollow timber body modes
        playNoiseBurst(0.07, 650, 2400, lvl * 1.1, 0.0);
        playNoiseBurst(0.05, 900, 3200, lvl * 0.8, 0.045);
        this.playModalSpectrum({ modes: [{ f: 280, z: 0.025, a: 0.9 }, { f: 520, z: 0.032, a: 0.6 }, { f: 940, z: 0.04, a: 0.4 }] }, lvl);
      } else if (kind === "concrete_crunch") {
        // Low-frequency rubble thud + granular gravel crush
        playNoiseBurst(0.32, 90, 780, lvl * 1.2, 0.0);
        playNoiseBurst(0.24, 300, 1400, lvl * 0.7, 0.08);
      } else if (kind === "ricochet") {
        // Doppler-swept whistling metallic ricochet
        const osc = ctx.createOscillator();
        const g = ctx.createGain();
        osc.type = "triangle";
        osc.frequency.setValueAtTime(2400, now);
        osc.frequency.exponentialRampToValueAtTime(520, now + 0.42);
        g.gain.setValueAtTime(lvl * 0.45, now);
        g.gain.exponentialRampToValueAtTime(0.0001, now + 0.44);
        osc.connect(g);
        g.connect(ctx.destination);
        osc.start(now);
        osc.stop(now + 0.45);
      } else if (kind === "transformer_hum") {
        // 50/100/150 Hz iron-core magnetostriction hum
        [100, 200, 300].forEach((f, idx) => {
          const osc = ctx.createOscillator();
          const g = ctx.createGain();
          osc.type = idx === 0 ? "sawtooth" : "sine";
          osc.frequency.setValueAtTime(f, now);
          g.gain.setValueAtTime(lvl * (0.28 / (idx + 1)), now);
          g.gain.exponentialRampToValueAtTime(0.0005, now + 1.2);
          osc.connect(g);
          g.connect(ctx.destination);
          osc.start(now);
          osc.stop(now + 1.25);
        });
      } else if (kind === "press_burst") {
        // Sudden 500t steel/glass press fracture bang + ring
        playNoiseBurst(0.22, 400, 5800, lvl * 1.2, 0.0);
        this.playModalSpectrum({ modes: [{ f: 420, z: 0.003, a: 0.9 }, { f: 1180, z: 0.004, a: 0.7 }, { f: 2650, z: 0.005, a: 0.5 }] }, lvl);
      } else {
        // Default: High-Q AISI 4340 steel metallic ring (bar bending harmonics 1 : 2.76 : 5.40)
        this.playModalSpectrum({
          modes: [
            { f: 620, z: 0.0012, a: 0.95 },
            { f: 1711, z: 0.0016, a: 0.65 },
            { f: 3348, z: 0.0022, a: 0.45 },
            { f: 5535, z: 0.0030, a: 0.25 },
          ],
        }, lvl);
      }
    }

    // Classic decaying 60 Hz / 120 Hz electromagnetic CRT Degauss Coil thump & hum
    playCrtDegauss() {
      if (!this.enabled) return;
      const ctx = this.ensureContext();
      if (!ctx) return;
      const now = ctx.currentTime;
      const osc1 = ctx.createOscillator();
      const osc2 = ctx.createOscillator();
      const g = ctx.createGain();
      osc1.type = "sawtooth";
      osc2.type = "triangle";
      osc1.frequency.setValueAtTime(60, now);
      osc2.frequency.setValueAtTime(120, now);
      g.gain.setValueAtTime(0.28, now);
      g.gain.exponentialRampToValueAtTime(0.0008, now + 1.55);
      osc1.connect(g);
      osc2.connect(g);
      g.connect(ctx.destination);
      osc1.start(now);
      osc2.start(now);
      osc1.stop(now + 1.6);
      osc2.stop(now + 1.6);
    }

    // Material Simulator 7.0 (Track 10): Live C++26 Solver-Driven Modal & Fracture Impulse Synthesizer
    // Automatically synthesizes damped modal eigenmodes + fracture noise burst directly from C++ telemetry!
    playSolverEvent(modalFreqHz, fractureImpulse, materialClass = "steel") {
      if (!this.enabled) return;
      const imp = Math.max(0, Math.min(1, Number(fractureImpulse) || 0));
      if (imp < 0.08) return;
      const nowMs = (typeof performance !== "undefined") ? performance.now() : Date.now();
      if (nowMs - this.lastImpulseTs < 140) return;  // Rate-limit bursts cleanly
      this.lastImpulseTs = nowMs;

      const f0 = Math.max(70, Math.min(4800, Number(modalFreqHz) || 480));
      const gain = Math.min(0.42, imp * this.masterVolume * 0.45);
      const cls = String(materialClass || "steel").toLowerCase();

      if (cls.includes("glass") || cls.includes("ceramic")) {
        this.playImpactPreset("glass_shatter", imp * this.masterVolume);
      } else if (cls.includes("wood") || cls.includes("timber") || cls.includes("izba") || cls.includes("paper")) {
        this.playImpactPreset("wood_crack", imp * this.masterVolume);
      } else if (cls.includes("concrete") || cls.includes("brick") || cls.includes("asphalt") || cls.includes("stone")) {
        this.playImpactPreset("concrete_crunch", imp * this.masterVolume);
      } else if (cls.includes("cnc") || cls.includes("titanium") || cls.includes("laser")) {
        // High-frequency metallic machining / spark chatter modes
        this.playModalSpectrum({
          modes: [
            { f: f0, z: 0.008, a: 0.85 },
            { f: f0 * 1.92, z: 0.010, a: 0.65 },
            { f: f0 * 3.45, z: 0.014, a: 0.45 },
          ],
        }, gain);
      } else if (cls.includes("tank") || cls.includes("armor") || cls.includes("press")) {
        this.playImpactPreset("press_burst", imp * this.masterVolume);
      } else {
        // Real Euler-Bernoulli bar/plate harmonic ratios driven by live C++26 f0
        this.playModalSpectrum({
          modes: [
            { f: f0, z: 0.0022, a: 0.95 },
            { f: Math.min(11500, f0 * 2.756), z: 0.0032, a: 0.62 },
            { f: Math.min(11800, f0 * 5.404), z: 0.0045, a: 0.35 },
          ],
        }, gain);
      }
    }
  }

  global.ModalPhysicsAudioEngine = ModalPhysicsAudioEngine;
})(typeof window !== "undefined" ? window : globalThis);
