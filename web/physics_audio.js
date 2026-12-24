// SPDX-License-Identifier: AGPL-3.0-only
// Procedural Modal Physics Audio Synthesizer (WebAudio API, zero external audio assets).
// Synthesizes glass shatter, metallic steel ring, brick crunch, wire rope snap, and CRT 60 Hz degauss
// directly from C++26 FEM/analytical eigenfrequencies (f_k) and material damping ratios (zeta_k).

(function (global) {
  "use strict";

  class ModalPhysicsAudioEngine {
    constructor() {
      this.ctx = null;
      this.enabled = false;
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

      for (const m of spec.modes.slice(0, 8)) {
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
  }

  global.ModalPhysicsAudioEngine = ModalPhysicsAudioEngine;
})(typeof window !== "undefined" ? window : globalThis);
