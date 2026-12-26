// SPDX-License-Identifier: AGPL-3.0-only
// Progressive Engine QuasiRay++ (`pe_gi`) WebGPU + Universal WASM BVH Ray-Tracing Engine.
// Path A (Hardware WebGPU): executes the 4 official unmodified Progressive Engine WGSL shaders
//   1. surfel_update.wgsl   (Pass 1: Multi-bounce barycentric surfel GI cache)
//   2. caustic_splat.wgsl   (Pass 2: Refractive dielectric photon caustic grid)
//   3. quasiray_trace.wgsl  (Pass 3: Two-level TLAS/BLAS BVH hybrid ray tracer + Bokeh DoF)
//   4. sss_tonemap.wgsl     (Pass 4: 15-tap 3D dipole separable SSS + ACES Filmic tonemap)
//   using explicit GPUBindGroupLayout + GPUPipelineLayout matching every WGSL binding exactly
//   and zero-copy binary PackedScene upload straight from `pe3dMod.HEAPU8`.
// Path B (Universal WASM BVH Fallback): when hardware WebGPU is unavailable, traces progressive
//   Monte-Carlo BVH ray-traced frames via `pe3d_quasiray_trace_cpu_pass` (`fs::gi::traceRayCpu`)
//   with physical area-light soft shadows, thin-lens Bokeh DoF & glossy metallic reflections.

(function () {
  "use strict";

  const SHADER_FILES = [
    "shaders/quasiray/surfel_update.wgsl",
    "shaders/quasiray/caustic_splat.wgsl",
    "shaders/quasiray/quasiray_trace.wgsl",
    "shaders/quasiray/sss_tonemap.wgsl",
  ];

  function vecSub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
  function vecCross(a, b) {
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  }
  function vecDot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
  function vecNorm(a) {
    const l = Math.hypot(a[0], a[1], a[2]);
    return l > 1e-8 ? [a[0] / l, a[1] / l, a[2] / l] : [0, 1, 0];
  }

  // Synthesize a 512x256 rgba32float 360-deg studio macro softbox HDRI matching Progressive Engine
  function buildStudioSoftboxHdri(w, h) {
    const data = new Float32Array(w * h * 4);
    const lKey = vecNorm([2.5, 2.75, 1.85]);
    const lFill = vecNorm([-2.5, 1.85, -2.05]);
    const lOver = vecNorm([-0.15, 3.2, 0.2]);
    for (let y = 0; y < h; y++) {
      const theta = ((y + 0.5) / h) * Math.PI;
      const sinT = Math.sin(theta);
      const cosT = Math.cos(theta);
      for (let x = 0; x < w; x++) {
        const phi = (((x + 0.5) / w) - 0.5) * Math.PI * 2.0;
        const dx = sinT * Math.cos(phi);
        const dy = cosT;
        const dz = sinT * Math.sin(phi);
        let r = 0.025 + Math.max(0, dy) * 0.045;
        let g = 0.032 + Math.max(0, dy) * 0.062;
        let b = 0.048 + Math.max(0, dy) * 0.092;
        const dKey = Math.max(0, dx * lKey[0] + dy * lKey[1] + dz * lKey[2]);
        if (dKey > 0.90) {
          const s = Math.pow((dKey - 0.90) / 0.10, 1.7) * 5.2;
          r += 1.04 * s; g += 0.98 * s; b += 0.88 * s;
        }
        const dFill = Math.max(0, dx * lFill[0] + dy * lFill[1] + dz * lFill[2]);
        if (dFill > 0.86) {
          const s = Math.pow((dFill - 0.86) / 0.14, 2.0) * 2.1;
          r += 0.58 * s; g += 0.78 * s; b += 1.12 * s;
        }
        const dOver = Math.max(0, dx * lOver[0] + dy * lOver[1] + dz * lOver[2]);
        if (dOver > 0.84) {
          const s = Math.pow((dOver - 0.84) / 0.16, 1.8) * 1.45;
          r += 0.96 * s; g += 0.98 * s; b += 1.04 * s;
        }
        const idx = (y * w + x) * 4;
        data[idx] = r; data[idx + 1] = g; data[idx + 2] = b; data[idx + 3] = 1.0;
      }
    }
    return data;
  }

  class QuasiRayWebGpuRenderer {
    constructor() {
      this.device = null;
      this.adapterName = "";
      this.layouts = null;
      this.pipelines = null;
      this.hdriTex = null;
      this.texAtlas = null;
      this.texSampler = null;
      this.buffers = {};
      this.bindGroups = null;
      this.width = 640;
      this.height = 400;
      this.numSurfels = 1024;
      this.causticRes = 16;
      this.fluidRes = 4;
      this.ready = false;
      this.failed = false;
    }

    async init() {
      if (this.ready) return true;
      if (this.failed || !navigator.gpu) return false;
      try {
        const adapter = await navigator.gpu.requestAdapter({ powerPreference: "high-performance" });
        if (!adapter) { this.failed = true; return false; }
        const maxBuf = Math.min(adapter.limits.maxStorageBufferBindingSize || 134217728, 268435456);
        this.device = await adapter.requestDevice({
          requiredLimits: { maxStorageBufferBindingSize: maxBuf },
        });
        this.adapterName = (adapter.info && (adapter.info.description || adapter.info.architecture)) || "WebGPU Hardware";

        const sources = await Promise.all(
          SHADER_FILES.map(async (url) => {
            const resp = await fetch(url, { cache: "no-cache" });
            if (!resp.ok) throw new Error(`Shader HTTP ${resp.status}: ${url}`);
            return resp.text();
          })
        );

        const dev = this.device;
        const [mSurfel, mCaustic, mTrace, mSss] = sources.map((code) => dev.createShaderModule({ code }));
        for (const mod of [mSurfel, mCaustic, mTrace, mSss]) {
          if (typeof mod.getCompilationInfo === "function") {
            const info = await mod.getCompilationInfo();
            if (info.messages.some((m) => m.type === "error")) {
              throw new Error("WGSL compilation error");
            }
          }
        }

        const C = GPUShaderStage.COMPUTE;
        const bUniform = (binding) => ({ binding, visibility: C, buffer: { type: "uniform" } });
        const bRo = (binding) => ({ binding, visibility: C, buffer: { type: "read-only-storage" } });
        const bRw = (binding) => ({ binding, visibility: C, buffer: { type: "storage" } });

        const lSurfel = dev.createBindGroupLayout({
          entries: [
            bUniform(0), bRo(1), bRo(2), bRo(3), bRo(4), bRw(5),
            { binding: 6, visibility: C, texture: { sampleType: "unfilterable-float", viewDimension: "2d" } },
          ],
        });
        const lCaustic = dev.createBindGroupLayout({
          entries: [bUniform(0), bRo(1), bRo(2), bRo(3), bRo(4), bRo(5), bRw(6), bRw(7)],
        });
        const lTrace0 = dev.createBindGroupLayout({
          entries: [bUniform(0), bRo(1), bRo(2), bRo(3), bRo(4), bRo(5), bRo(6), bRo(7), bRw(8)],
        });
        const lTrace1 = dev.createBindGroupLayout({
          entries: [
            { binding: 0, visibility: C, texture: { sampleType: "unfilterable-float", viewDimension: "2d" } },
            { binding: 1, visibility: C, texture: { sampleType: "float", viewDimension: "2d-array" } },
            { binding: 2, visibility: C, sampler: { type: "filtering" } },
          ],
        });
        const lSss = dev.createBindGroupLayout({
          entries: [bUniform(0), bRo(1), bRw(2), bRw(3)],
        });
        this.layouts = { surfel: lSurfel, caustic: lCaustic, trace0: lTrace0, trace1: lTrace1, sss: lSss };

        const plSurfel = dev.createPipelineLayout({ bindGroupLayouts: [lSurfel] });
        const plCaustic = dev.createPipelineLayout({ bindGroupLayouts: [lCaustic] });
        const plTrace = dev.createPipelineLayout({ bindGroupLayouts: [lTrace0, lTrace1] });
        const plSss = dev.createPipelineLayout({ bindGroupLayouts: [lSss] });

        this.pipelines = {
          surfel: dev.createComputePipeline({ layout: plSurfel, compute: { module: mSurfel, entryPoint: "main" } }),
          causticClear: dev.createComputePipeline({ layout: plCaustic, compute: { module: mCaustic, entryPoint: "clearCaustics" } }),
          causticSplat: dev.createComputePipeline({ layout: plCaustic, compute: { module: mCaustic, entryPoint: "splatPhotons" } }),
          causticFilter: dev.createComputePipeline({ layout: plCaustic, compute: { module: mCaustic, entryPoint: "filterCaustics" } }),
          trace: dev.createComputePipeline({ layout: plTrace, compute: { module: mTrace, entryPoint: "main" } }),
          sssH: dev.createComputePipeline({ layout: plSss, compute: { module: mSss, entryPoint: "sssHorizontal" } }),
          sssV: dev.createComputePipeline({ layout: plSss, compute: { module: mSss, entryPoint: "sssVerticalTonemap" } }),
        };

        // 512x256 rgba32float Studio Softbox HDRI (accessed via textureLoad, no float32-filterable needed)
        const hdriW = 512, hdriH = 256;
        const hdriData = buildStudioSoftboxHdri(hdriW, hdriH);
        this.hdriTex = dev.createTexture({
          size: [hdriW, hdriH, 1],
          format: "rgba32float",
          usage: GPUTextureUsage.TEXTURE_BINDING | GPUTextureUsage.COPY_DST,
        });
        dev.queue.writeTexture(
          { texture: this.hdriTex },
          hdriData,
          { bytesPerRow: hdriW * 16, rowsPerImage: hdriH },
          [hdriW, hdriH, 1]
        );

        // Minimal 2x2x2 rgba8unorm 2D array texture for @group(1) @binding(1)
        this.texAtlas = dev.createTexture({
          size: [2, 2, 2],
          format: "rgba8unorm",
          usage: GPUTextureUsage.TEXTURE_BINDING | GPUTextureUsage.COPY_DST,
        });
        dev.queue.writeTexture(
          { texture: this.texAtlas },
          new Uint8Array(2 * 2 * 2 * 4).fill(255),
          { bytesPerRow: 2 * 4, rowsPerImage: 2 },
          [2, 2, 2]
        );
        this.texSampler = dev.createSampler({ magFilter: "linear", minFilter: "linear" });

        this.ready = true;
        return true;
      } catch (_err) {
        this.failed = true;
        this.ready = false;
        return false;
      }
    }

    uploadScene(pe3dMod, stats, w, h, fluidMeta) {
      this.width = w;
      this.height = h;
      this.numSurfels = Math.max(1, stats.surfels || 1);
      this.fluidMeta = fluidMeta || null;
      this.fluidRes = (fluidMeta && fluidMeta.fluid_grid_res) ? fluidMeta.fluid_grid_res : 4;
      this.causticRes = (fluidMeta && fluidMeta.caustic_res) ? fluidMeta.caustic_res : 16;
      const dev = this.device;

      const makeStorageFromWasm = (bufId) => {
        const ptr = pe3dMod.ccall("pe3d_quasiray_buf_ptr", "number", ["number"], [bufId]);
        const bytes = Math.max(16, pe3dMod.ccall("pe3d_quasiray_buf_bytes", "number", ["number"], [bufId]));
        const aligned = (bytes + 15) & ~15;
        const buf = dev.createBuffer({
          size: aligned,
          usage: GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST,
        });
        if (ptr && bytes > 0) {
          const view = pe3dMod.HEAPU8.subarray(ptr, ptr + bytes);
          dev.queue.writeBuffer(buf, 0, view);
        }
        return buf;
      };

      for (const k of Object.keys(this.buffers)) {
        if (this.buffers[k] && typeof this.buffers[k].destroy === "function") this.buffers[k].destroy();
      }

      const npix = w * h;
      const causticCells = this.causticRes * this.causticRes;
      this.buffers = {
        params: dev.createBuffer({ size: 256, usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST }),
        bvhNodes: makeStorageFromWasm(0),
        instances: makeStorageFromWasm(1),
        triangles: makeStorageFromWasm(2),
        materials: makeStorageFromWasm(3),
        surfels: makeStorageFromWasm(4),
        fluidDensity: makeStorageFromWasm(6),
        causticAtomic: dev.createBuffer({ size: causticCells * 16, usage: GPUBufferUsage.STORAGE }),
        causticFiltered: dev.createBuffer({ size: causticCells * 16, usage: GPUBufferUsage.STORAGE }),
        gbuffer: dev.createBuffer({ size: npix * 64, usage: GPUBufferUsage.STORAGE }),
        sssTemp: dev.createBuffer({ size: npix * 16, usage: GPUBufferUsage.STORAGE }),
        outputRgba: dev.createBuffer({ size: npix * 4, usage: GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_SRC }),
        readback: dev.createBuffer({ size: npix * 4, usage: GPUBufferUsage.COPY_DST | GPUBufferUsage.MAP_READ }),
      };

      const b = this.buffers;
      const l = this.layouts;
      const hdriView = this.hdriTex.createView();
      const atlasView = this.texAtlas.createView({ dimension: "2d-array" });

      this.bindGroups = {
        surfel: dev.createBindGroup({
          layout: l.surfel,
          entries: [
            { binding: 0, resource: { buffer: b.params } },
            { binding: 1, resource: { buffer: b.bvhNodes } },
            { binding: 2, resource: { buffer: b.instances } },
            { binding: 3, resource: { buffer: b.triangles } },
            { binding: 4, resource: { buffer: b.materials } },
            { binding: 5, resource: { buffer: b.surfels } },
            { binding: 6, resource: hdriView },
          ],
        }),
        caustic: dev.createBindGroup({
          layout: l.caustic,
          entries: [
            { binding: 0, resource: { buffer: b.params } },
            { binding: 1, resource: { buffer: b.bvhNodes } },
            { binding: 2, resource: { buffer: b.instances } },
            { binding: 3, resource: { buffer: b.triangles } },
            { binding: 4, resource: { buffer: b.materials } },
            { binding: 5, resource: { buffer: b.fluidDensity } },
            { binding: 6, resource: { buffer: b.causticAtomic } },
            { binding: 7, resource: { buffer: b.causticFiltered } },
          ],
        }),
        trace0: dev.createBindGroup({
          layout: l.trace0,
          entries: [
            { binding: 0, resource: { buffer: b.params } },
            { binding: 1, resource: { buffer: b.bvhNodes } },
            { binding: 2, resource: { buffer: b.instances } },
            { binding: 3, resource: { buffer: b.triangles } },
            { binding: 4, resource: { buffer: b.materials } },
            { binding: 5, resource: { buffer: b.surfels } },
            { binding: 6, resource: { buffer: b.fluidDensity } },
            { binding: 7, resource: { buffer: b.causticFiltered } },
            { binding: 8, resource: { buffer: b.gbuffer } },
          ],
        }),
        trace1: dev.createBindGroup({
          layout: l.trace1,
          entries: [
            { binding: 0, resource: hdriView },
            { binding: 1, resource: atlasView },
            { binding: 2, resource: this.texSampler },
          ],
        }),
        sss: dev.createBindGroup({
          layout: l.sss,
          entries: [
            { binding: 0, resource: { buffer: b.params } },
            { binding: 1, resource: { buffer: b.gbuffer } },
            { binding: 2, resource: { buffer: b.sssTemp } },
            { binding: 3, resource: { buffer: b.outputRgba } },
          ],
        }),
      };
    }

    writeParams(cam, opts, frameIdx, totalFrames) {
      const ab = new ArrayBuffer(256);
      const f = new Float32Array(ab);
      const u = new Uint32Array(ab);
      const fwd = vecNorm(vecSub(cam.target, cam.eye));
      const upRef = Math.abs(vecDot(fwd, cam.up)) > 0.992 ? [0, 0, -1] : cam.up;
      const right = vecNorm(vecCross(fwd, upRef));
      const up = vecCross(right, fwd);
      const fovRad = (cam.fov_y_deg || 40.0) * (Math.PI / 180.0);
      const aspect = this.width / Math.max(1, this.height);
      const lKey = vecNorm([2.5, 2.75, 1.85]);

      const fm = this.fluidMeta;
      const hasFluid = fm && fm.has_fluid > 0.5;
      const photons = (fm && fm.photon_count) ? fm.photon_count : 0;

      f.set([cam.eye[0], cam.eye[1], cam.eye[2], fovRad], 0);
      f.set([fwd[0], fwd[1], fwd[2], aspect], 4);
      f.set([right[0], right[1], right[2], opts.aperture], 8);
      f.set([up[0], up[1], up[2], cam.focus_dist || 2.0], 12);
      f.set([lKey[0], lKey[1], lKey[2], hasFluid ? Math.min(opts.lightRad, 0.045) : opts.lightRad], 16);
      f.set([hasFluid ? 3.25 : 2.85, hasFluid ? 3.05 : 2.68, hasFluid ? 2.75 : 2.38, 1.05], 20);
      f.set(hasFluid ? [fm.fluid_min[0], fm.fluid_min[1], fm.fluid_min[2], 0.5] : [0, -10, 0, 0.5], 24);
      f.set(hasFluid ? [fm.fluid_max[0], fm.fluid_max[1], fm.fluid_max[2], fm.fluid_ior || 1.333] : [1, -9, 1, 1.333], 28);
      f.set(hasFluid && fm.absorption ? fm.absorption : [0, 0, 0, 0], 32);
      f.set(hasFluid && fm.scatter ? fm.scatter : [0, 0, 0, 0], 36);
      f.set([-1.8, -1.8, 3.6, 3.6], 40);
      f.set([fm ? (fm.counter_y || 0.0) : 0.0, fm ? (fm.caustic_intensity || 0.0) : 0.0, 1.18, 1.0], 44);
      u.set([this.width, this.height, frameIdx >>> 0, totalFrames >>> 0], 48);
      u.set([this.numSurfels >>> 0, this.fluidRes >>> 0, this.causticRes >>> 0, 0], 52);
      f.set(fm && fm.glass_min ? [fm.glass_min[0], fm.glass_min[1], fm.glass_min[2], photons] : [0, -10, 0, 0.0], 56);
      f.set(fm && fm.glass_max ? [fm.glass_max[0], fm.glass_max[1], fm.glass_max[2], hasFluid ? 1.0 : 0.0] : [0, -9, 0, 0.0], 60);
      this.device.queue.writeBuffer(this.buffers.params, 0, ab);
    }

    async traceFrame(cam, opts, frameIdx, totalFrames) {
      this.writeParams(cam, opts, frameIdx, totalFrames);
      const enc = this.device.createCommandEncoder();
      const wgX = Math.ceil(this.width / 8);
      const wgY = Math.ceil(this.height / 8);

      // Pass 1: Surfel GI Cache Update
      if (frameIdx < 12) {
        const p1 = enc.beginComputePass();
        p1.setPipeline(this.pipelines.surfel);
        p1.setBindGroup(0, this.bindGroups.surfel);
        p1.dispatchWorkgroups(Math.ceil(this.numSurfels / 64));
        p1.end();
      }
      // Pass 2: Real Refractive Glass + Live 3D Fluid Photon Caustic Map (clear -> splatPhotons -> filter!)
      const photonCount = (this.fluidMeta && this.fluidMeta.photon_count) ? this.fluidMeta.photon_count : 0;
      if (frameIdx === 0 || (photonCount > 0 && frameIdx < 4)) {
        const p2 = enc.beginComputePass();
        p2.setPipeline(this.pipelines.causticClear);
        p2.setBindGroup(0, this.bindGroups.caustic);
        p2.dispatchWorkgroups(Math.ceil((this.causticRes * this.causticRes) / 64));
        if (photonCount > 0) {
          p2.setPipeline(this.pipelines.causticSplat);
          p2.setBindGroup(0, this.bindGroups.caustic);
          p2.dispatchWorkgroups(Math.ceil(photonCount / 64));
        }
        p2.setPipeline(this.pipelines.causticFilter);
        p2.setBindGroup(0, this.bindGroups.caustic);
        p2.dispatchWorkgroups(Math.ceil(this.causticRes / 8), Math.ceil(this.causticRes / 8));
        p2.end();
      }
      // Pass 3: QuasiRay++ Two-Level TLAS/BLAS Ray Tracer
      const p3 = enc.beginComputePass();
      p3.setPipeline(this.pipelines.trace);
      p3.setBindGroup(0, this.bindGroups.trace0);
      p3.setBindGroup(1, this.bindGroups.trace1);
      p3.dispatchWorkgroups(wgX, wgY);
      p3.end();

      // Pass 4: Separable 15-Tap Dipole SSS + ACES Filmic Tonemap
      const p4 = enc.beginComputePass();
      p4.setPipeline(this.pipelines.sssH);
      p4.setBindGroup(0, this.bindGroups.sss);
      p4.dispatchWorkgroups(wgX, wgY);
      p4.setPipeline(this.pipelines.sssV);
      p4.setBindGroup(0, this.bindGroups.sss);
      p4.dispatchWorkgroups(wgX, wgY);
      p4.end();

      const byteLen = this.width * this.height * 4;
      enc.copyBufferToBuffer(this.buffers.outputRgba, 0, this.buffers.readback, 0, byteLen);
      this.device.queue.submit([enc.finish()]);

      await this.buffers.readback.mapAsync(GPUMapMode.READ);
      const mapped = new Uint8ClampedArray(this.buffers.readback.getMappedRange().slice(0));
      this.buffers.readback.unmap();
      return mapped;
    }
  }

  class QuasiRayController {
    constructor() {
      this.gpu = new QuasiRayWebGpuRenderer();
      this.active = false;
      this.runToken = 0;
      this.canvas = null;
      this.offscreen = document.createElement("canvas");
      this.pe3dMod = null;
      this.opts = { aperture: 0.014, lightRad: 0.14 };
      this.state = {
        backend: "idle",
        spp: 0,
        maxSpp: 16,
        bvhNodes: 0,
        instances: 0,
        triangles: 0,
        surfels: 0,
        sandCrystals: 0,
        plateName: "",
      };
      this.onStatus = null;
    }

    stop() {
      this.active = false;
      this.runToken++;
    }

    async start(pe3dMod, canvas, opts, onStatus) {
      this.pe3dMod = pe3dMod;
      this.canvas = canvas;
      if (opts) this.opts = { ...this.opts, ...opts };
      if (onStatus) this.onStatus = onStatus;
      this.active = true;
      const token = ++this.runToken;

      if (!pe3dMod || typeof pe3dMod.ccall !== "function") {
        this._emitStatus("QuasiRay++: waiting for PE WASM...");
        return;
      }

      // 1. Build live Two-Level TLAS/BLAS SAH BVH + Barycentric Surfels (+ 3D Fluid Grid for Scene 111!)
      const isFluidScene = (this.opts.sceneMode === "surface_fluid");
      const statsJson = isFluidScene
        ? pe3dMod.ccall("pe3d_quasiray_build_surface_fluid", "string", [], [])
        : pe3dMod.ccall("pe3d_quasiray_build_chladni", "string", ["number"], [3200]);
      let stats = {};
      try { stats = JSON.parse(statsJson || "{}"); } catch (_) {}
      let fluidMeta = null;
      try { fluidMeta = JSON.parse(pe3dMod.ccall("pe3d_quasiray_fluid_meta_json", "string", [], []) || "null"); } catch (_) {}
      const camJson = pe3dMod.ccall("pe3d_quasiray_camera_json", "string", [], []);
      let cam = { eye: [0.82, 2.18, 1.48], target: [0, 1.05, 0], up: [0, 1, 0], fov_y_deg: 40, focus_dist: 2.0 };
      try { cam = JSON.parse(camJson || "{}"); } catch (_) {}

      this.state.bvhNodes = stats.bvh_nodes || 0;
      this.state.instances = stats.instances || 0;
      this.state.triangles = stats.triangles || 0;
      this.state.surfels = stats.surfels || 0;
      this.state.sandCrystals = stats.sand_crystals || 0;
      this.state.plateName = stats.plate_name || "";
      this.state.spp = 0;

      // 2. Try Path A: Official Progressive Engine 4-Pass WebGPU Compute Ray Tracing
      const gpuOk = await this.gpu.init();
      if (token !== this.runToken || !this.active) return;

      const ctx = canvas.getContext("2d");
      if (gpuOk) {
        const rw = 640, rh = 400;
        const maxSpp = 24;
        this.state.backend = isFluidScene ? "WebGPU 4-Pass Caustics GI" : "WebGPU 4-Pass GI";
        this.state.maxSpp = maxSpp;
        this.gpu.uploadScene(pe3dMod, stats, rw, rh, fluidMeta);
        this.offscreen.width = rw;
        this.offscreen.height = rh;
        const octx = this.offscreen.getContext("2d");

        for (let s = 0; s < maxSpp; s++) {
          if (token !== this.runToken || !this.active) return;
          try {
            const rgba = await this.gpu.traceFrame(cam, this.opts, s, maxSpp);
            if (token !== this.runToken || !this.active) return;
            octx.putImageData(new ImageData(rgba, rw, rh), 0, 0);
            ctx.imageSmoothingEnabled = true;
            ctx.drawImage(this.offscreen, 0, 0, canvas.width, canvas.height);
            this.state.spp = s + 1;
            const extra = (fluidMeta && fluidMeta.photon_count > 0)
              ? ` | ${Math.round(fluidMeta.photon_count / 1024)}k Caustic Photons | Fluid ${fluidMeta.fluid_grid_res}^3`
              : ` | BVH: ${stats.bvh_nodes} | Surfels: ${stats.surfels}`;
            this._emitStatus(
              `QuasiRay++ WebGPU | ${this.state.spp}/${maxSpp} spp | ${rw}x${rh}${extra}`
            );
            await new Promise((r) => requestAnimationFrame(r));
          } catch (_gpuRunErr) {
            this.gpu.failed = true;
            this.gpu.ready = false;
            break;
          }
        }
        if (this.gpu.ready) return;
      }

      // 3. Path B: Universal Progressive WASM BVH Ray Tracer (`fs::gi::traceRayCpu`)
      const cw = 360, ch = 224;
      const maxSpp = 16;
      this.state.backend = "WASM BVH Ray Tracer";
      this.state.maxSpp = maxSpp;
      this.offscreen.width = cw;
      this.offscreen.height = ch;
      const octx = this.offscreen.getContext("2d");

      for (let s = 0; s < maxSpp; s++) {
        if (token !== this.runToken || !this.active) return;
        const ptr = pe3dMod.ccall(
          "pe3d_quasiray_trace_cpu_pass",
          "number",
          ["number", "number", "number", "number", "number", "number"],
          [cw, ch, this.opts.aperture, 0.0, this.opts.lightRad, s]
        );
        if (ptr) {
          const bytes = cw * ch * 4;
          const pixels = new Uint8ClampedArray(pe3dMod.HEAPU8.buffer, ptr, bytes);
          octx.putImageData(new ImageData(new Uint8ClampedArray(pixels), cw, ch), 0, 0);
          ctx.imageSmoothingEnabled = true;
          ctx.drawImage(this.offscreen, 0, 0, canvas.width, canvas.height);
        }
        this.state.spp = s + 1;
        this._emitStatus(
          `QuasiRay++ BVH RT | ${this.state.spp}/${maxSpp} spp | ${cw}x${ch} | BVH: ${stats.bvh_nodes} | Inst: ${stats.instances}`
        );
        await new Promise((r) => requestAnimationFrame(r));
      }
    }

    retrace(opts) {
      if (!this.active || !this.pe3dMod || !this.canvas) return;
      this.start(this.pe3dMod, this.canvas, opts || this.opts, this.onStatus);
    }

    savePng() {
      if (!this.canvas) return;
      const a = document.createElement("a");
      a.download = `material_sim_quasiray_${this.state.spp}spp.png`;
      a.href = this.canvas.toDataURL("image/png");
      a.click();
    }

    _emitStatus(msg) {
      if (typeof this.onStatus === "function") this.onStatus(msg, this.state);
    }
  }

  window.QuasiRayEngine = new QuasiRayController();
})();
