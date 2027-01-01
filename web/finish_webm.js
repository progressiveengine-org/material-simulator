// SPDX-License-Identifier: MIT
// Adapted from nk412/burn static/finish.js (MIT License, Copyright 2026 Nagarjuna Kumarappan).
// Rewrites WebM/MP4 Duration, SeekHead, and Cues for MediaRecorder recordings so players show
// exact playback length and seeking works cleanly. Frames are copied bit-for-bit.
(() => {
  "use strict";
  const WINDOW = 4 << 20;
  const viewOf = (bytes) => new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  function join(parts) {
    const all = new Uint8Array(parts.reduce((sum, part) => sum + part.length, 0));
    let at = 0;
    for (const part of parts) { all.set(part, at); at += part.length; }
    return all;
  }
  function createReader(file) {
    let start = 0, bytes = new Uint8Array(0);
    return async (at, length) => {
      if (at < start || at + length > start + bytes.length) {
        start = at;
        bytes = new Uint8Array(await file.slice(at, at + Math.max(length, WINDOW)).arrayBuffer());
      }
      return bytes.subarray(at - start, at - start + length);
    };
  }
  const u32 = (...lists) => {
    const values = lists.flat();
    const bytes = new Uint8Array(values.length * 4), view = viewOf(bytes);
    values.forEach((value, i) => view.setUint32(i * 4, value));
    return bytes;
  };
  const u64 = (value) => u32(Math.floor(value / 2 ** 32), value % 2 ** 32);
  function box(name, ...parts) {
    const body = join(parts);
    return join([u32(body.length + 8), new TextEncoder().encode(name), body]);
  }
  function boxHead(bytes, room) {
    if (bytes.length < 8) throw new Error("The video is cut short.");
    const view = viewOf(bytes);
    let size = view.getUint32(0), head = 8;
    if (size === 1) { size = Number(view.getBigUint64(8)); head = 16; }
    else if (size === 0) size = room;
    if (size < head || size > room) throw new Error("The video is cut short.");
    return { size, head, name: String.fromCharCode(...bytes.subarray(4, 8)) };
  }
  function boxesIn(bytes) {
    const found = [];
    for (let at = 0; at < bytes.length;) {
      const { size, head, name } = boxHead(bytes.subarray(at), bytes.length - at);
      found.push({ name, body: bytes.subarray(at + head, at + size), whole: bytes.subarray(at, at + size) });
      at += size;
    }
    return found;
  }
  function find(bytes, ...path) {
    for (const name of path) bytes = bytes && boxesIn(bytes).find((b) => b.name === name)?.body;
    return bytes;
  }
  const rebuild = (bytes, changes) => join(boxesIn(bytes).map(({ name, body, whole }) =>
    (changes[name] ? box(name, changes[name](body)) : whole)));
  function withDuration(bytes, at, atLong, duration) {
    const copy = bytes.slice(), long = copy[0] === 1;
    copy.set(long ? u64(duration) : u32(duration), long ? atLong : at);
    return copy;
  }
  function readFragment(moof, from, defaults, frames, chunks) {
    const trafs = boxesIn(moof).filter((b) => b.name === "traf");
    if (trafs.length !== 1) throw new Error("Expected one track.");
    const traf = trafs[0].body;
    const tfhd = viewOf(find(traf, "tfhd")), has = tfhd.getUint32(0);
    let at = 8, base = from, { duration, size, flags } = defaults;
    if (has & 0x1) { base = Number(tfhd.getBigUint64(at)); at += 8; }
    if (has & 0x2) at += 4;
    if (has & 0x8) { duration = tfhd.getUint32(at); at += 4; }
    if (has & 0x10) { size = tfhd.getUint32(at); at += 4; }
    if (has & 0x20) flags = tfhd.getUint32(at);
    const tfdt = find(traf, "tfdt");
    if (tfdt) {
      const time = tfdt[0] === 1 ? Number(viewOf(tfdt).getBigUint64(4)) : viewOf(tfdt).getUint32(4);
      const last = frames.at(-1);
      if (last) last.duration = Math.max(0, time - last.time);
      frames.time = time;
    }
    let place = base;
    for (const { name, body } of boxesIn(traf)) {
      if (name !== "trun") continue;
      const trun = viewOf(body), has2 = trun.getUint32(0), count = trun.getUint32(4);
      let at2 = 8, first = null;
      if (has2 & 0x1) { place = base + trun.getInt32(at2); at2 += 4; }
      if (has2 & 0x4) { first = trun.getUint32(at2); at2 += 4; }
      const chunk = { start: place, size: 0, count };
      for (let i = 0; i < count; i++) {
        const frame = { time: frames.time ?? 0, duration, size, flags: i === 0 && first !== null ? first : flags, shift: 0 };
        if (has2 & 0x100) { frame.duration = trun.getUint32(at2); at2 += 4; }
        if (has2 & 0x200) { frame.size = trun.getUint32(at2); at2 += 4; }
        if (has2 & 0x400) { frame.flags = trun.getUint32(at2); at2 += 4; }
        if (has2 & 0x800) { frame.shift = trun.getInt32(at2); at2 += 4; }
        frames.push(frame);
        frames.time = frame.time + frame.duration;
        chunk.size += frame.size;
      }
      place += chunk.size;
      if (count) chunks.push(chunk);
    }
  }
  function runs(values) {
    const out = [];
    for (const value of values) {
      if (out.length && out.at(-1) === value) out[out.length - 2]++;
      else out.push(1, value);
    }
    return out;
  }
  async function finishMP4(file) {
    const read = createReader(file);
    let ftyp = null, moov = null, defaults = null;
    const frames = [], chunks = [];
    for (let at = 0; at < file.size;) {
      const { size, head, name } = boxHead(await read(at, Math.min(16, file.size - at)), file.size - at);
      if (name === "ftyp") ftyp = (await read(at, size)).slice();
      else if (name === "moov") {
        moov = (await read(at + head, size - head)).slice();
        const trex = find(moov, "mvex", "trex");
        if (!trex) return null;
        const view = viewOf(trex);
        defaults = { duration: view.getUint32(12), size: view.getUint32(16), flags: view.getUint32(20) };
      } else if (name === "moof") {
        if (!moov) throw new Error("The video has no header.");
        readFragment(await read(at + head, size - head), at, defaults, frames, chunks);
      }
      at += size;
    }
    const counts = moov && find(moov, "trak", "mdia", "minf", "stbl", "stsz");
    if (!ftyp || !counts || !frames.length || viewOf(counts).getUint32(8)) throw new Error("Unexpected video layout.");
    if (chunks.some((c) => c.start + c.size > file.size)) throw new Error("The video is cut short.");
    const scaleOf = (bytes) => viewOf(bytes).getUint32(bytes[0] === 1 ? 20 : 12);
    const length = frames.reduce((sum, frame) => sum + frame.duration, 0);
    const shown = Math.round(length / scaleOf(find(moov, "trak", "mdia", "mdhd")) * scaleOf(find(moov, "mvhd")));
    const bytes = chunks.reduce((sum, chunk) => sum + chunk.size, 0);
    const large = bytes + frames.length * 32 + (1 << 20) > 2 ** 32;
    const isKey = (frame) => !(frame.flags & 0x10000);
    const keys = frames.flatMap((frame, i) => (isKey(frame) ? [i + 1] : []));
    const times = runs(frames.map((f) => f.duration)), shifts = runs(frames.map((f) => f.shift));
    const perChunk = chunks.flatMap((c, i) => (c.count === chunks[i - 1]?.count ? [] : [i + 1, c.count, 1]));
    const header = (start) => {
      let place = start;
      const places = chunks.map((chunk) => { const at = place; place += chunk.size; return at; });
      const tables = [
        box("stts", u32(0, times.length / 2, times)),
        ...(frames.some((f) => f.shift) ? [box("ctts", u32(1 << 24, shifts.length / 2, shifts))] : []),
        ...(keys.length < frames.length ? [box("stss", u32(0, keys.length, keys))] : []),
        box("stsc", u32(0, perChunk.length / 3, perChunk)),
        box("stsz", u32(0, 0, frames.length, frames.map((f) => f.size))),
        box(large ? "co64" : "stco", u32(0, places.length), large ? join(places.map(u64)) : u32(places)),
      ];
      const stbl = (body) => join([...boxesIn(body).filter((b) => b.name === "stsd").map((b) => b.whole), ...tables]);
      const elst = (body) => {
        const copy = body.slice(), view = viewOf(copy), long = copy[0] === 1;
        if (view.getUint32(4) !== 1) return copy;
        const from = long ? Number(view.getBigInt64(16)) : view.getInt32(12);
        const left = Math.round((length - Math.max(0, from)) / length * shown);
        copy.set(long ? u64(left) : u32(left), 8);
        return copy;
      };
      const whole = boxesIn(moov).filter((b) => b.name !== "mvex").map((b) => b.whole);
      return box("moov", rebuild(join(whole), {
        mvhd: (body) => withDuration(body, 16, 24, shown),
        trak: (body) => rebuild(body, {
          tkhd: (b) => withDuration(b, 20, 28, shown),
          edts: (b) => rebuild(b, { elst }),
          mdia: (b) => rebuild(b, {
            mdhd: (c) => withDuration(c, 16, 24, length),
            minf: (c) => rebuild(c, { stbl }),
          }),
        }),
      }));
    };
    const mdat = large
      ? join([u32(1), new TextEncoder().encode("mdat"), u64(bytes + 16)])
      : join([u32(bytes + 8), new TextEncoder().encode("mdat")]);
    const start = ftyp.length + header(0).length + mdat.length;
    return [ftyp, header(start), mdat, ...chunks.map((c) => file.slice(c.start, c.start + c.size))];
  }

  const EBML = 0x1a45dfa3, SEGMENT = 0x18538067, SEEK_HEAD = 0x114d9b74, INFO = 0x1549a966, TRACKS = 0x1654ae6b;
  const CLUSTER = 0x1f43b675, CUES = 0x1c53bb6b, TIME = 0xe7, SIMPLE_BLOCK = 0xa3, GROUP = 0xa0, BLOCK = 0xa1;
  const REFERENCE = 0xfb, DURATION = 0x4489;
  function elementHead(bytes) {
    const lengthOf = (first) => Math.clz32(first) - 23;
    const ids = lengthOf(bytes[0]), sizes = lengthOf(bytes[ids]);
    if (!(ids <= 4 && sizes <= 8 && bytes.length >= ids + sizes)) throw new Error("The video is cut short.");
    let id = 0;
    for (let i = 0; i < ids; i++) id = id * 256 + bytes[i];
    let size = bytes[ids] & (0xff >> sizes), unknown = size === 0xff >> sizes;
    for (let i = 1; i < sizes; i++) { size = size * 256 + bytes[ids + i]; unknown &&= bytes[ids + i] === 0xff; }
    return { id, size: unknown ? null : size, head: ids + sizes };
  }
  function elementsIn(bytes) {
    const found = [];
    for (let at = 0; at < bytes.length;) {
      const { id, size, head } = elementHead(bytes.subarray(at));
      if (size === null || at + head + size > bytes.length) throw new Error("The video is cut short.");
      found.push({ id, body: bytes.subarray(at + head, at + head + size), whole: bytes.subarray(at, at + head + size) });
      at += head + size;
    }
    return found;
  }
  const number = (bytes) => bytes.reduce((sum, byte) => sum * 256 + byte, 0);
  function idBytes(id) {
    const bytes = u32(id);
    return bytes.subarray(bytes.findIndex((byte) => byte));
  }
  function elementStart(id, size) {
    const bytes = u64(size);
    bytes[0] = 1;
    return join([idBytes(id), bytes]);
  }
  function element(id, ...parts) {
    const body = join(parts);
    return join([elementStart(id, body.length), body]);
  }
  function elementTrack(block) {
    const length = Math.clz32(block[0]) - 23;
    return { length, number: number(block.subarray(0, length)) - 2 ** (7 * length) };
  }
  async function finishWebM(file) {
    const read = createReader(file);
    let ebml = null, info = null, tracks = null, cluster = null, inside = false;
    const clusters = [], keys = [];
    let last = 0, gap = 0;
    const frame = (block, key) => {
      const view = viewOf(block), track = elementTrack(block);
      const time = cluster.time + view.getInt16(track.length);
      if (time > last) { gap = time - last; last = time; }
      if (key ?? block[track.length + 2] & 0x80) keys.push({ time, track: track.number, cluster });
    };
    for (let at = 0; at < file.size;) {
      const { id, size, head } = elementHead(await read(at, Math.min(12, file.size - at)));
      const body = at + head;
      if (id === SEGMENT) { inside = true; at = body; continue; }
      if (id === CLUSTER) {
        cluster = { start: body, end: body, time: 0 };
        clusters.push(cluster);
        at = body;
        continue;
      }
      if (size === null) throw new Error("Unexpected video layout.");
      if (body + size > file.size) break;
      const all = () => read(at, head + size).then((bytes) => bytes.slice());
      if (!inside) { if (id === EBML) ebml = await all(); }
      else if (id === INFO) info = (await all()).subarray(head);
      else if (id === TRACKS) tracks = await all();
      else if (id === CUES && !cluster) return null;
      else if (cluster && id < 0x10000000) {
        if (id === TIME) cluster.time = number(await read(body, size));
        else if (id === SIMPLE_BLOCK) frame(await read(body, Math.min(size, 16)), null);
        else if (id === GROUP) {
          const group = elementsIn(await read(body, size)), block = group.find((e) => e.id === BLOCK);
          if (block) frame(block.body, !group.some((e) => e.id === REFERENCE));
        }
        cluster.end = body + size;
      }
      at = body + size;
    }
    if (!ebml || !info || !tracks || !keys.length) throw new Error("Unexpected video layout.");
    const duration = new Uint8Array(8);
    viewOf(duration).setFloat64(0, last + gap);
    const kept = elementsIn(info).filter((e) => e.id !== DURATION).map((e) => e.whole);
    const newInfo = element(INFO, ...kept, element(DURATION, duration));
    const cues = () => element(CUES, ...keys.map((key) => element(0xbb,
      element(0xb3, u64(key.time)),
      element(0xb7, element(0xf7, u64(key.track)), element(0xf1, u64(key.cluster.place ?? 0))))));
    const seek = (id, place) => element(0x4dbb, element(0x53ab, idBytes(id)), element(0x53ac, u64(place)));
    const seekHead = (a, b, c) => element(SEEK_HEAD, seek(INFO, a), seek(TRACKS, b), seek(CUES, c));
    const infoAt = seekHead(0, 0, 0).length, tracksAt = infoAt + newInfo.length, cuesAt = tracksAt + tracks.length;
    let place = cuesAt + cues().length;
    const copies = [];
    for (const c of clusters) {
      const start = elementStart(CLUSTER, c.end - c.start);
      c.place = place;
      copies.push(start, file.slice(c.start, c.end));
      place += start.length + c.end - c.start;
    }
    return [ebml, elementStart(SEGMENT, place), seekHead(infoAt, tracksAt, cuesAt), newInfo, tracks, cues(), ...copies];
  }

  window.finishRecordedVideo = async function finishRecordedVideo(blob) {
    try {
      const parts = await (blob.type === "video/mp4" ? finishMP4(blob) : finishWebM(blob));
      return parts ? new Blob(parts, { type: blob.type || "video/webm" }) : blob;
    } catch (_err) {
      return blob;
    }
  };
})();
