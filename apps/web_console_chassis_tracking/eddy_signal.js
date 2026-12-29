// Eddy waveform wire format, signal units and full-rate CSV. No DOM dependencies.
"use strict";
(() => {
  const HZ = 10000, N = 20, CHANNELS = 8, STRIDE = 680;
  const order = [0, 2, 4, 6, 1, 3, 5, 7];
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
  const converted = (mv, ch) => ch % 2
    ? clamp(90 - (mv - 900) / 10, 0, 180) : clamp((mv - 900) / 30, -30, 30);
  const clipped = mv => mv < 0 || mv > 1800;
  const unit = (ch, physical) => physical ? (ch % 2 ? "°" : "dB") : "mV";

  // Bound decompression before retaining data from an untrusted WebSocket.
  async function decode(w) {
    if (w.encoding !== "eddy-v1-zlib" || w.sample_hz !== HZ ||
        !Number.isInteger(w.frames) || w.frames < 1 || w.frames > 256 ||
        typeof w.data !== "string" || w.data.length > 240000) throw Error("波形包格式错误");
    if (typeof DecompressionStream !== "function") throw Error("浏览器缺少解压支持，请更新浏览器");
    const encoded = Uint8Array.from(atob(w.data), s => s.charCodeAt(0));
    const bytes = new Uint8Array(w.frames * STRIDE);
    const reader = new Blob([encoded]).stream().pipeThrough(new DecompressionStream("deflate")).getReader();
    let used = 0;
    for (;;) {
      const {done, value} = await reader.read();
      if (done) break;
      if (used + value.length > bytes.length) {
        await reader.cancel();
        throw Error("波形包过长");
      }
      bytes.set(value, used);
      used += value.length;
    }
    if (used !== bytes.length) throw Error("波形包不完整");
    const view = new DataView(bytes.buffer), frames = [];
    // Fixed 40-byte headers, then low/high byte planes for every channel.
    const size = w.frames*N, base = w.frames*40;
    for (let k = 0; k < w.frames; k++) {
      const offset = k*40;
      const tick = view.getUint32(offset, true) + view.getUint32(offset + 4, true) * 4294967296;
      const peaks = bytes.subarray(offset + 8, offset + 40);
      if (!Number.isSafeInteger(tick + N) || (frames.length && tick < frames.at(-1).tick + N)
          || peaks.some(i => i >= N)) throw Error("波形时间或峰值索引错误");
      const samples = new Int16Array(320);
      for (let stream = 0; stream < 16; stream++) {
        const start = base + 2*stream*size + k*N;
        const index = stream < 8 ? stream : stream-8+160;
        for (let i = 0; i < N; i++)
          samples[index+i*8] = bytes[start+i] | (bytes[start+size+i]<<8);
      }
      frames.push({tick, samples, peaks, count:N});
    }
    return frames;
  }

  // Tick intervals are half open. Edges, cursor and exports use original samples.
  function windowOf(frames, start, end) {
    const visible = [];
    let previous = start, gaps = 0, count = 0;
    for (const f of frames) {
      if (f.tick >= end) break;
      if (f.tick + f.count <= start) continue;
      if (visible.length && f.tick > previous) gaps++;
      visible.push(f);
      previous = f.tick + f.count;
      count += Math.min(previous, end) - Math.max(start, f.tick);
    }
    return {visible, start, end, gaps, count};
  }

  // Emit the two extrema in their original time order. If a frame spans several
  // pixels, use all its samples. Never combine across a discontinuity.
  function points(view, ch, physical, width) {
    const offset = physical ? 160 : 0, peak = (physical ? 16 : 0) + ch*2;
    const thin = view.end - view.start >= width * N;
    const points = [];
    let min = Infinity, max = -Infinity, over = false, prev = null, bucket = -1;
    let low, high;
    function flush() {
      if (!low) return;
      if (low.tick > high.tick) points.push(high, low);
      else if (low.tick < high.tick) points.push(low, high);
      else points.push(low);
      low = high = null;
    }
    function take(f, i) {
      const tick = f.tick + i, mv = f.samples[offset + i*CHANNELS + ch];
      if (!Number.isFinite(mv)) return;
      if (physical && clipped(mv)) over = true;
      const value = physical ? converted(mv, ch) : mv;
      min = Math.min(min, value);
      max = Math.max(max, value);
      const bin = Math.floor((tick - view.start) * width / (view.end - view.start));
      if (bin !== bucket) { flush(); bucket = bin; }
      if (!low || value < low.value) low = {tick, value};
      if (!high || value > high.value) high = {tick, value};
    }
    for (const f of view.visible) {
      if (prev !== null && f.tick !== prev) { flush(); points.push(null); }
      const first = Math.max(0, view.start - f.tick), end = Math.min(f.count, view.end - f.tick);
      if (thin && f.peaks && first === 0 && end === N) {
        const a = f.peaks[peak], b = f.peaks[peak+1];
        take(f, Math.min(a,b));
        take(f, Math.max(a,b));
      } else {
        for (let i = first; i < end; i++) take(f, i);
      }
      prev = f.tick + f.count;
    }
    flush();
    return {points, min, max, over};
  }

  function atTick(view, tick, physical) {
    const f = view.visible.find(f => f.tick <= tick && tick < f.tick + f.count);
    if (!f) return null;
    const start = (physical ? 160 : 0) + (tick - f.tick)*CHANNELS;
    return Array.from(f.samples.slice(start, start + CHANNELS), (mv, ch) =>
      physical ? converted(mv, ch) : mv);
  }

  async function csv(view, physical) {
    const labels = order.map(ch => physical
      ? (ch%2 ? "相位" : "幅值") + "_CH" + (ch+1) + "(" + unit(ch, true) + ")"
      : "raw_CH" + (ch+1) + "(mV)");
    const chunks = ["\uFEFFTime(s)," + labels.join(",") + "\r\n"];
    let lines = [];
    for (const f of view.visible) {
      for (let i = Math.max(0, view.start - f.tick); i < Math.min(N, view.end - f.tick); i++) {
        const values = order.map(ch => physical
          ? converted(f.samples[160 + i*CHANNELS + ch], ch).toFixed(2) : f.samples[i*CHANNELS + ch]);
        lines.push(((f.tick+i-view.start)/HZ).toFixed(4) + "," + values.join(",") + "\r\n");
      }
      if (lines.length >= 4000) {
        chunks.push(lines.join(""));
        lines = [];
        await new Promise(resolve => setTimeout(resolve, 0));
      }
    }
    chunks.push(lines.join(""));
    return new Blob(chunks, {type:"text/csv;charset=utf-8"});
  }

  const api = {HZ, N, order, converted, clipped, unit, clamp, decode, windowOf, points, atTick, csv};
  if (typeof module !== "undefined") module.exports = api;
  else window.EddySignal = Object.freeze(api);
})();
