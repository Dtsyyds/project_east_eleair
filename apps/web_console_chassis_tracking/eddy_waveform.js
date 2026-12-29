"use strict";
window.EddyWaveform = (() => {
  const S = window.EddySignal;
  const {HZ, N, clamp} = S;
  const HISTORY = HZ * 30;
  const seconds = (tick, digits = 4) => (tick / HZ).toFixed(digits);
  const $ = name => document.getElementById("eddy-" + name);

  function mount(theme) {
    const canvas = $("chart"), ctx = canvas.getContext("2d"), mode = $("mode"), scale = $("scale");
    const seek = $("seek"), spanSelect = $("window"), live = $("live"), legend = $("legend");
    const tooltip = $("tooltip"), cursor = $("cursor"), status = $("state");
    const visible = Array(8).fill(true);
    let span = HZ, history = null, anchor = 0, incoming = [], kind = "", unit = "", channels = 8;
    let received = 0, connected = false, saving = false, lastError = "";
    let queue = [], revision = 0, reading = false, dropped = 0;
    let layout = null, drag = null, pointer = null, raf = 0, clockOrigin = 0;
    const physical = () => mode.value === "physical" && (!kind || kind === "wave");
    const source = () => history || incoming;
    const endOf = a => a.length ? a.at(-1).tick + a.at(-1).count : 0;
    const range = () => {
      const a = source(), first = a[0]?.tick || 0, last = endOf(a);
      const start = Math.max(first, Math.min((history ? anchor : last) - span, last - span));
      return {first, last, start, end:start + span};
    };
    const viewNow = () => {
      const {start, end} = range();
      return S.windowOf(source(), start, end);
    };

    function hideTip() { tooltip.hidden = cursor.hidden = true; }
    function paintSoon() {
      if (!raf) raf = requestAnimationFrame(() => { raf = 0; paint(); });
    }
    function update(isConnected) {
      connected = isConnected;
      const fresh = connected && received && performance.now() - received < 1500;
      const label = history ? "历史回看" : !received ? "等待数据" : !connected ? "已断开" : fresh ? "实时" : "数据已停更";
      if (status.textContent !== label) {
        status.textContent = label;
        status.dataset.live = String(label === "实时");
      }
    }
    function reset() {
      revision++;
      queue = [];
      reading = false;
      incoming = [];
      kind = unit = lastError = "";
      history = layout = drag = pointer = null;
      received = clockOrigin = dropped = 0;
      channels = 8;
      visible.fill(true);
      $("export-status").textContent = "";
      hideTip();
      buildLegend();
      paintSoon();
    }
    function add(frames, type, n = 8, u = "mV") {
      if (kind !== type || channels !== n || unit !== u) {
        kind = type; channels = n; unit = u;
        incoming = []; history = null; drag = pointer = null;
        visible.fill(true);
        buildLegend();
      }
      if (incoming.length && frames[0].tick < endOf(incoming)) {
        // A restarted bridge must not be joined to the previous sample clock.
        incoming = []; history = null; drag = pointer = null;
      }
      incoming.push(...frames);
      const cutoff = endOf(incoming) - HISTORY;
      let trim = Math.max(0, incoming.length - HISTORY / N);
      while (trim < incoming.length && incoming[trim].tick + incoming[trim].count <= cutoff) trim++;
      if (trim) incoming.splice(0, trim);
      received = performance.now();
      update(connected);
      if (!history) paintSoon();
    }

    // Serialize decoder jobs and discard old callbacks when reconnecting.
    async function drain(generation) {
      reading = true;
      while (queue.length) {
        const packet = queue.shift();
        try {
          const frames = await S.decode(packet);
          if (generation !== revision) return;
          lastError = "";
          add(frames, "wave");
        } catch (error) {
          if (generation !== revision) return;
          dropped++;
          lastError = error.message;
          paintSoon();
        }
      }
      reading = false;
    }

    function receive(eca) {
      if (eca.waveform) {
        if (queue.length >= 8) { queue.shift(); dropped++; }
        queue.push(eca.waveform);
        if (!reading) drain(revision);
        return;
      }
      // Older bridges supply one frame or a mean. Keep their units explicit;
      // never run the full-rate IIR across these sparse previews.
      if (kind === "wave" || reading || dropped) return;
      const raw = eca.raw, mean = eca.mean;
      const valid = raw?.channel_count === 8 && raw.samples_per_channel === N &&
        Array.isArray(raw.data) && raw.data.length === 160 && raw.data.every(Number.isFinite);
      if (!valid && (!Array.isArray(mean?.channel_mean) || !mean.channel_mean.length ||
          mean.channel_mean.length > 8 || !mean.channel_mean.every(Number.isFinite))) return;
      const f = valid ? raw : mean;
      const t = Number(f.stamp_ns) > 0 ? Number(f.stamp_ns)/1e5 : performance.now()*10;
      if (!clockOrigin) clockOrigin = t;
      const tick = Math.round(t - clockOrigin);
      add([{tick, count:valid ? N : 1, samples:valid ? f.data : f.channel_mean}],
        valid ? "legacy" : "mean", valid ? 8 : f.channel_mean.length,
        valid ? "mV" : String(f.unit || "单位未知").slice(0,24));
    }

    function buildLegend() {
      legend.replaceChildren();
      for (let c = 0; c < channels; c++) {
        const button = document.createElement("button");
        button.type = "button";
        button.textContent = "CH" + (c+1);
        button.title = "CH" + (c+1) + (c%2 ? " 相位差" : " 幅值差") + " · 双击单独查看";
        button.style.setProperty("--trace", theme.channels[c]);
        button.onclick = () => {
          visible[c] = !visible[c];
          paintSoon();
        };
        button.ondblclick = () => {
          visible.fill(false);
          visible[c] = true;
          paintSoon();
        };
        legend.appendChild(button);
      }
    }

    function plot(view, width, height, showPhysical) {
      const left = showPhysical ? 58 : 68, right = width-12, bottom = height-25;
      const pixels = Math.max(1, Math.floor(right-left));
      const X = tick => left + (tick-view.start)*pixels/(view.end-view.start);
      const active = Array.from({length:channels}, (_,i) => i).filter(i => visible[i]);
      const groups = showPhysical ? [active.filter(i => !(i%2)), active.filter(i => i%2)] : active.map(i => [i]);
      const traces = active.map(c => [c, S.points(view, c, showPhysical, pixels)]);
      const byChannel = new Map(traces);
      const over = traces.filter(([,data]) => data.over).map(([c]) => "CH" + (c+1));
      ctx.font = "11px monospace";
      ctx.textBaseline = "middle";
      ctx.lineWidth = 1;
      function line(x1,y1,x2,y2) {
        ctx.beginPath(); ctx.moveTo(x1,y1); ctx.lineTo(x2,y2); ctx.stroke();
      }
      function label(text,x,y,align = "left",color = theme.text) {
        ctx.fillStyle = color; ctx.textAlign = align; ctx.fillText(text,x,y);
      }
      ctx.strokeStyle = theme.grid;
      const divisions = Math.max(2, Math.min(10, Math.floor(pixels/86)));
      for (let i=0; i<=divisions; i++) {
        const tick = view.start + i * span/divisions, x = X(tick);
        line(x, 6, x, bottom);
        label(seconds(tick,span < 1000 ? 4 : span < HZ ? 3 : 2),x,bottom+14,
              i===divisions ? "right" : i===0 ? "left" : "center");
      }
      label("时间 s", left-9, bottom+14, "right");
      if (!active.length || !view.count) {
        label(!active.length ? "请选择通道" : kind ? "该区间无采样" : "等待涡流数据",
              left+pixels/2, bottom/2, "center");
        return {left, pixels, view, over, showPhysical};
      }
      // Mark the missing time instead of drawing an interpolated segment.
      if (kind === "wave") {
        ctx.fillStyle = theme.warning;
        ctx.globalAlpha = .13;
        let previous = view.start;
        for (const f of view.visible) {
          if (f.tick > previous) ctx.fillRect(X(previous), 6, Math.max(1, X(f.tick)-X(previous)), bottom-6);
          previous = f.tick + f.count;
        }
        ctx.globalAlpha = 1;
      }
      const lane = (bottom-4)/groups.length;
      groups.forEach((ids,index) => {
        const top = 4 + lane*index, y0 = top+(showPhysical ? 26 : 7), y1 = top+lane-8;
        if (showPhysical) {
          label(index ? "VPHS  相位差 (°)" : "VMAG  幅值差 (dB)", 8, top+11);
          if (pixels>255) label(ids.map(c => "CH"+(c+1)).join("  "),right,top+11,"right");
        }
        if (!ids.length) { label("通道已隐藏",left+pixels/2,(y0+y1)/2,"center"); return; }
        let lo = Math.min(...ids.map(c => byChannel.get(c).min));
        let hi = Math.max(...ids.map(c => byChannel.get(c).max));
        if (scale.value === "fixed" && kind !== "mean") {
          [lo,hi] = showPhysical ? (index ? [0,180] : [-30,30]) : [-5000,5000];
        } else {
          const margin = (hi - lo)*.10 + 1;
          lo -= margin; hi += margin;
        }
        const Y = v => y1 - (v-lo)/(hi-lo)*(y1-y0);
        ctx.strokeStyle = theme.grid;
        ctx.lineWidth = 1;
        if (!showPhysical) label("CH"+(ids[0]+1),5,(y0+y1)/2,"left",theme.channels[ids[0]]);
        const intervals = showPhysical ? 4 : 1;
        for (let i=0; i<=intervals; i++) {
          const v = lo + (hi-lo)*i/intervals, y = Y(v);
          line(left,y,right,y);
          label(v.toFixed(hi-lo < 12 && showPhysical ? 2 : showPhysical ? 1 : 0),left-5,y,"right");
        }
        ctx.save();
        ctx.beginPath(); ctx.rect(left-1,y0-1,pixels+2,y1-y0+2); ctx.clip();
        ctx.lineWidth = 1.45;
        ctx.lineJoin = "round";
        ctx.lineCap = "round";
        for (const c of ids) {
          ctx.strokeStyle = theme.channels[c];
          ctx.beginPath();
          let started = false;
          for (const p of byChannel.get(c).points) {
            if (!p) { started = false; continue; }
            const x = X(p.tick), y = Y(p.value);
            if (!started) { ctx.moveTo(x,y); ctx.lineTo(x+.3,y); started = true; }
            else ctx.lineTo(x,y);
          }
          ctx.stroke();
        }
        ctx.restore();
      });
      return {left,pixels,view,over,showPhysical};
    }

    function paint() {
      const a = source(), {first,last,start} = range();
      update(connected);
      live.disabled = !a.length;
      live.textContent = history ? "回到实时" : "暂停回看";
      mode.disabled = !!kind && kind !== "wave";
      if (mode.disabled && mode.value !== "raw") {
        mode.dataset.restore = mode.value;
        mode.value = "raw";
      } else if (!mode.disabled && mode.dataset.restore) {
        mode.value = mode.dataset.restore;
        delete mode.dataset.restore;
      }
      const showPhysical = physical();
      scale.disabled = kind === "mean";
      for (let i=0; i<legend.children.length; i++)
        legend.children[i].setAttribute("aria-pressed",String(visible[i]));
      seek.max = Math.max(0,last-first-span);
      seek.disabled = Number(seek.max) === 0;
      seek.value = start-first;
      const preset = [1000,HZ,5*HZ,10*HZ].includes(span);
      spanSelect.querySelector('[value="custom"]').textContent = seconds(span,4) + " 秒";
      spanSelect.value = preset ? String(span/HZ) : "custom";
      const view = viewNow();
      canvas.classList.toggle("raw",!showPhysical);
      const width = canvas.clientWidth, height = canvas.clientHeight;
      const dpr = Math.min(2,window.devicePixelRatio || 1);
      if (width > 100 && height > 0) {
        if (canvas.width !== Math.round(width*dpr)) canvas.width = Math.round(width*dpr);
        if (canvas.height !== Math.round(height*dpr)) canvas.height = Math.round(height*dpr);
        ctx.setTransform(dpr,0,0,dpr,0,0);
        ctx.clearRect(0,0,width,height);
        layout = plot(view,width,height,showPhysical);
      } else layout = null;
      const caption = showPhysical ? "低通 α 0.10 · dB / °" : kind === "mean" ? "均值 · " + unit : "原始 mV";
      $("meta").textContent = !a.length ? "等待涡流数据" :
        [caption, seconds(start)+"–"+seconds(start+span)+" s",view.count+" 点/通道",
         kind === "wave" ? "10 kHz" : "旧版稀疏预览"].join(" · ");
      const alerts = [];
      if (layout?.over.length) alerts.push(layout.over.join("、")+" 超出显示量程，已限幅");
      if (kind === "wave" && (view.gaps || (a.length && !view.count))) {
        alerts.push(view.count ? "窗口内 "+view.gaps+" 处数据缺口" : "当前窗口缺测");
      }
      if (dropped) alerts.push("未显示 "+dropped+" 批"+(lastError ? " · "+lastError : ""));
      $("warning").hidden = !alerts.length;
      $("warning").textContent = alerts.join(" · ");
      $("raw-csv").disabled = $("physical-csv").disabled = saving || !view.count || kind !== "wave";
      showTip();
    }

    function showTip() {
      hideTip();
      if (!pointer || !layout || drag || !layout.view.count) return;
      const {left,pixels,view,showPhysical} = layout, {x,y} = pointer;
      if (x<left || x>left+pixels || y>canvas.clientHeight-24) return;
      const tick = view.start + Math.min(span-1,Math.round((x-left)*span/pixels));
      const values = S.atTick(view,tick,showPhysical);
      const rows = [seconds(tick)+" s"];
      if (!values) rows.push("此处无采样");
      else values.forEach((v,c) => {
        if (visible[c]) rows.push("CH"+(c+1)+"  "+v.toFixed(showPhysical ? 2 : kind==="mean" ? 1 : 0)+" "+
                                  (showPhysical ? S.unit(c,true) : unit));
      });
      cursor.hidden = tooltip.hidden = false;
      cursor.style.left = x+"px";
      tooltip.textContent = rows.join("\n");
      tooltip.style.left = clamp(x+tooltip.offsetWidth+18>canvas.clientWidth ? x-tooltip.offsetWidth-10 : x+10,
                                 0,Math.max(0,canvas.clientWidth-tooltip.offsetWidth))+"px";
      tooltip.style.top = clamp(y-20,2,canvas.clientHeight-tooltip.offsetHeight-2)+"px";
    }

    function freeze() {
      if (!history && incoming.length) { history = incoming.slice(); anchor = endOf(history); }
    }
    function zoom(size, fraction) {
      const focus = range().start + span*fraction;
      span = clamp(Math.round(size),50,10*HZ);
      if (history) anchor = clamp(Math.round(focus+span*(1-fraction)),history[0].tick,endOf(history));
      paintSoon();
    }
    live.onclick = () => {
      if (history) history = null;
      else freeze();
      paintSoon();
    };
    $("all").onclick = () => { visible.fill(true); paintSoon(); };
    mode.onchange = scale.onchange = paintSoon;
    spanSelect.onchange = () => zoom(Number(spanSelect.value)*HZ,1);
    seek.oninput = () => {
      freeze();
      if (history) anchor = history[0].tick + Number(seek.value) + span;
      paintSoon();
    };
    canvas.addEventListener("wheel", e => {
      if (e.ctrlKey || !layout || !source().length || !e.deltaY) return;
      e.preventDefault();
      const f = clamp((e.offsetX-layout.left)/layout.pixels,0,1);
      zoom(span*(e.deltaY>0 ? 1.25 : .8),f);
    }, {passive:false});
    canvas.onpointerdown = e => {
      if (!source().length || !layout || e.button !== 0 || drag) return;
      canvas.setPointerCapture(e.pointerId);
      drag = {id:e.pointerId,x:e.clientX,end:range().start+span};
      hideTip();
    };
    canvas.onpointermove = e => {
      pointer = {x:e.offsetX,y:e.offsetY};
      if (!drag) { showTip(); return; }
      if (drag.id !== e.pointerId || !layout || Math.abs(e.clientX-drag.x)<3 && !drag.moved) return;
      freeze(); drag.moved = true;
      anchor = clamp(Math.round(drag.end-(e.clientX-drag.x)*span/layout.pixels),
                     history[0].tick+span,endOf(history));
      paintSoon();
    };
    canvas.onlostpointercapture = () => { drag = null; };
    canvas.onpointerleave = () => { pointer = null; hideTip(); };

    async function save(physicalCsv) {
      const view = viewNow(), generation = revision;
      if (saving || !view.count || kind !== "wave") return;
      saving = true; paintSoon();
      $("export-status").textContent = "正在生成 CSV…";
      try {
        const blob = await S.csv(view,physicalCsv);
        if (generation !== revision) return;
        const a = document.createElement("a");
        a.href = URL.createObjectURL(blob);
        a.download = "eddy-"+(physicalCsv?"db-deg":"raw-mv")+"-"+Date.now()+".csv";
        a.click();
        setTimeout(() => URL.revokeObjectURL(a.href),60000);
        $("export-status").textContent = "已生成 "+view.count+" 行 · "+view.gaps+" 处缺口，缺测点未填补";
      } catch (error) {
        if (generation === revision) $("export-status").textContent = "CSV 生成失败 · "+error.message;
      } finally { saving = false; paintSoon(); }
    }
    $("raw-csv").onclick = () => save(false);
    $("physical-csv").onclick = () => save(true);
    new ResizeObserver(paintSoon).observe(canvas);
    reset();
    return {receive,reset,update};
  }
  return {mount};
})();
