"use strict";
(() => {
  const byId = id => document.getElementById(id);
  const stop = byId("all-stop"), result = byId("all-stop-result");
  const picker = byId("replay-run"), remove = byId("delete-recording"), removal = byId("delete-result");
  const base = new URL(location.origin);
  base.port = "8089";
  let key = "", stopping = false, sending = false, deleting = false, latest = 0, handled = "", uncertain = "";
  window.ConsoleTaskStop = Object.freeze({active:()=>stopping || sending});
  async function request(path, body) {
    const opts = {cache:"no-store", signal:AbortSignal.timeout(20000)};
    if (body) Object.assign(opts,{method:"POST",headers:{"Content-Type":"application/json","X-Console-Key":key},body:JSON.stringify(body)});
    const res = await fetch(new URL(path,base), opts);
    const data = await res.json();
    if (!res.ok) throw Error(data.error || "板端操作失败");
    return data;
  }
  function disarm() {
    try { byId("robot-frame")?.contentWindow?.RobotTrackingControl?.disarmTasks(); }
    catch (error) { console.warn("底盘页面未能撤销手动指令", error); }
    try { window.RobotVisionLink?.stopIntents(); }
    catch (error) { console.warn("视觉页面未能撤销启动请求", error); }
  }
  function controls() {
    remove.disabled = !key || !picker.value || picker.disabled || stopping || sending || deleting;
    stop.disabled = stopping || sending;
    byId("workspace").inert = stopping || sending;
    document.querySelector(".commandbar").inert = stopping || sending;
  }
  function render(job) {
    stopping = job.state === "stopping";
    if (stopping && handled !== job.id) { handled = job.id; disarm(); }
    controls();
    if (uncertain && job.id !== uncertain) return;
    if (job.id === uncertain) uncertain="";
    if (!job.id) { result.hidden=true; return; }
    const parts = Object.values(job.parts).map(p=>p.message).join("。");
    const labels = {stopping:"正在停止任务并核对录制文件…",stopped:"上次 STOP 已完成",partial:"上次 STOP 有操作未确认，可重试"};
    result.hidden=false; result.dataset.state=job.state;
    result.textContent = [labels[job.state],parts].filter(Boolean).join("　");
  }
  async function refresh() {
    const serial = ++latest;
    try {
      const data = await request("/status");
      if (serial !== latest) return;
      key=data.key;
      render(data.job);
    } catch {
      if (serial !== latest) return;
      key=""; controls();
      result.hidden=false; result.dataset.state="partial";
      result.textContent="板端任务管理连接中断，停止和保存结果待确认。";
    }
  }
  stop.onclick = async () => {
    if (stopping || sending) return;
    sending=true; ++latest; disarm(); controls();
    result.hidden=false; result.textContent="正在请求板端停止任务…";
    try {
      if (!key) key=(await request("/status")).key;
      const token = byId("robot-frame")?.contentDocument?.getElementById("token")?.value || "";
      const id=globalThis.crypto?.randomUUID?.() || "stop-"+Date.now()+"-"+Math.random().toString(36).slice(2);
      uncertain=id;
      const data=await request("/stop",{id,token});
      uncertain="";
      render(data.job);
    } catch (e) {
      result.dataset.state="partial"; result.textContent="停止请求未确认："+e.message;
    } finally { sending=false; controls(); }
  };
  remove.onclick = async () => {
    const run=picker.value;
    if (remove.disabled || !run) return;
    if (!window.confirm("永久删除车端采集包 "+run+"？\n包内的原始 MCAP 和批次记录将一并删除。尚未传输的本批次也会取消投递。")) return;
    deleting=true; controls(); removal.textContent="正在删除 "+run+"…";
    try {
      const data=await request("/delete",{run,confirm:run});
      removal.dataset.failed="false"; removal.textContent=data.message;
      for (const option of [...picker.options]) if (option.value===run) option.remove();
      picker.dispatchEvent(new Event("change"));
      byId("replay-refresh").click();
    } catch (e) {
      removal.dataset.failed="true"; removal.textContent=e.message;
    } finally { deleting=false; controls(); }
  };
  picker.addEventListener("change",controls);
  new MutationObserver(controls).observe(picker,{childList:true,attributes:true,attributeFilter:["disabled"]});
  async function poll() {
    if (!sending) await refresh();
    setTimeout(poll,stopping?400:1500);
  }
  poll();
})();
