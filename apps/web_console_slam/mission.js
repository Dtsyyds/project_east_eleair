/* Optional offline chart in the existing Viewer. No transport or control API. */
"use strict";
(() => {
  const $ = id => document.getElementById(id);
  const panel = $("mission-panel"), canvas = $("mission-canvas");
  if (!panel || !canvas) return;
  let data = null, zoom = 1, pan = [0, 0], drag = null, generation = 0;
  const colors = {undetected: "#aab4c0", valid: "#49d597", rescan: "#ffb454", blocked: "#ff6060"};
  const labels = {undetected: "未检测", valid: "有效检测", rescan: "需复扫", blocked: "阻断"};
  function check(p) {
    if (p?.schema !== "tank_mission_plan_v1" || p.scene?.schema !== "tank_region_mission_v1" ||
        p.scene.map_version !== 1 || p.surface?.coordinates !== "s,z" || p.surface?.units !== "m" ||
        p.surface?.parameterization !== "cylinder_chart_not_tf" || !["synthetic", "unverified", "verified"].includes(p.trust) ||
        p.executable !== false || !p.source || !Array.isArray(p.scene.tasks) || p.scene.tasks.length > 8 ||
        !Array.isArray(p.scene.edges) || p.scene.edges.length > 2000) throw Error("不兼容或不完整的离线计划");
    if (!Array.isArray(p.scene.boundary) || p.scene.boundary.length !== 4 || !p.scene.boundary.every(Number.isFinite) ||
        p.scene.boundary[2] <= p.scene.boundary[0] || p.scene.boundary[3] <= p.scene.boundary[1]) throw Error("缺少有效区域边界");
    for (const node of Object.values(p.scene.nodes)) {
      if (!Array.isArray(node.pose) || node.pose.length !== 3 || !node.pose.every(Number.isFinite)) throw Error("任务姿态无效");
    }
    if (!p.scene.nodes[p.scene.entry] || !p.scene.nodes[p.scene.exit]) throw Error("缺少进出点");
    for (const e of p.scene.edges) if (!p.scene.nodes[e.from] || !p.scene.nodes[e.to]) throw Error("路径节点缺失");
    for (const t of p.scene.tasks) {
      if (t.type !== "weld" || !p.scene.edges.some(e => e.id === t.edge) || !labels[p.progress?.[t.id]?.status] ||
          !Array.isArray(t.interval_m) || t.interval_m.length !== 2 || !t.interval_m.every(Number.isFinite) ||
          t.interval_m[1] <= t.interval_m[0]) throw Error("任务或检测状态无效");
      for (const key of ["valid", "rescan", "remaining"]) {
        if (!Array.isArray(p.progress[t.id][key]) || !p.progress[t.id][key].every(v => Array.isArray(v) &&
            v.length === 2 && v.every(Number.isFinite) && t.interval_m[0] <= v[0] && v[0] < v[1] && v[1] <= t.interval_m[1])) throw Error("检测区间无效");
      }
    }
    return p;
  }
  function draw() {
    if (!data || !panel.open) return;
    const ctx = canvas.getContext("2d");
    if (!ctx) throw Error("任务画布不可用");
    const s = data.scene, b = s.boundary, W = canvas.width, H = canvas.height;
    const scale = Math.min((W-100)/(b[2]-b[0]), (H-100)/(b[3]-b[1]))*zoom;
    const xy = p => [W/2+(p[0]-(b[0]+b[2])/2)*scale+pan[0], H/2-(p[1]-(b[1]+b[3])/2)*scale+pan[1]];
    ctx.fillStyle = "#101923"; ctx.fillRect(0, 0, W, H); ctx.font = "15px sans-serif";
    function line(a, z, color, dashed=false, width=3, arrow=false) {
      a=xy(a); z=xy(z); ctx.strokeStyle=color; ctx.fillStyle=color; ctx.lineWidth=width; ctx.setLineDash(dashed?[9, 6]:[]);
      ctx.beginPath(); ctx.moveTo(...a); ctx.lineTo(...z); ctx.stroke(); ctx.setLineDash([]);
      if (arrow) {
        const x=(a[0]+z[0])/2, y=(a[1]+z[1])/2, h=Math.atan2(z[1]-a[1],z[0]-a[0]);
        ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x-12*Math.cos(h-.4),y-12*Math.sin(h-.4));
        ctx.lineTo(x-12*Math.cos(h+.4),y-12*Math.sin(h+.4)); ctx.closePath(); ctx.fill();
      }
    }
    function rect(bounds, color) {
      const a=xy([bounds[0],bounds[3]]), z=xy([bounds[2],bounds[1]]);
      ctx.strokeStyle=color;ctx.lineWidth=1;ctx.setLineDash([]);ctx.strokeRect(...a,z[0]-a[0],z[1]-a[1]);
    }
    rect(b, "#ffffff");
    for (const z of s.zones) if (z.state !== "permitted") rect(z.box,z.state==="forbidden"?"#ff6060":"#ffb454");
    for (const e of [...data.segments,...(data.exit_path||[])]) if (e.kind === "connection") {
      line(s.nodes[e.from].pose,s.nodes[e.to].pose,"#58aaff",true,2,true);
    }
    for (const task of s.tasks) {
      const edge=s.edges.find(e=>e.id===task.edge), a=s.nodes[edge.from].pose, z=s.nodes[edge.to].pose, row=data.progress[task.id];
      line(a,z,row.status==="blocked"?colors.blocked:colors.undetected,false,5,true);
      const at = distance => {
        let f=(distance-task.interval_m[0])/(task.interval_m[1]-task.interval_m[0]);
        if(task.direction==="reverse")f=1-f;
        return [a[0]+f*(z[0]-a[0]),a[1]+f*(z[1]-a[1])];
      };
      for (const key of ["valid","rescan"]) for (const [lo,hi] of row[key]) line(at(lo),at(hi),colors[key],false,7);
      const pos=xy(a);ctx.fillStyle="#fff";ctx.fillText(`${task.weld_id} · ${labels[row.status]}`,pos[0]+9,pos[1]-9);
    }
    for (const [id,label] of [[s.entry,"进场"],[s.exit,"安全退出点"]]) {
      const p=xy(s.nodes[id].pose);ctx.fillStyle="#7af2ff";ctx.beginPath();ctx.arc(...p,6,0,2*Math.PI);ctx.fill();ctx.fillText(label,p[0]+9,p[1]+18);
    }
    ctx.fillStyle="#fff";ctx.fillText(`s → 圆周弧长 (m)   z ↑ 高度 (m) · ${data.trust} · 非 XY / 非 TF`,20,H-15);
  }
  function clear() {
    generation++;data=null;canvas.hidden=true;$("mission-tasks").replaceChildren();
    $("mission-info").textContent="尚未加载 · 灰：未检测，绿：有效检测，橙：需复扫，红：阻断，蓝虚线：人工连接。";
  }
  $("mission-file").addEventListener("change", async event => {
    clear(); const token=generation, file=event.target.files[0];
    if (!file) return;
    try {
      if(file.size>2*1024*1024)throw Error("计划文件超过 2 MiB");
      const parsed=check(JSON.parse(await file.text()));
      if(token!==generation)return;
      data=parsed;zoom=1;pan=[0,0];canvas.hidden=false;
      $("mission-info").textContent=`${data.trust === "synthetic" ? "SYNTHETIC 合成演示" : "真实来源待验收"} · ${data.source} · 地图 ${data.map_id}/${data.map_version} · ${data.status} · 不可直接执行 · 仅显示文件内容，未验证签名或实机证据`;
      for(const task of data.scene.tasks) {
        const row=data.progress[task.id], li=document.createElement("li");
        li.textContent=`${task.weld_id}：${labels[row.status]}；有效 ${JSON.stringify(row.valid)} m；未完成 ${JSON.stringify(row.remaining)} m；复扫 ${JSON.stringify(row.rescan)} m${row.blocked_reason?"；"+row.blocked_reason:""}`;
        $("mission-tasks").append(li);
      }
      draw();
    } catch(error) {clear();$("mission-info").textContent=`加载失败：${error.message}`;}
  });
  $("mission-reset").onclick=()=>{zoom=1;pan=[0,0];draw();};
  $("mission-clear").onclick=()=>{clear();$("mission-file").value="";};
  panel.addEventListener("toggle",()=>{try{draw();}catch(error){$("mission-info").textContent=error.message;}});
  canvas.addEventListener("wheel",event=>{event.preventDefault();zoom=Math.max(.25,Math.min(8,zoom*Math.exp(-event.deltaY*.001)));draw();},{passive:false});
  canvas.addEventListener("pointerdown",event=>{drag=[event.clientX,event.clientY];canvas.setPointerCapture(event.pointerId);});
  canvas.addEventListener("pointermove",event=>{if(!drag)return;const bounds=canvas.getBoundingClientRect();
    pan[0]+=(event.clientX-drag[0])*canvas.width/bounds.width;pan[1]+=(event.clientY-drag[1])*canvas.height/bounds.height;
    drag=[event.clientX,event.clientY];draw();});
  canvas.addEventListener("pointerup",()=>{drag=null;});canvas.addEventListener("pointercancel",()=>{drag=null;});
})();
