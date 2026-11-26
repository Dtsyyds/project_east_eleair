/* Read-only mission status on the existing operations envelope. */
"use strict";
window.MissionStatus = (() => {
  let last = null, arrival = 0, imported = false;
  const $ = id => document.getElementById(id);
  function render(connected) {
    const body=$("mission-state"), rows=$("mission-progress");
    if(!body || !rows)return;
    rows.replaceChildren();
    if(!last){body.textContent="任务功能未启用；原采集流程保持可用。";return;}
    const fresh=!imported && connected && performance.now()-arrival<3000;
    body.textContent=`${imported?"导入的离线快照":fresh?"隔离任务状态":"状态已过期"} · ${last.mode} · ${last.status} · ${last.mission_id||"未加载"} · ${last.reason||""} · ${last.inspection_complete?"合成验收完成":"检测未完成"} · 无实机执行接口`;
    const sequence=last.region_sequence;
    if(sequence){
      const add=text=>{const li=document.createElement("li");li.textContent=text;rows.append(li);};
      add(`${sequence.formal_export_verified?"正式整罐计划":"本地合成编排（未验证服务器正式导出）"} · ${sequence.whole_plan_id||sequence.sequence_id} · 计划覆盖 ${sequence.planned_m}/${sequence.requested_m} m · 本轮真实有效检测新增 ${sequence.real_valid_detection_added_m} m`);
      for(const region of sequence.regions||[]){
        add(`${region.region_id} · 子计划 ${region.plan_id} · 地图 ${region.map_version} · 计划覆盖 ${region.planned_m}/${region.requested_m} m · 入口 ${region.entry_node}`);
        for(const edge of region.blocked_edges||[])add(`${region.region_id} · 通道 ${edge.edge_id} · ${edge.reason}`);
        for(const blocked of region.blocked_tasks||[])add(`${region.region_id} / ${blocked.task_id} · 阻断 ${JSON.stringify(blocked.remaining_intervals_m)} m · ${(blocked.reasons||[]).join("、")}`);
      }
      const transfer=sequence.pending_transfer;
      if(transfer)add(`等待人工转场：${transfer.from_region}（出口 ${transfer.from_node}） → ${transfer.to_region} · 应确认入口 ${transfer.target_entry} · 目标子计划 ${transfer.target_plan_id} · 尝试 ${last.attempt_id} · 代次 ${last.generation}`);
      const events=sequence.execution_events||[];
      add(`区域启动事件 ${events.filter(e=>e.kind==="region_started").length} · 已接受跨区转场 ${events.filter(e=>e.kind==="region_transfer_accepted").length} · 账本 ${last.ledger_reference||"execution.json#/ledger"}`);
    }
    for(const [id,row] of Object.entries(last.progress||{})) {
      const li=document.createElement("li");
      li.textContent=`${id} · ${row.status} · 走过 ${JSON.stringify(row.traversed_intervals_m||[])} m · 有效 ${JSON.stringify(row.valid_intervals_m)} m · 未完成 ${JSON.stringify(row.remaining_intervals_m)} m · 待确认 ${JSON.stringify(row.pending_intervals_m||[])} m · 复扫 ${JSON.stringify(row.rescan_intervals_m)} m`;
      rows.append(li);
    }
    const metric=last.metric_progress;
    if(metric){const li=document.createElement("li");
      li.textContent=`沿缝 ${metric.weld_id} · ${metric.position_m??"未知"} m · ${metric.direction} · ${metric.reference_point} · ${metric.source_kind} · ${metric.valid?"离线位置有效":"无效"} · ${metric.reason} · 几何 ${metric.geometry_version} · 质量未知`;
      rows.append(li);}
    for(const [name,item] of Object.entries(last.interfaces||{})) {
      if(!item)continue;
      const li=document.createElement("li");
      li.textContent=`${name} · ${item.source_kind||"未接入"} · ${item.status||(item.fresh?"本次人工绑定":"旧确认无效")} · ${item.evidence_ref?.source_ref||"无证据引用"}`;
      rows.append(li);
    }
  }
  function receive(packet) {
    const mission=packet?.payload?.mission;
    if(mission?.schema_version!=="tank_mission_execution_v1" || mission.physical_execution!==false)return;
    last=mission;arrival=performance.now();imported=false;
  }
  function reset(){last=null;arrival=0;imported=false;render(false);}
  document.addEventListener("DOMContentLoaded",()=>{
    $("mission-status-file")?.addEventListener("change",async event=>{
      reset();const file=event.target.files[0];if(!file)return;
      try {
        if(file.size>800000)throw Error("状态文件超过 800000 字节");
        const packet=JSON.parse(await file.text());receive(packet);
        if(!last)throw Error("需要隔离执行器 status.json，不能把 B 计划当成执行结果");
        imported=true;render(false);
      }catch(error){$("mission-state").textContent=error.message;}
    });
  });
  return {receive,render,reset};
})();
