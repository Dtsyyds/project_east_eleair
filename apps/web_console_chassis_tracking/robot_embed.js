/* 页面加载即连接；相机与底盘按路径共用同一个对外端口。 */
"use strict";
(() => {
  const frame = document.getElementById("robot-frame");
  const takeoverNotice=window.createTakeoverNotice(document.querySelector(".operations-dock"));
  const section = document.getElementById("view-chassis");
  document.getElementById("workspace").appendChild(section);
  const params = new URLSearchParams(location.search);
  const host=location.hostname.includes(":")?`[${location.hostname}]`:(location.hostname||"127.0.0.1");
  const endpoint = params.get("robot_ws") || window.RobotConnectionDefaults?.robot || `${location.protocol === "https:" ? "wss:" : "ws:"}//${host}:9001/ws/robot`;
  frame.src = "robot/index.html?ws=" + encodeURIComponent(endpoint);
  const badge = document.createElement("span");
  badge.id = "robot-connection";badge.className = "badge warn";badge.textContent = "底盘连接中";
  document.querySelector(".headline").append(badge);
  const notice=document.createElement("p");notice.className="reason";notice.id="vision-chassis-link";
  document.getElementById("vision-message").after(notice);
  notice.textContent="视觉启停已联动底盘：实车模式启动后可能运动；停止视觉同时停止底盘。";
  let intent=null, stopping=false, linked=false, seenEnabled=false, remoteHeld=false;
  let stopUnconfirmed=false, startedAt=0;
  const robot=()=>frame.contentWindow?.RobotTrackingControl;
  const snapshot=()=>robot()?.snapshot();
  const vision=()=>window.VisionControls?.snapshot();
  const liveVision=()=>window.VisionControls?.fresh();
  const identity=t=>t && [t.frame_seq,t.image_stamp?.sec,t.image_stamp?.nanosec].join("/");
  const released=f=>f?.authority?.fresh && [0,2].includes(f.authority.chassis_owner) && !f.remote_takeover?.active;
  function startReady(){
    const f=snapshot();
    return !intent&&!stopping&&!linked&&!remoteHeld&&!stopUnconfirmed&&robot()?.startReady()&&
      f?.tracking?.fresh&&f.tracking.service_ready&&!f.tracking.enabled&&(f.tracking.dry_run||released(f));
  }
  function cancel(message){
    intent=null;
    if(message)notice.textContent=message;
  }
  function prepareStop(){
    cancel();linked=false;seenEnabled=false;
    // 在途启动可能晚于停止响应。撤销发出启动的连接，桥接会撤销其授权。
    return robot()?.cancelStart();
  }
  async function stopChassis(){
    const reconnecting=prepareStop();
    if(reconnecting){
      const end=performance.now()+4000;
      while(!snapshot()&&performance.now()<end)await new Promise(resolve=>setTimeout(resolve,100));
    }
    if(!robot())throw Error("底盘桥接未就绪");
    await robot().request("tracking.stop");
  }
  function halt(message){
    if(stopping)return;
    stopping=true;notice.textContent=message;
    stopChassis().then(()=>{stopUnconfirmed=false;}).catch(error=>{
      stopUnconfirmed=true;notice.textContent=message+"；底盘停止未确认："+error.message;
    }).finally(()=>{stopping=false;});
  }
  window.RobotVisionLink=Object.freeze({
    stopIntents:prepareStop,
    canStart:startReady,
    active:()=>Boolean(intent||linked||snapshot()?.tracking?.enabled||stopUnconfirmed),
    canTune(){
      const t=snapshot()?.tracking;
      return !intent&&!linked&&!stopping&&!stopUnconfirmed&&liveVision()&&
        ["idle","stopped"].includes(vision()?.status)&&t?.fresh&&!t.enabled;
    },
    start(sendVision,alreadyRunning){
      if(!startReady())return;
      const r=snapshot().obstacle_review;
      if(r?.enabled&&(!r.fresh||!["awaiting_enable","closed"].includes(r.phase))){
        if(!alreadyRunning)sendVision();
        notice.textContent="请到「底盘与循迹」完成当前障碍处置，再显式启用";return;
      }
      const binding=r?.enabled?{event_id:r.event_id,ticket:r.ticket}:{};
      const baseline=identity(snapshot().tracking);
      const id=alreadyRunning?null:sendVision();
      if(!alreadyRunning&&!id){notice.textContent="视觉启动请求未发送";return;}
      intent={id,baseline,binding,motionEpoch:snapshot().software_stop?.epoch,accepted:alreadyRunning,sending:false,deadline:performance.now()+45000};
      notice.textContent=alreadyRunning?"视觉运行中，等待本次点击后的有效偏差":"等待视觉启动确认和新的有效偏差";
    },
    async stop(sendVision){
      if(stopping)return;
      stopping=true;notice.textContent="正在停止底盘和视觉循迹…";
      try{
        const result=stopChassis();
        const sent=sendVision();
        await result;
        stopUnconfirmed=false;
        notice.textContent=sent?"底盘停止已确认；视觉状态见上方。":"底盘停止已确认；视觉停止请求未发送，请核对视觉状态。";
      }catch(error){stopUnconfirmed=true;notice.textContent="底盘停止未确认："+error.message+"；请核对反馈并重试停止。";}
      finally{stopping=false;}
    },
    receive(p,current){
      if((linked||intent?.accepted)&&["failed","stopped","stopping"].includes(current?.status)&&
          (linked||intent?.running)){
        halt("视觉已停止或异常，正在停止底盘");return;
      }
      if(!intent)return;
      if(p.action==="vision.start"&&p.request_id===intent.id){
        if(p.status==="failed"){cancel("视觉启动失败："+(p.error||p.reason||"未提供原因"));return;}
        if(p.status==="completed")intent.accepted=true;
      }
      if(current?.status==="running"&&!current.capture_only)intent.running=true;
    },
    reset(){
      if(intent||linked||snapshot()?.tracking?.enabled)halt("视觉连接已重置，正在停止底盘");
    },
  });
  const details=document.createElement("div");
  notice.after(details);
  const rows=Array.from({length:3},()=>details.appendChild(document.createElement("p")));
  const fmt=v=>Number.isFinite(v)?v.toFixed(3):"—";
  setInterval(async()=>{
    const f=snapshot(), t=f?.tracking, fresh=t?.fresh;
    const owner=released(f)?"已交还":f?.authority?.chassis_owner===1?"遥控接管":"待确认";
    rows[0].textContent=fresh?`视觉偏差  ${t.observation_valid?"有效":"不可用"} · 横向 ${fmt(t.lateral_error_norm)} · 方向 ${fmt(t.heading_error_rad)} rad · 置信度 ${fmt(t.confidence)} · 接收年龄 ${fmt(t.receive_age_s)} s`:"等待循迹反馈";
    rows[1].textContent=fresh?`底盘  ${owner} · ${t.dry_run?"预览":"实车"} · ${t.enabled?"已授权":"未启用"} · ${t.reason||"—"} · 指令 ${fmt(t.command_linear_mps)} m/s，${fmt(t.command_angular_radps)} rad/s · 实测 ${fmt(f.chassis?.linear_velocity_mps)} m/s，${fmt(f.chassis?.angular_velocity_rad_s)} rad/s`:"底盘反馈未收到或已过期";
    rows[2].textContent=robot()?.tuning()||"";
    if(linked&&fresh){
      if(t.enabled)seenEnabled=true;
      else if(seenEnabled||performance.now()-startedAt>2000){linked=false;notice.textContent="循迹已停用："+t.reason+"；请确认后重新点击启动视觉循迹。";}
    }
    const current=intent;
    if(!current||current.sending)return;
    if(!current.accepted&&performance.now()>current.deadline){cancel("视觉启动未确认，请检查后重试");return;}
    if(!current.accepted||!liveVision()||vision()?.status!=="running"||vision()?.capture_only)return;
    current.running=true;
    if(!fresh||!t.service_ready||!t.observation_valid||identity(t)===current.baseline)return;
    if(!t.dry_run&&!released(f))return;
    if(!robot()?.startReady()){cancel("底盘手动控制或调参尚未释放，请检查后再启动");return;}
    current.sending=true;
    try{
      if(current.motionEpoch!==f?.software_stop?.epoch || f?.software_stop?.latched){
        cancel("软件急停状态已变更，请重新启用");return;
      }
      await robot().request("tracking.start", current.binding,current.motionEpoch);
      if(intent!==current)return;
      intent=null;linked=true;startedAt=performance.now();seenEnabled=Boolean(snapshot()?.tracking?.enabled);
      notice.textContent=t.dry_run?"循迹预览已启用":"底盘循迹已启用，丢线停车等待，收到有效偏差后继续。";
    }catch(error){
      if(intent!==current)return;
      if(["vision_invalid","vision_receive_timed_out","no_valid_observation","low_confidence"].includes(error.message)){
        current.baseline=identity(t);current.sending=false;
        notice.textContent="等待下一帧有效偏差："+error.message;
      }else cancel("底盘未启动："+error.message+"；请确认后重新点击启动视觉循迹。");
    }
  },100);
  const post = data => frame.contentWindow?.postMessage(data, location.origin === "null" ? "*" : location.origin);
  frame.addEventListener("load", () => post({type:"robot-page-active", active:section.classList.contains("active")}));
  window.addEventListener("message", event => {
    if (event.source !== frame.contentWindow || event.origin !== location.origin) return;
    if(event.data?.type==="robot-remote-state"){
      takeoverNotice.update(event.data.snapshot);
      const state=event.data.snapshot?.chassis;
      if(state==="remote"){
        remoteHeld=true;
        if(intent||linked)halt("遥控器接管，底盘循迹暂停");
        notice.textContent="遥控器接管中；CH11 交还后请点击启动视觉循迹。";
      }else if(remoteHeld&&state==="released"){
        remoteHeld=false;notice.textContent="遥控已交还，等待人工点击启动视觉循迹。";
      }
      return;
    }
    if(event.data?.type !== "robot-link-state")return;
    badge.textContent = "底盘" + event.data.label;
    badge.className = "badge " + (event.data.connected ? "good" : "warn");
    if(!event.data.connected){linked=false;cancel("底盘连接中断；不自动恢复循迹，请检查后重新启动视觉。");}
  });
  document.getElementById("disconnect").addEventListener("click", () => post({type:"robot-link-disconnect"}));
  document.getElementById("connect").addEventListener("click", () => {
    try {
      const address = new URL(document.getElementById("endpoint").value);
      if (!window.RobotConnectionDefaults?.unified) address.port = new URL(endpoint).port;
      address.pathname = window.RobotConnectionDefaults?.unified ? "/ws/robot" : "/ws";
      address.search = "";address.hash = "";
      post({type:"robot-link-connect", endpoint:address.href});
    } catch (_) { /* 主页面会显示无效地址，不修改旧连接。 */ }
  });
  // 键盘事件不会穿过 iframe。主页和底盘子页共用同一个运动状态与连接。
  const keyboard = () => frame.contentWindow?.RobotKeyboard;
  for (const type of ["keydown", "keyup"]) {
    document.addEventListener(type, event => keyboard()?.handle(event));
  }
  document.addEventListener("focusin", () => keyboard()?.stop());
  window.addEventListener("blur", () => keyboard()?.focusChanged());
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) keyboard()?.disarm();
  });
  window.addEventListener("pagehide", () => keyboard()?.disarm());
  // 续发由可见主页计时，切换工作页后无需依赖隐藏子页的定时器。
  setInterval(() => keyboard()?.heartbeat(), 100);
  document.querySelectorAll("nav [data-view]").forEach(button => button.addEventListener("click", () => {
    post({type:"robot-page-active", active:button.dataset.view === "chassis"});
  }));
})();
