/* Dataset/model actions share the existing request-correlated operations channel. */
'use strict';
window.ModelWorkbench = (() => {
  const $ = id => document.getElementById(id);
  let api, state={}, sample=null, picture=null, draft={left_xy:[],right_xy:[]}, dirty=false, activeSha=null, generation=0;
  function message(text){$('model-message').textContent=text;}
  const pending=new Map();let imageTransfer=null;
  function send(action, parameters={}){const id=api.send('model.'+action,parameters);if(id)pending.set(id,action);}
  function open(number){if(dirty&&!confirm('当前草稿未保存，是否切换图片？'))return;send('sample',{dataset:$('model-dataset').value,number});}
  function draw(){const c=$('model-canvas'),ctx=c.getContext('2d');ctx.clearRect(0,0,c.width,c.height);if(picture?.complete&&picture.naturalWidth)ctx.drawImage(picture,0,0);
    for(const [key,color] of [['left_xy','#63b4ff'],['right_xy','#65e296']]){const points=[...draft[key]].sort((a,b)=>a[1]-b[1]);ctx.strokeStyle=color;ctx.fillStyle=color;ctx.lineWidth=2;ctx.beginPath();points.forEach((p,i)=>i?ctx.lineTo(...p):ctx.moveTo(...p));ctx.stroke();for(const p of points){ctx.beginPath();ctx.arc(...p,3,0,7);ctx.fill();}}
  }
  function receive(packet){const p=packet.payload;if(p.models)state=p.models;
    if(!p.action?.startsWith('model.')||!pending.has(p.request_id))return;
    if(['completed','failed'].includes(p.status))pending.delete(p.request_id);
    if(p.status==='failed'){message(p.error||'操作失败');return;}if(p.status!=='completed')return;
    const r=p.model_result||{};message('操作完成');
    if(p.action==='model.list'){
      activeSha=r.configured_model_sha256;$('model-current').textContent='当前配置模型 SHA256：'+(activeSha||'未配置');
      const selected=$('model-dataset').value;$('model-dataset').replaceChildren();for(const d of r.datasets||[]){const o=new Option(`${d.id} · ${d.labelled}/${d.count} 已标注${d.synthetic?' · 合成':''}`,d.id);$('model-dataset').add(o);}if([...$('model-dataset').options].some(o=>o.value===selected))$('model-dataset').value=selected;
      $('model-job').replaceChildren();for(const j of r.jobs||[]){const o=new Option(`${j.id} · ${j.status} · ${j.eligible?'可替换':(j.blocking_reasons||[j.error||'尚未合格']).join(', ')}`,j.id);o.dataset.eligible=String(!!j.eligible);$('model-job').add(o);}
    }
    if(p.action==='model.sample'){
      if(r.dataset!==$('model-dataset').value)return;
      if(r.part===0)imageTransfer={dataset:r.dataset,number:r.number,hash:r.raw_sha256,chunks:[]};
      if(!imageTransfer||imageTransfer.dataset!==r.dataset||imageTransfer.number!==r.number||imageTransfer.hash!==r.raw_sha256||imageTransfer.chunks.length!==r.part){message('图片传输已变化，请重新打开');return;}
      imageTransfer.chunks.push(r.image_chunk);
      if(r.part+1<r.image_parts){send('sample',{dataset:r.dataset,number:r.number,part:r.part+1,raw_sha256:r.raw_sha256,source_sha256:r.source_sha256});return;}
      r.image='data:image/png;base64,'+imageTransfer.chunks.join('');imageTransfer=null;
      sample=r;dirty=false;draft=structuredClone(r.label?.annotation||{left_xy:[],right_xy:[]});
      $('model-negative').checked=!!draft.no_seam;$('model-author').value=draft.author||$('model-author').value;
      $('model-group').value=r.label?.group||'';$('model-split').value=r.label?.split||'train';
      $('model-position').textContent=`${r.number+1}/${r.count} · 左 ${draft.left_xy.length} / 右 ${draft.right_xy.length} 点`;
      const c=$('model-canvas');c.width=r.width;c.height=r.height;picture=new Image();const g=++generation;picture.onload=()=>{if(g===generation)draw();};picture.src=r.image;
    }
    if(p.action==='model.label'){if(sample)sample.revision=r.revision;dirty=false;message('人工标注已保存（原图未修改）');}
    if(['model.activate','model.rollback'].includes(p.action)){activeSha=r.model_sha256;message('已配置，下次人工启动视觉时生效；未启动硬件');send('list');}
  }
  function render(connected){if(!api)return;const busy=state.busy||['list','sample','label','train','cancel','activate','rollback'].some(a=>api.inFlight('model.'+a));
    const gate=api.gate('model.list');
    const reason=!connected?'连接断开，连接后可刷新数据与任务':!gate.allowed?
      (state.enabled===false?'板端尚未启用数据与模型服务，请启用后重启服务':gate.reason||'板端尚未提供数据与模型操作'):
      busy?'正在处理数据与模型操作，请稍候':'';
    $('model-availability').textContent=reason;
    $('model-refresh').title=reason;
    for(const b of document.querySelectorAll('[data-model-action]'))b.disabled=!connected||!api.gate('model.'+b.dataset.modelAction).allowed||busy;
    $('model-open').disabled ||= !$('model-dataset').value;
    $('model-prev').disabled ||= !sample||sample.number===0;$('model-next').disabled ||= !sample||sample.number>=sample.count-1;
    $('model-save').disabled ||= !sample;$('model-cancel').disabled ||= !state.running;
    $('model-train').disabled ||= !!state.running||!$('model-dataset').value;
    $('model-activate').disabled ||= !!state.running||$('model-job').selectedOptions[0]?.dataset.eligible!=='true';
    $('model-rollback').disabled ||= !!state.running||!state.active?.previous;
    $('model-job-status').textContent=JSON.stringify({job:state.job_id,...state.job,progress:state.progress});
  }
  function init(options){api=options;$('model-refresh').onclick=()=>send('list');$('model-open').onclick=()=>open(0);
    $('model-prev').onclick=()=>open(sample.number-1);$('model-next').onclick=()=>open(sample.number+1);
    $('model-dataset').onchange=()=>{sample=null;picture=null;generation++;draft={left_xy:[],right_xy:[]};dirty=false;draw();};
    $('model-canvas').onclick=e=>{if(!sample||$('model-negative').checked||api.inFlight('model.label')||api.inFlight('model.sample'))return;const c=e.currentTarget,b=c.getBoundingClientRect(),x=(e.clientX-b.left)*c.width/b.width,y=(e.clientY-b.top)*c.height/b.height;if(x<0||y<0||x>=c.width||y>=c.height)return;draft[$('model-side').value].push([x,y]);dirty=true;draw();};
    $('model-undo').onclick=()=>{draft[$('model-side').value].pop();dirty=true;draw();};$('model-clear').onclick=()=>{draft={left_xy:[],right_xy:[]};dirty=true;draw();};
    for(const id of ['model-negative','model-author','model-group','model-split'])$(id).onchange=()=>dirty=true;
    $('model-save').onclick=()=>{const negative=$('model-negative').checked;send('label',{dataset:sample.dataset,number:sample.number,source_sha256:sample.source_sha256,raw_sha256:sample.raw_sha256,revision:sample.revision,group:$('model-group').value,split:$('model-split').value,
      annotation:{status:'approved',origin:'human',author:$('model-author').value,created_at:new Date().toISOString(),no_seam:negative,left_xy:negative?[]:[...draft.left_xy].sort((a,b)=>a[1]-b[1]),right_xy:negative?[]:[...draft.right_xy].sort((a,b)=>a[1]-b[1]),interpolation:'linear_in_original_y'}});};
    $('model-train').onclick=()=>send('train',{dataset:$('model-dataset').value,epochs:Number($('model-epochs').value)});
    $('model-cancel').onclick=()=>send('cancel',{job_id:state.job_id});
    $('model-activate').onclick=()=>{if(confirm('将所选合格模型设为下次视觉启动版本，并保存当前模型用于回退？'))send('activate',{job_id:$('model-job').value,expected_active_sha256:activeSha});};
    $('model-rollback').onclick=()=>{if(confirm('回退到保存的上一模型，下次人工启动视觉时生效？'))send('rollback',{expected_active_sha256:activeSha});};
  }
  function reset(){imageTransfer=null;pending.clear();state={};sample=null;activeSha=null;generation++;picture=null;draft={left_xy:[],right_xy:[]};dirty=false;draw();}
  return {init,receive,render,reset};
})();
