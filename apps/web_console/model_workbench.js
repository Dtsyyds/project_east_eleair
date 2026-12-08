/* Dataset/model actions share the existing request-correlated operations channel. */
'use strict';
window.ModelWorkbench = (() => {
  const $ = id => document.getElementById(id);
  let api, state={}, sample=null, picture=null, draft={left_xy:[],right_xy:[]}, dirty=false, activeSha=null, generation=0;
  function message(text){$('model-message').textContent=text;}
  const pending=new Map();let imageTransfer=null;
  function send(action, parameters={}){const id=api.send('model.'+action,parameters);if(id)pending.set(id,action);}
  const errors={
    held_out_positive_and_negative_samples_required:'测试集需同时包含有焊缝和无焊缝样本',
    covered_fraction_regressed_or_missing:'覆盖率下降或缺少覆盖率数据',
    center_row_recall_regressed_or_empty:'5px 中心召回率下降、为零或缺少数据',
    both_boundaries_row_recall_regressed_or_empty:'5px 双边界召回率下降、为零或缺少数据',
    center_error_regressed_or_missing:'中心误差增大或缺少误差数据',
    negative_false_positive_regressed_or_missing:'负样本误报率升高或缺少数据',
    candidate_not_eligible:'候选模型尚不能替换，请刷新任务并检查评估状态。',
    active_model_changed_retrain_or_revalidate:'当前模型已变化，请基于当前模型重新训练或验证。',
    candidate_changed:'候选配置或权重校验失败，请重新训练。',
    active_model_changed_refresh:'当前模型已变化，请刷新后重新选择。',
    invalid_model_name:'模型名称最多 80 个可打印字符。',
    invalid_dataset_id:'请刷新数据与任务，然后选择有效的数据集。',
    invalid_scene_group:'请输入物理样件/场景组（1 至 96 个可打印字符）。',
    annotation_author_required:'请输入标注人。',
    six_points_per_boundary_required:'请在左右边界各标注至少 6 个点。',
    annotate_all_samples_first:'请先保存此数据集的每张图片，再开始训练。',
    labels_stale_or_missing:'未找到与当前数据集匹配的已保存标注，请刷新并核对已标注张数。',
    three_distinct_samples_required:'随机划分至少需要 3 个不同的原始样本。',
    train_val_test_groups_required:'训练未启动。当前服务仍要求手动划分数据，请重启上位机服务以加载随机划分。已保存的标注可直接沿用。',
    capture_segment_leaks_across_splits:'同一物理样件/场景组的图片必须选择同一种用途。'
  };
  function datasetText(d){return `${d.id} · ${d.labelled}/${d.count} 已标注${d.synthetic?' · 合成':''}`;}
  const statuses={queued:'排队中',running:'训练或评估中',completed:'评估完成',failed:'失败',cancelled:'已停止',interrupted:'已中断'};
  const jobNames=new Map();
  let datasets=[];
  const savedGroups=new Map();
  function open(number){if(dirty&&!confirm('当前草稿未保存，是否切换图片？'))return;send('sample',{dataset:$('model-dataset').value,number});}
  function draw(){const c=$('model-canvas'),ctx=c.getContext('2d');ctx.clearRect(0,0,c.width,c.height);if(picture?.complete&&picture.naturalWidth)ctx.drawImage(picture,0,0);
    for(const [key,color] of [['left_xy','#63b4ff'],['right_xy','#65e296']]){const points=[...draft[key]].sort((a,b)=>a[1]-b[1]);ctx.strokeStyle=color;ctx.fillStyle=color;ctx.lineWidth=2;ctx.beginPath();points.forEach((p,i)=>i?ctx.lineTo(...p):ctx.moveTo(...p));ctx.stroke();for(const p of points){ctx.beginPath();ctx.arc(...p,3,0,7);ctx.fill();}}
  }
  function receive(packet){const p=packet.payload;if(p.models)state=p.models;
    if(!p.action?.startsWith('model.')||!pending.has(p.request_id))return;
    if(['completed','failed'].includes(p.status))pending.delete(p.request_id);
    if(p.status==='failed'){message((p.action==='model.label'?'标注未保存。':'')+(errors[p.error]||p.error||'操作失败'));return;}if(p.status!=='completed')return;
    const r=p.model_result||{};message('操作完成');
    if(p.action==='model.train'){
      if(r.display_name)jobNames.set(r.job_id,r.display_name);
      message('已创建离线训练任务 '+(r.display_name||r.job_id.slice(0,8))+'，进度见训练任务状态。');
    }
    if(p.action==='model.list'){
      activeSha=r.configured_model_sha256;$('model-current').textContent='下次启动模型：'+(r.configured_model_name||'D405 焊缝模型')+(activeSha?' · '+activeSha.slice(0,8):'');$('model-current').title=activeSha||'';
      const selected=$('model-dataset').value;$('model-dataset').replaceChildren();datasets=r.datasets||[];for(const d of datasets){const o=new Option(datasetText(d),d.id);$('model-dataset').add(o);}if([...$('model-dataset').options].some(o=>o.value===selected))$('model-dataset').value=selected;
      const selectedJob=$('model-job').value;
      $('model-job').replaceChildren();
      for(const j of r.jobs||[]){
        if(j.display_name)jobNames.set(j.id,j.display_name);
        const reasons=(j.blocking_reasons||[j.error]).filter(Boolean).map(key=>errors[key]||key);
        const label=[j.display_name||'D405 焊缝模型',j.id.slice(0,8),statuses[j.status]||j.status,j.eligible?'可替换':reasons.join('、')].filter(Boolean).join(' · ');
        const option=new Option(label,j.id);
        option.dataset.eligible=String(!!j.eligible);
        option.dataset.selectable=String(j.status==='completed'&&(j.eligible===true||(j.eligible===false&&r.supports_quality_override===true)));
        $('model-job').add(option);
        if(j.id===selectedJob)option.selected=true;
      }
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
      if(r.group||r.label?.group)savedGroups.set(r.source_sha256,r.group||r.label.group);
      $('model-group').value=savedGroups.get(r.source_sha256)||'';
      $('model-position').textContent=`${r.number+1}/${r.count} · 左 ${draft.left_xy.length} / 右 ${draft.right_xy.length} 点`;
      const c=$('model-canvas');c.width=r.width;c.height=r.height;picture=new Image();const g=++generation;picture.onload=()=>{if(g===generation)draw();};picture.src=r.image;
    }
    if(p.action==='model.label'){if(!sample)return;
      sample.revision=r.revision;dirty=false;
      savedGroups.set(sample.source_sha256,$('model-group').value.trim());
      const dataset=datasets.find(d=>d.id===sample.dataset);
      if(dataset){
        dataset.labelled=Number.isInteger(r.labelled)?r.labelled:dataset.labelled+(sample.label?0:1);
        $('model-dataset').selectedOptions[0].textContent=datasetText(dataset);
      }
      sample.label={group:$('model-group').value.trim()};
      message('人工标注已保存 · 第 '+(sample.number+1)+' 张');}
    if(['model.activate','model.rollback'].includes(p.action)){activeSha=r.model_sha256;message('已配置，下次人工启动视觉时生效；未启动硬件');send('list');}
  }
  function render(connected){if(!api)return;const busy=state.busy||['list','sample','label','train','cancel','activate','rollback'].some(a=>api.inFlight('model.'+a));
    const gate=api.gate('model.list');
    const reason=!connected?'连接断开，连接后可刷新数据与任务':!gate.allowed?
      (state.enabled===false?'板端尚未启用数据与模型服务，请启用后重启服务':gate.reason||'板端尚未提供数据与模型操作'):
      busy?'正在处理数据与模型操作，请稍候':'';
    $('model-availability').textContent=reason;
    $('model-dataset').disabled=busy;
    for(const id of ['model-negative','model-author','model-group','model-undo','model-clear'])
      $(id).disabled=api.inFlight('model.label')||api.inFlight('model.sample');
    $('model-refresh').title=reason;
    for(const b of document.querySelectorAll('[data-model-action]'))b.disabled=!connected||!api.gate('model.'+b.dataset.modelAction).allowed||busy;
    $('model-open').disabled ||= !$('model-dataset').value;
    $('model-prev').disabled ||= !sample||sample.number===0;$('model-next').disabled ||= !sample||sample.number>=sample.count-1;
    $('model-save').disabled ||= !sample;$('model-cancel').disabled ||= !state.running;
    $('model-train').disabled ||= !!state.running||!$('model-dataset').value;
    $('model-activate').disabled ||= !!state.running||$('model-job').selectedOptions[0]?.dataset.selectable!=='true';
    $('model-rollback').disabled ||= !!state.running||!state.active?.previous;
    const job=state.job||{}, progress=state.progress||{};
    const details=[jobNames.get(state.job_id)||state.job_id?.slice(0,8),statuses[job.status]||job.status,
      job.phase==='held_out_evaluation'?'正在测试集上评估':'',progress.epoch?'第 '+progress.epoch+' 轮':'',
      ...['train_loss','val_loss'].filter(k=>Number.isFinite(progress[k])).map(k=>(k==='train_loss'?'训练损失 ':'验证损失 ')+progress[k].toFixed(4)),
      ...(job.blocking_reasons||[]).map(key=>errors[key]||key),job.error];
    $('model-job-status').textContent=details.filter(Boolean).join(' · ');
  }
  function init(options){api=options;$('model-refresh').onclick=()=>send('list');$('model-open').onclick=()=>open(0);
    $('model-prev').onclick=()=>open(sample.number-1);$('model-next').onclick=()=>open(sample.number+1);
    $('model-dataset').onchange=()=>{sample=null;picture=null;generation++;draft={left_xy:[],right_xy:[]};dirty=false;draw();};
    $('model-canvas').onclick=e=>{if(!sample||$('model-negative').checked||api.inFlight('model.label')||api.inFlight('model.sample'))return;const c=e.currentTarget,b=c.getBoundingClientRect(),x=(e.clientX-b.left)*c.width/b.width,y=(e.clientY-b.top)*c.height/b.height;if(x<0||y<0||x>=c.width||y>=c.height)return;draft[$('model-side').value].push([x,y]);dirty=true;draw();};
    $('model-undo').onclick=()=>{draft[$('model-side').value].pop();dirty=true;draw();};$('model-clear').onclick=()=>{draft={left_xy:[],right_xy:[]};dirty=true;draw();};
    for(const id of ['model-negative','model-author','model-group'])$(id).onchange=()=>dirty=true;
    $('model-save').onclick=()=>{const group=$('model-group').value.trim();
      if(!group){message(errors.invalid_scene_group);$('model-group').focus();return;}
      if(!$('model-author').value.trim()){message(errors.annotation_author_required);$('model-author').focus();return;}
      // Older services require a per-image split and omit the dataset group in sample replies.
      const legacyFields=Object.hasOwn(sample,'group')?{}:{split:'train'};
      const negative=$('model-negative').checked;send('label',{dataset:sample.dataset,number:sample.number,source_sha256:sample.source_sha256,raw_sha256:sample.raw_sha256,revision:sample.revision,group,...legacyFields,
      annotation:{status:'approved',origin:'human',author:$('model-author').value,created_at:new Date().toISOString(),no_seam:negative,left_xy:negative?[]:[...draft.left_xy].sort((a,b)=>a[1]-b[1]),right_xy:negative?[]:[...draft.right_xy].sort((a,b)=>a[1]-b[1]),interpolation:'linear_in_original_y'}});};
    $('model-train').onclick=()=>{
      const dataset=$('model-dataset').value;
      if(!datasets.some(d=>d.id===dataset)){message(errors.invalid_dataset_id);return;}
      if(dirty){message('请先保存当前图片的人工标注，再开始训练。');return;}
      send('train',{dataset,display_name:$('model-name').value.trim(),split_group:'sha256',epochs:Number($('model-epochs').value)});
    };
    $('model-cancel').onclick=()=>send('cancel',{job_id:state.job_id});
    $('model-activate').onclick=()=>{
      const option=$('model-job').selectedOptions[0];
      if(option?.dataset.selectable!=='true')return;
      const override=option.dataset.eligible!=='true';
      const prompt=override?'此模型未通过离线质量评估。仍要替换吗？':'将此模型设为下次视觉启动版本？';
      if(confirm([option.text,prompt,'当前模型将保存用于回退。'].join('\n')))
        send('activate',{job_id:option.value,expected_active_sha256:activeSha,confirm_quality_override:override});
    };
    $('model-rollback').onclick=()=>{if(confirm('回退到保存的上一模型，下次人工启动视觉时生效？'))send('rollback',{expected_active_sha256:activeSha});};
  }
  function reset(){jobNames.clear();imageTransfer=null;pending.clear();state={};sample=null;activeSha=null;generation++;picture=null;draft={left_xy:[],right_xy:[]};dirty=false;draw();}
  return {init,receive,render,reset};
})();
