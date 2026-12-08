(() => {
  const select = document.querySelector('#replay-run');
  const section = document.querySelector('#view-replay');
  if (!section || !select) return;
  const address = new URL(location.href);
  address.port = '8086';
  const api = address.origin;
  const panel = document.createElement('section');
  panel.className = 'panel';
  panel.id = 'bev-assets';
  panel.innerHTML = '<div class="head"><h2>BEV 资产</h2></div><div class="buttons"><label>采集批次 <select id="bev-run"></select></label><button id="bev-native">板端三维重建</button><button id="bev-submit">提交到工作站</button><label><input type="checkbox" id="bev-auto"> 自动导入全部已封口批次</label><button id="bev-check" hidden>检查本终端回看连接</button><button id="bev-review" disabled>回看资产</button></div><p id="bev-progress" aria-live="polite"></p><p id="bev-receipt"></p><p id="bev-link"></p><div id="bev-jobs" class="buttons"></div>';
  select.closest('.panel')?.after(panel);
  if (!panel.isConnected) section.append(panel);
  const nav = document.createElement('button');
  nav.textContent = 'BEV 资产';
  nav.className = 'quiet';
  const replay = document.querySelector('nav button[data-view="replay"]');
  replay?.after(nav);
  nav.onclick = () => { replay.click(); panel.scrollIntoView({block:'center'}); };
  const el = name => panel.querySelector('#bev-' + name);
  let data, busy = false, url = null, checkKey = '', reachable = false, probeTime = 0;
  let windowCheck=null, nonce='', verifiedUntil=0;
  async function request(path, body) {
    const res = await fetch(api + path, body ? {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(body)} : {cache:'no-store'});
    if (!res.ok) throw Error('HTTP ' + res.status);
    return res.json();
  }
  function probe(job) {
    let target;
    if (job?.published && job.state === '已发布' && /^[0-9a-f]{64}$/.test(job.asset_id)) {
      const base = new URL(data.review_origin);
      const result = new URL(job.review_url, base);
      if (result.origin === base.origin && result.pathname === '/vehicle/' && result.searchParams.get('asset') === job.asset_id) target = result;
    }
    const key = target?.href || '';
    if (checkKey !== key) { checkKey = key; reachable = false; probeTime = 0; verifiedUntil=0; nonce=''; }
    url = target;
    el('check').hidden = !target || reachable;
    el('review').disabled = !target || !reachable;
    el('link').textContent = target ? (reachable ? '本终端已连通回看端点' : '已发布，本终端尚未连通回看端点') : '';
    if (!target || Date.now() - probeTime < 15000) return;
    probeTime = Date.now();
    const image = new Image();
    const done = value => {
      if (checkKey !== key) return;
      if (!value && verifiedUntil>Date.now()) return;
      reachable = value;
      el('check').hidden=value;
      el('review').disabled = !value;
      el('link').textContent = value ? '本终端已连通回看端点' : '已发布，本终端尚未连通回看端点';
    };
    image.onload = () => done(true);
    image.onerror = () => done(false);
    image.src = target.origin + '/api/bev/assets/' + job.asset_id + '/coverage.png?probe=' + probeTime;
  }
  let catalogKey = '', jobsKey = '';
  function render() {
    if (!data) return;
    // Use the original replay selector. Keep recording and recovered runs selectable
    // for delivery separately when the recorder limits its own replay catalogue.
    const ids = [...new Set([...select.options].map(o=>o.value).filter(Boolean).concat(Object.keys(data.runs)))].sort().reverse();
    const key = ids.join('|'), picker = el('run');
    if (catalogKey !== key) {
      const previous = picker.value || select.value;
      picker.replaceChildren(...ids.map(id => new Option(id,id)));
      if (ids.includes(previous)) picker.value = previous;
      catalogKey = key;
    }
    const id = picker.value, job = data.jobs.find(j => j.run_id === id);
    const offline = (Date.now()/1000-data.heartbeat)>22;
    el('auto').checked = data.auto;
    el('submit').disabled = busy || !id || !!job?.pending && !job.failure_stage;
    const queue = JSON.stringify(data.jobs.map(j=>[j.run_id,j.state]));
    if (jobsKey !== queue) {
      el('jobs').replaceChildren(...data.jobs.map(j => {
        const b=document.createElement('button');
        b.textContent=j.run_id+' · '+j.state;
        b.onclick=()=>{ picker.value=j.run_id;render(); };
        return b;
      }));
      jobsKey=queue;
    }
    const state = offline && job?.state==='传输中' ? '等待连接（保留传输断点）' : job?.state || data.runs[id] || '请选择历史批次';
    el('progress').textContent = [id, state, offline ? '等待工作站连接' : '', job?.total ? (job.bytes||0)+' / '+job.total+' 字节' : '', job?.stage,job?.message,job?.warning,job?.failure_stage,job?.reason].filter(Boolean).join(' · ');
    el('receipt').textContent = job ? ['传输验收 '+(job.received?'已接收':'待完成'),'工作站任务 '+(job.job_id||'待入队'),'资产 '+(job.published?job.asset_id:'待发布'),job.receipt_reused && '复用同源收件回执',job.digest && 'SHA256 '+job.digest].filter(Boolean).join(' ｜ ') : '';
    probe(job);
  }
  async function refresh(path='/status',payload) {
    if (busy) return;
    busy=true;
    try { data=await request(path,payload); }
    catch(e){ el('progress').textContent='待工作站联调 · 投递服务暂未连通 '+e.message; data=null; url=null; checkKey=''; el('review').disabled=true; el('submit').disabled=true; el('receipt').textContent=''; el('link').textContent=''; }
    finally { busy=false; render(); }
  }
  el('native').onclick=()=>{
    const target=new URL(location.origin);
    target.port='8087';
    const run=el('run').value || select.value;
    if (run) target.searchParams.set('run',run);
    window.open(target.href,'_blank','noopener,noreferrer');
  };
  el('submit').onclick=()=>refresh('/submit',{run:el('run').value});
  el('auto').onchange=e=>refresh('/auto',{enabled:e.target.checked});
  el('check').onclick=()=>{
    const job=data?.jobs.find(j=>j.run_id===el('run').value);
    if (!url || !job?.published) return;
    nonce=Array.from(crypto.getRandomValues(new Uint8Array(16)),x=>x.toString(16).padStart(2,'0')).join('');
    const check=new URL('/vehicle/assets/bev-delivery-check.html',url);
    check.hash=new URLSearchParams({job:job.job_id,asset:job.asset_id,nonce});
    windowCheck=window.open(check.href,'_blank');
    if (!windowCheck) el('link').textContent='请允许本次连接检查打开工作站窗口';
  };
  window.addEventListener('message',e=>{
    const job=data?.jobs.find(j=>j.run_id===el('run').value), m=e.data;
    if (!url || !job?.published || e.origin!==url.origin || e.source!==windowCheck || !nonce ||
        m?.type!=='bev-review-verified' || m.nonce!==nonce || m.asset!==job.asset_id || m.job!==job.job_id) return;
    nonce='';reachable=true;verifiedUntil=Date.now()+60000;render();
  });
  el('review').onclick=()=>{if(url && reachable) window.open(url.href,'_blank','noopener,noreferrer');};
  el('run').addEventListener('change', render);
  select.addEventListener('change', () => { el('run').value=select.value; render(); });
  new MutationObserver(render).observe(select,{childList:true});
  refresh();
  setInterval(refresh,3000);
})();
