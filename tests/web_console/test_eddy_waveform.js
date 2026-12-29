// node tests/web_console/test_eddy_waveform.js  (Node 20+)
"use strict";
const assert = require("node:assert/strict");
const {deflateSync} = require("node:zlib");
const S = require("../../apps/web_console_chassis_tracking/eddy_signal.js");

function envelope(ticks) {
  const buf = Buffer.alloc(ticks.length * 680);
  const groups = ticks.length*20;
  ticks.forEach((tick,k) => {
    buf.writeBigUInt64LE(BigInt(tick),k*40);
    for (let ch=0;ch<16;ch++) {
      const base = ticks.length*40 + ch*groups*2 + k*20;
      const samples = Array(20).fill(900);
      if (ch===0) { samples[3]=3199; samples[7]=-2345; }
      if (ch===9) { samples[4]=1200; samples[8]=1801; }
      if (ch===10) samples[5]=1200;
      if (ch===15) samples[6]=-100;
      for (const [i,v] of samples.entries()) {
        buf[base+i]=v&255;
        buf[base+groups+i]=(v>>8)&255;
      }
      buf[k*40+8+2*ch]=samples.indexOf(Math.min(...samples));
      buf[k*40+9+2*ch]=samples.indexOf(Math.max(...samples));
    }
  });
  return {encoding:"eddy-v1-zlib",sample_hz:10000,frames:ticks.length,data:deflateSync(buf).toString("base64")};
}

(async () => {
  assert.equal(S.converted(1200,0),10);
  assert.equal(S.converted(1200,1),60);
  assert.equal(S.converted(2411,6),30);
  assert.equal(S.converted(-2,5),180);
  assert(!S.clipped(1800) && !S.clipped(0) && S.clipped(-1));
  const high = 2**32;
  const packet = envelope([high,high+20,high+60]);
  const frames = await S.decode(packet);
  const view = S.windowOf(frames, high, high+80);
  assert.equal(view.count,60);
  assert.equal(view.gaps,1);
  assert.equal(S.atTick(view,high+50,true),null);
  assert.equal(S.atTick(view,high+4,true)[1],60);
  assert.equal(S.atTick(view,high+6,true)[7],180);
  const line = S.points(view,0,false,1);
  assert.equal(line.min,-2345);
  assert.equal(line.max,3199);
  assert.deepEqual(line.points.map(p=>p?.value ?? null),[3199,-2345,null,3199,-2345]);
  assert.equal(S.points(view,1,true,2).over,true);
  const partial = S.windowOf(frames,high+4,high+10);
  assert.equal(S.points(partial,0,false,1).max,900);
  assert.equal(S.points(partial,0,false,1).min,-2345);
  for (const physical of [false,true]) {
    const rows = (await (await S.csv(view,physical)).text()).trim().split("\r\n").map(s=>s.split(","));
    assert.equal(rows.length,61);
    assert.equal(rows[41][0],"0.0060");  // 20 missing groups must not be filled
    assert.equal(rows[4][1],physical ? "0.00" : "3199");
    assert.equal(rows[6][2],physical ? "10.00" : "900");
    assert.equal(rows[5][5],physical ? "60.00" : "900");
  }
  await assert.rejects(S.decode({...packet,frames:257}));
  await assert.rejects(S.decode({...packet,frames:1}));
  await assert.rejects(S.decode(envelope([22,20])));
  console.log("Eddy signal tests passed");
})().catch(err => { console.error(err); process.exitCode=1; });
