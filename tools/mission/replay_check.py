#!/usr/bin/env python3
"""Current CandidatePipeline output parity and passive mission overhead on saved RGB."""
import argparse
import copy
import json
from pathlib import Path
import resource
import statistics
import sys
import time

from execute import ROOT, prepare, contract, MissionExecutor, file_sha


def semantic(value):
    if isinstance(value,dict):
        return {k: ('<run-epoch>:'+v.split(':',1)[1] if k=='candidate_set_id' and isinstance(v,str) and ':' in v else semantic(v))
                for k,v in value.items() if k!='timing_ms'}
    if isinstance(value,list): return [semantic(v) for v in value]
    return value


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--preview',type=Path,required=True)
    p.add_argument('--run',type=Path,required=True);p.add_argument('--index',type=Path,required=True);a=p.parse_args()
    prepare(a.run,a.preview,'shadow',3600)
    from d405_seam_tracking.candidate_pipeline import CandidatePipeline
    from d405_seam_tracking.contracts import load_config
    from d405_seam_tracking.dataset import load_index,read_sample
    from inspection_runtime.mission_isolation import isolate
    import torch
    root,index=load_index(a.index)
    records=sorted(index['samples'],key=lambda r:r['sample'])
    frames=[read_sample(root,r) for r in records]
    config=load_config(ROOT/'config/d405/round1_a.yaml')
    # Independent instances avoid carrying temporal/recovery state across modes.
    pipelines=[CandidatePipeline(copy.deepcopy(config)) for _ in range(4)]
    owner=MissionExecutor(a.run,contract.load(a.run/'policy.json'))
    owner.handle(dict(action='mission.load',request_id='load',client_id='replay',parameters={}))
    isolation=isolate()
    outputs=[];bench=[];baseline_budget=None
    try:
        for phase,pipeline in enumerate(pipelines):
            enabled=phase>=2
            # Initial model construction set the existing 2 CPU threads.
            # All phases process the same frames, including the first cold frame.
            latencies=[];layer=[];hashes=[];states=[]
            start=time.perf_counter();cpu=time.process_time()
            for i,frame in enumerate(frames):
                tick=time.perf_counter();result=pipeline.process(frame)
                inference_done=time.perf_counter();hashes.append(contract.digest(semantic(result)));states.append(result['state'])
                if enabled:
                    owner.handle(dict(action='mission.tracking',request_id=f'phase{phase}-frame{i}',client_id='replay',parameters={
                        'generation':owner.state['generation'],'result':result}))
                end=time.perf_counter();latencies.append((end-tick)*1000);layer.append((end-inference_done)*1000)
            elapsed=time.perf_counter()-start
            rss=next(int(line.split()[1]) for line in Path('/proc/self/status').read_text().splitlines() if line.startswith('VmRSS:'))
            item=dict(enabled=enabled,phase=phase,frames=len(frames),wall_seconds=elapsed,cpu_seconds=time.process_time()-cpu,
                      throughput_fps=len(frames)/elapsed,rss_kib=rss,peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                      latency_ms=latencies,adapter_and_hash_ms=layer,median_ms=statistics.median(latencies),
                      p95_ms=sorted(latencies)[int(.95*(len(latencies)-1))],queue_depth=1 if enabled else 0,states=states)
            bench.append(item);outputs.append(hashes)
            if phase==1:
                # Fix the comparison allowance BEFORE enabled measurements.
                samples=bench[0]['latency_ms']+bench[1]['latency_ms'];median=statistics.median(samples)
                mad=statistics.median(abs(x-median) for x in samples)
                baseline_budget=dict(baseline_median_ms=median,baseline_mad_ms=mad,
                    allowance_ms=max(.05*median,3*mad),basis='max(5% measured off median, 3x measured off MAD), fixed before enabled passes')
            if phase==2:
                # A second source replay is a separate passive input attempt.
                owner.state.pop('tracking_shadow',None)
        on=statistics.median(bench[2]['latency_ms']+bench[3]['latency_ms'])
        report=dict(task='TANK-MISSION-C',source='saved_real_RGB_resources_only',spatiotemporal_fusion=False,
                    frames=[dict(sample=r['sample'],sha256=r['sha256'],session=r['session']) for r in records],
                    config_sha256=file_sha(ROOT/'config/d405/round1_a.yaml'),model_sha256=config['checkpoint_sha256'],
                    pipeline_source_sha256=file_sha(ROOT/'packages/d405_seam_tracking/src/d405_seam_tracking/candidate_pipeline.py'),
                    executor_source_sha256=file_sha(ROOT/'packages/inspection_runtime/src/inspection_runtime/mission_execution.py'),
                    outputs_equal=all(h==outputs[0] for h in outputs),semantic_output_sha256=outputs,
                    normalization=['timing_ms excluded', 'candidate_set_id UUID epoch normalized; frame suffix and all candidate numeric values retained'],
                    baseline_budget=baseline_budget,enabled_median_ms=on,
                    overhead_within_measured_allowance=on-baseline_budget['baseline_median_ms']<=baseline_budget['allowance_ms'],
                    benchmarks=bench,isolation=isolation,physical_execution=False,
                    limitations=['CPU/RSS include four simultaneously loaded CPU models for identical modes; no production load claim',
                                 'Source sessions are resource tests only; no map/probe pose association',
                                 'No metric quality, target identity or real execution acceptance'])
        contract.save_new(a.run/'replay-result.json',report)
        print(json.dumps({k:report[k] for k in ('outputs_equal','baseline_budget','enabled_median_ms','overhead_within_measured_allowance')},ensure_ascii=False))
        return 0 if report['outputs_equal'] and report['overhead_within_measured_allowance'] else 2
    finally:
        owner.close()
        for pipeline in pipelines:pipeline.close()


if __name__=='__main__':raise SystemExit(main())
