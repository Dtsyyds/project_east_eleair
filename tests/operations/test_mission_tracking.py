"""Exercise actual stable control core with mission veto, without its ROS node."""
from dataclasses import fields,replace
from pathlib import Path
import sys

import yaml

CHASSIS=Path('/media/mcap_data/robot_chassis_ros2ctrl')
sys.path.insert(0,str(CHASSIS/'src/duct_robot_tracking'))
from duct_robot_tracking.core import Observation,TrackingConfig,TrackingCore
from inspection_runtime.mission_tracking import TrackingShadowAdapter


def test_stable_config_unchanged_and_mission_loss_veto_before_grace():
    raw=yaml.safe_load((CHASSIS/'src/duct_robot_tracking/config/weld_tracking.yaml').read_text())['/**']['ros__parameters']
    names={f.name for f in fields(TrackingConfig)}
    config=TrackingConfig(**{k:v for k,v in raw.items() if k in names})
    assert config.loss_grace_s==.25
    original=TrackingCore(config);shadow=TrackingShadowAdapter(TrackingCore(config))
    shadow.bind_generation('attempt1')
    stamp=100000000000
    obs=Observation(stamp,1,config.expected_frame_id,True,.1,.02,.95)
    original.receive(obs,0,stamp);assert original.enable(0,stamp)[0]
    a=original.tick(.01,stamp+10000000)
    result=shadow.step(dict(physical_execution=False,status='scanning',generation='attempt1'),obs,0,stamp)
    # First tick is a zero acceleration step; compare the same next control tick.
    b=shadow.core.tick(.01,stamp+10000000)
    assert a.linear==b.linear and a.angular==b.angular
    lost=replace(obs,stamp_ns=stamp+20000000,frame_seq=2,valid=False)
    stopped=shadow.step(dict(physical_execution=False,status='scanning',generation='attempt1'),lost,.02,stamp+20000000)
    assert stopped['command']['linear']==0 and stopped['command']['angular']==0
    assert stopped['veto']=='mission_current_measurement_invalid' and not stopped['dispatched']
    assert config.loss_grace_s==.25


def test_pause_and_external_authority_veto_cannot_be_bypassed():
    config=TrackingConfig();adapter=TrackingShadowAdapter(TrackingCore(config));stamp=1000000000
    adapter.bind_generation('g')
    obs=Observation(stamp,1,config.expected_frame_id,True,0,0,.95)
    result=adapter.step(dict(physical_execution=False,status='paused',generation='g'),obs,0,stamp)
    assert result['command']['linear']==0 and not adapter.core.enabled
    adapter.bind_generation('g2')
    result=adapter.step(dict(physical_execution=False,status='scanning',generation='g2'),replace(obs,frame_seq=2,stamp_ns=stamp+1),.01,stamp+1,'manual_owner')
    assert result['command']['linear']==0 and not adapter.core.enabled
    result=adapter.step(dict(physical_execution=False,status='scanning',generation='g'),replace(obs,frame_seq=3,stamp_ns=stamp+2),.02,stamp+2)
    assert result['veto']=='stale_mission_generation' and not adapter.core.enabled
