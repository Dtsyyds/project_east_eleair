"""Synthetic depth uses ray/plane intersections at the specified physical heights."""
from pathlib import Path

import numpy as np
import pytest
import yaml

from d405_seam_tracking.contracts import Calibration
from d405_seam_tracking.micro_obstacle import DEPTH_TOPIC, DepthObserver, Geometry

FIXTURE = Path(__file__).parent / 'fixtures/micro_obstacle.yaml'
CONFIG = yaml.safe_load(FIXTURE.read_text())
K = [200., 0., 80., 0., 200., 64., 0., 0., 1.]
CAL = Calibration(161, 129, K, [], 'none', CONFIG['depth_frame'], 'rectified_depth_camera_info.P')
STAMP = 10_000_000_000


def plate(case):
    v, u = np.indices((CAL.height, CAL.width))
    depth = np.full(v.shape, 100, dtype=np.uint16)
    # Trace the first intersection of each ray with each fixture top face.
    def top(height, mask):
        z = 100-height
        x = 25 - (v-K[5])*z/K[4]
        y = -(u-K[2])*z/K[0]
        depth[mask(x, y)] = z

    if case in ('seam', 'on_seam'):
        top(1, lambda x, y: abs(y) <= 2)
    if case == 'lap':
        top(1, lambda x, y: y > 1)
    if case == 'transverse_step':
        top(2, lambda x, y: x > 25)
    bumps = {'h1': (1, 23, 5), 'h2': (2, 23, 5), 'h3': (3, 23, 5),
             'outside': (3, 23, 18), 'far': (2, 43, 5), 'on_seam': (3, 23, 0),
             'broad': (2, 23, 5), 'tiny': (1, 25, 0), 'subpixel': (1, 24.75, .25)}
    if case in bumps:
        height, forward, lateral = bumps[case]
        dx = 8 if case == 'broad' else .03 if case in ('tiny','subpixel') else 2
        dy = .03 if case in ('tiny','subpixel') else 1.5
        top(height, lambda x, y: (abs(x-forward) <= dx) & (abs(y-lateral) <= dy))
    if case == 'biased_patch':
        # Ground truth is a flat plate. Simulate a coherent -1 mm depth return error.
        depth[65:73, 67:74] -= 1
    if case == 'missing':
        depth[:] = 0
    if case == 'hole':
        depth[60:70, 75:85] = 0
    return depth


def observation(case='flat', config=CONFIG, stamp=STAMP, scale=.001, calibration=CAL, now=STAMP):
    obj = DepthObserver(config, fixture=True)
    out = obj.record('analytic_fixture', DEPTH_TOPIC, CAL.frame_id, stamp)
    return obj.observe(out, plate(case), scale, calibration, now)


@pytest.mark.parametrize('case,state,height', [
    ('flat','clear',None), ('seam','clear',None), ('lap','clear',None),
    ('h1','obstacle',1), ('h2','obstacle',2), ('h3','obstacle',3),
    ('on_seam','obstacle',2), ('outside','clear',None), ('far','obstacle',2),
    ('hole','unknown',None), ('missing','unknown',None), ('broad','unknown',None),
    ('tiny','unknown',None), ('subpixel','clear',None), ('biased_patch','obstacle',1), ('transverse_step','unknown',None)])
def test_metric_result(case, state, height):
    out = observation(case)
    assert out['state'] == state, out
    assert out['stop_requested'] == (height is not None and case != 'far')
    if height is not None:
        assert out['candidates'][0]['height_mm'] == pytest.approx(height, abs=.05)


@pytest.mark.parametrize('changes', [dict(depth_to_probe_rotation=np.zeros((3,3)).tolist()),
    dict(depth_to_probe_translation_mm=None), dict(half_width_mm=-1), dict(stop_distance_mm=60),
    dict(camera_working_distance_mm=[120,80]), dict(provenance='unmeasured'),
    dict(source_clock='device'), dict(expected_intrinsics_sha256='0'*64), dict(depth_frame='color'), dict(half_width_mm=500), dict(depth_to_probe_rotation=np.diag([1,1,-1]).tolist())])
def test_unknown_for_bad_geometry(changes):
    assert observation(config=dict(CONFIG, **changes))['state'] == 'unknown'


@pytest.mark.parametrize('changes', [dict(scale=None), dict(scale=float('nan')), dict(calibration=None),
                                     dict(now=STAMP+1_000_000_000), dict(stamp=STAMP+1)])
def test_missing_or_stale(changes):
    assert observation(**changes)['state'] == 'unknown'


def test_oblique_camera_rigid_transform_and_depth_scale():
    from dataclasses import replace
    from d405_seam_tracking.contracts import rays
    angle = np.deg2rad(9)
    co, si = np.cos(angle), np.sin(angle)
    rotate = np.array([[co,0,si],[0,1,0],[-si,0,co]]) @ np.array(CONFIG['depth_to_probe_rotation'])
    cal = replace(CAL, width=301, height=241, k=[200.,0.,150.,0.,200.,120.,0.,0.,1.])
    config = dict(CONFIG, depth_to_probe_rotation=rotate.tolist(), expected_intrinsics_sha256=cal.fingerprint)
    v, u = np.indices((cal.height, cal.width))
    directions = rays(cal, np.stack((u,v),axis=-1)).reshape(*u.shape,3) @ rotate.T
    t = np.array(config['depth_to_probe_translation_mm'])
    def intersection(height):
        z = (height - config['probe_clearance_mm'] - t[2]) / directions[...,2]
        return z, t + directions*z[...,None]
    z, _ = intersection(0)
    top, pos = intersection(2)
    mask = (abs(pos[...,0]-23)<=2) & (abs(pos[...,1]-5)<=1.5)
    z[mask] = top[mask]
    obs = DepthObserver(config,fixture=True)
    result = obs.observe(obs.record('oblique',DEPTH_TOPIC,cal.frame_id,STAMP),
                         np.rint(z*10).astype(np.uint16),.0001,cal,STAMP)
    assert result['stop_requested'], result
    point = result['candidates'][0]
    assert point['height_mm'] == pytest.approx(2, abs=.12)
    assert point['position_probe_mm'][:2] == pytest.approx([23,5],abs=.7)


def test_fixture_is_never_accepted_as_production_geometry():
    with pytest.raises(ValueError, match='not_accepted'):
        Geometry.read(FIXTURE)
    production = Path(__file__).resolve().parents[2] / 'config/d405/micro_obstacle.yaml'
    with pytest.raises(ValueError, match='not_accepted'):
        Geometry.read(production)
