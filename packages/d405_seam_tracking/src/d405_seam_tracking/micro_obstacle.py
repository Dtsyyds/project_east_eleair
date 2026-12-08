"""Metric depth observations in a calibrated, probe-centred swept corridor.

Coordinates in this module are mm. X is travel, Y left, Z away from the plate.
Only the ROS depth conversion takes metres per raw unit.
"""
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
import yaml

from .contracts import project, rays
from .geometry import basis, robust_lstsq


OBS_TOPIC = '/vision/d405_seam/micro_obstacle'
DEPTH_TOPIC = '/d405/camera/depth/image_rect_raw'


class Geometry:
    def __init__(self, config, *, fixture=False):
        if not isinstance(config, dict):
            raise ValueError('invalid_geometry_document')
        self.config = config
        def vector(key, shape):
            value = np.asarray(config[key], dtype=float)
            if value.shape != shape or not np.isfinite(value).all():
                raise ValueError('invalid_' + key)
            return value

        if config.get('provenance') not in (('accepted', 'fixture') if fixture else ('accepted',)):
            raise ValueError('probe_geometry_not_accepted')
        for key in ('version', 'depth_frame', 'probe_frame', 'calibration_id'):
            if not isinstance(config.get(key), str) or not config[key].strip():
                raise ValueError('missing_' + key)
        if config['depth_frame'] == config['probe_frame']:
            raise ValueError('depth_and_probe_frames_identical')
        if config.get('source_clock') != 'ros':
            raise ValueError('source_clock_not_comparable')
        fingerprint = config.get('expected_intrinsics_sha256')
        if not isinstance(fingerprint, str) or len(fingerprint) != 64 or any(ch not in '0123456789abcdef' for ch in fingerprint):
            raise ValueError('missing_depth_profile_identity')
        self.rotation = vector('depth_to_probe_rotation', (3, 3))
        self.translation = vector('depth_to_probe_translation_mm', (3,))
        if not (np.allclose(self.rotation.T @ self.rotation, np.eye(3), atol=1e-6)
                and abs(np.linalg.det(self.rotation) - 1.) < 1e-6):
            raise ValueError('invalid_rigid_rotation')
        self.forward = vector('observe_forward_mm', (2,))
        self.working = vector('camera_working_distance_mm', (2,))
        for key in ('half_width_mm', 'stop_distance_mm', 'height_threshold_mm',
                    'grid_mm', 'reference_band_mm', 'max_candidate_span_mm', 'surface_tolerance_mm',
                    'max_background_relief_mm', 'max_age_ms', 'min_valid_ratio'):
            if type(config.get(key)) not in (float, int) or not np.isfinite(config[key]) or config[key] <= 0:
                raise ValueError('invalid_' + key)
        clearance = config.get('probe_clearance_mm')
        if type(clearance) not in (int, float) or not np.isfinite(clearance) or clearance < 0:
            raise ValueError('invalid_probe_clearance_mm')
        if self.translation[2] <= -clearance:
            raise ValueError('camera_on_wrong_side_of_plate')
        if not (0 <= self.forward[0] < config['stop_distance_mm'] <= self.forward[1]
                and 0 < self.working[0] < self.working[1] and config['min_valid_ratio'] <= 1
                and np.ptp(self.forward) >= 2 * config['grid_mm']
                and config['reference_band_mm'] >= 3 * config['grid_mm']
                and config['half_width_mm'] >= 2 * config['grid_mm']
                and config['max_candidate_span_mm'] >= 2 * config['grid_mm']):
            raise ValueError('invalid_observation_region')
        sample_counts = (np.array([np.ptp(self.forward), 2*config['half_width_mm']])
                         + 2*config['reference_band_mm']) / config['grid_mm'] + 2
        if np.prod(sample_counts) > 200000 or min(sample_counts) < 5:
            raise ValueError('invalid_observation_grid')

    @classmethod
    def read(cls, path, *, fixture=False):
        return cls(yaml.safe_load(Path(path).read_text()), fixture=fixture)


class DepthObserver:
    def __init__(self, config, *, fixture=False):
        self.config = config if isinstance(config, dict) else {}
        self.digest = hashlib.sha256(json.dumps(self.config, sort_keys=True).encode()).hexdigest()
        self.geometry = None
        self.grid = None
        try:
            self.geometry = Geometry(self.config, fixture=fixture)
        except (KeyError, TypeError, ValueError) as exc:
            self.geometry_error = str(exc)

    def record(self, session, topic, frame, stamp):
        c = self.config
        return dict(enabled=True, state='unknown', reason='no_depth', source={
            'session': session, 'topic': topic, 'frame_id': frame, 'stamp_ns': str(stamp)},
            version=c.get('version'), config_sha256=self.digest, probe_frame=c.get('probe_frame'),
            provenance=c.get('provenance'), region={key: c.get(key) for key in (
                'observe_forward_mm', 'half_width_mm', 'stop_distance_mm',
                'camera_working_distance_mm', 'probe_clearance_mm')},
            valid_depth_ratio=None, candidates=[], stop_requested=False,
            evidence='single_depth_frame_local_relief')

    def observe(self, out, depth, scale_m, calibration, now_ns):
        try:
            if self.geometry is None:
                raise ValueError(self.geometry_error)
            stamp = int(out['source']['stamp_ns'])
            if stamp <= 0 or not 0 <= now_ns - stamp <= self.config['max_age_ms'] * 1e6:
                raise ValueError('source_time_invalid_or_expired')
            if scale_m is None or not np.isfinite(scale_m) or scale_m <= 0:
                raise ValueError('missing_depth_scale')
            out['depth_scale_m'] = scale_m
            if depth is None or depth.dtype != np.uint16 or depth.ndim != 2:
                raise ValueError('raw_16uc1_depth_required')
            if calibration is None:
                raise ValueError('missing_depth_intrinsics')
            if (out['source']['frame_id'] != calibration.frame_id or
                    calibration.frame_id != self.config['depth_frame'] or
                    depth.shape != (calibration.height, calibration.width)):
                raise ValueError('depth_profile_mismatch')
            fingerprint = calibration.fingerprint
            out['intrinsics_sha256'] = fingerprint
            if fingerprint != self.config['expected_intrinsics_sha256']:
                raise ValueError('unaccepted_depth_intrinsics')
            if self.grid is None or self.grid[0] != fingerprint:
                self.grid = (fingerprint, self.make_grid(calibration))
            self.measure(out, depth, scale_m, self.grid[1])
        except (ValueError, np.linalg.LinAlgError) as exc:
            out.update(state='unknown', reason=str(exc), stop_requested=False)
        return out

    def make_grid(self, calibration):
        c, g = self.config, self.geometry
        band, pitch, half = c['reference_band_mm'], c['grid_mm'], c['half_width_mm']
        lo, hi = g.forward
        x = np.arange(lo-band, hi+band+pitch*.01, pitch)
        y = np.arange(-half-band, half+band+pitch*.01, pitch)
        xx, yy = np.meshgrid(x, y, indexing='ij')
        probe = np.stack((xx, yy, np.full_like(xx, -c['probe_clearance_mm'])), axis=-1)
        optical = (probe - g.translation) @ g.rotation
        if np.any(optical[..., 2] <= 0):
            raise ValueError('region_behind_camera')
        uv = np.rint(project(calibration, optical)).astype(int).reshape(*xx.shape, 2)
        u, v = uv[..., 0], uv[..., 1]
        if u.min() < 0 or v.min() < 0 or u.max() >= calibration.width or v.max() >= calibration.height:
            raise ValueError('region_or_reference_out_of_view')
        directions = rays(calibration, uv).reshape(*xx.shape, 3) @ g.rotation.T
        return xx, yy, u, v, directions

    def measure(self, out, depth, scale, grid):
        c, g = self.config, self.geometry
        xx, yy, u, v, directions = grid
        lo, hi = g.forward
        half = c['half_width_mm']
        nominal = (xx >= lo) & (xx <= hi) & (abs(yy) <= half)
        z = depth[v, u].astype(float) * (scale * 1000.)
        good = (z >= g.working[0]) & (z <= g.working[1])
        out['valid_depth_ratio'] = float(good[nominal].mean())
        out['region_pixel_bounds_uv'] = [int(u[nominal].min()), int(v[nominal].min()),
                                         int(u[nominal].max()), int(v[nominal].max())]
        if out['valid_depth_ratio'] < c['min_valid_ratio']:
            raise ValueError('insufficient_depth_in_corridor')
        # Use longitudinal reference bands on both sides of the observation.
        # A narrow continuous weld is an outlier in the neighbouring plate fit.
        before, after = xx < lo, xx > hi
        reference = (before | after) & good
        xyz = directions * z[..., None] + g.translation
        x, y, h = np.moveaxis(xyz, -1, 0)
        if reference.sum() < 24:
            raise ValueError('insufficient_reference_depth')
        abc, residual = robust_lstsq(basis(x[reference], y[reference], False), h[reference])
        norm = np.linalg.norm([1., *abc[1:]])
        plane = abc[0] + abc[1]*x + abc[2]*y
        if np.max(abs(plane[nominal & good] + c['probe_clearance_mm'])) > c['surface_tolerance_mm']:
            raise ValueError('plate_outside_calibrated_corridor')
        h = (h - plane) / norm
        threshold = c['height_threshold_mm']
        noise = 1.4826 * np.median(abs(residual - np.median(residual))) / norm
        out.update(surface_noise_mm=float(noise), plane_z_mm=list(abc))

        # Learn the continuous cross-track profile independently at both ends.
        # Subtracting it preserves an additional bump on top of a weld bead.
        profiles = []
        for side in (before, after):
            rows = side[:, 0]
            values = np.ma.array(h[rows], mask=~good[rows])
            profiles.append(np.ma.median(values, axis=0).filled(np.nan))
        a, b = profiles
        lateral = abs(yy[0]) <= half + c['grid_mm']
        if any(np.any((good & side).sum(axis=0)[lateral] < side[:, 0].sum()*.7) for side in (before, after)):
            raise ValueError('incomplete_reference_profile')
        stable = np.isfinite(a+b) & (abs(a-b) < threshold)
        if not stable[lateral].all():
            raise ValueError('reference_disagreement_weld_or_step')
        background = (a+b) / 2
        if np.max(abs(background[lateral])) > c['max_background_relief_mm']:
            raise ValueError('continuous_relief_exceeds_profile')
        excess = h - background
        # A stable lap step contributes deterministic relief to the plane residual.
        reference_errors = excess[reference & np.broadcast_to(stable, reference.shape)]
        profile_noise = 1.4826 * np.median(abs(reference_errors - np.median(reference_errors)))
        out['local_noise_mm'] = float(profile_noise)
        if 3 * profile_noise > threshold:
            raise ValueError('surface_noise_above_height_resolution')
        inside = (x >= lo) & (x <= hi) & (abs(y) <= half)
        raised = good & stable & (excess >= threshold)
        count, labels = cv2.connectedComponents(raised.astype(np.uint8), connectivity=8)
        covered = good & inside & stable
        if not covered.any():
            raise ValueError('no_depth_points_inside_probe_corridor')
        out['max_local_excess_mm'] = float(np.max(excess[covered]))
        ambiguities = set()
        for index in range(1, count):
            component = labels == index
            where = component & inside
            if not where.any():
                continue
            native = np.unique(v[where] * depth.shape[1] + u[where])
            if len(native) < 3:
                ambiguities.add('insufficient_native_support')
                continue
            if max(np.ptp(x[component]), np.ptp(y[component])) > c['max_candidate_span_mm']:
                ambiguities.add('extended_relief_weld_step_or_object')
                continue
            # Missing neighbours may turn a continuous edge into an apparent compact peak.
            ring = cv2.dilate(component.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
            if not good[ring].all() or (ring[0].any() or ring[-1].any() or ring[:, 0].any() or ring[:, -1].any()):
                ambiguities.add('component_truncated_or_next_to_hole')
                continue
            samples = np.column_stack((x[where], y[where], xyz[..., 2][where]))
            target = np.median(samples, axis=0)
            pos = np.argmin(np.linalg.norm(samples-target, axis=1))
            out['candidates'].append(dict(position_probe_mm=samples[pos].tolist(),
                depth_pixel_uv=[int(u[where][pos]), int(v[where][pos])],
                height_mm=float(np.median(excess[where])), plate_height_mm=float(np.median(h[where])),
                nearest_forward_mm=float(x[where].min()), support_depth_pixels=int(len(native))))
        stop = any(p['nearest_forward_mm'] <= c['stop_distance_mm'] for p in out['candidates'])
        # A valid positive remains actionable despite another uncovered portion.
        if not good[nominal].all():
            ambiguities.add('depth_hole_in_corridor')
        if np.any((excess < -threshold) & covered):
            ambiguities.add('local_depression_or_step')
        out['uncertainties'] = sorted(ambiguities)
        if not stop and ambiguities:
            raise ValueError('+'.join(out['uncertainties']))
        if out['candidates']:
            out.update(state='obstacle', reason='in_stop_distance' if stop else 'beyond_stop_distance',
                       stop_requested=stop)
        else:
            out.update(state='clear', reason='continuous_profile_no_local_peak')
