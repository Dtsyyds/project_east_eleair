"""Pure shadow adapter for the existing external TrackingCore; no ROS publisher.

The external control-owning package must still implement any future physical
handoff. This adapter only returns a value for offline inspection.
"""
from dataclasses import asdict


class TrackingShadowAdapter:
    def __init__(self, tracking_core):
        if type(tracking_core).__module__ != 'duct_robot_tracking.core':
            raise ValueError('existing_pure_tracking_core_required')
        self.core = tracking_core
        self.generation = None

    def bind_generation(self, generation):
        """Only the owner binds a new attempt; incoming frames cannot re-arm it."""
        self.core.stop('mission_generation_changed')
        self.generation = generation

    def step(self, mission, observation, mono, source_now_ns, authority_reason=''):
        """Use the stable PID unchanged; a mission veto precedes its loss grace."""
        if mission.get('physical_execution') is not False:
            raise ValueError('shadow_only')
        generation = mission.get('generation')
        if not generation or generation != self.generation:
            self.core.stop('stale_mission_generation')
            command = self.core.tick(mono, source_now_ns, safety_reason='stale_mission_generation')
            return dict(mode='shadow', dispatched=False, mission_generation=generation,
                        command=asdict(command), veto='stale_mission_generation')
        accepted = self.core.receive(observation, mono, source_now_ns)
        veto = authority_reason
        if mission.get('status') != 'scanning': veto = 'mission_not_scanning'
        elif not observation.valid: veto = 'mission_current_measurement_invalid'
        elif not accepted: veto = 'mission_observation_rejected'
        if veto:
            self.core.stop(veto)
        elif not self.core.enabled:
            self.core.enable(mono, source_now_ns, safety_reason=authority_reason)
        command = self.core.tick(mono, source_now_ns, safety_reason=veto)
        return dict(mode='shadow', dispatched=False, mission_generation=generation,
                    command=asdict(command), veto=veto)
