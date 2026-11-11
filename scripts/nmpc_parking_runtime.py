"""Parking runner integration and append-only common-NMPC diagnostics."""

import hashlib
import json
import math
import os
from pathlib import Path
import time

from nmpc_parking_log import ParkingEvidence
from nmpc_parking_validation import source_files
import numpy as np
from project_support.nmpc.config import load_config
from project_support.nmpc.context_runtime import ContextRuntime
from project_support.nmpc.model import tracking_errors
from project_support.nmpc.parking import ParkingActuatorMap, ParkingNMPC
from project_support.nmpc.parking_coordinates import actor_predictions
from project_support.nmpc.solver import KinematicNMPC
import yaml


class ParkingRuntime:
    """One serial solver; the caller retains the existing supervisor and writer."""

    def __init__(self, root, folder, mode, reference, max_wheel_angle, front_track, planner):
        config, weights, _ = load_config(
            root / 'configs/nmpc_shadow.yaml', root / 'configs/carla.yaml'
        )
        solver = KinematicNMPC(config, weights)
        self.context_runtime = ContextRuntime(
            root, folder, solver, os.environ.get('NMPC_WEIGHT_MODE', 'fixed'),
            os.environ.get('NMPC_ADAPTIVE_SHADOW', '0') == '1')
        self.consumer = ParkingNMPC(solver, reference, mode, to_axle=planner.axle,
                                    context_runtime=self.context_runtime)
        self.planner = planner
        self.mode, self.folder = mode, folder
        self.segment = 0
        self.last_solve = -math.inf
        self.last_state_wall = None
        self.rows = []
        self.log = ParkingEvidence(folder, 'parking_control.csv', 'parking_predictions.jsonl')
        self.failure = None
        self.actual_publications = 0
        self.command_created_wall = None
        self.command_input = None
        sources = source_files(root)
        source_dir = folder / 'nmpc_source'
        source_dir.mkdir()
        for path in sources:
            target = source_dir / path.relative_to(root)
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(path.read_bytes())
        (folder / 'nmpc_source_sha256.json').write_text(
            json.dumps(
                {
                    str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest()
                    for p in sources
                },
                indent=2,
            )
        )
        self.actuator = None
        (folder / 'nmpc_actuator_geometry.yaml').write_text(
            yaml.safe_dump(
                {
                    'wheelbase': config.wheelbase,
                    'measured_front_track': front_track,
                    'measured_max_wheel_angle': max_wheel_angle,
                    'steering_input': 'bicycle_equivalent',
                    'normalized_output': 'inner_ackermann_wheel_angle / max_wheel_angle',
                    'model_reference_point': 'rear_axle',
                    'public_reference_point': 'actor_origin',
                    'rear_offset_m': planner.vehicle.rear_offset,
                    'geometry_source': 'live measured Vehicle geometry / HybridAStar.axle',
                    'inverse_geometry_source': 'HybridAStar.origin',
                }
            )
        )
        if mode == 'nmpc_parking_active':
            maps = Path(
                '/home/kjy/autoware/install/autoware_carla_interface/share/'
                'autoware_carla_interface'
            )
            self.actuator = ParkingActuatorMap(
                maps / 'accel_map.csv',
                maps / 'brake_map.csv',
                max_wheel_angle,
                config.wheelbase,
                front_track,
            )

    def update(
        self,
        *,
        state,
        previous_input,
        actual_gear,
        follower,
        supervisor_command,
        previous_phase,
        previous_segment,
        sim_time,
        state_wall,
        owned,
        tire_angles,
        applied_command_input,
        measured_planar_rates,
    ):
        self.log.check()
        wall = time.monotonic()
        released = (
            previous_phase == follower.phase == 'FOLLOW' and previous_segment == follower.segment
        )
        if released:
            self.segment = follower.segment
        phase = follower.phase if released else 'SUPERVISOR_HOLD'
        command = list(supervisor_command)
        self.command_created_wall = wall
        self.command_input = None
        if self.actuator:
            solver_previous = (
                applied_command_input
                if applied_command_input is not None
                else (0.0, previous_input[1])
            )
            previous_source = (
                'published_nmpc_command'
                if applied_command_input is not None
                else 'stopped_initialization_and_measured_steering'
            )
        else:
            solver_previous, previous_source = previous_input, 'measured_shadow_input'
        transition = self.consumer.identity != (self.segment, actual_gear, phase, owned)
        if transition:
            self.consumer.invalidate('PARKING_SUPERVISOR_TRANSITION')
        proposal = self.consumer.proposal
        wall_refresh = (
            proposal is not None and wall - proposal.wall >= self.consumer.solver.config.dt
        )
        # CARLA simulation time can advance less than wall time. Recompute from
        # this fresh state instead of reusing an aging command between sim ticks.
        # The independent .15 s lease still expires/latches faults unchanged.
        if sim_time - self.last_solve >= 0.099 or transition or wall_refresh:
            self.last_solve = sim_time
            try:
                result, horizon, projection = self.consumer.solve(
                    state,
                    solver_previous,
                    segment_id=self.segment,
                    actual_gear=actual_gear,
                    phase=phase,
                    owned=owned,
                    sim_time=sim_time,
                    wall_time=wall,
                    state_age=wall - state_wall,
                    reference_age=wall - state_wall,
                )
                ref = horizon.points[0]
                end = self.consumer.reference.segments[self.segment][-1]
                goal = self.consumer.reference.final_goal
                e = tracking_errors(state, horizon.states[0])
                solver_state = self.consumer.last_model_state
                solver_horizon = self.consumer.last_model_horizon
                vx, vy, yaw_rate = measured_planar_rates
                actor_lateral = -math.sin(state[2]) * vx + math.cos(state[2]) * vy
                row = {
                    'sim_time': sim_time,
                    'wall_time': wall,
                    'phase': phase,
                    'segment_id': self.segment,
                    'supervisor_segment': follower.segment,
                    'direction': ref.direction,
                    'gear': actual_gear,
                    'gear_state': follower.phase,
                    'x': state[0],
                    'y': state[1],
                    'yaw': state[2],
                    'v': state[3],
                    'state_reference_point': 'actor_origin',
                    'reference_point': 'actor_origin',
                    'error_reference_point': 'actor_origin',
                    'model_reference_point': 'rear_axle',
                    'rear_offset_m': self.planner.vehicle.rear_offset,
                    'model_x': solver_state[0],
                    'model_y': solver_state[1],
                    'model_reference_x': solver_horizon.states[0, 0],
                    'model_reference_y': solver_horizon.states[0, 1],
                    'model_e_y': result.initial_errors.lateral,
                    'actor_velocity_x': vx,
                    'actor_velocity_y': vy,
                    'physical_yaw_rate': yaw_rate,
                    'actor_origin_lateral_model_residual': actor_lateral,
                    'rear_axle_lateral_model_residual': actor_lateral
                    - self.planner.vehicle.rear_offset * yaw_rate,
                    'reference_x': ref.x,
                    'reference_y': ref.y,
                    'reference_yaw': ref.yaw,
                    'reference_v': ref.v_ref,
                    'curvature': ref.curvature,
                    'e_y': e.lateral,
                    'e_psi': e.yaw,
                    'e_v': e.velocity,
                    'corridor_error': projection.cross_track_distance,
                    'distance_to_cusp': projection.remaining_segment_distance
                    if end.is_cusp
                    else '',
                    'distance_to_final_goal': math.hypot(state[0] - goal.x, state[1] - goal.y),
                    'nmpc_a': result.first_acceleration,
                    'nmpc_delta': result.first_steering,
                    'applied_a': previous_input[0],
                    'applied_delta': previous_input[1],
                    'previous_a': solver_previous[0],
                    'previous_delta': solver_previous[1],
                    'previous_input_source': previous_source,
                    'measured_left_delta': tire_angles[0],
                    'measured_right_delta': tire_angles[1],
                    'solver_status': result.status,
                    'solve_time_ms': result.solve_time_ms,
                    'constraint_violation': result.max_constraint_violation,
                    'warm_start': result.warm_start_used,
                    'warm_start_reset': result.warm_start_reset_reason,
                    'controller_owner': 'NMPC' if self.actuator else 'ParkingFollower',
                    'command_lease': 0.15 if self.actuator and released else 0.0,
                    'is_stop': ref.is_stop,
                    'is_cusp': ref.is_cusp,
                    'is_final_goal': ref.is_final_goal,
                    'follower_target': follower.target_signed_speed_mps,
                    'follower_throttle': supervisor_command[0],
                    'follower_brake': supervisor_command[1],
                    'follower_steer': supervisor_command[2],
                    'terminal_v_ref': horizon.points[-1].v_ref,
                    'predicted_terminal_v': float(result.predicted_states[-1, 3]),
                    'state_age': wall - state_wall,
                    'reference_heartbeat_age': wall - state_wall,
                    'wall_clock_refresh': wall_refresh,
                }
                self.rows.append(row)
                self.log.record(
                    row=row,
                    prediction={
                        'sim_time': sim_time,
                        'segment_id': self.segment,
                        'phase': phase,
                        'reference_point': 'actor_origin',
                        'states_reference_point': 'actor_origin',
                        'solver_reference_point': 'rear_axle',
                        'states_rear_axle_reference_point': 'rear_axle',
                        'solver_reference_states': solver_horizon.states.tolist(),
                        'reference': [
                            {
                                'segment_id': p.segment_id,
                                'x': p.x,
                                'y': p.y,
                                'direction': p.direction,
                                'v': p.v_ref,
                                'yaw': p.yaw,
                                'is_stop': p.is_stop,
                                'is_cusp': p.is_cusp,
                                'is_final_goal': p.is_final_goal,
                            }
                            for p in horizon.points
                        ],
                        'states': actor_predictions(
                            result.predicted_states, self.planner.origin, ref.direction
                        ).tolist(),
                        'states_rear_axle': result.predicted_states.tolist(),
                        'controls': result.predicted_controls.tolist(),
                    },
                )
            except RuntimeError as error:
                self.failure = str(error)
                result = self.consumer.last_result
                self.log.record(
                    prediction={
                        'sim_time': sim_time,
                        'phase': phase,
                        'segment_id': self.segment,
                        'actual_gear': actual_gear,
                        'state': list(state),
                        'state_reference_point': 'actor_origin',
                        'predicted_states_reference_point': 'rear_axle',
                        'previous_input': list(solver_previous),
                        'failure': self.failure,
                        'measured_left_delta': tire_angles[0],
                        'measured_right_delta': tire_angles[1],
                        'solver_status': result.status if result else None,
                        'backend_status': result.backend_status if result else None,
                        'solve_time_ms': result.solve_time_ms if result else None,
                        'constraint_violation': result.max_constraint_violation
                        if result
                        else None,
                        'predicted_states': result.predicted_states.tolist() if result else None,
                    },
                )
                raise
        if self.actuator and released:
            proposal = self.consumer.proposal
            if proposal is None or not proposal.valid(
                now=sim_time,
                wall=time.monotonic(),
                segment_id=follower.segment,
                gear=actual_gear,
                phase=follower.phase,
                owned=owned,
                mode=self.mode,
            ):
                detail = {
                    'sim_time': sim_time,
                    'wall_time': time.monotonic(),
                    'segment_id': follower.segment,
                    'actual_gear': actual_gear,
                    'phase': follower.phase,
                    'owned': owned,
                    'mode': self.mode,
                    'proposal': vars(proposal) if proposal else None,
                }
                self.log.record(prediction={'command_gate_failure': detail})
                raise RuntimeError('PARKING_COMMAND_LEASE_OR_AUTHORITY_INVALID: ' + str(detail))
            command = self.actuator.command(proposal, state[3])
            self.command_created_wall = proposal.wall
            self.command_input = (proposal.acceleration, proposal.delta)
            follower.last_steer = command[2]
            self.actual_publications += 1
        return command

    def close(self):
        self.log.close()
        self.context_runtime.close()
        times = [r['solve_time_ms'] for r in self.rows]
        report = {
            'mode': self.mode,
            'success': len(times),
            'failures': int(bool(self.failure)),
            'failure': self.failure,
            'segments': sorted({r['segment_id'] for r in self.rows}),
            'nmpc_actual_publications': self.actual_publications,
            'timing_ms': {
                key: float(value)
                for key, value in zip(
                    ('mean', 'median', 'p95', 'max'),
                    (np.mean(times), np.median(times), np.percentile(times, 95), max(times)),
                )
            }
            if times
            else {},
        }
        (self.folder / 'nmpc_summary.yaml').write_text(yaml.safe_dump(report, sort_keys=False))
        return report
