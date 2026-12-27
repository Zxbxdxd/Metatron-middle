"""Two-level scheduler, independent final evaluator and physical boundary recovery."""

from __future__ import annotations

import time
import math
import uuid
import threading

from . import grasp_approach, push_segment
from .backend import BackendError, UnsupportedRecovery
from .contracts import Program, canonical, clone, digest, evaluate
from .execution_budget import CircuitOpen, ExecutionCircuitBreaker
from .navigation_evidence import NavigationEvidence, SKILL, catalog


class UnitFailure(RuntimeError):
    def __init__(self, kind, details):
        self.kind, self.details = kind, details
        super().__init__(kind)


def _motion_refusal(record):
    reply = record['response']
    reason = 'motion_declined' if reply['status'] == 'declined' else 'motion_not_executed'
    return dict(reason=reason, skill=record['name'], status=reply['status'], action_completed=False,
                physical_state_changed=reply.get('physical_state_changed'), next_action=reply['next_action'],
                evidence_id=record.get('evidence_id'))


def _retained_chair_motion(arguments, response):
    """Keep a measured chair advance on a recoverable missed base endpoint."""
    carry = response.get('carry') or {}
    side = arguments.get('carry_hand') or (response.get('navigation_clearance') or {}).get('auto_carry_hand')
    if not arguments.get('point_frames') or side not in ('both', 'right') or carry.get('side') != side:
        return False
    if carry.get('lost_contact') is not False or carry.get('opposed_contact_end') is not True:
        return False
    if side == 'both':
        hands = carry.get('hands') or {}
        if not all((hands.get(s) or {}).get('opposed_contact_end') is True
                   and hands[s].get('lost_contact') is False for s in ('left', 'right')):
            return False
    if response.get('displacement_verified') is True:
        return (response.get('displacement_basis') == 'chair_base' and response.get('effective_push') is True
                and response.get('target_gain_m', 0) > 0 and response.get('forward_m', 0) > 0)
    # Camera mode only provides a method attestation. Re-localize to measure displacement.
    evidence = response.get('method_evidence') or {}
    return evidence.get('method') == 'held' and evidence.get('verified') is True


def _retained_transport(arguments, response):
    """A missed endpoint with the original load still in hand can branch locally."""
    from .held_sweep import transport
    from .retained_progress import boundary
    hand = transport(response.get('observation') or {})
    carry = response.get('carry') or {}
    side = arguments.get('carry_hand') or (response.get('navigation_clearance') or {}).get('auto_carry_hand')
    return bool(hand and hand[1] == side == carry.get('side')
                and 'carry_setdown_offset_world_m' not in arguments
                and carry.get('transport') is True and carry.get('lost_contact') is False
                and carry.get('detached_at_s') is None
                and boundary('move_base', arguments, response) == 'base_advanced')


def _retained_opening(arguments, response):
    """A partial draw is reusable only after an independently measured safe release."""
    if arguments.get('action') != 'hook_pull' or response.get('door_open_confirmed') is not False:
        return False
    if (response.get('physics_advanced') is not True or response.get('released') is not True
            or response.get('stationary_after_release') is not True
            or response.get('error') not in (None, 'hook_slip')
            or response.get('interruption') not in (None, 'hook_slip')
            or response.get('observed_target_contact') or response.get('other_movable_contact')
            or response.get('unexpected_contact') or response.get('recoverable') is False):
        return False
    if response.get('completed') is not True and not (
            response.get('recoverable') is True and response.get('error') == 'hook_slip'):
        return False
    obs = response.get('observation') or {}
    if not obs.get('robot') or obs.get('stopped_reason'):
        return False
    hand = (obs.get('hand_resources') or {}).get(arguments.get('side')) or {}
    if hand.get('state') != 'free' or hand.get('occupied') or hand.get('fingers'):
        return False
    contact = response.get('hook_contact') or {}
    angle, gain = response.get('joint_rad'), response.get('opening_gain_rad')
    draw, frames = contact.get('loaded_draw_m'), contact.get('draw_contact_frames')
    if not all(type(x) in (float, int) and math.isfinite(x) for x in (angle, gain, draw, frames)):
        return False
    return draw > 0 and frames > 0 and .01 <= gain <= abs(angle) + 1e-8


class Robot:
    """Public cell facade with measured feedback and invariant checks after each call."""
    def __init__(self, backend, store, attempt_id, invariant, admission, evidence=None, navigation=None,
                 *, execution_circuit=None):
        self._backend, self._store = backend, store
        self._attempt, self._invariant = attempt_id, invariant
        self._admission = admission
        self._evidence = evidence
        self._navigation = navigation
        self._execution_circuit = execution_circuit
        self.retain_progress = False
        self.interruption = None
        self.calls = []

    def observe(self):
        if getattr(self, "_execution_budget", None) is not None:
            self._execution_budget.check()
        if self._execution_circuit is not None:
            self._execution_circuit.check()
        value = clone(self._backend.observe())
        if self._evidence:
            self._evidence("robot.observe", value)
        return value

    def api(self):
        return clone(catalog(self._backend) if self._navigation is not None else self._backend.api())

    def call(self, name, **arguments):
        return self._execute(name, arguments, False)

    def _approach_call(self, name, **arguments):
        return self._execute(name, arguments, True)

    def _execute(self, name, arguments, approaching):
        if getattr(self, 'phase_fault', None) is not None:
            raise self.phase_fault
        # A completed no-op may be inspected. A settle in the same stage
        # requires the last motion to have run, even across cells. Exposure
        # admission remains with ExposureGuard, including static refusals.
        if (name in ('hold', 'hold_pose') and self.interruption is None
                and getattr(self._backend, 'forward_only', False) is True):
            calls = getattr(self, 'stage_calls', self.calls)
            last = next((c for c in reversed(calls) if c['name'] in ('change_stance', 'move_bimanual')), None)
            if last and (last.get('response') or {}).get('action_completed') is False:
                self.interruption = _motion_refusal(last)
        if self.interruption is not None:
            raise UnitFailure(self.interruption['reason'], self.interruption)
        self._admission()
        handled = arguments.pop("handle_errors", [])
        if not isinstance(handled, list) or not all(isinstance(k, str) and k for k in handled):
            raise ValueError("handle_errors must be a list of explicit receipt codes")
        phase_motion = getattr(self, 'phase_motion', None)
        replace_reason = None
        if phase_motion is not None and not approaching:
            if 'replace_reason' in arguments:
                replace_reason = arguments.pop('replace_reason')
                if not isinstance(replace_reason, str) or not replace_reason.strip():
                    raise ValueError('replace_reason must describe the observed reason to change the target')
            retained = phase_motion.before(name, arguments, replace_reason)
            if retained is not None:
                return retained
        # A full preview includes meshes and historical observations. Only persist
        # the fields consumed by the loop, once per call, in the action ledger.
        if name == grasp_approach.NAME:
            grasp_approach.validate_preparation(arguments.get('preparation'))
            arguments = dict(arguments, preparation=grasp_approach.inputs(arguments['preparation']))
        budget = getattr(self, "_execution_budget", None)
        circuit = self._execution_circuit
        # The composite helpers dispatch their own metered calls. Charging their
        # outer duration as another physical move would duplicate elapsed time.
        if budget is not None:
            budget.check()
        # Resolve once so admission and dispatch always agree on which layer
        # owns the work. A native skill of the same name is a billable leaf.
        composite = None
        if self._navigation is not None and name in (push_segment.NAME, grasp_approach.NAME):
            helper = push_segment if name == push_segment.NAME else grasp_approach
            if helper.REQUIRED <= self._backend.api().keys():
                composite = helper.run
        if circuit is not None:
            # A wrapper can hit a circuit limit before its first child. Give
            # the demo limit priority here, but reserve only actual leaves.
            if budget is not None:
                budget.check(dispatch=True)
            weight = circuit.before(name, composite=composite is not None)
        if composite is not None:
            budget = None
        if budget is not None:
            budget.before(name, arguments)
        frames = getattr(self, "_exposure_guard", None)
        if frames is not None:
            location = frames.before(name, arguments)
        intent = self._store.event("atomic_intent", attempt_id=self._attempt, name=name, arguments=clone(arguments))
        record = {"intent": intent, "name": name, "arguments": clone(arguments)}
        if replace_reason:
            record['replace_reason'] = replace_reason
        ledger_record = self._ledger.open(name, arguments, stateful=name != SKILL) if hasattr(self, "_ledger") else None
        self.calls.append(record)
        if hasattr(self, 'stage_calls'):
            self.stage_calls.append(record)
        try:
            if circuit is not None:
                circuit.charge(name, weight)
            response = clone(composite(self, **arguments) if composite is not None else self._call(name, arguments))
            if budget is not None:
                budget.after(response)
            if frames is not None:
                frames.after(name, response, location)
            if name == 'prepare_grasp':
                response = grasp_approach.bind_preparation(response, arguments, response.get('observation') or {})
            if 'observation' not in response and response.get('completed') is False:
                from .retained_progress import preview_refusal
                if preview_refusal(name, response):
                    response['observation'] = clone(self._backend.observe())
            if self._navigation is not None and name != SKILL:
                self._navigation.after_call(name, response)
                if (name == 'prepare_grasp' and response.get('status') in
                        (*grasp_approach.ACCEPT, 'push_target_available', 'hook_path_unreachable')
                        and response.get('status') != grasp_approach.OPTIONAL_STANCE
                        and isinstance(response.get('suggested_stance'), dict)):
                    if (response['status'] == 'load_stance_recommended'
                            or grasp_approach.approach_load(response.get('observation') or {}, response)):
                        approach = self._navigation.grasp_step(response)
                    elif response['status'] == 'closer_stance_recommended':
                        approach = self._navigation.grasp_approach(response)
                    else:
                        approach = self._navigation.approach(
                            response.get('observation') or {}, response['suggested_stance'])
                    response['approach'] = approach
                    # Selecting an operating point alone does not establish reach.
                    if approach['status'] != 'at_stance_recheck_operation':
                        response['next_skill'] = {
                            'step_available': 'build_move_reference',
                            'capture_required': 'observe',
                        }.get(approach['status'], 'check_navigation_clearance')
                    if (response['status'] == 'push_target_available'
                            and push_segment.REQUIRED <= self._backend.api().keys()):
                        response['next_skill'] = push_segment.NAME
                    if (response['status'] in grasp_approach.ACCEPT and response.get('repeat_prepare_arguments')
                            and approach['status'] != 'at_stance_recheck_operation'
                            and grasp_approach.REQUIRED <= self._backend.api().keys()):
                        prep = grasp_approach.inputs(response)
                        try:
                            grasp_approach.validate_preparation(prep)
                        except ValueError:
                            pass  # Keep the underlying path recommendation.
                        else:
                            response['next_skill'] = grasp_approach.NAME
                            response['approach_grasp_arguments'] = dict(preparation=prep)
            partial = (name == 'move_base' and response.get('recoverable') is True
                       and response.get('error') == response.get('status') == 'base_not_arrived'
                       and (approaching is True or _retained_chair_motion(arguments, response)
                            or _retained_transport(arguments, response))
                       and bool(response.get('observation', {}).get('robot'))
                       and not response['observation'].get('stopped_reason'))
            if name == 'grasp_object' and _retained_opening(arguments, response):
                partial = True
                response['recovery_action'] = 'replan_from_released_door'
            if name == 'grasp_object' and arguments.get('action') == 'place':
                from .setdown import supported_release
                # A shelf may safely support the object away from the requested
                # orientation. Keep the measured result and score the task/method
                # independently at the boundary, without upgrading pose accuracy.
                pose_miss = (response.get('status') in ('released_off_target', 'released_destination_unconfirmed')
                             and not response.get('error'))
                withdrawal_stall = (response.get('status') == 'placement_incomplete'
                                    and response.get('error') == 'placement_reach_stalled'
                                    and response.get('recoverable') is True
                                    and response.get('failed_phase') == 'place_held_object/withdraw')
                # A measured release can be consumed by the Agent's next branch.
                # Keep completed and destination_evidence unchanged for precision tasks.
                if ((pose_miss or withdrawal_stall) and response.get('released') is True
                        and response.get('detached') is True and response.get('fully_opened') is True
                        and not response.get('stopped_reason') and response.get('recoverable') is not False
                        and not (response.get('observation') or {}).get('stopped_reason')
                        and getattr(self, 'agent_control', False)):
                    partial = True
                    response['recovery_action'] = 'assess_measured_release'
                elif ((pose_miss or withdrawal_stall)
                        and response.get('released') is True and response.get('detached') is True
                        and response.get('fully_opened') is True
                        and not (response.get('observation') or {}).get('stopped_reason')
                        and self._backend.task_success() is True):
                    partial = True
                    response['recovery_action'] = 'verify_task_before_repositioning'
                elif supported_release(arguments, response):
                    partial = True
                    response['recovery_action'] = 'verify_fill_alignment_before_opening'
            if name == 'move_base' and 'carry_setdown_offset_world_m' in arguments and getattr(self._navigation, '_truth', None):
                from .setdown import recoverable_slip
                if recoverable_slip(arguments, response):
                    partial = True
                    response['recovery_action'] = 'recheck_grip_for_setdown_only'
            if approaching=='palm_push' and name=='push_object':
                partial = push_segment.partial_contact(response)
            from .retained_progress import interrupted_brake, interrupted_translation, live_issue, preview_refusal
            if name == 'settle_base' and approaching is True and interrupted_brake(response):
                partial = True
                response['recovery_action'] = 'report_unsettled_stance'
            if name == 'move_base' and approaching is True and interrupted_translation(arguments, response):
                # The worker has stopped this segment. The approach loop must
                # re-bind and re-sweep at the measured pose before any new step.
                partial = True
                response['recovery_action'] = 'recheck_loaded_translation'
            elif name == 'move_base' and approaching is True and phase_motion is not None:
                from .retained_progress import interrupted_approach_turn
                if interrupted_approach_turn(arguments, response):
                    partial = True
                    response['recovery_action'] = 'recheck_loaded_approach'
            issue = live_issue(name, arguments, response) if handled or getattr(self, 'agent_control', False) else None
            detached = (name in ('move_base', 'wait', 'settle_base')
                        and response.get('status') == response.get('error') == 'carry_detached'
                        and (response.get('carry') or {}).get('detached_at_s') is not None)
            phase_detach_handled = False
            live = response.get('observation') or {}
            stopped = response.get('stopped_reason') or live.get('stopped_reason')
            # approach_grasp has its own measured base_still_unsettled branch.
            # Give that branch the same valid negative receipt as a direct
            # call. Keep its internal brake out of the phase's motion ledger.
            if phase_motion is not None and approaching is True and name == 'settle_base':
                from .motion_goal import number
                from .retained_progress import phase_receipt
                if (response.get('completed') is False and not stopped and live.get('robot')
                        and number(live.get('time_s')) and phase_receipt(name,response)):
                    partial = True
                    response['recovery_action'] = 'report_unsettled_stance'
            if phase_motion is not None and not approaching:
                from .motion_goal import number
                from .retained_progress import phase_receipt
                phase_motion.record(name, arguments, response, replace_reason)
                if (response.get('completed') is False and not stopped
                        and response.get('recoverable') is not False and live.get('robot')
                        and number(live.get('time_s'))):
                    if detached:
                        phase_detach_handled = ('carry_detached' in handled
                            and number(response['carry']['detached_at_s'])
                            and 0 <= response['carry']['detached_at_s'] <= live['time_s'] + 1e-6)
                    if phase_detach_handled or (not detached and (response.get('recoverable') is True
                            or issue or phase_receipt(name, response))):
                        partial = True
                        response['handled_by_program'] = True
            if issue and (issue in handled or (name == 'prepare_grasp' and preview_refusal(name, response)
                          and getattr(self, 'agent_control', False))):
                partial = True
                response['handled_by_program'] = True
            if getattr(self, 'agent_control', False) and name == 'grasp_object':
                from .retained_progress import open_hand_on_support
                if open_hand_on_support(name, arguments, response):
                    partial = True
                    response['handled_by_program'] = True
                    response['recovery_action'] = 'assess_contact_after_opening'
            if (getattr(self,'agent_control',False) and response.get('completed') is False
                    and not response.get('error') and not (response.get('observation') or {}).get('stopped_reason')
                    and (name=='manipulate_articulation' and response.get('segments') is not None
                         or (name=='grasp_object' and response.get('status')=='released_support_unconfirmed'
                             and response.get('released') and response.get('detached')))):
                partial = True
                response['recovery_action']='assess_measured_progress'
            if partial:
                response['retained_for_replanning'] = True
            if name in ('move_base','settle_base','move_hand','grasp_object','lift_grasp','recover_grasp','release_object','fill_kettle',
                        'push_object','push_segment','manipulate_articulation','approach_grasp','wait'):
                from .operation_state import handoff
                state = handoff(response)
                if state:
                    response['operation_state'] = state
            # Keep the worker acknowledgement. It does not certify movement.
            status = response.get('status')
            motion_block = (name in ('change_stance', 'move_bimanual')
                            and getattr(self._backend, 'forward_only', False) is True
                            and response.get('completed') is True
                            and (status == 'declined' or
                                 (status == 'completed' and response.get('physical_state_changed') is False)))
            if motion_block:
                response = dict(response, action_completed=False,
                                next_action='核对拒因和实测状态，另行预演新方案。勿按动作成功接 hold 或重拍。')
            record["response"] = response
            if self._evidence:
                record["evidence_id"] = self._evidence("atomic:" + name, response)
            self._store.event("atomic_result", attempt_id=self._attempt, **record)
            if circuit is not None and circuit.stopped:
                # A comparison was stopped after prepare_grasp returned. Its
                # real receipt is durable, but no incomplete comparison can run on.
                if ledger_record:
                    ledger_record.ok = False
                    ledger_record.summary = response
                self._invariant()
                circuit.check()
            reason = None
            if phase_motion is not None and (stopped or response.get('recoverable') is False and response.get('completed') is False):
                raise UnitFailure("atomic_failure", record)
            if detached and not phase_detach_handled:
                reason = 'carry_detached'
            elif not partial and getattr(self, 'retain_progress', False):
                from .retained_progress import boundary
                reason = boundary(name, arguments, response)
            if (not partial and not reason and getattr(self, 'agent_control', False)
                    and getattr(self, 'retain_progress', False)):
                from .retained_progress import measured_block
                reason = issue or measured_block(response)
                # A known rejection can lack an embedded observation. Require a
                # fresh live state before yielding, never guess an RPC outcome.
                if (not reason and response.get('completed') is False
                        and (response.get('recoverable') is True or
                             (response.get('recoverable') is not False
                              and type(response.get('physics_advanced')) is bool))
                        and (response.get('status') or response.get('error'))
                        and not (response.get('observation') or {}).get('stopped_reason')):
                    live = self._backend.observe()
                    if live.get('robot') and not live.get('stopped_reason'):
                        reason = 'action_blocked'
            if motion_block:
                if (stopped or response.get('episode_finished') or response.get('error') is not None
                        or response.get('recoverable') is False):
                    raise UnitFailure("atomic_failure", record)
                if response['status'] == 'declined':
                    reason = 'motion_declined'
            if reason:
                self._invariant()
                self.interruption = dict(reason=reason, skill=name, error=response.get('error') or response.get('status'),
                                         evidence_id=record.get('evidence_id'))
                if reason == 'motion_declined':
                    self.interruption.update(_motion_refusal(record))
                if reason == 'carry_detached':
                    self.interruption.update(clone(response['carry']))
                if ledger_record:
                    ledger_record.ok = False
                    ledger_record.summary = response
                raise UnitFailure(reason, self.interruption)
            if not partial and (response.get("error") is not None or response.get("completed") is False):
                raise UnitFailure("atomic_failure", record)
            self._invariant()
            if ledger_record:
                ledger_record.ok = not partial and not motion_block
                ledger_record.summary = response
            return response
        except Exception as exc:
            if budget is not None:
                budget.abort_call()
            if phase_motion is not None and self.interruption is None:
                self.phase_fault = exc
            record["exception"] = type(exc).__name__ + ": " + str(exc)
            self._store.event("atomic_exception", attempt_id=self._attempt, **record)
            raise
        finally:
            if ledger_record:
                ledger_record.elapsed_s = time.time() - ledger_record.started_at
                self._ledger.complete(ledger_record)

    def _call(self, name, arguments):
        if name == 'scene_truth' and getattr(self._backend, 'scene_truth', None):
            return self._backend.scene_truth.read(**arguments)
        if self._navigation is not None:
            choices = getattr(self._navigation, 'grasp_choices', None)
            if choices is not None and name == 'prepare_grasp':
                prep = self._backend.call(name, **arguments)
                if prep.get('preparation_recipe') == 'apple_B':
                    circuit = getattr(self, "_execution_circuit", None)
                    def preview(skill, **params):
                        self._admission()
                        # These are direct host dispatches inside compare(), not
                        # Robot._execute calls. The demo timer covers their wall
                        # time inside prepare_grasp, without overlapping services.
                        if circuit is not None:
                            circuit.charge(skill, circuit.before(skill))
                        return self._backend.call(skill, **params)
                    try:
                        return choices.compare(arguments, prep, preview, self._backend.api())
                    except CircuitOpen:
                        if circuit is None or not circuit.stopped:
                            raise
                        # Close the already dispatched parent before propagating
                        # the latched stop in _execute. Do not invent a child RPC.
                        return prep
                return prep
            if choices is not None and name == 'grasp_object':
                result = self._backend.call(name, **arguments)
                choices.record(arguments, result)
                return result
            if name == 'plan_grasp_approach':
                from .grasp_choices import preview_options
                return preview_options(arguments, self._backend.call(name, **arguments))
            if name == SKILL:
                return self._navigation.check(**arguments)
            if name == 'move_base' and arguments.get('target_xy_m') is not None:
                extra = {}
                if 'carry_setdown_offset_world_m' in arguments and getattr(self._navigation, '_truth', None):
                    extra['carry_setdown_offset_world_m'] = arguments['carry_setdown_offset_world_m']
                clearance = self._navigation.check(arguments['target_xy_m'], arguments.get('target_yaw_rad'), **extra)
                held = clearance.get('held_sweep') or {}
                if (arguments.get('carry_hand') == 'both' and held.get('side') != 'both'
                        and not clearance.get('movement_gate')):
                    clearance['movement_gate'] = 'both_backrest_grip_required'
                if ((held.get('mask_pixels') or held.get('source') == 'simulator_truth')
                        and not clearance.get('movement_gate')):
                    if (not extra and 'carry_hand' not in arguments and arguments.get('preserve_hand', 'none') == 'none'
                            and held.get('side') in ('left', 'right', 'both')):
                        from .held_sweep import contact
                        current = contact(self._backend.observe())
                        if current == (held.get('object_id'), held['side']):
                            arguments = dict(arguments, carry_hand=held['side'])
                            clearance['auto_carry_hand'] = held['side']
                    if arguments.get('carry_hand') != held['side']:
                        clearance['movement_gate'] = 'held_sweep_requires_matching_carry_hand'
                if clearance.get('movement_gate'):
                    error = clearance['movement_gate']
                    return {'completed': False, 'physics_advanced': False,
                            'error': error, 'status': error,
                            'navigation_clearance': clearance}
                risk = clearance.get('hand_handoff') or {}
                if (risk and not held and 'preserve_hand' not in arguments
                        and arguments.get('carry_hand', 'none') == 'none'):
                    side = min(risk, key=lambda x: risk[x]['drop_m'])
                    if side in ('left', 'right'):
                        arguments = dict(arguments, preserve_hand=side)
                        clearance['auto_preserve_hand'] = side
                return {**self._backend.call(name, **arguments), 'navigation_clearance': clearance}
        return self._backend.call(name, **arguments)


class Runner:
    def __init__(self, backend, executor, store, *, execution_circuit=None):
        self.backend, self.executor, self.store = backend, executor, store
        self.execution_circuit = execution_circuit
        self.navigation = NavigationEvidence(backend)
        self.cancelled = threading.Event()
        from .planning import PlanningContext
        self.knowledge = PlanningContext()
        self.context_epoch = 0

    def cancel(self):
        self.cancelled.set()
        if hasattr(self.executor, "cancel"):
            self.executor.cancel()

    def _admission(self):
        if self.cancelled.is_set():
            raise UnitFailure("cancelled", {"message": "User/owner cancelled execution"})

    def _check(self, predicate, context, kind):
        # Invariant callers discard observations. A literal true has no dependencies.
        if kind in ('stage_invariant', 'cell_invariant') and predicate == {'const': True} and predicate['const'] is True:
            return
        obs = clone(self.backend.observe())
        value = evaluate(predicate, obs, context)
        if value is not True:
            raise UnitFailure(kind, {"value": value, "predicate": predicate, "observation": obs})
        return obs

    @staticmethod
    def _stage_contract(stage):
        return {k: v for k, v in stage.items() if k != "cells"}

    def _checkpoint(self, program, attempt, cursor, context, prefix, kind, owner, **extra):
        self.backend.quiesce()
        state = clone(self.backend.snapshot())
        live_only=(getattr(self.backend,"forward_only",False) is True and
                   state.get("restorable") is False and state.get("kind")=="live_boundary" and
                   state.get("episode") and state["episode"]==self.backend.scenario.get("episode_id"))
        if state.get("restorable") is not True and not live_only:
            raise UnsupportedRecovery("Backend has not declared a restorable boundary")
        ident = self.store.put({"schema_version": 1, "kind": kind, "owner": owner,
            "program_version": program.version, "program": self.store.put(program.document),
            "dependencies": program.dependencies, "backend": clone(self.backend.identity),
            "scenario": clone(self.backend.scenario), "attempt_id": attempt,
            "cursor": clone(cursor), "prefix": clone(prefix),
            **({"context_manifest": self.store.save_context(context)} if "orchestration" in extra
               else {"context": clone(context)}),
            "snapshot": self.store.put(state), "observation": clone(self.backend.observe()),
            "navigation_memory": self.navigation.snapshot() if program.document.get("navigation_clearance") else None,
            "planning_context": self.knowledge.snapshot(), **extra})
        self.store.event("checkpoint", attempt_id=attempt, checkpoint=ident, boundary_kind=kind, owner=owner)
        return ident

    def compatible(self, checkpoint, program):
        """Prove all already executed code/contracts are unchanged before reuse."""
        if checkpoint["dependencies"] != program.dependencies or checkpoint["backend"] != self.backend.identity:
            return False
        original = self.store.get(checkpoint["program"])
        if original.get("navigation_clearance") != program.document.get("navigation_clearance"):
            return False
        if original["schema_version"] != program.schema_version:
            return False
        if program.schema_version == 2:
            if checkpoint["kind"] not in ("task_entry", "stage_entry", "cell_entry", "planning_boundary") or "orchestration" not in checkpoint:
                return False
            if checkpoint["kind"] != "task_entry" and original["code"] != program.document["code"]:
                return False
            if checkpoint["kind"] == "planning_boundary":
                if not original.get("planning") or not program.document.get("planning"):
                    return False
                # Only append to a fully executed stage registry at this boundary.
                if program.stages[:len(original["stages"])] != original["stages"]:
                    return False
        stages = program.stages
        for entry in checkpoint["prefix"]:
            si = entry["stage_index"]
            if si >= len(stages) or stages[si]["id"] != entry["stage_id"]:
                return False
            if entry["kind"] == "stage_entry":
                value = self._stage_contract(stages[si])
            elif entry["kind"] == "stage_complete":
                value = stages[si]
            else:
                ci = entry["cell_index"]
                if ci >= len(stages[si]["cells"]):
                    return False
                value = stages[si]["cells"][ci]
            if digest(value) != entry["version"]:
                return False
        cursor = checkpoint["cursor"]
        si, ci = cursor["stage"], cursor["cell"]
        if si == len(stages):
            return checkpoint["kind"] in ("task_completion", "planning_boundary")
        if si > len(stages) or ci > len(stages[si]["cells"]):
            return False
        # A cell's own entry checkpoint names its stable unit, even if its code changes.
        owner = checkpoint["owner"]
        if checkpoint["kind"] in ("cell_entry", "stage_entry"):
            target = stages[si]["id"] + ("/" + stages[si]["cells"][ci]["id"] if checkpoint["kind"] == "cell_entry" else "")
            if owner != target:
                return False
        return True

    def recovery_checkpoint(self, failure, program, granularity="cell"):
        """User-approved default: cell; expand to stage/initial when changed dependencies require it."""
        if granularity not in ("cell", "stage", "initial"):
            raise ValueError("Expected cell, stage or initial")
        paths = failure["boundaries"]
        if getattr(self, 'agent_control', False):
            # Forward continuation is handled by the planning boundary before
            # this function. A revision may only restore the requested snapshot.
            if getattr(self, 'requested_rollback', None) != granularity:
                raise ValueError("No rollback performed. Append at the live planning boundary or explicitly choose recovery_level=cell, stage or initial for a revision.")
            ident = paths.get(granularity)
            if not ident or not self.compatible(self.store.get(ident), program):
                raise ValueError(f"Incompatible {granularity} checkpoint. No rollback performed. Choose another level explicitly.")
            return ident
        candidates = ([] if granularity != "cell" else [paths.get("cell")])
        candidates += ([] if granularity == "initial" else [paths.get("stage")])
        candidates += list(reversed(paths.get("earlier_stages", []))) + [paths.get("initial")]
        for ident in dict.fromkeys(c for c in candidates if c):
            cp = self.store.get(ident)
            if self.compatible(cp, program):
                return ident
        raise UnsupportedRecovery("No compatible checkpoint; start a new initial episode")

    def run(self, program: Program, *, mode: str, recovery=None, parent_attempt=None):
        # Validation can also enter directly through Runner, outside the CLI.
        circuit = None
        if mode == "explore":
            if self.execution_circuit is None:
                self.execution_circuit = ExecutionCircuitBreaker.from_options()
            circuit = self.execution_circuit
            if circuit.start is None:
                circuit.begin()
                # Also persist the effective runtime policy for compact owners
                # which enter Runner directly, outside rsi_code.__main__.
                self.store.event("execution_circuit_config", config=circuit.describe())
        clock = getattr(self, "execution_budget", None)
        binding = program.document.get("execution_time")
        if "frame_policy" in program.document and mode == "frozen":
            from .execution_budget import ExposureGuard
            if (program.schema_version != 2 or binding is not None
                    or program.document["frame_policy"] != ExposureGuard.policy):
                raise ValueError("Incompatible frozen frame policy")
            if getattr(self, "exposure_guard", None) is None:
                self.exposure_guard = ExposureGuard()
        if binding is not None and mode == "frozen":
            from .execution_budget import OperationBudget, Schedule
            expected = Schedule.restore(binding)
            if clock is None:
                self.execution_budget = clock = OperationBudget(expected, validation=True)
            elif not clock.validation or expected != clock.plan:
                raise ValueError("Time policy differs from frozen demonstration")
        if clock is not None and program.schema_version != 2:
            raise ValueError("Timed execution requires schema_version=2")
        if program.schema_version == 2:
            from .orchestration import PythonRun
            return PythonRun(self, program, mode, recovery, parent_attempt).run()
        if mode not in ("explore", "frozen"):
            raise ValueError("Expected explore or frozen")
        if program.dependencies != self.backend.identity:
            raise ValueError("Program dependencies do not match the actual backend")
        self._admission()
        attempt = uuid.uuid4().hex
        start = time.monotonic()
        program_artifact = self.store.put(program.document)
        context, prefix = {}, []
        cursor = {"stage": 0, "cell": 0, "stage_entered": False}
        boundaries = {"initial": None, "stage": None, "cell": None, "earlier_stages": []}
        report = {"attempt_id": attempt, "program_version": program.version, "program": program_artifact,
            "mode": mode, "executor": self.executor.name, "backend": clone(self.backend.identity),
            "scenario": clone(self.backend.scenario), "recovery": recovery, "parent_attempt": parent_attempt,
            "independent_initial": recovery is None, "units": [], "status": "unknown",
            "program_origin": program.document.get("origin", {"kind": "unspecified"}), "frozen_rollback_policy": "disabled"}
        robo = None
        stage = cell = None
        try:
            if circuit is not None:
                circuit.check()
            if recovery:
                if mode == "frozen":
                    # A later frozen policy can encode bounded rollback in the immutable program.
                    raise UnsupportedRecovery("External recovery is exploration-only; frozen program cannot be revised")
                cp = self.store.get(recovery)
                if not self.compatible(cp, program) or cp["scenario"] != self.backend.scenario:
                    raise UnsupportedRecovery("Checkpoint code/dependencies/scenario incompatible")
                self.backend.quiesce()
                restored = self.backend.restore(self.store.get(cp["snapshot"]))
                if restored.get("verified") is not True:
                    raise UnsupportedRecovery("Recovery consistency was not verified")
                report["recovery_verified"] = True
                self.store.event("restoration", attempt_id=attempt, checkpoint=recovery, result=clone(restored))
                if hasattr(self, 'progress'):
                    self.progress.restore(self.store, cp, attempt)
                cursor, context, prefix = clone(cp["cursor"]), clone(cp["context"]), clone(cp["prefix"])
                # Recover source initial/earlier boundaries from immutable parent evidence.
                if parent_attempt:
                    old = self.store.get(parent_attempt)
                    boundaries = clone(old.get("boundaries", boundaries))
            else:
                boundaries["initial"] = self._checkpoint(program, attempt, cursor, context, prefix, "task_entry", "$initial")
            self.store.event("attempt_started", **{k: v for k, v in report.items() if k != "units"})
            stages = program.stages
            while cursor["stage"] < len(stages):
                self._admission()
                si = cursor["stage"]
                stage = stages[si]
                if not cursor["stage_entered"]:
                    boundaries["stage"] = self._checkpoint(program, attempt, cursor, context, prefix, "stage_entry", stage["id"])
                    self._check(stage["pre"], context, "stage_precondition")
                    prefix.append({"kind": "stage_entry", "stage_index": si, "stage_id": stage["id"], "version": digest(self._stage_contract(stage))})
                    cursor["stage_entered"] = True
                self._check(stage.get("invariant", {"const": True}), context, "stage_invariant")
                while cursor["cell"] < len(stage["cells"]):
                    self._admission()
                    ci = cursor["cell"]
                    cell = stage["cells"][ci]
                    unit_id = stage["id"] + "/" + cell["id"]
                    boundaries["cell"] = self._checkpoint(program, attempt, cursor, context, prefix, "cell_entry", unit_id)
                    obs = self._check(cell["pre"], context, "cell_precondition")
                    working = clone(context)

                    def invariants():
                        current = robo._context() if robo is not None and hasattr(robo, "_context") else working
                        self._check(stage.get("invariant", {"const": True}), current, "stage_invariant")
                        self._check(cell.get("invariant", {"const": True}), current, "cell_invariant")

                    robo = None
                    invariants()
                    robo = Robot(self.backend, self.store, attempt, invariants, self._admission,
                                 execution_circuit=circuit)
                    result = self.executor.run(cell["code"], robo, obs, working)
                    if circuit is not None and (circuit.stopped or not result.get("exception")):
                        circuit.check()
                    self.store.event("cell_execution", attempt_id=attempt, unit=unit_id, result=clone(result), calls=clone(robo.calls))
                    if result.get("exception") or result.get("episode_finished"):
                        raise UnitFailure("cell_exception", result)
                    candidate = clone(result["context"])
                    self._check(cell["post"], candidate, "cell_postcondition")
                    self._check(stage.get("invariant", {"const": True}), candidate, "stage_invariant")
                    context = candidate
                    report["units"].append({"kind": "cell", "id": unit_id, "version": program.unit_version(stage["id"], cell["id"]), "status": "passed"})
                    prefix.append({"kind": "cell", "stage_index": si, "stage_id": stage["id"], "cell_index": ci, "version": digest(cell)})
                    branch = result.get("branch")
                    if branch is not None:
                        if branch not in cell.get("branches", {}):
                            raise UnitFailure("undeclared_branch", {"branch": branch})
                        target = cell["branches"][branch]
                        cursor["cell"] = len(stage["cells"]) if target == "$end" else next(i for i, c in enumerate(stage["cells"]) if c["id"] == target)
                    else:
                        cursor["cell"] += 1
                    self._checkpoint(program, attempt, cursor, context, prefix, "cell_completion", unit_id)
                self._check(stage["post"], context, "stage_postcondition")
                report["units"].append({"kind": "stage", "id": stage["id"], "version": program.unit_version(stage["id"]), "status": "passed"})
                prefix.append({"kind": "stage_complete", "stage_index": si, "stage_id": stage["id"], "version": digest(stage)})
                boundaries["earlier_stages"].append(boundaries["stage"])
                cursor = {"stage": si + 1, "cell": 0, "stage_entered": False}
                self._checkpoint(program, attempt, cursor, context, prefix, "stage_completion" if si + 1 < len(stages) else "task_completion", stage["id"])
            success = self.backend.task_success()
            final = clone(self.backend.observe())
            from .operation_state import score
            verified = score(self.backend, report, final, success)
            report["final_observation"] = final
            water = final.get("water")
            report["quality"] = {"spilled_l": water.get("spilled_l") if isinstance(water, dict) else None,
                                 "contact_events": final.get("contact_events")}
            report["environment_success"] = success
            if success is not True:
                raise UnitFailure("task_not_complete", {"environment_success": success})
            if not verified:
                raise UnitFailure("method_not_verified", {"required_method": report["required_method"]})
            report["status"] = "passed"
        except Exception as exc:
            report["status"] = "failed"
            report["failure"] = {"kind": exc.kind if isinstance(exc, UnitFailure) else type(exc).__name__,
                "details": clone(exc.details) if isinstance(exc, UnitFailure) else str(exc),
                "stage": stage["id"] if stage else None, "cell": cell["id"] if cell else None,
                "calls": clone(robo.calls) if robo else []}
            try:
                report["failure"]["observation"] = clone(self.backend.observe())
            except Exception as observation_error:
                report["failure"]["observation_unavailable"] = type(observation_error).__name__
        if circuit is not None:
            report["execution_circuit"] = circuit.snapshot()
        report.update(boundaries=boundaries, context=clone(context), elapsed_wall_s=time.monotonic() - start)
        artifact = self.store.put(report)
        self.store.event("attempt_finished", attempt_id=attempt, report=artifact, status=report["status"])
        return {"artifact": artifact, **report}
