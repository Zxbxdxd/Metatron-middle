"""Single-G1 sparse world targets using the checkpoint's native MaskedMimic packer."""
import torch
from protomotions.envs.control.masked_mimic_tasks.controller import MaskedMimicTaskControl
from protomotions.envs.control.masked_mimic_tasks.goals import BodyGoal, pack_goals

# Semantic order exposed to the caller, independent of the checkpoint's mask order.
NATIVE = ('torso_link','left_ankle_roll_link','right_ankle_roll_link','left_rubber_hand','right_rubber_hand')


class FivePointControl(MaskedMimicTaskControl):
    def __init__(self, config, inputs):
        super().__init__(config, inputs)
        names=inputs.robot.kinematic_info.body_names
        self.feedback_steering = None
        self.five_ids=[names.index(name) for name in NATIVE]
        if set(self.five_ids)!=set(self.body_ids) or self.anchor!=self.five_ids[0] or self.body_pos.shape[0]!=1:
            raise ValueError('The five-point adapter requires the pinned single-G1 canvas')
        self.slots=config.canvas.num_masked_future_steps
        add=self.state.add
        self.five_count=add('five_count',(),torch.long,0)
        self.five_world=add('five_world',(self.slots,5,3),torch.float,0.)
        self.five_deadline=add('five_deadline',(self.slots,),torch.float,0.)
        self.five_heading=add('five_heading',(4,),torch.float,0.)

        self.support_rotations = add('support_rotations', (3,4), torch.float, 0.)
        self.hand_slot = add('five_hand_index', (), torch.long, -1)
        self.wrist_only = add('active_wrist_only', (), torch.bool, False)
        self.support_mode = add('opposite_hand_support', (), torch.long, 0)
        self.balance_position = add('balance_position', (), torch.bool, False)
        self.balance_world = add('balance_world', (), torch.bool, False)
        self.hand_rotation = add('five_hand_rotation', (self.slots, 2, 4), torch.float, 0.)

    def configure_five(self,ids,world,fractions,seconds,facing):
        if not 1<=len(world)<=self.slots:
            raise ValueError('number of targets exceeds the native time slots')
        self.hold(ids)
        ref=self.five_world
        targets=torch.as_tensor(world,dtype=ref.dtype,device=ref.device)
        times=torch.as_tensor(fractions,dtype=ref.dtype,device=ref.device)
        if targets.shape!=(len(times),5,3) or not targets.isfinite().all():
            raise ValueError('five world XYZ targets required per frame')
        self.five_world[0,:len(times)]=targets
        self.five_deadline[0,:len(times)]=self._clock()[0]+times*seconds
        from protomotions.utils.robot_heading import heading_to_quat_for_forward_axis
        heading=ref.new_tensor([facing])
        self.five_heading[ids]=heading_to_quat_for_forward_axis(heading,self.forward_axis,w_last=True)
        self.five_count[ids]=len(times)
        self.hand_slot[ids] = -1
        self.wrist_only[ids] = False
        self.support_mode[ids] = 0
        self.balance_position[ids] = False
        self.balance_world[ids] = False

    def configure_hands(self, ids, world, fractions, side, rotations, seconds, facing, *, wrist_only=False, support_mode=0, balance_position=False, balance_world=False):
        quat = self.five_world.new_tensor(rotations)
        if quat.shape != (len(world), 2, 4) or not torch.allclose(quat.norm(dim=-1),
                torch.ones_like(quat[...,0]), atol=1e-5):
            raise ValueError('Expected unit XYZW rotations for both hands at each time slot')
        self.configure_five(ids, world, fractions, seconds, facing)
        self.hand_slot[ids] = NATIVE.index(side + '_rubber_hand')
        self.hand_rotation[0, :len(world)] = quat
        self.wrist_only[ids] = wrist_only
        self.support_mode[ids] = support_mode
        self.balance_position[ids] = balance_position
        self.balance_world[ids] = balance_world

    def reset_rows(self,ids,state):
        super().reset_rows(ids,state)
        self.five_count[ids]=0

    def hold(self,ids):
        super().hold(ids)
        self.five_count[ids]=0

    def set_location(self,ids,position_xy,seconds):
        super().set_location(ids,position_xy,seconds)
        self.five_count[ids]=0

    def set_steering(self,ids,speed,heading,facing=None):
        super().set_steering(ids,speed,heading,facing)
        self.five_count[ids]=0

    def set_reaching(self,ids,position_xyz,seconds):
        super().set_reaching(ids,position_xyz,seconds)
        self.five_count[ids]=0

    def _pack_prompt(self,env_ids=None):
        packet = self._motion_packet(env_ids)
        carry = getattr(self, 'carry', None)
        if carry is None or self.recovering[0] or (env_ids is not None and not len(env_ids)):
            return packet
        # The submitted five-point packet already translates both wrists.
        # Their local feedback owns attitude. Forcing *both* rotations and
        # braking poses in every future slot competes with torso balancing.
        if carry.get('local_dual_feedback'):
            return packet
        for goal in carry.get('hands', (carry,)):
            hand = self.five_ids[3 if goal['side']=='left' else 4]
            slot = self.body_ids.index(hand)
            masks = packet.target_bodies_masks.view(1,self.slots,5,2)
            local = packet.local_target_bodies_masks.view_as(masks)
            local[:,:,slot,:] = False
            active = packet.target_poses_masks[0].bool()
            if active.any():
                if goal.get('position_only'):
                    masks[0,active,slot,0] = True
                    masks[0,active,slot,1] = False
                    packet.ref_pos[0,active,hand] = packet.ref_pos.new_tensor(goal['xyz'])
                    continue
                masks[0,active,slot,:] = True
                if goal.get('rotations') is not None:
                    count = int(self.five_count[0])
                    if not count or len(goal['rotations']) != count:
                        raise ValueError('Carry orientation and five-point slots disagree')
                    # The motion packet right-aligns the submitted slots. Keep
                    # those indices even after early waypoints expire.
                    rotations = packet.ref_rot.new_tensor(goal['rotations'])
                    live = active[-count:]
                    packet.ref_rot[0,-count:,hand][live] = rotations[live]
                    packet.ref_pos[0,active,hand,2] += goal['height_delta_m']
                    continue
                # During walking retain the five-point translation and replace the
                # palm attitude. Braking needs both world position and attitude.
                if self.feedback_steering is not None and self.feedback_steering.goal is not None:
                    packet.ref_pos[0,active,hand] = packet.ref_pos.new_tensor(goal['xyz'])
                packet.ref_rot[0,active,hand] = packet.ref_rot.new_tensor(goal['xyzw'])
        # Keep global and local positions unchanged. Apply no second motor action.
        if carry.get('idle_palms'):
            active = packet.target_poses_masks[0].bool()
            masks = packet.target_bodies_masks.view(1, self.slots, 5, 2)
            local = packet.local_target_bodies_masks.view_as(masks)
            for foot, rotations in zip(self.five_ids[1:3], carry.get('foot_rotations', ())):
                count = int(self.five_count[0])
                if not count or len(rotations) != count:
                    raise ValueError('Idle pivot and five-point slots disagree')
                slot = self.body_ids.index(foot)
                local[:, :, slot, 1] = False
                masks[0, active, slot, 1] = True
                values = packet.ref_rot.new_tensor(rotations)
                live = active[-count:]
                packet.ref_rot[0, -count:, foot][live] = values[live]
            # For a stationary hold there is no timed five-point arc. Use
            # the live hold slots only, preserving foot positions and yaw.
            for foot, rotation in zip(self.five_ids[1:3], carry.get('level_soles', ())):
                slot = self.body_ids.index(foot)
                local[:, :, slot, 1] = False
                masks[0, active, slot, 1] = True
                packet.ref_rot[0, active, foot] = packet.ref_rot.new_tensor(rotation)
            for side, xyzw in carry['idle_palms'].items():
                hand = self.five_ids[3 if side == 'left' else 4]
                slot = self.body_ids.index(hand)
                local[:, :, slot, 1] = False
                masks[0, active, slot, 1] = True
                arc = carry.get('palm_arc', {}).get(side)
                if arc is None:
                    packet.ref_rot[0, active, hand] = packet.ref_rot.new_tensor(xyzw)
                else:
                    count = int(self.five_count[0])
                    if not count or len(arc) != count:
                        raise ValueError('Palm and five-point slots disagree')
                    live = active[-count:]
                    packet.ref_rot[0, -count:, hand][live] = packet.ref_rot.new_tensor(arc)[live]
        return packet

    def _motion_packet(self,env_ids=None):
        if self.feedback_steering is not None and self.feedback_steering.goal is not None:
            packet = super()._pack_prompt(env_ids)
            if env_ids is None or len(env_ids):
                return self.feedback_steering.pack(packet)
            return packet
        count=int(self.five_count[0])
        # Values 8..15 are reserved for explicit Agent packets. The low bits
        # encode optional left/right wrist orientations and locomotion.
        direct = 8 <= int(self.support_mode[0]) <= 15
        if not count or (not direct and self.recovering[0]) or (env_ids is not None and len(env_ids)==0):
            return super()._pack_prompt(env_ids)
        clock=self._clock()
        hand_index = int(self.hand_slot[0])
        manip = hand_index >= 0
        full_pose = manip and not bool(self.wrist_only[0])
        constrained_body = int(self.support_mode[0]) in (3, 4, 5, 6)
        coordinated_step = int(self.support_mode[0]) == 4
        indices = (hand_index,) if manip and not full_pose else range(len(self.five_ids))
        support_mode = int(self.support_mode[0])
        if direct:
            indices = range(5)
        elif support_mode:
            indices = (range(5) if support_mode in (5, 6) else ((0, 1, 2, hand_index) if support_mode in (3, 4) else
                       ((3, 4) if support_mode == 1 else (0, 3, 4))))
        if bool(self.balance_position[0]) and support_mode in (3, 4):
            indices = range(5)
        goals=[]
        rolling = (getattr(self, 'carry', None) or {}).get('rolling_push') if not manip else None
        world = self.five_world
        deadlines = self.five_deadline
        shift = (getattr(self, 'carry', None) or {}).get('native_shift')
        if not manip and shift and any(shift):
            # Apply a common translation so hand, foot and torso offsets are preserved.
            world = world.clone()
            world[0,:count,:,:2] += world.new_tensor(shift)
        if rolling:
            # A lagging pelvis must never chase expired metre-scale foot goals.
            # Translate the final footprint back along the commanded line,
            # preserving the submitted heading, stance width and stop location.
            horizon = world.new_tensor([.24*(i+1) for i in range(count)])
            deadlines = clock[:,None] + horizon[None,:]
            speed = rolling['speed'] * min(1., .35+rolling['elapsed']*.65) * rolling['scale']
            remaining = rolling['remaining']
            back = (remaining-speed*horizon).clamp_min(0.)
            world = world[:,count-1:count].expand(-1,count,-1,-1).clone()
            world[0,:,:3,:2] -= back[:,None,None]*world.new_tensor(rolling['axis'])
            # Let the torso lead the ankles while applying pressure, taper
            # out the bias before the actual stop target.
            lead = back.clamp_max(.055) * min(1., rolling['elapsed']/1.25) * rolling['scale']
            world[0,:,0,:2] += lead[:,None]*world.new_tensor(rolling['axis'])
            world[0,:,1:3,:2] -= .5*lead[:,None,None]*world.new_tensor(rolling['axis'])
            hands = world.new_tensor([h['xyz'] for h in self.carry['hands']])
            world[0,:,3:] = hands
            world[0,:,3:,:2] += (remaining-back)[:,None,None]*world.new_tensor(rolling['axis'])
        headings = (getattr(self, 'carry', None) or {}).get('headings') if not manip else None
        if headings is not None:
            from protomotions.utils.robot_heading import heading_to_quat_for_forward_axis
            if len(headings) != count:
                raise ValueError('Carry heading and five-point slots disagree')
            heading_quats = heading_to_quat_for_forward_axis(
                world.new_tensor(headings), self.forward_axis, w_last=True)
        # An idle pivot already supplies a leveled heading and orientation
        # cues for both free palms and feet. Send its tilt as well as yaw.
        upright = (not manip and not direct and headings is not None
                   and bool(self.carry.get('palm_arc')))
        for i in range(count):
            deadline=deadlines[:,i]
            active=(clock<deadline) if i<count-1 else torch.ones_like(clock,dtype=torch.bool)
            for j in indices:
                if bool(self.balance_position[0]) and j >= 3 and j != hand_index and i < count - 2:
                    continue
                body = self.five_ids[j]
                rot = self.support_rotations[:,j] if manip and j < 3 else (self.five_heading if j == 0 else None)
                if headings is not None and j == 0:
                    rot = heading_quats[i:i+1]
                if manip and j >= 3:
                    rot = self.hand_rotation[:,i,j-3]
                orientation = manip and not (support_mode == 1 and j != hand_index)
                # Mode 6 retains the seated hand position while freeing its rotation.
                if support_mode in (3, 4, 6):
                    orientation = j < 3 or j == hand_index
                if direct and j >= 3:
                    orientation = bool(support_mode & (1 << (j-3)))
                    rot = self.hand_rotation[:, i, j-3] if orientation else None
                if not orientation and manip:
                    rot = None
                goals.append(BodyGoal(body,self.slots-count+i,deadline,active,
                    position=world[:,i,j],rotation=rot,
                    orientation=(True, False) if upright and j == 0 else (orientation,not manip)))
        canvas=self.config.canvas
        # The checkpoint grounds each pose at its lowest body origin. With both
        # ankles specified, invisible padding must use the same support height.
        ground = (self.five_world[:,0,1:3,2].amin(1) if manip
                  else self.inputs.ground_height(self.body_pos[:,self.anchor]))
        packed = pack_goals(goals,clock=clock,body_count=self.inputs.robot.kinematic_info.num_bodies,
            conditionable_ids=self.body_ids,anchor_id=self.anchor,frames=self.slots,
            style_frames=canvas.style_frames or 0,ground_height=ground,
            velocity=clock.new_zeros(1,2) if full_pose or (constrained_body and not coordinated_step) else None,
            velocity_mask=clock.new_ones((1,1),dtype=torch.bool) if full_pose or (constrained_body and not coordinated_step) else None)
        if full_pose or constrained_body:
            # The native local modality encodes hand pose relative to the planned
            # torso heading. The global modality still carries the world target.
            packed.local_time_offsets = packed.time_offsets
            packed.local_target_times = packed.target_times
            packed.local_target_poses_masks = packed.target_poses_masks
            packed.local_target_bodies_masks = packed.target_bodies_masks.clone()
            if bool(self.balance_position[0]):
                idle_slot = 3 if hand_index == 4 else 4
                idle_body = self.body_ids.index(self.five_ids[idle_slot])
                # The Agent workspace is defined in world metres. Retain only that
                # modality for it; inherited natural avoidance uses the local cue.
                unused = packed.local_target_bodies_masks if bool(self.balance_world[0]) else packed.target_bodies_masks
                unused.view(1, self.slots, len(self.body_ids), 2)[:, :, idle_body, :] = False
        if full_pose:
            # Add the stationary support posture as an untimed native style sample.
            # Only the torso and feet are held at zero velocity.
            from protomotions.envs.obs.masked_mimic import compute_style_pose_samples, apply_style_condition_masks
            style_count = packed.style_frame_masks.shape[1]
            if style_count:
                pos = packed.ref_pos[:,:1].expand(-1,style_count,-1,-1)
                rot = packed.ref_rot[:,:1].expand(-1,style_count,-1,-1)
                body_indices = torch.as_tensor(self.body_ids, device=clock.device)
                raw = compute_style_pose_samples(pos,rot,self.anchor,body_indices)
                packed.style_frame_masks[:] = True
                bits = packed.style_condition_masks
                for body in self.five_ids[:3]:
                    offset = self.body_ids.index(body)*2
                    bits[:,:,offset:offset+2] = True
                bits[:,:,-1] = True
                packed.style_pose_samples, packed.style_velocity_samples = apply_style_condition_masks(
                    raw, packed.style_velocity_samples, bits)
        return packed
