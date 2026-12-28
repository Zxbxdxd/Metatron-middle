"""Hand control through six MuJoCo actuators only; no external grasp forces."""
import copy
import numpy as np
import mujoco

from .model import HandProfile


class HandController:
    def __init__(self, model, profile, prefix=""):
        self.model = model
        self.profile = HandProfile(profile)
        self.prefix = prefix
        self.qadr = np.array([model.joint(prefix+n).qposadr[0] for n in self.profile.names], dtype=int)
        self.vadr = np.array([model.joint(prefix+n).dofadr[0] for n in self.profile.names], dtype=int)
        self.aids = np.array([model.actuator(prefix+n).id for n in self.profile.active], dtype=int)
        self.active_rows = [self.profile.names.index(n) for n in self.profile.active]
        self.state = {"profile_sha256": profile["profile_sha256"], "target": self.profile.lower.copy(),
                      "command": self.profile.lower.copy(), "trajectory": [], "elapsed": 0., "cursor": 0}

    def set_hand_joints(self, targets):
        self.state["target"] = self.profile.vector(targets)
        self.state.update(trajectory=[], elapsed=0., cursor=0)

    def execute_hand_trajectory(self, points):
        trajectory = []
        previous_t, previous_q = 0., self.state["command"].copy()
        for point in points:
            t = float(point["time_s"])
            q = self.profile.vector(point["joints"])
            if not np.isfinite(t) or t <= previous_t:
                raise ValueError("Trajectory times must be finite, positive and increasing")
            if np.any(np.abs(q-previous_q)/(t-previous_t) > self.profile.speed+1e-8):
                raise ValueError("Trajectory exceeds coupled velocity limits")
            trajectory.append({"time_s": t, "q": q.copy()})
            previous_t, previous_q = t, q
        if not trajectory:
            raise ValueError("Empty hand trajectory")
        self.state.update(trajectory=trajectory, start=self.state["command"].copy(), elapsed=0., cursor=0)

    def step(self, data, dt):
        if not np.isfinite(dt) or dt <= 0:
            raise ValueError("Invalid control timestep")
        s = self.state
        if s["trajectory"]:
            s["elapsed"] += dt
            while s["cursor"] < len(s["trajectory"])-1 and s["elapsed"] > s["trajectory"][s["cursor"]]["time_s"]:
                s["cursor"] += 1
            i = s["cursor"]
            prev_t = s["trajectory"][i-1]["time_s"] if i else 0.
            prev_q = s["trajectory"][i-1]["q"] if i else s["start"]
            nxt = s["trajectory"][i]
            alpha = np.clip((s["elapsed"]-prev_t)/(nxt["time_s"]-prev_t), 0, 1)
            s["target"] = prev_q + alpha*(nxt["q"]-prev_q)
        s["command"] += np.clip(s["target"]-s["command"], -self.profile.speed*dt, self.profile.speed*dt)
        data.ctrl[self.aids] = s["command"]

    def observe_hand(self, data):
        q = data.qpos[self.qadr].copy()
        u = q[self.active_rows]
        return {"side": self.profile.side, "joints_rad": dict(zip(self.profile.names, q.tolist())),
                "velocities_rad_s": dict(zip(self.profile.names, data.qvel[self.vadr].tolist())),
                "actuator_force_nm": dict(zip(self.profile.active, data.actuator_force[self.aids].tolist())),
                "command_rad": dict(zip(self.profile.active, self.state["command"].tolist())),
                "coupling_error_rad": float(np.max(np.abs(q-self.profile.expand(u)))),
                "trajectory_cursor": self.state["cursor"], "elapsed_s": self.state["elapsed"],
                "profile_sha256": self.state["profile_sha256"]}

    def capture(self):
        return copy.deepcopy(self.state)

    def restore(self, state):
        if state["profile_sha256"] != self.state["profile_sha256"]:
            raise ValueError("Hand controller version mismatch")
        self.state = copy.deepcopy(state)
