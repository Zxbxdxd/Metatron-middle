"""Calibrated MuJoCo RGB-D capture. Camera placement never reads the target."""
import json
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image


def calibration(camera, width, height):
    """OpenCV optical axes: +X right, +Y down, +Z forward; depth is Z metres."""
    forward = np.asarray(camera.forward, dtype=float)
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, camera.up)
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    world_T_camera = np.eye(4)
    world_T_camera[:3, :3] = np.column_stack((right, -up, forward))
    world_T_camera[:3, 3] = camera.pos
    top, bottom, near = camera.frustum_top, camera.frustum_bottom, camera.frustum_near
    # An explicit MuJoCo frustum_width is measured from the centre to one side.
    span_x = 2 * camera.frustum_width or (top - bottom) * width / height
    fx, fy = width * near / span_x, height * near / (top - bottom)
    cx = width / 2 - .5 - width * camera.frustum_center / span_x
    cy = height * top / (top - bottom) - .5
    return {'K': [[fx, 0, cx], [0, fy, cy], [0, 0, 1]],
            'world_T_camera': world_T_camera.tolist(), 'width': width, 'height': height,
            'axes': 'OpenCV: right, down, forward', 'depth_unit': 'metre',
            'depth_kind': 'optical_z', 'pixel_origin': 'top_left_pixel_center'}


def _renderer(model, config):
    # Only the new context needs this framebuffer. Keep other views unchanged.
    vis = model.vis.global_
    old = vis.offwidth, vis.offheight
    try:
        vis.offwidth, vis.offheight = config['width'], config['height']
        return mujoco.Renderer(model, config['height'], config['width'])
    finally:
        vis.offwidth, vis.offheight = old


class RGBDCamera:
    def __init__(self, model, config):
        self.model = model
        self.config = config
        self.rig = None
        self.left = self.registration = None
        if 'profile' in config or 'body_T_camera' in config or 'profile_sha256' in config:
            from . import insight9
            insight9.checked(config)
            self.rig = insight9
        self.width, self.height = config['width'], config['height']
        self.renderer = _renderer(model, config)
        self.option = mujoco.MjvOption()
        self.option.geomgroup[3] = 0
        # Sites are simulator instrumentation, not physical scene objects.
        self.option.sitegroup[:] = 0

    def _mount(self, data, renderer, lens):
        body = data.body(self.config['body'])
        pose = self.rig.mounted(lens, body.xpos, body.xmat)
        renderer.update_scene(data, scene_option=self.option)
        self.rig.configure_gl(renderer.scene.camera, pose, lens['K'], lens['width'], lens['height'])
        return pose

    def update_scene(self, data):
        """Update the RGB view only. No extra sensor exposure or physics step."""
        cfg = self.config
        if self.rig:
            return self._mount(data, self.renderer, cfg)
        origin, look = np.asarray(cfg['position_m']), np.asarray(cfg['look_at_m'])
        if cfg.get('body'):
            body = data.body(cfg['body'])
            rotation = body.xmat.reshape(3, 3)
            origin, look = body.xpos + rotation @ origin, body.xpos + rotation @ look
        delta = look - origin
        camera = mujoco.MjvCamera()
        camera.lookat[:] = look
        camera.distance = float(np.linalg.norm(delta))
        camera.azimuth = float(np.degrees(np.arctan2(delta[1], delta[0])))
        camera.elevation = float(np.degrees(np.arcsin(delta[2] / camera.distance)))
        self.renderer.update_scene(data, camera=camera, scene_option=self.option)

    def _depth(self, renderer):
        model = self.model
        original = model.vis.map.znear
        try:
            if self.rig:
                # Renderer converts reverse-Z with model near/far, not the
                # GL camera values. Match the actual frustum during readback.
                model.vis.map.znear = self.rig.NEAR_M / model.stat.extent
            renderer.enable_depth_rendering()
            return renderer.render().copy()
        finally:
            renderer.disable_depth_rendering()
            model.vis.map.znear = original

    def _own_returns(self, renderer, depth):
        # Render the known robot alone at the same instant and in the same lens.
        scene, model = renderer.scene, self.model
        for g in scene.geoms[:scene.ngeom]:
            own = (g.objtype == mujoco.mjtObj.mjOBJ_GEOM and g.objid >= 0
                   and model.body(model.geom_bodyid[g.objid]).name.startswith('robot_1/'))
            if not own:
                g.pos[:] = [0., 0., -1000.]
        predicted = self._depth(renderer)
        return (predicted < 4.) & (np.abs(predicted-depth) < .003)

    def arrays(self, data, *, robot_depth=False):
        """Upright RGB, registered depth in metres, self mask, calibration of this exposure."""
        pose = self.update_scene(data)
        cfg = self.config
        gl_camera = mujoco.mjv_averageCamera(*self.renderer.scene.camera)
        record = calibration(gl_camera, self.width, self.height)
        record.update(time_s=float(data.time), camera_id=cfg['id'],
                      source='simulated_rgbd', extrinsics_source='calibrated_mount_and_robot_proprioception')
        self.renderer.disable_depth_rendering()
        rgb = self.renderer.render()
        own = None
        if self.rig:
            if self.left is None:
                self.registration = self.rig.Registration(cfg)
                self.left = _renderer(self.model, cfg['depth'])
            left_pose = self._mount(data, self.left, cfg['depth'])
            depth = self._depth(self.left)
            far = self.model.stat.extent * self.model.vis.map.zfar
            depth[depth >= far * (1. - 1.e-5)] = 0.
            if robot_depth:
                own = self._own_returns(self.left, depth)
            depth, own = self.registration.align(depth, own=own)
            record.update(K=cfg['K'], world_T_camera=pose.tolist(),
                          profile=cfg['profile'], profile_sha256=cfg['profile_sha256'],
                          calibration_qualified=cfg['calibration_qualified'],
                          orientation=cfg['orientation'], near_m=cfg['near_m'],
                          depth_registration='left_to_rgb_zbuffer', missing_depth=0.,
                          depth_source=dict(width=cfg['depth']['width'], height=cfg['depth']['height'],
                                            K=cfg['depth']['K'], world_T_camera=left_pose.tolist()))
        else:
            depth = self._depth(self.renderer)
            if robot_depth:
                try:
                    own = self._own_returns(self.renderer, depth)
                finally:
                    self.update_scene(data)
        return rgb, depth, own, record

    def capture(self, data, directory, *, robot_depth=False):
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=False)
        rgb, depth, own, record = self.arrays(data, robot_depth=robot_depth)
        Image.fromarray(rgb).save(directory / 'rgb.png')
        if own is not None:
            np.save(directory / 'robot_depth_matches.npy', own)
        np.save(directory / 'depth.npy', depth)
        (directory / 'camera.json').write_text(json.dumps(record, indent=2) + '\n')
        return record

    def close(self):
        if self.left is not None:
            self.left.close()
        self.renderer.close()
