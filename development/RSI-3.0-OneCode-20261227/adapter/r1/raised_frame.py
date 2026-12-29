"""R1 post-motion processing. Capture, pairing and first view stay on the original path."""
from single_frame import (SingleFrame as Source, Measured, calibrated, Image, np, site,
    json, inspect_rim, refine_observation, ensure, dump)
from frame_alignment import raised_camera
import housing
import rim_width


class SingleFrame(Source):
    def process(self,bundle,pair,model):
        if self.log.get("session_frame") not in (2,3):
            return super().process(bundle,pair,model)
        snap,stamp,meta,rgb_data,depth_data=pair
        robot=Measured(bundle,snap)
        rgb,depth,cal=calibrated(meta,rgb_data,depth_data,robot,stamp)
        timing=self.log["synchronization"]
        cal["sync"].update(mode="static_inspection",measurement=timing,
                           clocks=self.log["clock_estimate"],exact_exposure_time=False)
        # Only after A / W, never for the startup or V1 sweep. Prefer the
        # existing registration. The same exposure must supply all geometry.
        if not cal["single_exposure_alignment"]["calibrated"]:
            try:
                cal=raised_camera(robot,depth,cal)
            except (ValueError,np.linalg.LinAlgError) as err:
                self.log["raised_alignment_issue"]=str(err)
        path=self.folder
        Image.fromarray(rgb).save(path/"rgb.png",compress_level=2)
        np.savez_compressed(path/"depth.npz",z=depth)
        site.save(path/"camera.json",cal)
        # An isolated chair measurement is useful for inspection even if a hand
        # is outside the image. It must not become an aligned observation.
        model.request(path,["chair","desk"])
        with np.load(path/"masks.npz",allow_pickle=False) as labels:
            hypotheses=json.loads((path/"wapr.json").read_bytes())["output"]
            rim=inspect_rim(labels,depth,cal["K"],hypotheses,robot.ops.region["grip_point_object_m"])
            self.log["rim"]=rim
        result=robot.register(path)
        if self.quiet_capture(timing):
            housing.complete(robot,result,cal,depth,rgb)
        refine_observation(robot,result,rim,depth,cal,hypotheses,path)
        if self.quiet_capture(timing) and rim.get("fit_issue"):
            rim_width.review(robot,result,rim,depth,cal,hypotheses,path)
            proof=rim.get("refinement",{}).get("width_review")
            if proof:
                self.log["width_review"]=proof
                print("椅背偏宽，两端与下方深度复核通过。实测、模型、允许差值（毫米）",
                      np.round([proof[k]*1000 for k in ("measured_m","model_m","allowed_m")],1),flush=True)
            elif rim.get("width_review_issue"):
                print("椅背宽度复核未通过",rim["width_review_issue"],flush=True)
        site.save(path/"visible-rim.json",rim)
        view=result["vision"]
        align=cal["single_exposure_alignment"]
        view.update(frame_time_s=stamp/1e9,single_exposure_alignment=align)
        static=self.quiet_capture(timing)
        timing["quiet_interval"]=static
        confirmed="independent_check" not in align or result.get("bilateral_shell_check") is True
        if not static or not align["calibrated"] or align["static_mount"] or not confirmed:
            view.update(registered=False,calibration="unknown",guidance=None,
                        reason="camera_or_body_moved" if not static else
                              "missing_bilateral_shell_confirmation" if not confirmed else
                              view.get("reason") or "insufficient_same_frame_shell_geometry")
            if not confirmed:
                robot.last_registration=None
                view["registration_frames"]={}
                result["offset"]=dict(bias=None,source="unknown")
            view.pop("registered_pose",None)
            view.pop("grasp_center_robot_m",None)
        result["hashes"]={file:site.fingerprint(path/file) for file in
                          ("rgb.png","depth.npz","camera.json","masks.npz","wapr.json","sam3.json")}
        ensure(result["hashes"]["rgb.png"]==result["registered_frame"],"frame_changed_after_inference")
        (path/"sensor.json").write_bytes(dump(result))
        self.log["detection"]={k:dict(points=d.get("n"),error=d.get("error"))
                               for k,d in result["details"].items()}
        if "chair" in result["measurement"] and view["registered"]:
            pose=np.asarray(view["registered_pose"],float)
            center=(pose@np.r_[robot.ops.region["grip_point_object_m"],1.])[:3]
            cam=(np.linalg.inv(np.asarray(cal["world_T_camera"]))@np.r_[center,1.])[:3]
            if cam[2]>0 and np.isfinite(cam).all():
                u,v,_=np.asarray(cal["K"])@cam/cam[2]
                self.log["chair_point"]=dict(frame_id=view["frame_id"],source="sam3_wapr_chair_upper",
                    pixel_uv=[round(float(u),1),round(float(v),1)],camera_xyz_m=cam.tolist(),
                    robot_flz_m=view.get("grasp_center_robot_m") if view["registered"] else None,
                    in_view=bool(0<=u<cal["width"] and 0<=v<cal["height"]),dispatchable=False)
                print("椅背上缘中心（正立 RGB 像素）",self.log["chair_point"]["pixel_uv"],
                      "机体坐标（米）",self.log["chair_point"]["robot_flz_m"],flush=True)
        return robot,view

    @staticmethod
    def quiet_capture(timing):
        interval=timing["window"]
        return (interval["peak_joint_change_rad"]<.09 and interval["peak_base_change_m"]<.015 and
                interval["peak_base_rotation_rad"]<.02)
