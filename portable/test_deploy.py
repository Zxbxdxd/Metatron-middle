"""Hermetic installation checks. No SSH, device, GPU, or publisher."""
import sys
from pathlib import Path
import unittest
from unittest.mock import patch
import tempfile
sys.path.insert(0, str(Path(__file__).resolve().parent))
import assets
import native
import paths
import runtime


class Tests(unittest.TestCase):
    def test_scope(self):
        with tempfile.TemporaryDirectory() as td, patch.object(runtime,"STORE",Path(td)), \
                patch.object(runtime,"ARCHIVE",Path(td)/"unused"):
            result=runtime.load_task()
            self.assertEqual(result["scope"],"catalog_only")
            self.assertEqual(len(result["tools"]),4)
            self.assertEqual(result["cells"],2)
            self.assertEqual(result["profile_count"],3)
            self.assertFalse(result["scene_loaded"] or result["robot_output"] or result["motion_authorized"])
            (Path(td)/"chair.mjb").write_bytes(b"partial")
            with self.assertRaisesRegex(ValueError,"partial g0010"):
                runtime.load_task()

    def test_no_invalid_package_fallback(self):
        with tempfile.TemporaryDirectory() as td, patch.object(runtime,"STORE",Path(td)):
            (Path(td)/"g0010.zip").write_bytes(b"wrong")
            with self.assertRaises(ValueError):
                runtime.load_task()

    def test_source_selection(self):
        with tempfile.TemporaryDirectory() as td:
            src=Path(td).resolve()
            (src/"a").write_bytes(b"changed")
            (src/"b").write_bytes(b"correct")
            (src/"alias").symlink_to(src/"b")
            pin=(paths.sha(src/"b"),)
            with self.assertRaises(ValueError):
                assets.locate(src,["a","alias"],pin)
            self.assertEqual(assets.locate(src,["a","b"],pin),src/"b")

    def test_geometry(self):
        with self.assertRaises(ValueError):
            assets.normalized_xml(b'<mujoco><compiler meshdir="meshes"/><include file="other"/></mujoco>')
        specs=assets.specs()
        self.assertEqual(sum(n.endswith(".stl")for n in specs),63)
        self.assertEqual(len(assets.TREES),4)
        self.assertEqual(len(specs),75)

    def test_local_policy(self):
        with tempfile.TemporaryDirectory() as td:
            local=Path(td).resolve()/"site.local.json"
            with patch.object(paths,"CONFIG",local):
                cfg=paths.read(paths.ROOT/"configs/site.example.json")
                paths.save(local,cfg)
                self.assertFalse(paths.config()["motion_authorized"])
                for key,value in (("nic","a/b"),("motion_authorized",True),
                                  ("robot_ipv4","0.0.0.0"),("gpu_uuid","GNU")):
                    paths.save(local,dict(cfg,**{key:value}))
                    with self.assertRaises(ValueError):
                        paths.config()

    def test_binaries(self):
        self.assertEqual(len(native.TARGETS),len(set(native.TARGETS)))
        self.assertFalse(native.CPU & {"r1-owner","mode","switch_once","feedback-reader","listen","model_only"})
        self.assertEqual(native.clean_env()["CUDA_VISIBLE_DEVICES"],"")


if __name__=="__main__":
    unittest.main()
