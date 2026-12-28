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
import field
from zipfile import ZipFile,ZipInfo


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

    def test_field_kit(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td)
            kit=root/"kit.zip"
            info=ZipInfo("dir/file")
            info.external_attr=0o100600<<16
            with ZipFile(kit,"w") as z:
                z.writestr(info,b"pins")
            src=root/"known"
            src.write_bytes(b"pins")
            expected={Path("dir/file"):paths.sha(src)}
            field.unpack(kit,root/"layout",expected)
            self.assertEqual((root/"layout/dir/file").read_bytes(),b"pins")
            with self.assertRaisesRegex(ValueError,"mismatch"):
                field.unpack(kit,root/"other",{Path("dir/file"):"0"*64})
            with ZipFile(kit,"a") as z:
                z.writestr("../escape",b"outside")
            with self.assertRaisesRegex(ValueError,"membership"):
                field.unpack(kit,root/"bad",expected)
            self.assertFalse((root/"escape").exists())

    def test_manifest_rejects_duplicate_or_escape(self):
        with tempfile.TemporaryDirectory() as td:
            f=Path(td)/"pins"
            for names in (("a","a"),("../a",),("/abs",)):
                f.write_text("".join("0"*64+"  "+v+"\n" for v in names))
                with self.assertRaisesRegex(ValueError,"invalid manifest"):
                    field.pins(f)

    def test_field_profile(self):
        self.assertTrue(set(field.host_map().values())<=set(native.TARGETS))
        self.assertEqual(len(field.SEALS),6)
        self.assertEqual(len(field.pins(field.KIT)),565)
        self.assertEqual(len(field.pins(paths.ROOT/"configs/field-wheels.sha256")),61)
        with tempfile.TemporaryDirectory(dir=paths.ROOT) as td, patch.object(paths,"CONFIG",Path(td)/"site.json"), \
                patch.object(paths.subprocess,"check_output",side_effect=AssertionError("GPU probe")):
            paths.configure(probe_gpu=False)
            self.assertIsNone(paths.config()["gpu_uuid"])

    def test_binaries(self):
        self.assertEqual(len(native.TARGETS),len(set(native.TARGETS)))
        self.assertFalse(native.CPU & {"r1-owner","mode","switch_once","feedback-reader","listen","model_only"})
        self.assertEqual(native.clean_env()["CUDA_VISIBLE_DEVICES"],"")


if __name__=="__main__":
    unittest.main()
