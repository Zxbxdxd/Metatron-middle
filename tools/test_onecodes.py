"""Public catalog regression tests. No simulation, device or network access."""
import copy
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch
from zipfile import ZipFile

sys.path.insert(0, str(Path(__file__).resolve().parent))
import offline
from check_site import compare, content

sys.path.insert(0, str(offline.RUNTIME))
from packages import inspect_package


class CatalogTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = offline.verified_catalog()

    def test_catalog(self):
        rows = self.rows
        self.assertEqual(set(rows), {"g0010", "c0020", "d0030", "g0001", "c0006", "c0012"})
        self.assertEqual({k for k, x in rows.items() if x["group"] == "programs"},
                         {"g0010", "c0020", "d0030"})
        self.assertEqual(len({x["program_version"] for x in rows.values()}), 6)
        self.assertEqual(len({r["id"] for x in rows.values() for r in x["trials"]}), 8)
        for x in rows.values():
            self.assertTrue(x["simulation_only"])
            self.assertFalse(x["production_release"] or x["robot_output"] or
                             x["motion_authorized"] or x["dispatchable"])
            self.assertEqual(x["device_status"], "not_queried")
            self.assertTrue(all(r["accepted"] and r["timed_accepted"] is None for r in x["trials"]))

    def test_routes(self):
        self.assertEqual({k for k, x in self.rows.items() if x["r1_tool_schema_match"]}, {"g0010"})
        self.assertEqual({k for k, x in self.rows.items() if x["protocol_known"]},
                         {"g0001", "c0006", "c0012", "c0020"})
        self.assertEqual(self.rows["d0030"]["accepted_terminal"], "right_lift_hold")
        self.assertEqual(self.rows["d0030"]["tool_count"], 7)
        self.assertFalse(self.rows["d0030"]["release_in_task"])
        self.assertTrue(self.rows["c0020"]["release_in_task"])

    def test_recorded_results(self):
        def metrics(code):
            return self.rows[code]["trials"][0]["recorded_metrics"]
        self.assertEqual((metrics("g0010")["both"], metrics("g0010")["samples"]), (144, 144))
        self.assertAlmostEqual(metrics("c0020")["wheel_m"], 2.05766, places=5)
        self.assertAlmostEqual(metrics("d0030")["terminal_rise_mm"], 94.76, places=2)
        self.assertAlmostEqual(metrics("d0030")["hold_s"], 2.08, places=2)
        self.assertTrue(metrics("d0030")["stage_accepted"])
        self.assertFalse(metrics("d0030")["full_accepted"])

    def test_directory_and_single_program_zip(self):
        with tempfile.TemporaryDirectory() as tmp:
            for k, report in self.rows.items():
                folder = offline.ROOT / report["path"]
                path = Path(tmp) / (k + ".zip")
                with ZipFile(path, "w") as z:
                    for member in folder.rglob("*"):
                        if member.is_file():
                            z.write(member, member.relative_to(folder).as_posix())
                self.assertEqual(offline.inspect(path), offline.inspect(folder))

    def test_reject_multi_root(self):
        with self.assertRaisesRegex(ValueError, "ambiguous_package_root"):
            inspect_package(offline.CATALOG)

    def test_d01_identity(self):
        src = offline.ROOT / self.rows["d0030"]["path"]
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / "sample"
            shutil.copytree(src, folder)
            real = json.loads((folder / "onecode.json").read_bytes())
            manifest = json.loads((folder / "manifest.json").read_bytes())
            for key, value in (("robot_output", True), ("simulation_only", False)):
                (folder / "manifest.json").write_text(json.dumps(dict(manifest, **{key: value})))
                with self.assertRaisesRegex(ValueError, "source_permission_conflict"):
                    inspect_package(folder)
            (folder / "manifest.json").write_text(json.dumps(manifest))
            for origin in ("other", [], None):
                changed = copy.deepcopy(real)
                changed["origin"] = origin
                (folder / "onecode.json").write_text(json.dumps(changed))
                with self.assertRaisesRegex(ValueError, "unsupported_origin"):
                    inspect_package(folder)

    def test_altered_data(self):
        with tempfile.TemporaryDirectory() as tmp:
            altered = Path(tmp) / "onecodes"
            shutil.copytree(offline.CATALOG, altered)
            with patch.object(offline, "CATALOG", altered):
                (altered / "index.json").write_bytes(b"{}")
                with self.assertRaisesRegex(ValueError, "digest mismatch"):
                    offline.verified_catalog()
                (altered / "verify.py").write_text('raise RuntimeError("must not execute")')
                with self.assertRaisesRegex(ValueError, "Unexpected bundled file"):
                    offline.verified_catalog()

    def test_site_inventory(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp).resolve()
            self.assertTrue(all(not m["manifest_match"] and m["counts"]["missing"] == m["total"]
                                for m in compare(root).values()))
            (root / "link").symlink_to(offline.CATALOG)
            self.assertEqual(content(root, Path("link/index.json")), "review")


if __name__ == "__main__":
    unittest.main()
