import hashlib
import json
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / "assets"
TRAINING = ASSETS / "training"
sys.path.insert(0, str(ROOT / "scripts"))

from tron2_arm_profile import FIELDS as ARM_FIELDS, isaaclab_arm_actuator_kwargs, load_arm_dynamics, load_arm_profile  # noqa: E402


TRAINING_URDFS = (
    "model5200_official_aligned_20261023_importer_runtime.urdf",
    "model5200_official_aligned_20261023_icp.source.urdf",
)

EXPECTED_ARM_KP = {
    "proximal_pitch_R_Joint": 420.0,
    "proximal_roll_R_Joint": 420.0,
    "proximal_yaw_R_Joint": 400.0,
    "elbow_R_Joint": 400.0,
    "wrist_yaw_R_Joint": 300.0,
    "wrist_pitch_R_Joint": 200.0,
    "wrist_roll_R_Joint": 150.0,
}

EXPECTED_ARM_KD = {
    "proximal_pitch_R_Joint": 12.0,
    "proximal_roll_R_Joint": 12.0,
    "proximal_yaw_R_Joint": 15.0,
    "elbow_R_Joint": 15.0,
    "wrist_yaw_R_Joint": 10.0,
    "wrist_pitch_R_Joint": 10.0,
    "wrist_roll_R_Joint": 10.0,
}

EXPECTED_HAND_LIMITS_DEG = {
    "right_thumb_CMP_joint": (0.0, 110.0),
    "right_thumb_CMR_joint": (0.0, 106.0),
    "right_thumb_MCP_joint": (-4.0, 76.0),
    "right_thumb_PIP_joint": (-15.0, 89.0),
    "right_thumb_DIP_joint": (-9.0, 100.0),
    "right_index_MPR_joint": (-10.0, 30.0),
    "right_index_MCP_joint": (-5.0, 90.0),
    "right_index_PIP_joint": (-8.0, 91.0),
    "right_index_DIP_joint": (-18.0, 91.0),
    "right_middle_MPR_joint": (-20.0, 25.0),
    "right_middle_MCP_joint": (-5.0, 90.0),
    "right_middle_PIP_joint": (-8.0, 91.0),
    "right_middle_DIP_joint": (-18.0, 91.0),
    "right_ring_MPR_joint": (-25.0, 20.0),
    "right_ring_MCP_joint": (-5.0, 90.0),
    "right_ring_PIP_joint": (-8.0, 91.0),
    "right_ring_DIP_joint": (-18.0, 91.0),
    "right_little_MPR_joint": (-30.0, 10.0),
    "right_little_MCP_joint": (-5.0, 90.0),
    "right_little_PIP_joint": (-8.0, 91.0),
    "right_little_DIP_joint": (-18.0, 91.0),
}


class TrainingAssetUpdateTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arm_doc = load_arm_dynamics()
        cls.arm_joints = load_arm_profile()
        cls.training_manifest = json.loads((TRAINING / "manifest.json").read_text(encoding="utf-8"))
        cls.root_manifest = json.loads((ASSETS / "manifest.json").read_text(encoding="utf-8"))

    def test_arm_sidecar_gains_match_robot_config_and_urdfs_omit_dynamics(self):
        self.assertEqual(set(self.arm_joints), set(EXPECTED_ARM_KP))
        for jname, values in self.arm_joints.items():
            self.assertEqual(set(values), set(ARM_FIELDS), jname)
            self.assertEqual(values["kp"], EXPECTED_ARM_KP[jname], jname)
            self.assertEqual(values["kd"], EXPECTED_ARM_KD[jname], jname)
            self.assertGreater(values["armature"], 0.0, jname)
            self.assertGreater(values["viscous_damping"], 0.0, jname)
            self.assertGreater(values["friction"], 0.0, jname)

        for urdf_name in TRAINING_URDFS:
            root = ET.parse(TRAINING / urdf_name).getroot()
            self.assertEqual(len(root.findall(".//dynamics")), 0, urdf_name)
            joints = {j.get("name"): j for j in root.findall("joint")}
            for jname, values in self.arm_joints.items():
                j = joints[jname]
                dyn = j.find("dynamics")
                lim = j.find("limit")
                self.assertIsNone(dyn, f"{urdf_name}:{jname}")
                self.assertAlmostEqual(float(lim.get("effort")), values["effort_limit"], places=7)
                self.assertAlmostEqual(float(lim.get("velocity")), values["velocity_limit"], places=7)

        kwargs = isaaclab_arm_actuator_kwargs()
        self.assertEqual(
            set(kwargs),
            {"stiffness", "damping", "armature", "friction", "viscous_friction", "effort_limit_sim", "velocity_limit_sim"},
        )
        self.assertEqual(kwargs["stiffness"], EXPECTED_ARM_KP)
        self.assertEqual(kwargs["damping"], EXPECTED_ARM_KD)

    def test_hand_joint_limits_match_upstream_20261107(self):
        for urdf_name in TRAINING_URDFS:
            root = ET.parse(TRAINING / urdf_name).getroot()
            joints = {j.get("name"): j for j in root.findall("joint")}
            for jname, (lo_deg, hi_deg) in EXPECTED_HAND_LIMITS_DEG.items():
                lim = joints[jname].find("limit")
                self.assertAlmostEqual(float(lim.get("lower")), math.radians(lo_deg), places=10, msg=f"{urdf_name}:{jname}")
                self.assertAlmostEqual(float(lim.get("upper")), math.radians(hi_deg), places=10, msg=f"{urdf_name}:{jname}")

    def test_preserved_merging_and_updated_collisions(self):
        for urdf_name, expected_links in ((TRAINING_URDFS[0], 32), (TRAINING_URDFS[1], 37)):
            root = ET.parse(TRAINING / urdf_name).getroot()
            links = {l.get("name"): l for l in root.findall("link")}
            self.assertEqual(len(links), expected_links)
            # Preserved static rigid-body merging & wrist camera bracket/D405 & adapter flange
            self.assertAlmostEqual(float(links["base_Link"].find("inertial/mass").get("value")), 53.4949868056, places=6)
            self.assertEqual(len(links["base_Link"].findall("visual")), 44)
            self.assertAlmostEqual(float(links["wrist_roll_R_Link"].find("inertial/mass").get("value")), 0.264939446617, places=6)
            self.assertEqual(len(links["wrist_roll_R_Link"].findall("visual")), 3)
            self.assertEqual(
                links["right_adapter_link"].find("collision/geometry/mesh").get("filename"),
                "meshes/model5200_collision/right_adapter_single_convex.obj",
            )
            # Updated arm collision meshes
            self.assertEqual(
                links["proximal_yaw_R_Link"].find("collision/geometry/mesh").get("filename"),
                "meshes/tron2/proximal_yaw_R_Link_collision.STL",
            )
            self.assertEqual(
                links["wrist_roll_R_Link"].find("collision/geometry/mesh").get("filename"),
                "meshes/tron2/wrist_roll_R_Link_collision.STL",
            )
            # Updated hand 144-hull optimized collisions + 9 arm/base/adapter = 153
            self.assertEqual(len(root.findall(".//collision")), 153)
            self.assertEqual(len(links["right_hand_base_link"].findall("collision")), 42)
            self.assertEqual(len(links["right_thumb_CMR_Link"].findall("collision")), 3)
            self.assertEqual(len(links["right_index_PIP_Link"].findall("collision")), 7)

    def test_assembly_and_scene_sync_bilateral_limits_and_arm_dynamics(self):
        asm = ET.parse(ASSETS / "assembly.urdf").getroot()
        scene = ET.parse(ASSETS / "scene.xml").getroot()
        self.assertEqual(len(asm.findall(".//dynamics")), 0)
        asm_j = {j.get("name"): j for j in asm.findall("joint")}
        scene_j = {j.get("name"): j for j in scene.findall(".//joint") if j.get("name")}
        # Assembly URDF omits <dynamics> (avoiding Isaac Sim 5.x legacy physxJoint:jointFriction);
        # scene.xml keeps MuJoCo armature/damping/frictionloss on bilateral 14 arm joints.
        for right_name, vals in self.arm_joints.items():
            for jname in (right_name, right_name.replace("_R_", "_L_")):
                self.assertIsNone(asm_j[jname].find("dynamics"), jname)
                sj = scene_j[jname]
                self.assertAlmostEqual(float(sj.get("armature")), vals["armature"], places=7)
                self.assertAlmostEqual(float(sj.get("damping")), vals["viscous_damping"], places=7)
                self.assertAlmostEqual(float(sj.get("frictionloss")), vals["friction"], places=7)
        # Bilateral 42 hand joints carry upstream 2026-11-07 limits
        for right_name, (lo_deg, hi_deg) in EXPECTED_HAND_LIMITS_DEG.items():
            for jname in (right_name, right_name.replace("right_", "left_", 1)):
                lim = asm_j[jname].find("limit")
                self.assertAlmostEqual(float(lim.get("lower")), math.radians(lo_deg), places=10, msg=jname)
                self.assertAlmostEqual(float(lim.get("upper")), math.radians(hi_deg), places=10, msg=jname)
                s_lo, s_hi = (float(v) for v in scene_j[jname].get("range").split())
                self.assertAlmostEqual(s_lo, math.radians(lo_deg), places=10, msg=jname)
                self.assertAlmostEqual(s_hi, math.radians(hi_deg), places=10, msg=jname)

    def test_all_manifests_and_mesh_closures_verify(self):
        # Full assembly hash matches manifest
        self.assertEqual(
            hashlib.sha256((ASSETS / "assembly.urdf").read_bytes()).hexdigest(),
            "9bc8ed573865378cf7dbe83248562e0f965d17ca0d15cf051094faecb3fab28a",
        )
        self.assertEqual(
            hashlib.sha256((ASSETS / "scene.xml").read_bytes()).hexdigest(),
            self.root_manifest["source_scene_sha256"],
        )
        # Training manifest files & URDFs
        for key, record in self.training_manifest["files"].items():
            path = (TRAINING / key).resolve()
            self.assertTrue(path.is_file(), key)
            self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(), record["sha256"], key)
        for key in ("training_source_urdf", "isaac_runtime_urdf"):
            rec = self.training_manifest[key]
            self.assertEqual(hashlib.sha256((ROOT / rec["path"]).read_bytes()).hexdigest(), rec["sha256"], key)
        # Runtime URDF mesh closure
        rt_root = ET.parse(TRAINING / TRAINING_URDFS[0]).getroot()
        meshes = {node.get("filename") for node in rt_root.findall(".//mesh")}
        self.assertEqual(len(meshes), self.training_manifest["mesh_closure_count"])
        for m in meshes:
            self.assertTrue((TRAINING / m).is_file(), m)
        # Root assets/manifest.json every entry matches SHA-256
        for rel, record in self.root_manifest["files"].items():
            path = (ROOT / rel).resolve()
            self.assertTrue(path.is_file(), rel)
            self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(), record["sha256"], rel)

    def test_bilateral_palm_thumb_collisions_symmetric_and_no_cross_side_refs(self):
        asm = ET.parse(ASSETS / "assembly.urdf").getroot()
        scene = ET.parse(ASSETS / "scene.xml").getroot()
        asm_links = {l.get("name"): l for l in asm.findall("link")}
        for suf, expected_cols in (
            ("hand_base_link", 161),
            ("thumb_CMP_Link", 1),
            ("thumb_CMR_Link", 32),
            ("thumb_MCP_Link", 3),
            ("thumb_PIP_Link", 3),
            ("thumb_DIP_Link", 2),
        ):
            self.assertEqual(len(asm_links[f"left_{suf}"].findall("collision")), expected_cols, suf)
            self.assertEqual(len(asm_links[f"right_{suf}"].findall("collision")), expected_cols, suf)

        # Ensure zero left/right cross-side mesh references in assembly.urdf and scene.xml
        mesh_by_name = {m.get("name"): m.get("file") for m in scene.findall("asset/mesh")}
        for l in asm.findall("link"):
            lname = l.get("name", "")
            side = "left" if lname.startswith("left_") or "_L_" in lname else ("right" if lname.startswith("right_") or "_R_" in lname else None)
            if not side:
                continue
            other = "right" if side == "left" else "left"
            for m in l.findall(".//mesh"):
                fn = m.get("filename", "")
                self.assertNotIn(f"/{other}/", fn, f"{lname}: {fn}")
                self.assertFalse(Path(fn).name.startswith(f"{other}_"), f"{lname}: {fn}")
        for b in scene.findall(".//body"):
            bname = b.get("name", "")
            side = "left" if bname.startswith("left_") or "_L_" in bname else ("right" if bname.startswith("right_") or "_R_" in bname else None)
            if not side:
                continue
            other = "right" if side == "left" else "left"
            for g in b.findall("geom"):
                mn = g.get("mesh")
                if mn and mn in mesh_by_name:
                    fn = mesh_by_name[mn]
                    self.assertNotIn(f"/{other}/", fn, f"{bname}: {mn} -> {fn}")
                    self.assertFalse(Path(fn).name.startswith(f"{other}_"), f"{bname}: {mn} -> {fn}")

    def test_revo3_mt_utl1_utr1_tactile_sidecar_and_urdf(self):
        doc = json.loads((ASSETS / "revo3_mt_tactile_points.json").read_text(encoding="utf-8"))
        self.assertEqual(doc["hardware_models"]["left"], "UTL1")
        self.assertEqual(doc["hardware_models"]["right"], "UTR1")
        asm = ET.parse(ASSETS / "assembly.urdf").getroot()
        asm_mt = ET.parse(ASSETS / "assembly_mt_touch.urdf").getroot()
        asm_links = {l.get("name") for l in asm.findall("link")}
        mt_links = {l.get("name"): l for l in asm_mt.findall("link")}
        self.assertEqual(len(asm_mt.findall(".//dynamics")), 0)
        self.assertEqual(len(asm_mt.findall(".//collision")), len(asm.findall(".//collision")))
        self.assertEqual(len(mt_links) - len(asm_links), 534 * 2)
        for side, hw in (("left", "UTL1"), ("right", "UTR1")):
            cnt = doc["counts"][side]
            self.assertEqual(cnt["hardware"], hw)
            self.assertEqual(cnt["total"], 534)
            self.assertEqual(cnt["by_region"], {"palm": 71, "fingerpad_main": 265, "fingerpad_sub": 83, "fingertip": 115})
            pts = doc["hands"][side]["points"]
            self.assertEqual(len(pts), 534)
            for p in pts:
                self.assertIn(p["body_link"], asm_links)
                self.assertIn(p["link"], mt_links)
                self.assertIsNone(mt_links[p["link"]].find("collision"))
                self.assertIsNone(mt_links[p["link"]].find("inertial"))
        for m in asm_mt.findall(".//mesh"):
            self.assertTrue((ASSETS / m.get("filename")).is_file(), m.get("filename"))


if __name__ == "__main__":
    unittest.main()
