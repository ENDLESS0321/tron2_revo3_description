import json
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / "assets"
sys.path.insert(0, str(ROOT / "viewers"))

from _runtime import _load_urdf_model, assembly, load_training_model, set_pose, verify_assets  # noqa: E402


class ReleaseAssetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.urdf = ET.parse(ASSETS / "assembly.urdf").getroot()
        cls.scene = ET.parse(ASSETS / "scene.xml").getroot()
        cls.runtime = json.loads((ASSETS / "runtime.json").read_text())

    def link(self, name):
        return self.urdf.find(f"./link[@name='{name}']")

    def joint(self, name):
        return self.urdf.find(f"./joint[@name='{name}']")

    def scene_body(self, name):
        return self.scene.find(f".//body[@name='{name}']")

    def color(self, link_name):
        material = self.link(link_name).find("./visual/material")
        color = material.find("color")
        if color is None:
            color = self.urdf.find(f"./material[@name='{material.get('name')}']/color")
        return color.get("rgba")

    def test_manifest_and_models_load(self):
        self.assertEqual(verify_assets()["referenced_meshes"], 404)
        urdf = _load_urdf_model(ASSETS / "assembly.urdf")
        scene = mujoco.MjModel.from_xml_path(str(ASSETS / "scene.xml"))
        self.assertEqual((urdf.nq, scene.nq, scene.ncam), (58, 58, 6))

    def test_runtime_models_and_release_metadata_are_synchronized(self):
        manifest = json.loads((ASSETS / "manifest.json").read_text())
        self.assertEqual(self.runtime["release"], manifest["release"])
        self.assertEqual(self.runtime["pose"], self.runtime["models"]["full"]["display_pose"])
        for name, expected in (("full", (58, 6)), ("training", (28, 0))):
            model, data, cfg = assembly(name)
            self.assertEqual((model.nq, model.ncam), expected)
            self.assertEqual(len(cfg["cameras"]), 3 if name == "full" else 0)
            self.assertEqual(cfg["selected_asset"], self.runtime["models"][name]["preview"])
            for joint_name, value in cfg["pose"].items():
                joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
                self.assertGreaterEqual(joint_id, 0)
                self.assertAlmostEqual(data.qpos[model.jnt_qposadr[joint_id]], value)
            set_pose(model, data, {})
            np.testing.assert_allclose(data.qpos, model.qpos0)
        self.assertEqual(verify_assets()["training_referenced_meshes"], 198)

    def test_training_camera_selection_is_rejected_before_render(self):
        import subprocess

        result = subprocess.run([sys.executable, str(ROOT / "viewers/_viewer.py"),
                                 "--mode", "cameras", "--model", "training", "--check"],
                                capture_output=True, text=True, check=False)
        self.assertEqual(result.returncode, 2)
        self.assertIn("supported only for assembly preview", result.stderr)

    def test_table_top_is_45_cm_below_robot_origin(self):
        urdf_origin = self.joint("world_to_base").find("origin")
        urdf_base_z = float(urdf_origin.get("xyz").split()[2])
        scene_base_z = float(self.scene_body("base_Link").get("pos").split()[2])
        table = self.scene.find("./worldbody/geom[@name='work_table']")
        table_center_z = float(table.get("pos").split()[2])
        table_half_height = float(table.get("size").split()[2])
        table_top_z = table_center_z + table_half_height
        self.assertAlmostEqual(urdf_base_z, 1.20035)
        self.assertAlmostEqual(scene_base_z - table_top_z, 0.45)
        layout = self.runtime["world_layout"]
        np.testing.assert_allclose(np.fromstring(table.get("size"), sep=" ") * 2, layout["table_size"])
        np.testing.assert_allclose(np.fromstring(table.get("pos"), sep=" "), layout["table_center"])
        np.testing.assert_allclose(np.fromstring(self.scene_body("base_Link").get("pos"), sep=" "), layout["base_pos"])
        np.testing.assert_allclose(np.fromstring(self.scene_body("base_Link").get("quat"), sep=" "), layout["base_quat_wxyz"])
        self.assertAlmostEqual(table_top_z, 0.507)
        for cube in self.scene.findall("./worldbody/geom"):
            if cube.get("name", "").startswith("test_cube_"):
                bottom_z = float(cube.get("pos").split()[2]) - float(cube.get("size").split()[2])
                self.assertAlmostEqual(bottom_z, table_top_z)


    def test_default_urdf_is_exact_approved_artifact(self):
        import hashlib

        expected = "e2b84835786aa5ccf21dac63c64afa23e53d19113152067acbc7872692ffe07e"
        self.assertEqual(hashlib.sha256((ASSETS / "assembly.urdf").read_bytes()).hexdigest(), expected)
        self.assertFalse((ASSETS / "assembly_bilateral_axis180.urdf").exists())
        origin = self.joint("world_to_base").find("origin")
        self.assertAlmostEqual(float(origin.get("xyz").split()[2]), 1.20035)

    def test_bilateral_mounts_preserve_finger_axis_and_mating_positions(self):
        for side, expected_palm in (("left", [1, 0, 0]), ("right", [1, 0, 0])):
            adapter = self.joint(f"{side}_adapter_mount").find("origin")
            hand = self.joint(f"{side}_hand_base_joint").find("origin")
            np.testing.assert_allclose(np.fromstring(adapter.get("xyz"), sep=" "), [-0.0317, 0, -0.0812])
            combined = Rotation.from_euler("xyz", np.fromstring(adapter.get("rpy"), sep=" ")).as_matrix() @ Rotation.from_euler("xyz", np.fromstring(hand.get("rpy"), sep=" ")).as_matrix()
            np.testing.assert_allclose(combined[:, 2], [0, 0, -1], atol=1e-10)
            np.testing.assert_allclose(combined[:, 0], expected_palm, atol=1e-10)

    def test_urdf_and_scene_mount_poses_match(self):
        models = [_load_urdf_model(ASSETS / "assembly.urdf"),
                  mujoco.MjModel.from_xml_path(str(ASSETS / "scene.xml"))]
        states = [mujoco.MjData(model) for model in models]
        # Exercise both zero and nonzero arm poses using joint names, not ordering.
        for angle in (0.0, 0.2):
            for model, data in zip(models, states):
                for joint_id in range(model.njnt):
                    name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
                    if name and any(part in name for part in ("shoulder", "elbow", "wrist")):
                        data.qpos[model.jnt_qposadr[joint_id]] = angle
                mujoco.mj_forward(model, data)
            for side in ("left", "right"):
                for suffix in ("adapter_link", "hand_base_link", "wrist_camera_mount_frame"):
                    name = f"{side}_{suffix}"
                    ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
                           for model in models]
                    self.assertTrue(all(body_id >= 0 for body_id in ids))
                    layout = self.runtime["world_layout"]
                    wxyz = layout["base_quat_wxyz"]
                    rotation = Rotation.from_quat([*wxyz[1:], wxyz[0]]).as_matrix()
                    expected_pos = rotation @ (states[0].xpos[ids[0]] - [0, 0, 1.20035]) + layout["base_pos"]
                    expected_rotation = rotation @ states[0].xmat[ids[0]].reshape(3, 3)
                    np.testing.assert_allclose(expected_pos, states[1].xpos[ids[1]], atol=1e-9)
                    np.testing.assert_allclose(expected_rotation, states[1].xmat[ids[1]].reshape(3, 3), atol=1e-9)

    def test_training_asset_is_exact_runtime_with_portable_verified_closure(self):
        import hashlib

        path = ASSETS / "training/model5200_official_aligned_20261023_importer_runtime.urdf"
        record = self.runtime["models"]["training"]
        self.assertEqual(record["urdf"], "training/model5200_official_aligned_20261023_importer_runtime.urdf")
        self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(),
                         "35c8fe1ea989f23744103a409eab1f389b97601d028748947e61c2f246799f95")
        root = ET.parse(path).getroot()
        self.assertEqual((len(root.findall("link")), len(root.findall("joint")),
                          len(root.findall(".//collision"))), (32, 31, 153))
        moving = [joint for joint in root.findall("joint") if joint.get("type") != "fixed"]
        self.assertEqual(len(moving), 28)
        manifest = json.loads((ASSETS / "training/manifest.json").read_text())
        self.assertEqual(manifest["training_source_urdf"]["sha256"],
                         "6b14fcc91e667ae1009d5e3101b36eff6d2bd38df72d02879f9e0ca57562bdb8")
        self.assertEqual(manifest["mesh_closure_count"], 198)
        for mesh in {node.get("filename") for node in root.findall(".//mesh")}:
            self.assertTrue((path.parent / mesh).is_file(), mesh)
        self.assertEqual(load_training_model().nq, 28)

    def test_reference_palette_is_applied(self):
        self.assertEqual(self.color("base_Link"), "0.15 0.16 0.17 1")
        self.assertEqual(self.color("left_adapter_link"), "0.42 0.20 0.68 1")
        self.assertEqual(self.color("right_adapter_link"), "0.42 0.20 0.68 1")
        self.assertEqual(self.color("left_hand_base_link"), "0.72 0.74 0.78 1")
        self.assertEqual(self.color("left_index_MPR_Link"), "0.72 0.74 0.78 1")
        self.assertEqual(self.color("left_index_MCP_Link"), "0.72 0.74 0.78 1")

    def test_head_camera_is_d455(self):
        mesh = self.link("head_camera_link").find("./visual/geometry/mesh")
        self.assertEqual(mesh.get("filename"), "meshes/cameras/d455_visual_mm.stl")
        self.assertEqual(mesh.get("scale"), "0.001 0.001 0.001")
        self.assertEqual(
            self.joint("head_camera_link_joint").find("origin").get("xyz"),
            "0.01115 0.0475 0.0145",
        )
        self.assertEqual(
            self.joint("head_camera_color_joint").find("origin").get("xyz"),
            "0 -0.059 0",
        )
        required_frames = {
            "head_camera_depth_optical_frame",
            "head_camera_color_optical_frame",
            "head_camera_infra1_optical_frame",
            "head_camera_infra2_optical_frame",
            "head_camera_accel_optical_frame",
            "head_camera_gyro_optical_frame",
            "head_camera_imu_optical_frame",
        }
        links = {node.get("name") for node in self.urdf.findall("link")}
        self.assertTrue(required_frames <= links)
        self.assertNotIn("d435i_visual_m.obj", ET.tostring(self.urdf, encoding="unicode"))

    def test_d455_mesh_and_runtime_parameters(self):
        mesh = trimesh.load_mesh(ASSETS / "meshes/cameras/d455_visual_mm.stl", process=False)
        self.assertAlmostEqual(mesh.extents[0], 124.0, delta=0.01)
        self.assertAlmostEqual(mesh.extents[1], 29.0, delta=0.01)
        self.assertAlmostEqual(mesh.extents[2], 26.0, delta=0.01)
        head = next(camera for camera in self.runtime["cameras"] if camera["name"] == "head")
        self.assertEqual(head["model"], "D455")
        self.assertEqual(head["color_fov_deg"], [90, 65])
        self.assertEqual(head["depth_fov_deg"], [87, 58])
        self.assertEqual(head["depth_range_m"], [0.6, 6.0])

    def test_hands_and_wrist_camera_brackets_are_flipped_about_finger_axis(self):
        expected_urdf_rpy = {
            "left_hand_base_joint": "-1.57079632679 -1.57079632679 0",
            "right_hand_base_joint": "-1.57079632679 1.57079632679 0",
            "left_wrist_camera_reference_joint": "1.57079632679 0 1.57079632679979",
            "right_wrist_camera_reference_joint": "1.57079632679 0 -1.57079632679979",
        }
        for joint_name, expected_rpy in expected_urdf_rpy.items():
            with self.subTest(joint=joint_name):
                self.assertEqual(self.joint(joint_name).find("origin").get("rpy"), expected_rpy)

        for joint_name in (
            "left_wrist_camera_reference_joint",
            "right_wrist_camera_reference_joint",
        ):
            with self.subTest(joint=joint_name):
                self.assertEqual(
                    self.joint(joint_name).find("origin").get("xyz"),
                    "-0.0317 -1.31006316906e-18 -0.0753",
                )

        expected_scene_quat = {
            "left_hand_base_link": "0.5 -0.5 -0.5 -0.5",
            "right_hand_base_link": "0.5 -0.5 0.5 0.5",
            "left_wrist_camera_mount_frame": "0.5 0.5 0.5 0.5",
            "right_wrist_camera_mount_frame": "0.5 0.5 -0.5 -0.5",
        }
        for body_name, expected_quat in expected_scene_quat.items():
            with self.subTest(body=body_name):
                actual = np.fromstring(self.scene_body(body_name).get("quat"), sep=" ")
                expected = np.fromstring(expected_quat, sep=" ")
                np.testing.assert_allclose(actual, expected, atol=1e-10)

        for body_name in (
            "left_wrist_camera_mount_frame",
            "right_wrist_camera_mount_frame",
        ):
            with self.subTest(body=body_name):
                self.assertEqual(self.scene_body(body_name).get("pos"), "-0.0317 0 -0.0753")

        original_offset = np.array([-0.0317, 0.0, -0.0753])
        original_camera_rpy = {
            "left": [np.pi / 2, 0.0, -np.pi / 2],
            "right": [np.pi / 2, 0.0, np.pi / 2],
        }
        for model_label, model in (("urdf", _load_urdf_model(ASSETS / "assembly.urdf")),
                                   ("scene", mujoco.MjModel.from_xml_path(str(ASSETS / "scene.xml")))):
            data = mujoco.MjData(model)
            mujoco.mj_forward(model, data)
            for side, suffix in (("left", "L"), ("right", "R")):
                wrist_id = mujoco.mj_name2id(
                    model,
                    mujoco.mjtObj.mjOBJ_BODY,
                    f"wrist_roll_{suffix}_Link",
                )
                camera_id = mujoco.mj_name2id(
                    model,
                    mujoco.mjtObj.mjOBJ_BODY,
                    f"{side}_wrist_camera_mount_frame",
                )
                hand_id = mujoco.mj_name2id(
                    model,
                    mujoco.mjtObj.mjOBJ_BODY,
                    f"{side}_hand_base_link",
                )
                wrist_rotation = data.xmat[wrist_id].reshape(3, 3)
                camera_rotation = data.xmat[camera_id].reshape(3, 3)
                hand_rotation = data.xmat[hand_id].reshape(3, 3)
                relative_offset = wrist_rotation.T @ (
                    data.xpos[camera_id] - data.xpos[wrist_id]
                )
                relative_rotation = wrist_rotation.T @ camera_rotation
                finger_axis = (
                    wrist_rotation.T @ hand_rotation @ np.array([0.0, 0.0, 1.0])
                )
                bracket_half_turn = Rotation.from_rotvec(
                    np.pi * finger_axis
                ).as_matrix()

                with self.subTest(model=model_label, side=side):
                    np.testing.assert_allclose(
                        finger_axis,
                        [0.0, 0.0, -1.0],
                        atol=1e-9,
                    )
                    np.testing.assert_allclose(
                        relative_offset,
                        original_offset,
                        atol=1e-9,
                    )
                    np.testing.assert_allclose(
                        relative_rotation,
                        bracket_half_turn
                        @ Rotation.from_euler(
                            "xyz", original_camera_rpy[side]
                        ).as_matrix(),
                        atol=1e-9,
                    )

        self.assertEqual(
            self.joint("head_camera_reference_joint").find("origin").get("rpy"),
            "0 0 0",
        )


if __name__ == "__main__":
    unittest.main()
