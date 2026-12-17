import json
from pathlib import Path
import tempfile
import unittest

from unitree_urdf_auditor import audit_urdf_text, build_demo_urdf, cli_main


def _wrap_robot(body: str, name: str = "unitree_test") -> str:
    return f'<robot name="{name}">\n{body}\n</robot>'


def _valid_link(name: str, mass: str = "1.5", ixx: str = "0.02", iyy: str = "0.02", izz: str = "0.02") -> str:
    return (
        f'  <link name="{name}">\n'
        f"    <inertial>\n"
        f'      <mass value="{mass}"/>\n'
        f'      <inertia ixx="{ixx}" ixy="0" ixz="0" iyy="{iyy}" iyz="0" izz="{izz}"/>\n'
        f"    </inertial>\n"
        f'    <collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision>\n'
        f"  </link>"
    )


class TestUrdfAuditor(unittest.TestCase):
    def test_01_demo_urdf_passes(self) -> None:
        report = audit_urdf_text(build_demo_urdf())
        self.assertEqual(report.status, "PASS")
        self.assertEqual(report.link_count, 2)
        self.assertEqual(report.actuated_joint_count, 1)
        self.assertAlmostEqual(report.total_mass_kg, 5.3)

    def test_02_missing_limit_on_revolute_joint_rejected(self) -> None:
        xml = _wrap_robot(
            _valid_link("pelvis")
            + "\n"
            + _valid_link("thigh")
            + '\n  <joint name="hip_joint" type="revolute"><parent link="pelvis"/><child link="thigh"/></joint>'
        )
        report = audit_urdf_text(xml)
        self.assertEqual(report.status, "REJECT")
        self.assertEqual(report.joint_limit_failures, 1)
        self.assertTrue(any("missing <limit>" in r for r in report.reject_reasons))

    def test_03_inverted_joint_limits_rejected(self) -> None:
        xml = _wrap_robot(
            _valid_link("pelvis")
            + "\n"
            + _valid_link("thigh")
            + '\n  <joint name="hip_joint" type="revolute"><parent link="pelvis"/><child link="thigh"/>'
            + '<limit lower="1.5" upper="-0.5" effort="88" velocity="20"/></joint>'
        )
        report = audit_urdf_text(xml)
        self.assertEqual(report.status, "REJECT")
        self.assertEqual(report.joint_limit_failures, 1)
        self.assertTrue(any("inverted range" in r for r in report.reject_reasons))

    def test_04_zero_effort_or_velocity_rejected(self) -> None:
        xml = _wrap_robot(
            _valid_link("pelvis")
            + "\n"
            + _valid_link("thigh")
            + '\n  <joint name="hip_joint" type="prismatic"><parent link="pelvis"/><child link="thigh"/>'
            + '<limit lower="-0.2" upper="0.2" effort="0.0" velocity="2.0"/></joint>'
        )
        report = audit_urdf_text(xml)
        self.assertEqual(report.status, "REJECT")
        self.assertEqual(report.joint_limit_failures, 1)

    def test_05_negative_mass_rejected(self) -> None:
        xml = _wrap_robot(_valid_link("pelvis", mass="-0.8"))
        report = audit_urdf_text(xml)
        self.assertEqual(report.status, "REJECT")
        self.assertEqual(report.inertia_failures, 1)
        self.assertTrue(any("negative mass" in r for r in report.reject_reasons))

    def test_06_non_positive_definite_sylvester_inertia_and_triangle_rejected(self) -> None:
        bad_pd = _wrap_robot(
            '  <link name="bad_pd"><inertial><mass value="2.0"/>'
            '<inertia ixx="0.01" ixy="0.05" ixz="0" iyy="0.01" iyz="0" izz="0.015"/></inertial></link>'
        )
        r1 = audit_urdf_text(bad_pd)
        self.assertEqual(r1.status, "REJECT")
        self.assertEqual(r1.inertia_failures, 1)

        bad_tri = _wrap_robot(_valid_link("bad_tri", ixx="0.01", iyy="0.01", izz="0.05"))
        r2 = audit_urdf_text(bad_tri)
        self.assertEqual(r2.status, "REJECT")
        self.assertTrue(any("triangle inequality" in r for r in r2.reject_reasons))

    def test_07_invalid_collision_dimensions_rejected(self) -> None:
        xml = _wrap_robot(
            '  <link name="pelvis"><collision><geometry><box size="0.2 0.0 0.1"/></geometry></collision></link>\n'
            '  <link name="thigh"><collision><geometry><cylinder radius="-0.05" length="0.2"/></geometry></collision></link>\n'
            '  <link name="foot"><collision><geometry><sphere radius="0.0"/></geometry></collision></link>\n'
            '  <joint name="j1" type="fixed"><parent link="pelvis"/><child link="thigh"/></joint>\n'
            '  <joint name="j2" type="fixed"><parent link="thigh"/><child link="foot"/></joint>'
        )
        report = audit_urdf_text(xml)
        self.assertEqual(report.status, "REJECT")
        self.assertEqual(report.collision_failures, 3)

    def test_08_duplicate_link_and_joint_rejected(self) -> None:
        xml = _wrap_robot(
            _valid_link("pelvis")
            + "\n"
            + _valid_link("pelvis")
            + "\n"
            + _valid_link("thigh")
            + '\n  <joint name="j1" type="fixed"><parent link="pelvis"/><child link="thigh"/></joint>'
            + '\n  <joint name="j1" type="fixed"><parent link="pelvis"/><child link="thigh"/></joint>'
        )
        report = audit_urdf_text(xml)
        self.assertEqual(report.status, "REJECT")
        self.assertGreaterEqual(report.naming_or_topology_errors, 2)

    def test_09_self_loop_joint_rejected(self) -> None:
        xml = _wrap_robot(
            _valid_link("pelvis")
            + '\n  <joint name="loop" type="fixed"><parent link="pelvis"/><child link="pelvis"/></joint>'
        )
        report = audit_urdf_text(xml)
        self.assertEqual(report.status, "REJECT")
        self.assertTrue(any("self-loop" in r for r in report.reject_reasons))

    def test_10_disconnected_multi_root_rejected(self) -> None:
        xml = _wrap_robot(_valid_link("root_a") + "\n" + _valid_link("root_b"))
        report = audit_urdf_text(xml)
        self.assertEqual(report.status, "REJECT")
        self.assertTrue(any("disconnected root" in r for r in report.reject_reasons))

    def test_11_nan_attribute_fails_closed(self) -> None:
        xml = _wrap_robot(_valid_link("pelvis", mass="nan"))
        report = audit_urdf_text(xml)
        self.assertEqual(report.status, "REJECT")
        self.assertEqual(report.inertia_failures, 1)
        self.assertTrue(any("NaN or Inf" in r for r in report.reject_reasons))

    def test_12_cli_demo_audit_strict_and_json_output(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            urdf_path = Path(tmp) / "warn_camel.urdf"
            out_json = Path(tmp) / "report.json"
            urdf_path.write_text(
                _wrap_robot(
                    _valid_link("PelvisLink")
                    + "\n"
                    + _valid_link("ThighLink")
                    + '\n  <joint name="HipPitch" type="revolute"><parent link="PelvisLink"/><child link="ThighLink"/>'
                    + '<limit lower="-1.0" upper="1.0" effort="80" velocity="15"/></joint>'
                ),
                encoding="utf-8",
            )
            rc_demo = cli_main(["demo"])
            self.assertEqual(rc_demo, 0)

            rc_warn = cli_main(["audit", "--input", str(urdf_path), "--strict-naming", "--format", "json", "--out", str(out_json)])
            self.assertEqual(rc_warn, 0)
            payload = json.loads(out_json.read_text(encoding="utf-8"))
            self.assertEqual(payload["status"], "WARN")
            self.assertEqual(len(payload["warnings"]), 3)

            rc_strict = cli_main(["audit", "--input", str(urdf_path), "--strict-naming", "--strict"])
            self.assertEqual(rc_strict, 1)


if __name__ == "__main__":
    unittest.main()
