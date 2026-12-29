import unittest
from pathlib import Path

from urdf_lint import check_urdf, check_file

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


def codes(issues):
    return {issue.code for issue in issues}


class TestExamples(unittest.TestCase):
    def test_good_example_is_clean(self):
        self.assertEqual(check_file(EXAMPLES / "two_link_arm.urdf"), [])

    def test_broken_example_is_caught(self):
        found = codes(check_file(EXAMPLES / "broken_robot.urdf"))
        for expected in ("link-no-inertial", "mass-non-positive", "inertia-triangle",
                         "mesh-no-filename", "joint-child-missing", "axis-zero",
                         "limit-inverted", "limit-no-effort", "limit-no-velocity"):
            self.assertIn(expected, found)


class TestChecker(unittest.TestCase):
    def test_xml_parse_error(self):
        self.assertEqual(codes(check_urdf("<robot>")), {"xml-parse"})

    def test_root_must_be_robot(self):
        self.assertEqual(codes(check_urdf("<model/>")), {"root-not-robot"})

    def test_duplicate_names(self):
        xml = """<robot name="r">
          <link name="a"/><link name="a"/>
        </robot>"""
        self.assertIn("link-duplicate", codes(check_urdf(xml)))

    def test_multiple_parents_rejected(self):
        xml = """<robot name="r">
          <link name="a"/><link name="b"/><link name="c"/>
          <joint name="j1" type="fixed"><parent link="a"/><child link="c"/></joint>
          <joint name="j2" type="fixed"><parent link="b"/><child link="c"/></joint>
        </robot>"""
        self.assertIn("link-multiple-parents", codes(check_urdf(xml)))

    def test_missing_limit(self):
        xml = """<robot name="r">
          <link name="a"/><link name="b"/>
          <joint name="j" type="revolute"><parent link="a"/><child link="b"/></joint>
        </robot>"""
        self.assertIn("limit-missing", codes(check_urdf(xml)))

    def test_axis_not_normalized_warns(self):
        xml = """<robot name="r">
          <link name="a"/><link name="b"/>
          <joint name="j" type="continuous">
            <parent link="a"/><child link="b"/><axis xyz="0 0 2"/>
          </joint>
        </robot>"""
        self.assertIn("axis-not-normalized", codes(check_urdf(xml)))


if __name__ == "__main__":
    unittest.main()


class TestXacroAndMesh(unittest.TestCase):
    def test_xacro_example_expands_clean(self):
        path = Path(__file__).parent.parent / "examples" / "two_link_arm.urdf.xacro"
        issues = check_file(path)
        self.assertEqual([i.code for i in issues], [])

    def test_mesh_not_found(self):
        xml = """<robot name="r"><link name="a">
          <inertial><mass value="1"/>
          <inertia ixx="0.1" ixy="0" ixz="0" iyy="0.1" iyz="0" izz="0.1"/></inertial>
          <visual><geometry><mesh filename="meshes/nope.stl"/></geometry></visual>
          </link></robot>"""
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            issues = check_urdf(xml, base_dir=tmp)
        self.assertIn("mesh-not-found", [i.code for i in issues])

    def test_package_mesh_unresolved_without_map(self):
        xml = """<robot name="r"><link name="a">
          <inertial><mass value="1"/>
          <inertia ixx="0.1" ixy="0" ixz="0" iyy="0.1" iyz="0" izz="0.1"/></inertial>
          <visual><geometry><mesh filename="package://foo/meshes/a.stl"/></geometry></visual>
          </link></robot>"""
        issues = check_urdf(xml, base_dir=".")
        self.assertIn("mesh-package-unresolved", [i.code for i in issues])

    def test_xacro_undefined_property_errors(self):
        xml = """<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="r">
          <link name="${missing}"/></robot>"""
        issues = check_urdf(xml, filename="r.urdf.xacro")
        self.assertIn("xacro-expand", [i.code for i in issues])


class TestProfiles(unittest.TestCase):
    XML = """<robot name="r">
      <link name="base">
        <inertial><origin xyz="5 0 0"/><mass value="10"/>
        <inertia ixx="100" ixy="0" ixz="0" iyy="100" iyz="0" izz="100"/></inertial>
        <collision><geometry><box size="0.2 0.2 0.2"/></geometry></collision>
        <visual><geometry><mesh filename="a.dae"/></geometry></visual>
      </link>
      <link name="tip">
        <inertial><mass value="0.001"/>
        <inertia ixx="1e-9" ixy="0" ixz="0" iyy="1e-9" iyz="0" izz="1e-9"/></inertial>
      </link>
      <joint name="j" type="planar">
        <parent link="base"/><child link="tip"/>
      </joint></robot>"""

    def test_mujoco_profile_flags(self):
        codes = {i.code for i in check_urdf(self.XML, profile="mujoco")}
        self.assertIn("mujoco-mesh-format", codes)      # .dae not in MuJoCo
        self.assertIn("mujoco-joint-type", codes)       # planar unsupported
        self.assertIn("mujoco-inertia-tiny", codes)
        self.assertIn("com-outside-geometry", codes)
        self.assertIn("inertia-implausible", codes)

    def test_isaac_accepts_dae(self):
        codes = {i.code for i in check_urdf(self.XML, profile="isaac")}
        self.assertNotIn("isaac-mesh-format", codes)

    def test_clean_example_quiet_under_profiles(self):
        for profile in ("mujoco", "isaac"):
            issues = check_file(EXAMPLES / "two_link_arm.urdf", profile=profile)
            self.assertEqual([i.code for i in issues
                              if i.severity == "error"], [])
