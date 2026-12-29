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
