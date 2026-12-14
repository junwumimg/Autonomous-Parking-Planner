import json
import unittest

from scene_checks import assert_scene_equal

from parking.suite import ROOT, cases, verify


class SuiteTests(unittest.TestCase):
    def test_saved_cases(self):
        names = set()
        for scene, commands in cases():
            name = scene["id"]
            names.add(name)
            with self.subTest(name=name):
                data = json.loads((ROOT / (name + ".json")).read_text(encoding="utf8"))
                assert_scene_equal(self, scene, data)
                verify(data, commands)
        self.assertEqual(len(names), 9)
