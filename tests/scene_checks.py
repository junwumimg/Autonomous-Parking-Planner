"""Compare generated geometry across platform math libraries."""


def assert_scene_equal(test, actual, expected, path="scene"):
    if isinstance(expected, dict):
        test.assertEqual(actual.keys(), expected.keys(), path)
        for key, value in expected.items():
            assert_scene_equal(test, actual[key], value, f"{path}.{key}")
    elif isinstance(expected, list):
        test.assertEqual(len(actual), len(expected), path)
        for i, value in enumerate(expected):
            assert_scene_equal(test, actual[i], value, f"{path}[{i}]")
    elif isinstance(expected, float):
        test.assertAlmostEqual(actual, expected, delta=1e-10, msg=path)
    else:
        test.assertEqual(actual, expected, path)
