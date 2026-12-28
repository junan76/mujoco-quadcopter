import subprocess
import sys
import tempfile
import unittest


class CliTests(unittest.TestCase):
    def test_runs_from_another_directory(self):
        with tempfile.TemporaryDirectory() as directory:
            result = subprocess.run(
                [sys.executable, "-m", "dronesim", "--seconds", "0.01"],
                cwd=directory, text=True, capture_output=True,
            )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("仿真时间", result.stdout)

    def test_invalid_throttle_is_reported(self):
        result = subprocess.run(
            [sys.executable, "-m", "dronesim", "--throttle", "nan"],
            text=True, capture_output=True,
        )
        self.assertEqual(result.returncode, 2)
        self.assertIn("油门", result.stderr)


if __name__ == "__main__":
    unittest.main()
