"""Tests of what scripts/backend.sh builds, and of what it gives the backend.

The build and the backend are fakes: nothing is built, nothing is recorded.
Run in the devcontainer: python3 -m unittest discover -s scripts/tests
"""

import subprocess
import tempfile
import unittest
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[1]
PROGRAM = "cpp/build/linux/app/backend/backend"

# Each says how it was called, one argument per line.
FAKE_BUILD = "#!/bin/sh\nprintf '%s\\n' build \"$@\"\n"
FAILED_BUILD = "#!/bin/sh\nexit 3\n"
FAKE_BACKEND = "#!/bin/sh\nprintf '%s\\n' backend \"$@\"\n"


class BackendTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        # A space in the path: the arguments stay whole.
        self.root = Path(folder.name).resolve() / "a repository"
        self.write("scripts/backend.sh", (SCRIPTS / "backend.sh").read_text())
        self.write("scripts/build.sh", FAKE_BUILD)
        self.write(PROGRAM, FAKE_BACKEND)

    def write(self, name, text):
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        path.chmod(0o755)

    def backend(self, *arguments):
        """Runs backend.sh from another folder than the repository."""
        return subprocess.run(
            [str(self.root / "scripts/backend.sh"), *arguments],
            cwd=self.root.parent,
            capture_output=True,
            text=True,
            timeout=30,
            check=False,
        )

    def test_builds_then_runs_with_the_files_of_the_repository(self):
        run = self.backend()
        self.assertEqual(run.returncode, 0, run.stderr)
        self.assertEqual(
            run.stdout.splitlines(),
            [
                "build",
                "linux",
                "backend",
                "backend",
                f"{self.root}/logs",
                f"{self.root}/cpp/config/telemetry.yaml",
            ],
        )

    def test_the_folder_alone_keeps_the_default_rates(self):
        run = self.backend("my logs")
        self.assertEqual(run.stdout.splitlines()[-2:], ["my logs", f"{self.root}/cpp/config/telemetry.yaml"])

    def test_gives_the_folder_and_the_rates_asked(self):
        run = self.backend("my logs", "my rates.yaml")
        self.assertEqual(run.stdout.splitlines()[-2:], ["my logs", "my rates.yaml"])

    def test_a_failed_build_runs_nothing(self):
        self.write("scripts/build.sh", FAILED_BUILD)
        run = self.backend()
        self.assertEqual(run.returncode, 3)
        self.assertEqual(run.stdout, "")

    def test_refuses_a_third_argument(self):
        run = self.backend("logs", "rates.yaml", "more")
        self.assertEqual(run.returncode, 1)
        self.assertIn("usage: scripts/backend.sh", run.stderr)
        self.assertEqual(run.stdout, "")


if __name__ == "__main__":
    unittest.main()
