"""Tests of scripts/clang_tidy_cache.py, run as run-clang-tidy runs it, on a project of two files.

clang-tidy is a fake that records its calls, except in RealClangTidyTest; clang-scan-deps is the
one of the image. Run in the devcontainer: python3 -m unittest discover -s scripts/tests
"""

import json
import os
import shutil
import subprocess
import sys
import tempfile
import textwrap
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / "clang_tidy_cache.py"
SCAN_DEPS = "clang-scan-deps-21"
CLANG_TIDY = "clang-tidy-21"

FAKE_CLANG_TIDY = textwrap.dedent(
    """\
    #!/usr/bin/env python3
    import json, os, sys
    args = sys.argv[1:]
    if args == ["--version"]:
        print("fake clang-tidy 1")
        sys.exit(0)
    with open(os.environ["FAKE_CALLS"], "a") as calls:
        calls.write(json.dumps(args) + "\\n")
    if os.environ.get("FAKE_CHANGE"):
        with open(os.environ["FAKE_CHANGE"], "a") as changed:
            changed.write("// changed while clang-tidy runs\\n")
    sys.stdout.write(os.environ.get("FAKE_STDOUT", ""))
    sys.exit(int(os.environ.get("FAKE_EXIT", "0")))
    """
)


class Project(unittest.TestCase):
    """A project of two files, its compile database, and the cache called on its source."""

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.cache = self.root / "cache"
        self.calls = self.root / "calls"
        self.log = self.root / "log"
        self.write("src/a.cpp", '#include "a.hpp"\nint a() { return A; }\n')
        self.write("include/a.hpp", "#pragma once\nconstexpr int A = 1;\n")
        self.write(".clang-tidy", "Checks: '-*,readability-braces-around-statements'\n")
        (self.root / "first").mkdir()
        self.write_database()
        self.fake = self.write("fake-clang-tidy", FAKE_CLANG_TIDY)
        self.fake.chmod(0o755)
        self.binary = str(self.fake)

    def write(self, name, text):
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        return path

    def write_database(self):
        command = (
            f"/usr/bin/c++ -I{self.root}/first -I{self.root}/include -std=c++20"
            f" -o a.o -c {self.root}/src/a.cpp"
        )
        entry = {"directory": str(self.root / "build"), "command": command, "file": f"{self.root}/src/a.cpp"}
        self.write("build/compile_commands.json", json.dumps([entry]))

    def tidy(self, *args, **environment):
        """Calls the cache as run-clang-tidy does, and returns the process."""
        if not args:
            args = (f"-p={self.root}/build", "-quiet", "--warnings-as-errors=*", f"{self.root}/src/a.cpp")
        env = dict(
            os.environ,
            CLANG_TIDY_CACHE_DIR=str(self.cache),
            CLANG_TIDY_CACHE_BINARY=self.binary,
            CLANG_TIDY_CACHE_SCAN_DEPS=SCAN_DEPS,
            CLANG_TIDY_CACHE_LOG=str(self.log),
            FAKE_CALLS=str(self.calls),
            **environment,
        )
        return subprocess.run(
            [sys.executable, "-I", str(SCRIPT), *args], env=env, capture_output=True, text=True, check=False
        )

    def runs(self):
        """Returns how many times clang-tidy ran on a file."""
        return len(self.calls.read_text().splitlines()) if self.calls.exists() else 0

    def entries(self):
        return sorted(self.cache.iterdir()) if self.cache.exists() else []



@unittest.skipUnless(shutil.which(SCAN_DEPS), f"{SCAN_DEPS} is in the devcontainer")
class CacheTest(Project):
    def assert_runs_again_after(self, change):
        self.assertEqual(self.tidy().returncode, 0)
        change()
        self.assertEqual(self.tidy().returncode, 0)
        self.assertEqual(self.runs(), 2)

    def test_a_clean_run_is_not_run_again(self):
        first = self.tidy()
        second = self.tidy()
        self.assertEqual((first.returncode, second.returncode), (0, 0))
        self.assertEqual(self.runs(), 1)
        self.assertEqual(len(self.entries()), 1)
        self.assertIn("not run", second.stderr)
        self.assertEqual(self.log.read_text().split(), ["run", f"{self.root}/src/a.cpp", "hit", f"{self.root}/src/a.cpp"])

    def test_a_change_in_an_included_header_runs_again(self):
        self.assert_runs_again_after(lambda: self.write("include/a.hpp", "#pragma once\nconstexpr int A = 2;\n"))

    def test_a_comment_in_an_included_header_runs_again(self):
        self.assert_runs_again_after(
            lambda: self.write("include/a.hpp", "#pragma once\nconstexpr int A = 1;  // NOLINT\n")
        )

    def test_a_header_found_first_in_another_folder_runs_again(self):
        self.assert_runs_again_after(lambda: self.write("first/a.hpp", "#pragma once\nconstexpr int A = 1;\n"))

    def test_a_configuration_in_the_folder_of_the_source_runs_again(self):
        self.assert_runs_again_after(lambda: self.write("src/.clang-tidy", "InheritParentConfig: true\n"))

    def test_a_change_of_the_configuration_above_runs_again(self):
        self.assert_runs_again_after(lambda: self.write(".clang-tidy", "Checks: '-*,misc-*'\n"))

    def test_a_configuration_in_the_folder_of_a_header_runs_again(self):
        self.assert_runs_again_after(lambda: self.write("include/.clang-format", "BasedOnStyle: LLVM\n"))

    def test_a_change_of_the_compile_command_runs_again(self):
        def change():
            self.write("build/compile_commands.json", self.root.joinpath("build/compile_commands.json")
                       .read_text().replace("-std=c++20", "-std=c++17"))
        self.assert_runs_again_after(change)

    def test_other_arguments_run_again(self):
        self.tidy()
        args = (f"-p={self.root}/build", "-quiet", "-extra-arg=-DB", f"{self.root}/src/a.cpp")
        self.tidy(*args)
        self.tidy(*args)
        self.assertEqual(self.runs(), 2)

    def test_a_run_that_prints_a_diagnostic_is_not_cached(self):
        self.tidy(FAKE_STDOUT="a.cpp:2:1: warning: something [some-check]\n")
        self.tidy(FAKE_STDOUT="a.cpp:2:1: warning: something [some-check]\n")
        self.assertEqual(self.runs(), 2)
        self.assertEqual(self.entries(), [])

    def test_a_run_that_fails_is_not_cached_and_keeps_its_exit_code(self):
        self.assertEqual(self.tidy(FAKE_EXIT="1").returncode, 1)
        self.assertEqual(self.tidy(FAKE_EXIT="1").returncode, 1)
        self.assertEqual(self.runs(), 2)
        self.assertEqual(self.entries(), [])

    def test_a_file_changed_while_clang_tidy_runs_is_not_cached(self):
        self.tidy(FAKE_CHANGE=str(self.root / "include/a.hpp"))
        self.assertEqual(self.entries(), [])
        self.tidy()
        self.tidy()
        self.assertEqual(self.runs(), 2)

    def test_a_source_whose_includes_are_not_found_runs_without_the_cache(self):
        self.write("src/a.cpp", '#include "missing.hpp"\n')
        first = self.tidy()
        self.tidy()
        self.assertEqual(self.runs(), 2)
        self.assertEqual(self.entries(), [])
        self.assertIn("no cache", first.stderr)

    def test_an_argument_the_cache_does_not_know_runs_clang_tidy_as_is(self):
        args = (f"-p={self.root}/build", "-export-fixes", f"{self.root}/fixes.yaml", f"{self.root}/src/a.cpp")
        self.tidy(*args)
        self.tidy(*args)
        self.assertEqual(self.runs(), 2)
        self.assertEqual(json.loads(self.calls.read_text().splitlines()[0]), list(args))
        self.assertEqual(self.entries(), [])
        self.assertFalse(self.log.exists())

    def test_a_missing_setting_fails(self):
        env = {key: value for key, value in os.environ.items() if not key.startswith("CLANG_TIDY_CACHE")}
        run = subprocess.run([sys.executable, "-I", str(SCRIPT), "x.cpp"], env=env, capture_output=True, text=True, check=False)
        self.assertEqual(run.returncode, 2)


@unittest.skipUnless(shutil.which(SCAN_DEPS) and shutil.which(CLANG_TIDY), "in the devcontainer")
class RealClangTidyTest(Project):
    """With the clang-tidy of the image: a clean run prints nothing on stdout, a finding does."""

    def setUp(self):
        super().setUp()
        self.binary = CLANG_TIDY

    def test_a_clean_file_is_cached_and_a_finding_is_not(self):
        self.assertEqual(self.tidy().returncode, 0)
        self.assertEqual(len(self.entries()), 1)
        self.assertIn("not run", self.tidy().stderr)

        self.write("src/a.cpp", '#include "a.hpp"\nint a(int b) { if (b) return A; return 0; }\n')
        finding = self.tidy()
        self.assertNotEqual(finding.returncode, 0)
        self.assertIn("readability-braces-around-statements", finding.stdout)
        self.assertEqual(len(self.entries()), 1)
        self.assertNotEqual(self.tidy().returncode, 0)


if __name__ == "__main__":
    unittest.main()
