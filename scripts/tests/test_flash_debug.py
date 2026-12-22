"""Tests of the program that scripts/flash.sh and scripts/debug.sh take, on a small project.

The project has the presets of cpp/, built for the laptop, and files of the names of its programs
in folders that its build does not make, as a library that was renamed leaves them. The tools that
reach a board, and gdb, are fakes that record their calls: no board is touched.
Run in the devcontainer: python3 -m unittest discover -s scripts/tests
"""

import json
import os
import shutil
import subprocess
import tempfile
import textwrap
import unittest
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[1]
TOOLS = ("cmake", "ninja", "cc")

CMAKE_LISTS = """\
cmake_minimum_required(VERSION 3.25)
project(small LANGUAGES C)

function(board_program target)
    add_executable(${target} ${CMAKE_SOURCE_DIR}/main.c)
    set_target_properties(${target} PROPERTIES SUFFIX .elf)
    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:${target}> $<TARGET_FILE_DIR:${target}>/${target}.bin)
endfunction()

if(NODE STREQUAL "esp32c3")
    board_program(gateway)
    set(check ${CMAKE_BINARY_DIR}/board-check)
    add_custom_target(esp32c3-board-check
        COMMAND ${CMAKE_COMMAND} -E make_directory ${check}
        COMMAND ${CMAKE_COMMAND} -E touch ${check}/esp32c3-board-check.elf ${check}/esp32c3-board-check.bin)
else()
    add_subdirectory(lib/attitude)
endif()
"""

LIBRARY_CMAKE_LISTS = """\
add_library(quadrille-attitude STATIC ${CMAKE_SOURCE_DIR}/main.c)
if(NODE STREQUAL "linux")
    add_executable(attitude-tests ${CMAKE_SOURCE_DIR}/main.c)
else()
    board_program(attitude-board-check)
    add_executable(without-image ${CMAKE_SOURCE_DIR}/main.c)
    set_target_properties(without-image PROPERTIES SUFFIX .elf)
endif()
"""

# Records its folder and its arguments, and the script given to JLinkExe, removed after the call.
FAKE_TOOL = textwrap.dedent(
    """\
    #!/usr/bin/env python3
    import json, os, pathlib, sys
    call = {"tool": pathlib.Path(sys.argv[0]).name, "folder": os.getcwd(), "args": sys.argv[1:]}
    if "-CommanderScript" in sys.argv:
        call["script"] = pathlib.Path(sys.argv[-1]).read_text()
    with open(os.environ["FAKE_CALLS"], "a") as calls:
        calls.write(json.dumps(call) + "\\n")
    """
)


@unittest.skipUnless(all(map(shutil.which, TOOLS)), f"{', '.join(TOOLS)} are in the devcontainer")
class ProgramTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name).resolve()
        self.calls = self.root / "calls"
        shutil.copytree(SCRIPTS, self.root / "scripts", ignore=shutil.ignore_patterns("tests", "__pycache__"))
        self.write("cpp/CMakeLists.txt", CMAKE_LISTS)
        self.write("cpp/lib/attitude/CMakeLists.txt", LIBRARY_CMAKE_LISTS)
        self.write("cpp/main.c", "int main(void) { return 0; }\n")
        presets = ("linux", "stm32f405", "esp32c3")
        self.write(
            "cpp/CMakePresets.json",
            json.dumps(
                {
                    "version": 6,
                    "configurePresets": [
                        {
                            "name": preset,
                            "generator": "Ninja",
                            "binaryDir": "${sourceDir}/build/${presetName}",
                            "cacheVariables": {"NODE": preset},
                        }
                        for preset in presets
                    ],
                    "buildPresets": [{"name": preset, "configurePreset": preset} for preset in presets],
                }
            ),
        )
        self.write("idf/export.sh", "")
        for tool in ("JLinkExe", "JLinkGDBServerCLExe", "esptool", "gdb", "gdb-multiarch"):
            self.write(f"bin/{tool}", FAKE_TOOL).chmod(0o755)

    def write(self, name, text):
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        return path

    def leave_old_files(self, preset, *names):
        """Puts files of these names in many folders: a search by name meets one of them first."""
        for number in range(30):
            for name in names:
                self.write(f"cpp/build/{preset}/lib/old_{number}/{name}", "old").chmod(0o755)

    def run_script(self, script, *args):
        """Runs a script of the project, and returns its process and the calls of the fakes."""
        env = dict(
            os.environ,
            PATH=f"{self.root}/bin:{os.environ['PATH']}",
            IDF_PATH=str(self.root / "idf"),
            ESPPORT="/nonexistent",
            FAKE_CALLS=str(self.calls),
        )
        process = subprocess.run(
            [str(self.root / "scripts" / script), *args],
            env=env,
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=120,
        )
        calls = self.calls.read_text().splitlines() if self.calls.exists() else []
        return process, [json.loads(call) for call in calls]

    def call_of(self, script, *args):
        """Runs a script that must pass, and returns the one call it makes."""
        process, calls = self.run_script(script, *args)
        self.assertEqual(process.returncode, 0, process.stderr)
        self.assertEqual(len(calls), 1, calls)
        return calls[0]

    def assert_refused(self, message, script, *args):
        process, calls = self.run_script(script, *args)
        self.assertNotEqual(process.returncode, 0)
        self.assertIn(message, process.stderr)
        self.assertEqual(calls, [])

    def test_flash_takes_the_image_of_the_build_on_the_flight_controller_board(self):
        self.leave_old_files("stm32f405", "attitude-board-check.elf", "attitude-board-check.bin")
        call = self.call_of("flash.sh", "stm32f405", "attitude-board-check")
        image = self.root / "cpp/build/stm32f405/lib/attitude/attitude-board-check.bin"
        self.assertIn(f"loadfile {image} 0x08000000\n", call["script"])

    def test_flash_takes_the_folder_of_the_gateway_on_the_wifi_module(self):
        self.leave_old_files("esp32c3", "gateway.elf", "gateway.bin")
        call = self.call_of("flash.sh", "esp32c3", "gateway")
        self.assertEqual(call["tool"], "esptool")
        self.assertEqual(call["folder"], str(self.root / "cpp/build/esp32c3"))

    def test_flash_takes_the_folder_of_the_board_check_on_the_wifi_module(self):
        self.leave_old_files("esp32c3", "esp32c3-board-check.elf", "esp32c3-board-check.bin")
        call = self.call_of("flash.sh", "esp32c3", "esp32c3-board-check")
        self.assertEqual(call["folder"], str(self.root / "cpp/build/esp32c3/board-check"))

    def test_debug_takes_the_program_of_the_build_on_the_laptop(self):
        self.leave_old_files("linux", "attitude-tests")
        call = self.call_of("debug.sh", "linux", "attitude-tests")
        self.assertEqual(call["tool"], "gdb")
        self.assertEqual(call["args"], [str(self.root / "cpp/build/linux/lib/attitude/attitude-tests")])

    def test_a_target_that_is_not_a_program_is_refused(self):
        self.leave_old_files("stm32f405", "quadrille-attitude.elf", "quadrille-attitude.bin")
        self.leave_old_files("linux", "quadrille-attitude")
        message = "ERROR: quadrille-attitude is not a program of "
        self.assert_refused(message, "flash.sh", "stm32f405", "quadrille-attitude")
        self.assert_refused(message, "debug.sh", "linux", "quadrille-attitude")

    def test_a_program_without_its_image_is_not_flashed(self):
        self.leave_old_files("stm32f405", "without-image.bin")
        image = self.root / "cpp/build/stm32f405/lib/attitude/without-image.bin"
        self.assert_refused(f"ERROR: the build made no {image}", "flash.sh", "stm32f405", "without-image")

    def test_the_list_names_the_programs_and_nothing_else(self):
        for preset, programs in {
            "linux": ["attitude-tests"],
            "stm32f405": ["attitude-board-check", "without-image"],
            "esp32c3": ["esp32c3-board-check", "gateway"],
        }.items():
            process, _ = self.run_script("build.sh", preset, "--list")
            self.assertEqual(sorted(process.stdout.split()), programs, process.stderr)


if __name__ == "__main__":
    unittest.main()
