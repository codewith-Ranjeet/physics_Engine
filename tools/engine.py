"""Small CMake wrapper for the Physics Engine project."""
import argparse
import os
import platform
import shutil
import subprocess
import sys
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
BUILD_DIR = ROOT_DIR / "build"
GCC = Path(r"C:\toolchains\mingw64\bin\g++.exe")
CMAKE_CANDIDATES = [GCC.with_name("cmake.exe"), Path(r"C:\Program Files\CMake\bin\cmake.exe")]
SFML_DIR = Path(r"C:\SFML\lib\cmake\SFML")
if os.environ.get("SFML_DIR"):
    SFML_DIR = Path(os.environ["SFML_DIR"])


def find_cmake():
    found = shutil.which("cmake")
    if found:
        return found
    for candidate in CMAKE_CANDIDATES:
        if candidate.is_file():
            return str(candidate)
    raise RuntimeError("CMake was not found. Install CMake or add it to PATH.")


def run(command):
    print("\n> " + subprocess.list2cmdline([str(arg) for arg in command]), flush=True)
    subprocess.run([str(arg) for arg in command], cwd=ROOT_DIR, check=True)


def configure(cmake, headless=False):
    command = [cmake, "-S", str(ROOT_DIR), "-B", str(BUILD_DIR)]
    if platform.system() == "Windows" and GCC.is_file():
        command += ["-G", "MinGW Makefiles", "-DCMAKE_CXX_COMPILER=" + str(GCC)]
        make = GCC.with_name("mingw32-make.exe")
        if make.is_file():
            command += ["-DCMAKE_MAKE_PROGRAM=" + str(make)]
    command += ["-DPHYSICS2D_BUILD_DEMO=" + ("OFF" if headless else "ON")]
    command += ["-DCMAKE_BUILD_TYPE=Release"]
    if not headless and SFML_DIR.is_dir():
        command += ["-DSFML_DIR=" + str(SFML_DIR)]
    run(command)


def build(headless=False):
    cmake = find_cmake()
    configure(cmake, headless)
    run([cmake, "--build", str(BUILD_DIR), "--config", "Release"])
    if not headless and platform.system() == "Windows":
        publish_demo()


def publish_demo():
    """Copy the demo and its runtime DLLs to the easy-to-find bin folder."""
    built_bin = BUILD_DIR / "bin"
    demo = built_bin / "demo.exe"
    if not demo.is_file():
        raise RuntimeError("Build completed without producing build/bin/demo.exe.")
    output_bin = ROOT_DIR / "bin"
    output_bin.mkdir(exist_ok=True)
    for artifact in built_bin.iterdir():
        if artifact.is_file() and (artifact.name == demo.name or artifact.suffix.lower() == ".dll"):
            shutil.copy2(artifact, output_bin / artifact.name)
    built_assets = built_bin / "assets"
    if built_assets.is_dir():
        shutil.copytree(built_assets, output_bin / "assets", dirs_exist_ok=True)
    print("Demo ready: " + str(output_bin / demo.name), flush=True)


def main():
    parser = argparse.ArgumentParser(prog="engine", description="Physics Engine CMake helper")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("deps", help="Check the installed CMake and SFML dependencies")
    build_parser = commands.add_parser("build", help="Configure and build the engine")
    build_parser.add_argument("--headless", action="store_true", help="Build the core and tests without SFML")
    commands.add_parser("test", help="Build and run headless physics tests")
    commands.add_parser("start", help="Run the SFML demo")
    commands.add_parser("clean", help="Remove CMake build output")
    rebuild_parser = commands.add_parser("rebuild", help="Clean and build the engine")
    rebuild_parser.add_argument("--headless", action="store_true")
    args = parser.parse_args()
    try:
        if args.command == "deps":
            cmake = find_cmake()
            print("CMake: " + cmake)
            if platform.system() == "Windows" and GCC.is_file():
                result = subprocess.run([str(GCC), "--version"], check=True, text=True, capture_output=True)
                print(result.stdout.splitlines()[0])
            if SFML_DIR.is_dir():
                print("SFML package: " + str(SFML_DIR))
            elif platform.system() != "Windows":
                print("CMake will search for SFML 3.1 in the native package paths; set SFML_DIR for a custom install.")
            else:
                print("SFML package not found at C:/SFML. Use build --headless or set SFML_DIR.")
        elif args.command == "build":
            build(args.headless)
        elif args.command == "test":
            build(headless=True)
            run([find_cmake(), "--build", str(BUILD_DIR), "--target", "physics_tests"])
            run([find_cmake(), "--build", str(BUILD_DIR), "--target", "test"])
        elif args.command == "start":
            exe = BUILD_DIR / "bin" / ("demo.exe" if platform.system() == "Windows" else "demo")
            if not exe.is_file():
                raise RuntimeError("Demo executable not found. Run 'engine build' first.")
            run([str(exe)])
        elif args.command == "clean":
            if BUILD_DIR.exists():
                shutil.rmtree(BUILD_DIR)
                print("Build output removed.")
            else:
                print("Nothing to clean.")
        elif args.command == "rebuild":
            if BUILD_DIR.exists():
                shutil.rmtree(BUILD_DIR)
            build(args.headless)
    except (OSError, RuntimeError, subprocess.CalledProcessError) as error:
        print("Error: " + str(error), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
