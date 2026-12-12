# Physics Playground for Linux

This directory contains a native Linux build of the Physics Playground.

## Run

From this directory, run:

```sh
./demo
```

The UI uses the bundled Roboto font at `assets/fonts/Roboto.ttf`. The font is licensed under the SIL Open Font License 1.1; see `assets/fonts/OFL.txt`.

## System requirements

- A Linux system with a graphical session (X11 or Wayland).
- SFML 3.1 runtime libraries: Graphics, Window, and System.
- The system graphics/windowing libraries required by SFML, including FreeType.

The executable is built for the architecture of the Linux machine that ran `tools/build_linux.sh`. The distribution includes the project executable and font assets; it does not include ordinary system libraries.

To rebuild and run the regression tests, install a C++17 compiler, CMake 3.22 or newer, SFML 3.1 development files, and optionally Ninja, then run `bash tools/build_linux.sh` from the repository root.
