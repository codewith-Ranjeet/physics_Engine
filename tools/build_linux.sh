#!/usr/bin/env bash
set -euo pipefail

if [[ "$(uname -s)" != "Linux" ]]; then
  echo "This script must be run in a native Linux environment." >&2
  exit 1
fi

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="$ROOT_DIR/build-linux"
CORE_BUILD_DIR="$ROOT_DIR/build-linux-core"
DIST_DIR="$ROOT_DIR/dist/linux"

# These paths are reserved for generated build and distribution output.
rm -rf -- "$BUILD_DIR" "$CORE_BUILD_DIR" "$DIST_DIR"

GENERATOR=()
if command -v ninja >/dev/null 2>&1; then
  GENERATOR=(-G Ninja)
fi

cmake -S "$ROOT_DIR" -B "$BUILD_DIR" "${GENERATOR[@]}" \
  -DCMAKE_BUILD_TYPE=Release \
  -DPHYSICS2D_BUILD_DEMO=ON \
  -DPHYSICS2D_BUILD_TESTS=ON
cmake --build "$BUILD_DIR" --config Release --parallel
ctest --test-dir "$BUILD_DIR" --output-on-failure

# Verify that the core target configures and compiles with SFML disabled.
cmake -S "$ROOT_DIR" -B "$CORE_BUILD_DIR" "${GENERATOR[@]}" \
  -DCMAKE_BUILD_TYPE=Release \
  -DPHYSICS2D_BUILD_DEMO=OFF \
  -DPHYSICS2D_BUILD_TESTS=OFF
cmake --build "$CORE_BUILD_DIR" --config Release --target physics2d --parallel

DEMO="$BUILD_DIR/bin/demo"
if [[ ! -x "$DEMO" ]]; then
  echo "Expected native demo executable was not produced: $DEMO" >&2
  exit 1
fi

mkdir -p "$DIST_DIR"
cp -p "$DEMO" "$DIST_DIR/demo"
mkdir -p "$DIST_DIR/assets/fonts"
cp "$BUILD_DIR/bin/assets/fonts/Roboto.ttf" "$DIST_DIR/assets/fonts/Roboto.ttf"
cp "$BUILD_DIR/bin/assets/fonts/OFL.txt" "$DIST_DIR/assets/fonts/OFL.txt"
cp "$ROOT_DIR/packaging/linux/README.md" "$DIST_DIR/README.md"

echo "Linux build, tests, core-only build, and distribution staging complete."
echo "Executable: $DIST_DIR/demo"
