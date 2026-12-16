#!/usr/bin/env bash
# Builds RoverSim.exe and roversim-cli.exe with PyInstaller and zips them,
# with the user docs and the example command files:
#   release/RoverSim-<version>-windows.zip
#     RoverSim/RoverSim.exe, roversim-cli.exe, _internal/
#     RoverSim/Instructions.md, RELEASE_NOTES.md   (from docs/release/)
#     RoverSim/test_data/                          (from tests/data/)
# Run from Git Bash on Windows:  scripts/build_exe.sh
set -euo pipefail
cd "$(dirname "$0")/.."

VERSION=$(uv run python -c "import tomllib; print(tomllib.load(open('pyproject.toml', 'rb'))['project']['version'])")
NAME="RoverSim-${VERSION}-windows"

if ! grep -qx "## ${VERSION}" docs/release/RELEASE_NOTES.md; then
    echo "docs/release/RELEASE_NOTES.md has no '## ${VERSION}' section: add notes for this version first." >&2
    exit 1
fi

echo "Building RoverSim ${VERSION}..."
uv run --group build pyinstaller --noconfirm --clean --distpath dist --workpath build roversim.spec

cp docs/release/Instructions.md docs/release/RELEASE_NOTES.md dist/RoverSim/
mkdir -p dist/RoverSim/test_data
cp tests/data/*.txt tests/data/*.expected dist/RoverSim/test_data/

mkdir -p release
rm -f "release/${NAME}.zip"
(cd dist && uv run python -m zipfile -c "../release/${NAME}.zip" RoverSim/)

echo "Done: release/${NAME}.zip"
echo "Unzip it and see RoverSim/Instructions.md."
