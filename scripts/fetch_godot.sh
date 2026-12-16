#!/usr/bin/env bash
# Downloads the official Godot editor binary used by CI to run the tests, and
# prints its path. The version is the latest patch release of the extension's
# compatibility_minimum (4.7).
#
#   GODOT="$(scripts/fetch_godot.sh some/dir)"
#   GODOT_ARCHIVE=/path/to/Godot_vX_linux.x86_64.zip scripts/fetch_godot.sh some/dir
#                       # use an already-downloaded archive (still checksum-verified)
#
# On Windows (from Git Bash) it prints the path of the console build,
# Godot_v<version>_win64_console.exe, which passes Godot's output through to the
# terminal; the plain .exe beside it opens the editor without a console.
#
# To change version: update `version` and the archive's SHA-256 below (Godot
# publishes SHA512-SUMS.txt with each release to check a download against).
set -euo pipefail

version="4.7.2-stable"
dest="${1:?usage: $0 <directory>}"
# Made absolute, and on Windows turned into a /c/... path: bash can't run a
# program from a path written with backslashes, such as CI's $RUNNER_TEMP.
mkdir -p "$dest"
dest="$(cd "$dest" && pwd)"

case "$(uname -s)-$(uname -m)" in
    Linux-x86_64)
        archive="Godot_v${version}_linux.x86_64.zip"
        binary="$dest/Godot_v${version}_linux.x86_64"
        ;;
    MINGW64_NT*-x86_64 | MSYS_NT*-x86_64)
        archive="Godot_v${version}_win64.exe.zip"
        binary="$dest/Godot_v${version}_win64_console.exe"
        ;;
    *)
        echo "error: no Godot archive configured for $(uname -s)-$(uname -m)." >&2
        exit 1
        ;;
esac

case "$archive" in
    Godot_v4.7.2-stable_linux.x86_64.zip) sha256="cadd3204e728a35d3f13adb7fd0d7902636b79f6b95c40c265eb73b6c35329e4" ;;
    Godot_v4.7.2-stable_win64.exe.zip) sha256="731980f9608d61333e5baf54a2ef17210acc7a538446c0cb9969f002aca1e953" ;;
    *)
        echo "error: no checksum recorded for $archive; add it to $0." >&2
        exit 1
        ;;
esac

if [[ -x "$binary" ]]; then
    echo "$binary"
    exit 0
fi

tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

if [[ -n "${GODOT_ARCHIVE:-}" ]]; then
    cp "$GODOT_ARCHIVE" "$tmp/$archive"
else
    url="https://github.com/godotengine/godot/releases/download/${version}/${archive}"
    echo "Downloading $url" >&2
    curl --fail --location --silent --show-error --output "$tmp/$archive" "$url"
fi
echo "$sha256  $tmp/$archive" | sha256sum --check --quiet - >&2

case "$archive" in
    # Newer Git for Windows releases have no unzip; Python is already needed for SCons.
    *win64*) python -I -m zipfile -e "$tmp/$archive" "$dest" ;;
    *) unzip -q -o "$tmp/$archive" -d "$dest" ;;
esac
chmod +x "$binary"
echo "$binary"
