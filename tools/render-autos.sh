#!/usr/bin/env bash
# Redraws docs/autos (index.html plus one SVG per route and alliance) from the route code.
# Compiles only the plain-Java config/ and logic/ sources with javac into a temp folder and runs RenderRoutesMain.
# Needs only a JDK 8 or newer: no Gradle, Android SDK or robot.
# Usage: tools/render-autos.sh [output folder]           print style (default: docs/autos)
#        tools/render-autos.sh --debug [output folder]   programmer pictures with findings (default: build/autos-debug, not committed)
set -eu

# Work from the repo root, wherever the script is started from.
cd "$(dirname "$0")/.."

SRC="TeamCode/src/main/java"
MAIN_CLASS="org.firstinspires.ftc.teamcode.logic.render.RenderRoutesMain"
MAIN_FILE="$SRC/org/firstinspires/ftc/teamcode/logic/render/RenderRoutesMain.java"

# javac: from JAVA_HOME if it has one, else from the PATH.
if [ -n "${JAVA_HOME:-}" ] && [ -x "$JAVA_HOME/bin/javac" ]; then
    JAVAC="$JAVA_HOME/bin/javac"
    JAVA="$JAVA_HOME/bin/java"
elif command -v javac >/dev/null 2>&1; then
    JAVAC="javac"
    JAVA="java"
else
    echo "javac was not found. Install a JDK (8 or newer) or set JAVA_HOME, then run this script again." >&2
    exit 1
fi

BUILD="$(mktemp -d "${TMPDIR:-/tmp}/render-autos.XXXXXX")"
trap 'rm -rf "$BUILD"' EXIT

"$JAVAC" -encoding UTF-8 -nowarn -sourcepath "$SRC" -d "$BUILD" "$MAIN_FILE"
"$JAVA" -cp "$BUILD" "$MAIN_CLASS" "$@"
