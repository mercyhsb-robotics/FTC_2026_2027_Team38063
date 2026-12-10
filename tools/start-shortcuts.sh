#!/usr/bin/env bash
# Prints the start-shortcut table: per route family, the best legal start (rule G304) and the seconds it saves vs tile B1 or C1.
# Compiles only the plain-Java config/ and logic/ sources with javac into a temp folder and runs StartShortcuts. Takes a few minutes.
# Usage: tools/start-shortcuts.sh [family id]   (default: all families)
# Family ids: shoot_park, shoot_garden, shoot_flower, partner_park, partner_flower, leave_park. Needs only a JDK 8 or newer.
set -eu

# Work from the repo root, wherever the script is started from.
cd "$(dirname "$0")/.."

SRC="TeamCode/src/main/java"
MAIN_CLASS="org.firstinspires.ftc.teamcode.logic.routes.StartShortcuts"
MAIN_FILE="$SRC/org/firstinspires/ftc/teamcode/logic/routes/StartShortcuts.java"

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

BUILD="$(mktemp -d "${TMPDIR:-/tmp}/start-shortcuts.XXXXXX")"
trap 'rm -rf "$BUILD"' EXIT

"$JAVAC" -encoding UTF-8 -nowarn -sourcepath "$SRC" -d "$BUILD" "$MAIN_FILE"
"$JAVA" -cp "$BUILD" "$MAIN_CLASS" "$@"
