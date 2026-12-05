#!/usr/bin/env bash
# Makes the drive team booklet from the code: docs/booklet/booklet.html (+ controller SVGs), then prints it to
# docs/booklet/BIOBUZZ-drive-team-booklet.pdf with headless Microsoft Edge or Google Chrome.
# Compiles only the plain-Java config/ and logic/ sources with javac (no Gradle, Android SDK or robot needed).
# Usage: tools/render-booklet.sh            (set BROWSER=/path/to/chrome to pick the browser)
set -eu

# Work from the repo root, wherever the script is started from.
cd "$(dirname "$0")/.."

SRC="TeamCode/src/main/java"
MAIN_CLASS="org.firstinspires.ftc.teamcode.logic.booklet.BookletMain"
MAIN_FILE="$SRC/org/firstinspires/ftc/teamcode/logic/booklet/BookletMain.java"
OUT="docs/booklet"
HTML="$OUT/booklet.html"
PDF="$OUT/BIOBUZZ-drive-team-booklet.pdf"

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

# A browser that can print to PDF.
BROWSER="${BROWSER:-}"
if [ -z "$BROWSER" ]; then
    for b in "/c/Program Files (x86)/Microsoft/Edge/Application/msedge.exe" \
             "/c/Program Files/Microsoft/Edge/Application/msedge.exe" \
             "/c/Program Files/Google/Chrome/Application/chrome.exe" \
             "/c/Program Files (x86)/Google/Chrome/Application/chrome.exe" \
             "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome" \
             "/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge"; do
        if [ -x "$b" ]; then BROWSER="$b"; break; fi
    done
fi
if [ -z "$BROWSER" ]; then
    for b in google-chrome chromium chromium-browser microsoft-edge msedge; do
        if command -v "$b" >/dev/null 2>&1; then BROWSER="$(command -v "$b")"; break; fi
    done
fi

# What the booklet was built from (printed in every page footer): the last commit. The booklet is committed together with the code
# change it shows, so it is often built before that commit exists: then the footer says "+changes" (code changed since that commit).
# The booklet's own files do not count as changes.
COMMIT="$(git rev-parse --short HEAD 2>/dev/null || echo unknown)"
if [ "$COMMIT" != "unknown" ] && [ -n "$(git status --porcelain --untracked-files=normal -- . ':(exclude)docs/booklet' 2>/dev/null)" ]; then
    COMMIT="$COMMIT+changes"
fi
DATE="$(date +%Y-%m-%d)"

BUILD="$(mktemp -d "${TMPDIR:-/tmp}/render-booklet.XXXXXX")"
trap 'rm -rf "$BUILD"' EXIT

"$JAVAC" -encoding UTF-8 -nowarn -sourcepath "$SRC" -d "$BUILD/classes" "$MAIN_FILE"
PAGES="$("$JAVA" -cp "$BUILD/classes" "$MAIN_CLASS" --commit "$COMMIT" --date "$DATE" "$OUT" | tee /dev/stderr | sed -n 's/^PAGES=//p')"

if [ -z "$BROWSER" ]; then
    echo "No Edge or Chrome found: wrote $HTML but not the PDF. Set BROWSER=/path/to/chrome and run again." >&2
    exit 1
fi

# Absolute paths the browser understands (Windows paths under Git Bash).
abs() {
    if command -v cygpath >/dev/null 2>&1; then cygpath -m "$(pwd)/$1"; else echo "$(pwd)/$1"; fi
}
URL="file:///$(abs "$HTML" | sed 's#^/##')"
PROFILE="$BUILD/profile"
if command -v cygpath >/dev/null 2>&1; then PROFILE="$(cygpath -w "$PROFILE")"; fi

# 1. Pages whose content does not fit (the page marks itself when it loads).
DOM="$("$BROWSER" --headless --disable-gpu --user-data-dir="$PROFILE" --virtual-time-budget=8000 --dump-dom "$URL" 2>/dev/null || true)"
OVER="$(printf '%s' "$DOM" | sed -n 's/.*data-overflow-pages="\([^"]*\)".*/\1/p' | head -n 1)"
if [ -n "$OVER" ]; then
    echo "WARNING: these pages are too full and get cut off: $OVER" >&2
fi

# 2. The PDF.
rm -f "$PDF"
"$BROWSER" --headless --disable-gpu --user-data-dir="$PROFILE" --no-pdf-header-footer --print-to-pdf="$(abs "$PDF")" "$URL" 2>/dev/null || true
if [ ! -s "$PDF" ]; then
    echo "The browser did not write $PDF." >&2
    exit 1
fi
GOT="$(grep -a -c '/Type /Page$\|/Type /Page[^s]' "$PDF" || true)"
echo "Wrote $PDF ($GOT pages; the booklet has $PAGES)."
if [ -n "$PAGES" ] && [ "$GOT" != "$PAGES" ]; then
    echo "WARNING: the PDF has $GOT pages, not $PAGES: a page is too long or there is a blank page. Look at the PDF." >&2
fi
