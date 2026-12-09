#!/usr/bin/env bash
# Diff our vendored LoggedOpModeRobot against AdvantageKit upstream. Ours is AdvantageKit main's copy
# plus two TEMPORARY shims; run this before bumping AdvantageKit, and delete our copy once a release
# ships the class. The only expected differences are the header note and the TEMPORARY blocks.
# Needs the `gh` CLI. Usage: tools/upstream_drift.sh [ref]   (default: main)
set -euo pipefail
cd "$(dirname "$0")/.."

ref="${1:-main}"
rel=org/littletonrobotics/junction/LoggedOpModeRobot.java
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
echo "Comparing against Mechanical-Advantage/AdvantageKit@$ref"

echo "===== $rel"
# --strip-trailing-cr: our working copy is CRLF, upstream is LF.
if gh api "repos/Mechanical-Advantage/AdvantageKit/contents/akit/src/main/java/$rel?ref=$ref" \
    -H "Accept: application/vnd.github.raw" > "$tmp/up.java" 2>/dev/null; then
  diff -u --strip-trailing-cr "$tmp/up.java" "src/main/java/$rel" || true
else
  echo "  NOT FOUND upstream at $ref - moved, renamed, or deleted. Check before bumping."
fi
