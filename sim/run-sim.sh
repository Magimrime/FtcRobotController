#!/usr/bin/env bash
# BIOBUZZ AUTO simulator: compiles the REAL TeamCode OpModes (unchanged) against the fake FTC SDK in
# sim/sdk plus the simulator in sim/src, then runs it. Needs only a JDK (javac/java on PATH); no robot,
# no Android Studio, no Gradle. Run from anywhere:
#   ./sim/run-sim.sh                                   the full matrix
#   ./sim/run-sim.sh matrix suite=quick                fast Auto4/Auto5 matches
#   ./sim/run-sim.sh run opmode=Auto5 alliance=blue start=far up=far noise=harsh seed=3
#   ./sim/run-sim.sh run opmode=Auto3 up=far
# Results: sim/results/ (summary.md + per-run .log, .csv, .svg).
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo="$(dirname "$script_dir")"
cd "$repo"

teamcode="TeamCode/src/main/java/org/firstinspires/ftc/teamcode"
opmodes=(Auto3 Auto4 Auto5 Auto6 Auto7 Auto8 Auto10)

out="sim/out"
rm -rf "$out"
mkdir -p "$out"

argfile="$out/sources.txt"
find sim/sdk sim/src -name '*.java' | sort > "$argfile"
for op in "${opmodes[@]}"; do
    f="$teamcode/${op}.java"
    if [[ -f "$f" ]]; then
        echo "$f" >> "$argfile"
    fi
done

javac -nowarn -encoding UTF-8 -d "$out" "@$argfile"

if [[ $# -eq 0 ]]; then
    exec java -cp "$out" ftcsim.Main matrix
else
    exec java -cp "$out" ftcsim.Main "$@"
fi
