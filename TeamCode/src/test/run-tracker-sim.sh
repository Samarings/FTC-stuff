#!/usr/bin/env bash
# Off-robot test of TurretTracker against a simulated HIVE, turret motor and Limelight. No robot, no Gradle.
# Run from Git Bash:  bash TeamCode/src/test/run-tracker-sim.sh [S1 S3 ...] [--seed=N] [--combo=+1,-1]
#                                                              [--trace=S3,+1,-1] [--geom]
# TRACKER_SRC=/path/to/TurretTracker.java tests another tracker source (default: the real one).
set -e
cd "$(dirname "$0")/../../.."
SRC="${TRACKER_SRC:-TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/teleop/TurretTracker.java}"
SIM=TeamCode/src/test/java/org/firstinspires/ftc/teamcode/biobuzz/teleop/TurretTrackerSim.java
# javac on Windows does not understand /c/... paths
case "$(uname -s)" in MINGW*|MSYS*|CYGWIN*) SRC="$(cygpath -w "$SRC")";; esac

OUT=build/tracker-sim
mkdir -p "$OUT"
javac -nowarn -encoding UTF-8 -d "$OUT" "$SRC" "$SIM"
PROBE=TeamCode/src/test/java/org/firstinspires/ftc/teamcode/biobuzz/teleop/TrackerFaultProbe.java
javac -nowarn -encoding UTF-8 -d "$OUT" "$SRC" "$PROBE"
# The fault probe first (bad encoder values, a stuck turret, limits), then the simulator.
# A full run only: not when asking for --geom or one --trace.
case " $* " in *" --geom "*|*--trace=*) ;; *) java -cp "$OUT" org.firstinspires.ftc.teamcode.biobuzz.teleop.TrackerFaultProbe;; esac
java -cp "$OUT" org.firstinspires.ftc.teamcode.biobuzz.teleop.TurretTrackerSim "$@"
