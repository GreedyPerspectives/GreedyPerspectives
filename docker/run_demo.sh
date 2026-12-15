#!/usr/bin/env bash
# Headless demo for Greedy Perspectives: runs the unit tests, then the
# formation baseline and the sequential greedy planner on one scenario, and
# checks that every run produces a coverage value (and reports whether the
# sequential planner beats the formation baseline, as in the paper).
#
# Environment:
#   DEMO_SCENARIO  corridor | forest | large | merge | split   (default: merge)
#   DEMO_METHODS   space-separated config names                (default: "form seq")
#   DEMO_OUT       output directory for CSV/images (default: a fresh temp dir)
#   DEMO_SKIP_TESTS=1 to skip ctest
set -u -o pipefail

BUILD_DIR=${BUILD_DIR:-/app/build}
SCENARIO=${DEMO_SCENARIO:-merge}
METHODS=${DEMO_METHODS:-form seq}
OUT=${DEMO_OUT:-$(mktemp -d)}
mkdir -p "$OUT"

status=0

if [ "${DEMO_SKIP_TESTS:-0}" != "1" ]; then
    echo "[demo] ctest (GoogleTest unit tests)"
    if (cd "$BUILD_DIR" && ctest --output-on-failure); then
        echo "[demo] ctest: OK"
    else
        echo "[demo] ctest: FAILED"
        status=1
    fi
fi

# The planner resolves map, shader and output paths relative to the working
# directory, so run it from a writable copy of the resources.
cp -R "$BUILD_DIR"/experiments "$BUILD_DIR"/*.shader "$OUT"/
cd "$OUT" || exit 1

declare -A AVG
for m in $METHODS; do
    cfg="experiments/$SCENARIO/$m.yaml"
    echo "[demo] planner: $cfg"
    start=$(date +%s)
    log="$OUT/${SCENARIO}_${m}.log"
    xvfb-run -a -s "-screen 0 1280x1024x24" \
        "$BUILD_DIR/coverage-planner" "$cfg" 2>&1 | tee "$log"
    rc=${PIPESTATUS[0]}
    avg=$(sed -n 's/.*Average Coverage: \([-0-9.eE+]*\).*/\1/p' "$log" | tail -1)
    echo "[demo] $SCENARIO/$m: exit=$rc average_coverage=${avg:-none} time=$(( $(date +%s) - start ))s"
    if [ "$rc" -ne 0 ] || [ -z "$avg" ]; then
        status=1
    else
        AVG[$m]=$avg
    fi
done

if [ -n "${AVG[form]:-}" ] && [ -n "${AVG[seq]:-}" ]; then
    if awk -v s="${AVG[seq]}" -v f="${AVG[form]}" 'BEGIN { exit !(s > f) }'; then
        echo "[demo] sequential greedy (${AVG[seq]}) > formation (${AVG[form]})"
    else
        echo "[demo] sequential greedy (${AVG[seq]}) <= formation (${AVG[form]})"
    fi
fi

echo "[demo] outputs in $OUT:"
for f in "$OUT"/experiments/"$SCENARIO"/*_*.csv "$OUT"/experiments/"$SCENARIO"/*.png; do
    [ -e "$f" ] && echo "[demo]   $f"
done
if [ "$status" -eq 0 ]; then
    echo "[demo] RESULT: PASS"
else
    echo "[demo] RESULT: FAIL"
fi
exit "$status"
