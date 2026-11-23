#!/bin/sh
# Run the pixel check (and with --sheets the pictures) for rest and every check
# pose of a recipe side by side, one process per pose, and print the summaries.
#
#   [MODEL=MODEL_PITCH] tools/character/mh/check_poses.sh tools/character/mh/ren.json TAG [--sheets] [pose ...]
#
# The true views are cached (out/characters/<name>/truth-cache), so a run after
# an engine change only renders the engine's frames.
set -e
recipe=$1; tag=$2; shift 2
sheets=0
if [ "$1" = "--sheets" ]; then sheets=1; shift; fi
poses="$*"
[ -n "$poses" ] || poses="rest $(python3 -c "import json,sys; print(' '.join(json.load(open(sys.argv[1]))['check_poses']))" "$recipe")"
cd "$(dirname "$0")/../../.."
logs=$(mktemp -d)
for p in $poses; do
    if [ "$p" = rest ]; then arg=""; else arg="--pose $p"; fi
    ./target/release/mavian py tools/character/mh/pixels.py "$recipe" --step 15 --tag "$tag" --model "${MODEL:-MODEL}" $arg > "$logs/$p.log" 2>&1 &
    if [ $sheets = 1 ]; then
        ./target/release/mavian py tools/character/mh/sheet.py "$recipe" --model "${MODEL:-MODEL}" "$p" > "$logs/$p.sheet.log" 2>&1 &
    fi
done
wait
for p in $poses; do grep -h "^MODEL" "$logs/$p.log" || { echo "$p failed:"; tail -5 "$logs/$p.log"; }; done
rm -r "$logs"
