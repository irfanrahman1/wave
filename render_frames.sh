#!/bin/bash
# Render the animation frame by frame as PNGs.
#
# Each frame is rendered with ./build/wave --time t --snapshot (saved by A1's
# write_ppm), converted to PNG with macOS's built-in `sips` (lossless), and
# the PPM is deleted right away. Only one ~24 MB PPM exists at any moment;
# each PNG is under 100 KB.
#
# Usage:
#   ./render_frames.sh [num_frames] [fps] [out_dir]
#   ./render_frames.sh 60 30 frames     # the 2-second loop (default)
#   ./render_frames.sh 600 30 frames    # 20 seconds
#
# Then make the video (needs: brew install ffmpeg):
#   ffmpeg -framerate 30 -i frames/frame_%04d.png -pix_fmt yuv420p wave.mp4

set -euo pipefail

NUM_FRAMES=${1:-60}
FPS=${2:-30}
OUT=${3:-frames}
HERE="$(cd "$(dirname "$0")" && pwd)"
WAVE="$HERE/build/wave"

if [ ! -x "$WAVE" ]; then
  echo "Build first: cmake -S . -B build && cmake --build build -j8" >&2
  exit 1
fi
mkdir -p "$OUT"

start=$(date +%s)
for (( i = 0; i < NUM_FRAMES; i++ )); do
  name=$(printf "frame_%04d" "$i")
  t=$(awk -v i="$i" -v fps="$FPS" 'BEGIN { printf "%.6f", i / fps }')
  ppm="$OUT/$name.ppm"
  png="$OUT/$name.png"

  "$WAVE" --time "$t" --snapshot "$ppm" > /dev/null
  sips -s format png "$ppm" --out "$png" > /dev/null
  rm -f "$ppm"

  printf "\r%d / %d frames" "$((i + 1))" "$NUM_FRAMES"
done
echo
echo "done in $(( $(date +%s) - start ))s, $(du -sh "$OUT" | cut -f1) in $OUT/"
