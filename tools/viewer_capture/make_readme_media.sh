#!/usr/bin/env bash
# Re-record the README media from the 3D viewer itself:
#   assets/viewer_demo.gif     README hero: the recorded MuJoCo jump in slow motion, full UI, 960x780
#   assets/viewer_preview.png  social-preview image of the Pages site (og:image), 1440x900
#
# Every frame is one headless-Firefox page load of viewer/?capture=shot&anim=<ANIM>&t=<s>.
# In that mode the viewer renders the instant t, copies the WebGL canvas into an <img>
# (--screenshot does not capture WebGL canvases), and holds the page's load event on
# capture_server.py's /__wait__ until it is done, so the screenshot shows the finished
# frame. Each page load takes about eight seconds.
#
# Needs: firefox, ffmpeg, python3, curl.
# usage: tools/viewer_capture/make_readme_media.sh
#   env: PORT (default 8777), OUT_GIF, OUT_PNG (default: the files in assets/)
#        ANIM   motion or recorded run (default jump; walk, step, phase1, push, walk_plan)
#        T0     motion time of the first frame [s] (default 1.9: the end of the crouch)
#        FRAMES number of frames (default 45)
#        SPEED  motion seconds per GIF second (default 0.4: slow motion)
#        PREVIEW_T  motion time of the preview image (default 2.48: in flight)
set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
PORT=${PORT:-8777}
FPS=15
ANIM=${ANIM:-jump}
T0=${T0:-1.9}
FRAMES=${FRAMES:-45}     # 45 frames at 15 fps and 0.4x = 1.2 s of motion: push, flight, landing
SPEED=${SPEED:-0.4}
PREVIEW_T=${PREVIEW_T:-2.48}
CW=1280 CH=1040          # browser window for the GIF frames: tall enough to show the leg sliders
GW=960                   # GIF width
GH=$((CH * GW / CW))
OUT_GIF=${OUT_GIF:-$REPO/assets/viewer_demo.gif}
OUT_PNG=${OUT_PNG:-$REPO/assets/viewer_preview.png}

for cmd in firefox ffmpeg python3 curl; do
  command -v "$cmd" >/dev/null || { echo "missing: $cmd" >&2; exit 1; }
done

# Snap-packaged Firefox may only read and write under ~/snap/firefox/common.
if command -v snap >/dev/null && snap list firefox >/dev/null 2>&1; then
  mkdir -p "$HOME/snap/firefox/common"
  WORK=$(mktemp -d "$HOME/snap/firefox/common/atlas-capture.XXXXXX")
else
  WORK=$(mktemp -d)
fi
mkdir -p "$WORK/frames"

python3 "$HERE/capture_server.py" "$REPO" "$WORK/server" "$PORT" &
SERVER=$!
trap 'kill "$SERVER" 2>/dev/null || true; rm -rf "$WORK"' EXIT
for _ in $(seq 50); do
  curl -fs -o /dev/null "http://127.0.0.1:$PORT/viewer/" && break
  sleep 0.1
done
kill -0 "$SERVER" 2>/dev/null || { echo "capture server did not start (is port $PORT in use?)" >&2; exit 1; }

# shot URL OUT_PNG WIDTH,HEIGHT
shot() {
  local profile
  profile=$(mktemp -d "$WORK/profile.XXXXXX")
  echo 'user_pref("layout.css.devPixelsPerPx", "1");' > "$profile/user.js"
  timeout 180 firefox --headless --no-remote --profile "$profile" \
    --window-size="$3" --screenshot "$WORK/shot.png" "$1" >/dev/null 2>&1 || true
  rm -rf "$profile"
  [[ -f $WORK/shot.png ]] || { echo "capture failed: $1" >&2; exit 1; }
  mv "$WORK/shot.png" "$2"
}

echo "Recording $FRAMES frames of '$ANIM' (one page load each)..."
for ((i = 0; i < FRAMES; i++)); do
  t=$(python3 -c "print(round($T0 + $i * $SPEED / $FPS, 4))")
  shot "http://127.0.0.1:$PORT/viewer/?capture=shot&anim=$ANIM&t=$t" \
    "$WORK/frames/$(printf %03d "$i").png" "$CW,$CH"
  printf '\r  frame %d / %d' $((i + 1)) "$FRAMES"
done
echo

# The red/green "CoM outside/inside support" colours cover too few pixels to win palette
# entries of their own, so a swatch of both joins the palette pass (but not the GIF).
echo "Encoding $OUT_GIF ..."
ffmpeg -v error -y -framerate "$FPS" -i "$WORK/frames/%03d.png" \
  -f lavfi -i "color=c=0xff6b6b:s=$((GW / 2))x$GH:r=$FPS:d=0.4" \
  -f lavfi -i "color=c=0x39d98a:s=$((GW - GW / 2))x$GH:r=$FPS:d=0.4" \
  -filter_complex "[0:v]scale=$GW:$GH:flags=lanczos,format=rgb24,setsar=1[f];[1:v][2:v]hstack,format=rgb24,setsar=1[s];[f][s]concat=n=2:v=1,palettegen=max_colors=256:stats_mode=full" \
  "$WORK/palette.png"
ffmpeg -v error -y -framerate "$FPS" -i "$WORK/frames/%03d.png" -i "$WORK/palette.png" \
  -lavfi "[0:v]scale=$GW:$GH:flags=lanczos[f];[f][1:v]paletteuse=dither=sierra2_4a:diff_mode=rectangle" \
  -loop 0 "$OUT_GIF"

echo "Recording $OUT_PNG ..."
shot "http://127.0.0.1:$PORT/viewer/?capture=shot&anim=$ANIM&t=$PREVIEW_T" "$OUT_PNG" 1440,900

if [[ -s $WORK/server/console.log ]]; then
  echo "page errors:" >&2
  cat "$WORK/server/console.log" >&2
  exit 1
fi
echo "done: $(du -h "$OUT_GIF" | cut -f1) GIF, $(du -h "$OUT_PNG" | cut -f1) PNG"
