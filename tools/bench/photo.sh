#!/bin/sh
# photo.sh -- a picture of the Vectrex's screen, taken from Terminal.app (macOS).
#
#   tools/bench/photo.sh out.png "Camera name"        FRAMES=1 AVG=1 for a single exposure
#
# WHY TERMINAL: macOS gives a camera's frames only to an app the user has allowed. An assistant
# running in the background, or inside another app, opens the camera and gets no frames and no
# dialog. Terminal can ask, once: so the capture runs there, in a window of its own that is
# closed when it ends. With the permission already in hand, photo.swift's program runs alone.
OUT=${1:?usage: photo.sh out.png "Camera name"}
DEV=$2
HERE=$(cd "$(dirname "$0")" && pwd)
case $OUT in /*) ;; *) OUT=$PWD/$OUT ;; esac
BIN=${TMPDIR:-/tmp}/uvmc2_photo
[ "$BIN" -nt "$HERE/photo.swift" ] || swiftc -O -o "$BIN" "$HERE/photo.swift" || exit 1
[ -n "$DEV" ] || { "$BIN" "$OUT"; exit 1; }
LOG=$OUT.log
rm -f "$OUT" "$LOG"
WIN=$(osascript -e "tell application \"Terminal\" to do script \"FRAMES=${FRAMES:-24} AVG=${AVG:-8} '$BIN' '$OUT' '$DEV' > '$LOG' 2>&1; exit\"") || exit 1
WIN=${WIN##*window id }
i=0
while [ $i -lt 40 ] && [ ! -s "$LOG" ]; do sleep 1; i=$((i + 1)); done
cat "$LOG" 2>/dev/null
rm -f "$LOG"
# its window closed, only that one and only once its shell has ended
case $WIN in
*[!0-9]*|'') ;;
*) osascript -e "tell application \"Terminal\"
    repeat 20 times
        if not (busy of tab 1 of window id $WIN) and (count of processes of tab 1 of window id $WIN) is 0 then exit repeat
        delay 0.2
    end repeat
    if (count of processes of tab 1 of window id $WIN) is 0 then close window id $WIN
end tell" >/dev/null 2>&1 ;;
esac
[ -s "$OUT" ] || { echo "photo.sh: no picture" >&2; exit 1; }
