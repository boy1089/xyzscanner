#!/usr/bin/env bash
# ─────────────────────────────────────────────────────────────────────────────
#  XYZ Scanner – Build / Upload / GUI launcher
#  사용법:
#    ./run.sh              # 자동으로 USB 시리얼 포트 감지
#    ./run.sh /dev/cu.xxx  # 포트 직접 지정
# ─────────────────────────────────────────────────────────────────────────────

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
SKETCH_DIR="$SCRIPT_DIR/voicecoil_controller"
GUI_SCRIPT="$SCRIPT_DIR/scanner_gui/scanner_gui.py"
FQBN="arduino:avr:uno"
BAUD=115200

# ── 색상 출력 헬퍼 ────────────────────────────────────────────────────────────
info()  { echo -e "\033[1;34m[INFO]\033[0m  $*"; }
ok()    { echo -e "\033[1;32m[ OK ]\033[0m  $*"; }
warn()  { echo -e "\033[1;33m[WARN]\033[0m  $*"; }
die()   { echo -e "\033[1;31m[ERR ]\033[0m  $*" >&2; exit 1; }

# ── 의존성 확인 ───────────────────────────────────────────────────────────────
command -v arduino-cli >/dev/null 2>&1 || die "arduino-cli not found. Install: https://arduino.cc/en/software"
command -v python3     >/dev/null 2>&1 || die "python3 not found."

# ── 포트 결정 ─────────────────────────────────────────────────────────────────
PORT=""   # set -u 대비 초기화
if [[ $# -ge 1 ]]; then
    PORT="$1"
    info "Using specified port: $PORT"
else
    # USB 시리얼 포트 자동 감지 (usbserial 또는 usbmodem 우선)
    PORT=$(arduino-cli board list 2>/dev/null \
        | awk '/usbserial|usbmodem/{print $1; exit}')

    if [[ -z "$PORT" ]]; then
        warn "No usbserial/usbmodem port found automatically."
        echo ""
        echo "Available ports:"
        arduino-cli board list 2>/dev/null | grep -v "^Port" | awk '{print "  " $1}'
        echo ""
        read -r -p "Enter port path manually (e.g. /dev/cu.usbserial-120): " PORT || true
    fi
fi

[[ -z "$PORT" ]] && die "No port specified."
[[ -e "$PORT" ]] || die "Port $PORT does not exist."

# ── Python 의존성 확인 ────────────────────────────────────────────────────────
info "Checking Python dependencies…"
REQ="$SCRIPT_DIR/scanner_gui/requirements.txt"
if ! python3 -c "import serial, matplotlib, numpy" 2>/dev/null; then
    info "Installing Python dependencies…"
    python3 -m pip install -q -r "$REQ" || die "pip install failed."
fi
ok "Python dependencies OK"

# ── 컴파일 ───────────────────────────────────────────────────────────────────
info "Compiling sketch (FQBN=$FQBN)…"
arduino-cli compile \
    --fqbn "$FQBN" \
    --warnings default \
    "$SKETCH_DIR" \
    || die "Compilation failed."
ok "Compilation successful"

# ── 업로드 ───────────────────────────────────────────────────────────────────
# info "Uploading to $PORT…"
arduino-cli upload \
    --fqbn "$FQBN" \
    --port "$PORT" \
    "$SKETCH_DIR" \
    || die "Upload failed."
ok "Upload successful"

# ── Arduino 리셋 대기 ─────────────────────────────────────────────────────────
info "Waiting for Arduino to reboot (2 s)…"
sleep 2
ok "Arduino ready"

# ── GUI 실행 ──────────────────────────────────────────────────────────────────
info "Launching GUI…"
echo ""
python3 "$GUI_SCRIPT"
