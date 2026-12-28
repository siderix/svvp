#!/usr/bin/env bash
# Deploy and start/reload the persistent SVVP `svvpd` service on a PYNQ-Z2 or RFSoC 4x2 board.
#
# Usage:
#   SVVP_BOARD_HOST=xilinx@<board-ip> ./deploy_svvpd.sh \
#     [--host xilinx@<board-ip>] [--bitstream path/to/svvp_rfsoc4x2.bit] \
#     [--port 8787] [--remote-dir /home/xilinx/svvp] [--no-systemd]
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SVVP_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

HOST="${SVVP_BOARD_HOST:-xilinx@127.0.0.1}"
DEFAULT_BITSTREAM="$SVVP_ROOT/build/vivado/rfsoc4x2/artifacts/svvp_rfsoc4x2.bit"
BITSTREAM="${SVVP_BITSTREAM:-$DEFAULT_BITSTREAM}"
PORT="${SVVP_PORT:-8787}"
REMOTE_DIR="${SVVP_REMOTE_DIR:-/home/xilinx/svvp}"
USE_SYSTEMD=1

while [[ $# -gt 0 ]]; do
  case "$1" in
    --host) HOST="$2"; shift 2 ;;
    --bitstream) BITSTREAM="$2"; shift 2 ;;
    --port) PORT="$2"; shift 2 ;;
    --remote-dir) REMOTE_DIR="$2"; shift 2 ;;
    --no-systemd) USE_SYSTEMD=0; shift ;;
    -h|--help)
      sed -n '2,8p' "$0"
      exit 0
      ;;
    *) echo "Unknown argument: $1" >&2; exit 2 ;;
  esac
done

HWH="${BITSTREAM%.bit}.hwh"
DESC_STEM="${BITSTREAM%.bit}.descriptor.json"
DESC_DIR="$(dirname "$BITSTREAM")/descriptor.json"
BIT_NAME="$(basename "$BITSTREAM")"
BOARD_IP="${HOST#*@}"

if [[ ! -f "$BITSTREAM" ]]; then
  echo "ERROR: bitstream not found: $BITSTREAM (pass --bitstream or set SVVP_BITSTREAM)" >&2
  exit 1
fi
if [[ ! -f "$HWH" ]]; then
  echo "ERROR: hwh not found: $HWH" >&2
  exit 1
fi

STAGE_FILES=("$SCRIPT_DIR/svvpd.py" "$SCRIPT_DIR/svvpd.service" "$BITSTREAM" "$HWH")
[[ -f "$DESC_STEM" ]] && STAGE_FILES+=("$DESC_STEM")
[[ -f "$DESC_DIR" ]] && STAGE_FILES+=("$DESC_DIR")

echo "==> Staging svvpd + SVVP overlay ($BIT_NAME) to $HOST:$REMOTE_DIR"
ssh -o ConnectTimeout=10 "$HOST" "mkdir -p '$REMOTE_DIR'"
scp "${STAGE_FILES[@]}" "$HOST:$REMOTE_DIR/"

if [[ "$USE_SYSTEMD" -eq 1 ]]; then
  echo "==> Installing and starting systemd unit svvpd.service on $HOST"
  ssh -t "$HOST" "set -euo pipefail
    sed -e 's|--port 8787|--port $PORT|g' \
        -e 's|--bitstream /home/xilinx/svvp/[^ ]*|--bitstream $REMOTE_DIR/$BIT_NAME|g' \
        -e 's|--allowed-bitstream-dir /home/xilinx/svvp|--allowed-bitstream-dir $REMOTE_DIR|g' \
        -e 's|WorkingDirectory=/home/xilinx/svvp|WorkingDirectory=$REMOTE_DIR|g' \
        -e 's|/home/xilinx/svvp/svvpd.py|$REMOTE_DIR/svvpd.py|g' \
        '$REMOTE_DIR/svvpd.service' | sudo tee /etc/systemd/system/svvpd.service >/dev/null
    sudo mkdir -p /var/cache/svvpd
    sudo systemctl daemon-reload
    sudo systemctl enable svvpd.service
    sudo systemctl restart svvpd.service
    sudo systemctl --no-pager status svvpd.service | head -n 15
  "
else
  echo "==> Starting svvpd as background daemon on $HOST (non-systemd)"
  ssh -t "$HOST" "set -euo pipefail
    sudo pkill -f '$REMOTE_DIR/svvpd.py' || true
    sudo mkdir -p /var/cache/svvpd
    sudo bash -c '
      set -a
      [[ -f /etc/environment ]] && source /etc/environment
      [[ -f /etc/svvpd.env ]] && source /etc/svvpd.env
      set +a
      nohup /usr/local/share/pynq-venv/bin/python3 \"$REMOTE_DIR/svvpd.py\" \
        --bind \"\${SVVPD_BIND:-0.0.0.0}\" --port \"$PORT\" --bitstream \"$REMOTE_DIR/$BIT_NAME\" \
        --allowed-bitstream-dir \"$REMOTE_DIR\" --cache-dir /var/cache/svvpd \
        --exec-timeout 30 --max-body-mb 64 \
        >\"$REMOTE_DIR/svvpd.log\" 2>&1 </dev/null &
    '
  "
fi

echo "==> Waiting for http://$BOARD_IP:$PORT/health (READY/ok) ..."
READY=0
for _ in $(seq 1 30); do
  if curl -sf "http://$BOARD_IP:$PORT/health" | python3 -c 'import json,sys; d=json.load(sys.stdin); sys.exit(0 if d.get("status")=="ok" and d.get("state")=="READY" else 1)' 2>/dev/null; then
    READY=1
    break
  fi
  sleep 0.5
done
if [[ "$READY" -ne 1 ]]; then
  echo "ERROR: svvpd at http://$BOARD_IP:$PORT did not reach READY/ok state!" >&2
  curl -sS "http://$BOARD_IP:$PORT/health" >&2 || true
  exit 1
fi

echo "==> /health:"
curl -sf "http://$BOARD_IP:$PORT/health" | python3 -m json.tool
echo "==> /capabilities:"
curl -sf "http://$BOARD_IP:$PORT/capabilities" | python3 -m json.tool
