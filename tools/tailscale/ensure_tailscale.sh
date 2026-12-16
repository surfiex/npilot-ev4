#!/usr/bin/env bash
# Persistent & self-healing Tailscale VPN runner for comma 4 (AGNOS / aarch64).
#
# Survival guarantees:
# - AGNOS A/B OS updates: binaries + state live under /data/tailscale (never /usr or /etc).
# - Fork reinstalls / resets: state + hostname + optional authkey mirror to /data/etc/tailscale,
#   and missing ARM64 static binaries are automatically re-downloaded in the background on boot.
# - Zero driving impact: detached background execution, pinned to little cores 0-2 (nice 10,
#   GOMEMLIMIT=64MiB), --accept-dns=false so Wi-Fi/LTE/hotspot DNS is never altered.

set -u

TS_DIR="${TS_DIR:-/data/tailscale}"
TS_BIN_DIR="$TS_DIR/bin"
TS_BACKUP_DIR="${TS_BACKUP_DIR:-/data/etc/tailscale}"
TS_STATE="$TS_DIR/tailscaled.state"
TS_SOCK="/tmp/tailscaled.sock"
TS_LOG="$TS_DIR/tailscaled.log"
ENSURE_LOG="$TS_DIR/ensure.log"
LOCK_FILE="/tmp/npilot_tailscale_ensure.lock"
FALLBACK_TARBALL="tailscale_1.106.6_arm64.tgz"
DEFAULT_HOSTNAME="comma4-ev4"
SELF_PATH="$(cd "$(dirname "${BASH_SOURCE[0]}")" >/dev/null 2>&1 && pwd)/$(basename "${BASH_SOURCE[0]}")"

log() {
  local ts
  ts="$(date '+%Y-%m-%d %H:%M:%S' 2>/dev/null || echo 'now')"
  mkdir -p "$TS_DIR" 2>/dev/null || true
  printf '[%s] %s\n' "$ts" "$*" >> "$ENSURE_LOG" 2>/dev/null || true
}

ts_cmd() {
  sudo "$TS_BIN_DIR/tailscale" --socket="$TS_SOCK" "$@"
}

is_disabled() {
  [ -f "$TS_DIR/disabled" ] || sudo test -f "$TS_BACKUP_DIR/disabled"
}

get_hostname() {
  local h=""
  if [ -s "$TS_DIR/hostname" ]; then
    h="$(tr -d ' \r\n' < "$TS_DIR/hostname" 2>/dev/null || true)"
  elif sudo test -s "$TS_BACKUP_DIR/hostname"; then
    h="$(sudo cat "$TS_BACKUP_DIR/hostname" 2>/dev/null | tr -d ' \r\n' || true)"
  fi
  echo "${h:-$DEFAULT_HOSTNAME}"
}

get_authkey() {
  if sudo test -s "$TS_DIR/authkey"; then
    sudo cat "$TS_DIR/authkey" 2>/dev/null | tr -d ' \r\n' || true
  elif sudo test -s "$TS_BACKUP_DIR/authkey"; then
    sudo cat "$TS_BACKUP_DIR/authkey" 2>/dev/null | tr -d ' \r\n' || true
  fi
}

restore_from_backup() {
  mkdir -p "$TS_DIR" "$TS_BIN_DIR"
  if ! sudo test -s "$TS_STATE" && sudo test -s "$TS_BACKUP_DIR/tailscaled.state"; then
    log "Restoring tailscaled.state from $TS_BACKUP_DIR"
    sudo install -m 600 "$TS_BACKUP_DIR/tailscaled.state" "$TS_STATE"
  fi
  if [ ! -s "$TS_DIR/hostname" ] && sudo test -s "$TS_BACKUP_DIR/hostname"; then
    sudo cp "$TS_BACKUP_DIR/hostname" "$TS_DIR/hostname"
    sudo chown comma:comma "$TS_DIR/hostname" 2>/dev/null || true
    chmod 644 "$TS_DIR/hostname" 2>/dev/null || true
  fi
  if ! sudo test -s "$TS_DIR/authkey" && sudo test -s "$TS_BACKUP_DIR/authkey"; then
    log "Restoring authkey from $TS_BACKUP_DIR"
    sudo install -m 600 "$TS_BACKUP_DIR/authkey" "$TS_DIR/authkey"
  fi
}

backup_state() {
  sudo mkdir -p "$TS_BACKUP_DIR"
  sudo chmod 700 "$TS_BACKUP_DIR"
  if sudo test -s "$TS_STATE"; then
    local sz
    sz="$(sudo stat -c%s "$TS_STATE" 2>/dev/null || echo 0)"
    if [ "$sz" -gt 100 ]; then
      if ! sudo test -f "$TS_BACKUP_DIR/tailscaled.state" || ! sudo cmp -s "$TS_STATE" "$TS_BACKUP_DIR/tailscaled.state"; then
        sudo install -m 600 "$TS_STATE" "$TS_BACKUP_DIR/tailscaled.state"
        log "Backed up tailscaled.state ($sz bytes) -> $TS_BACKUP_DIR/tailscaled.state"
      fi
    fi
  fi
  if [ -s "$TS_DIR/hostname" ]; then
    sudo install -m 644 "$TS_DIR/hostname" "$TS_BACKUP_DIR/hostname"
  fi
  if sudo test -s "$TS_DIR/authkey"; then
    if ! sudo test -f "$TS_BACKUP_DIR/authkey" || ! sudo cmp -s "$TS_DIR/authkey" "$TS_BACKUP_DIR/authkey"; then
      sudo install -m 600 "$TS_DIR/authkey" "$TS_BACKUP_DIR/authkey"
    fi
  fi
}

install_wrappers() {
  cat > "$TS_DIR/ts" <<'EOF'
#!/usr/bin/env bash
exec sudo /data/tailscale/bin/tailscale --socket=/tmp/tailscaled.sock "$@"
EOF
  chmod 755 "$TS_DIR/ts"
  ln -sfn "$TS_DIR/ts" /tmp/ts 2>/dev/null || true

  cat > "$TS_DIR/start_tailscale.sh" <<EOF
#!/usr/bin/env bash
if [ -x /data/openpilot/tools/tailscale/ensure_tailscale.sh ]; then
  exec /data/openpilot/tools/tailscale/ensure_tailscale.sh start
fi
exec "$SELF_PATH" start
EOF
  chmod 755 "$TS_DIR/start_tailscale.sh"
}

resolve_tarball_name() {
  local arch ts_arch json name
  arch="$(uname -m)"
  case "$arch" in
    aarch64|arm64) ts_arch="arm64" ;;
    x86_64|amd64)  ts_arch="amd64" ;;
    *)             ts_arch="arm64" ;;
  esac
  json="$(curl -fsSL --connect-timeout 8 --max-time 15 'https://pkgs.tailscale.com/stable/?mode=json' 2>/dev/null || true)"
  if [ -n "$json" ]; then
    name="$(printf '%s' "$json" | python3 -c "import json,sys; d=json.load(sys.stdin); print((d.get('Tarballs') or {}).get('$ts_arch',''))" 2>/dev/null || true)"
    if [ -n "$name" ]; then
      echo "$name"
      return 0
    fi
  fi
  if [ "$ts_arch" = "arm64" ]; then
    echo "$FALLBACK_TARBALL"
    return 0
  fi
  return 1
}

download_binaries() {
  local max_wait_s="${1:-300}"
  local waited=0
  local tarball="" url="" tmpdir=""

  mkdir -p "$TS_DIR" "$TS_BIN_DIR"

  while [ "$waited" -le "$max_wait_s" ]; do
    if curl -fsSI --connect-timeout 5 --max-time 10 'https://pkgs.tailscale.com/stable/' >/dev/null 2>&1; then
      break
    fi
    if [ "$waited" -eq 0 ]; then
      log "Waiting for internet to download Tailscale static binaries..."
    fi
    sleep 10
    waited=$((waited + 10))
  done

  tarball="$(resolve_tarball_name)" || {
    log "ERROR: failed to resolve Tailscale tarball name"
    return 1
  }
  url="https://pkgs.tailscale.com/stable/$tarball"
  tmpdir="$(mktemp -d /tmp/tailscale_dl.XXXXXX)"
  log "Downloading $url ..."

  if ! curl -fsSL --connect-timeout 15 --max-time 180 -o "$tmpdir/ts.tgz" "$url"; then
    log "ERROR: download failed for $url"
    rm -rf "$tmpdir"
    return 1
  fi

  if ! tar -xzf "$tmpdir/ts.tgz" -C "$tmpdir"; then
    log "ERROR: failed to extract $tarball"
    rm -rf "$tmpdir"
    return 1
  fi

  local extracted_dir
  extracted_dir="$(find "$tmpdir" -maxdepth 1 -mindepth 1 -type d | head -n 1)"
  if [ -z "$extracted_dir" ] || [ ! -x "$extracted_dir/tailscaled" ] || [ ! -x "$extracted_dir/tailscale" ]; then
    log "ERROR: binaries missing in extracted archive $tarball"
    rm -rf "$tmpdir"
    return 1
  fi

  if ! "$extracted_dir/tailscaled" --version >/dev/null 2>&1; then
    log "ERROR: downloaded tailscaled failed version check"
    rm -rf "$tmpdir"
    return 1
  fi

  install -m 755 "$extracted_dir/tailscaled" "$TS_BIN_DIR/tailscaled.new"
  install -m 755 "$extracted_dir/tailscale" "$TS_BIN_DIR/tailscale.new"
  mv -f "$TS_BIN_DIR/tailscaled.new" "$TS_BIN_DIR/tailscaled"
  mv -f "$TS_BIN_DIR/tailscale.new" "$TS_BIN_DIR/tailscale"
  rm -rf "$tmpdir"

  local ver
  ver="$("$TS_BIN_DIR/tailscale" --version 2>/dev/null | head -n 1 || echo unknown)"
  log "Installed Tailscale static binaries ($ver) into $TS_BIN_DIR"
  install_wrappers
  return 0
}

ensure_binaries() {
  local max_wait_s="${1:-300}"
  if [ -x "$TS_BIN_DIR/tailscaled" ] && [ -x "$TS_BIN_DIR/tailscale" ]; then
    if "$TS_BIN_DIR/tailscaled" --version >/dev/null 2>&1; then
      install_wrappers
      return 0
    fi
  fi
  download_binaries "$max_wait_s"
}

is_daemon_running() {
  pgrep -f "$TS_BIN_DIR/tailscaled" >/dev/null 2>&1 && [ -S "$TS_SOCK" ]
}

start_daemon() {
  if is_daemon_running; then
    return 0
  fi

  # Trim log if > 1 MB so /data never fills up
  if [ -f "$TS_LOG" ]; then
    local lsz
    lsz="$(stat -c%s "$TS_LOG" 2>/dev/null || echo 0)"
    if [ "$lsz" -gt 1048576 ]; then
      tail -n 200 "$TS_LOG" > "$TS_LOG.tmp" 2>/dev/null && mv -f "$TS_LOG.tmp" "$TS_LOG" || : > "$TS_LOG"
    fi
  fi

  # Clean stale socket if daemon is not running
  sudo rm -f "$TS_SOCK" 2>/dev/null || true

  log "Starting tailscaled on little cores 0-2 (state=$TS_STATE)"
  sudo nohup env GOMEMLIMIT=64MiB GOGC=50 \
    taskset -c 0-2 nice -n 10 \
    "$TS_BIN_DIR/tailscaled" \
    --state="$TS_STATE" \
    --socket="$TS_SOCK" \
    --port=41641 \
    >> "$TS_LOG" 2>&1 < /dev/null &

  local i=0
  while [ "$i" -lt 25 ]; do
    if [ -S "$TS_SOCK" ]; then
      return 0
    fi
    sleep 0.5
    i=$((i + 1))
  done
  log "ERROR: tailscaled socket $TS_SOCK did not appear in time"
  return 1
}

get_backend_state() {
  ts_cmd status --json 2>/dev/null | python3 -c "import json,sys; print(json.load(sys.stdin).get('BackendState',''))" 2>/dev/null || true
}

get_tailscale_ip() {
  ts_cmd ip -4 2>/dev/null | head -n 1 || true
}

bring_up_and_backup() {
  local hostname authkey bstate
  hostname="$(get_hostname)"
  bstate="$(get_backend_state)"

  if [ "$bstate" = "NeedsLogin" ] || [ "$bstate" = "NoState" ] || [ -z "$bstate" ]; then
    authkey="$(get_authkey)"
    if [ -n "$authkey" ]; then
      log "Authenticating with stored authkey (hostname=$hostname)..."
      if ts_cmd up --authkey="$authkey" --hostname="$hostname" --accept-dns=false --ssh=false --timeout=30s >> "$ENSURE_LOG" 2>&1; then
        log "Authenticated via authkey; IP=$(get_tailscale_ip)"
      else
        log "WARNING: authkey login failed; check $ENSURE_LOG"
      fi
    else
      log "Tailscale NeedsLogin (no state/authkey yet). Run: $SELF_PATH login"
      return 0
    fi
  else
    # Already has state (Running / Starting / Stopped) -> enforce non-invasive flags
    ts_cmd set --hostname="$hostname" --accept-dns=false >> "$ENSURE_LOG" 2>&1 || true
  fi

  # Wait briefly for Running state, then mirror state to /data/etc/tailscale
  local j=0
  while [ "$j" -lt 12 ]; do
    bstate="$(get_backend_state)"
    if [ "$bstate" = "Running" ]; then
      backup_state
      log "Tailscale Running: hostname=$hostname ip=$(get_tailscale_ip)"
      return 0
    fi
    sleep 5
    j=$((j + 1))
  done
  backup_state
}

cmd_start() {
  if is_disabled; then
    log "Tailscale disabled via disabled marker; exiting."
    return 0
  fi

  exec 9>"$LOCK_FILE"
  if ! flock -n 9; then
    return 0
  fi

  restore_from_backup
  if ! ensure_binaries 300; then
    return 1
  fi
  if ! start_daemon; then
    return 1
  fi
  bring_up_and_backup
}

cmd_login() {
  local key="${1:-}"
  local hostname
  hostname="$(get_hostname)"

  restore_from_backup
  ensure_binaries 60 || return 1
  start_daemon || return 1

  if [ -n "$key" ]; then
    printf '%s\n' "$key" | sudo tee "$TS_DIR/authkey" >/dev/null
    sudo chmod 600 "$TS_DIR/authkey"
    ts_cmd up --authkey="$key" --hostname="$hostname" --accept-dns=false --ssh=false
  else
    echo "브라우저에서 아래 Tailscale 로그인 URL을 열어 승인해 주세요 (hostname=$hostname)..."
    ts_cmd up --hostname="$hostname" --accept-dns=false --ssh=false
  fi

  backup_state
  echo "Tailscale IP: $(get_tailscale_ip)"
  echo "Backup status:"
  sudo ls -la "$TS_BACKUP_DIR"
}

cmd_status() {
  echo "=== Binary ==="
  if [ -x "$TS_BIN_DIR/tailscale" ]; then
    "$TS_BIN_DIR/tailscale" --version | head -n 1
  else
    echo "NOT INSTALLED"
  fi
  echo "=== Daemon ==="
  if is_daemon_running; then
    echo "RUNNING (pid=$(pgrep -f "$TS_BIN_DIR/tailscaled" | tr '\n' ' '), sock=$TS_SOCK)"
    echo "BackendState: $(get_backend_state)"
    echo "Tailscale IP: $(get_tailscale_ip)"
    ts_cmd status 2>&1 | head -n 15
  else
    echo "STOPPED"
  fi
  echo "=== Backup ($TS_BACKUP_DIR) ==="
  sudo ls -la "$TS_BACKUP_DIR" 2>&1 || true
}

cmd_update() {
  if [ -f /data/params/d/IsOffroad ] && [ "$(cat /data/params/d/IsOffroad 2>/dev/null)" != "1" ]; then
    echo "ERROR: 주행 중에는 Tailscale 바이너리를 업데이트할 수 없습니다 (IsOffroad!=1)." >&2
    return 3
  fi
  download_binaries 30 || return 1
  sudo pkill -f "$TS_BIN_DIR/tailscaled" 2>/dev/null || true
  sleep 1
  start_daemon || return 1
  bring_up_and_backup
  cmd_status
}

case "${1:-start}" in
  start)  cmd_start ;;
  login)  cmd_login "${2:-}" ;;
  status) cmd_status ;;
  backup) restore_from_backup; backup_state; sudo ls -la "$TS_BACKUP_DIR" ;;
  update) cmd_update ;;
  *)
    echo "Usage: $0 {start|login [authkey]|status|backup|update}" >&2
    exit 1
    ;;
esac
