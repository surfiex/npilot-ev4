#!/usr/bin/env bash

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null && pwd )"

source "$DIR/launch_env.sh"

# Avoid detached `git gc --auto` / maintenance repacks spiking >1 GiB RAM on comma 4
export GIT_CONFIG_COUNT=3
export GIT_CONFIG_KEY_0="gc.auto"
export GIT_CONFIG_VALUE_0="0"
export GIT_CONFIG_KEY_1="gc.autoDetach"
export GIT_CONFIG_VALUE_1="false"
export GIT_CONFIG_KEY_2="maintenance.auto"
export GIT_CONFIG_VALUE_2="false"

function agnos_init {
  # TODO: move this to agnos
  sudo rm -f /data/etc/NetworkManager/system-connections/*.nmmeta
  rm -f /data/scons_cache/config.lock
  sudo mkdir -p /data/tmp
  sudo chown comma:comma /data/tmp
  sudo chmod 1777 /data/tmp

  # set success flag for current boot slot
  sudo abctl --set_success

  # Check if AGNOS update is required (accept both stock AGNOS and Bluetooth-enabled carrot-bt1 variant)
  CUR_AGNOS_VER="$(< /VERSION)"
  if [ "$CUR_AGNOS_VER" != "$AGNOS_VERSION" ] && [ "$CUR_AGNOS_VER" != "${AGNOS_VERSION}-carrot-bt1" ]; then
    AGNOS_PY="$DIR/openpilot/common/hardware/comma/agnos.py"
    MANIFEST="$DIR/openpilot/system/hardware/comma/agnos.json"
    if "$AGNOS_PY" --verify "$MANIFEST"; then
      sudo reboot
    fi
    while true; do
      "$DIR/openpilot/common/hardware/comma/updater" "$AGNOS_PY" "$MANIFEST"
    done
  fi
}

function launch {
  # Remove orphaned git lock if it exists on boot
  [ -f "$DIR/.git/index.lock" ] && rm -f "$DIR/.git/index.lock"

  # Check to see if there's a valid overlay-based update available. Conditions
  # are as follows:
  #
  # 1. The DIR init file has to exist, with a newer modtime than anything in
  #    the DIR Git repo. This checks for local development work or the user
  #    switching branches/forks, which should not be overwritten.
  # 2. The FINALIZED consistent file has to exist, indicating there's an update
  #    that completed successfully and synced to disk.

  if [ -f "${DIR}/.overlay_init" ]; then
    find "${DIR}/.git" -newer "${DIR}/.overlay_init" | grep -q '.' 2> /dev/null
    if [ $? -eq 0 ]; then
      echo "${DIR} has been modified, skipping overlay update installation"
    else
      if [ -f "${STAGING_ROOT}/finalized/.overlay_consistent" ]; then
        if [ ! -d /data/safe_staging/old_openpilot ]; then
          echo "Valid overlay update found, installing"
          LAUNCHER_LOCATION="${BASH_SOURCE[0]}"

          mv "$DIR" /data/safe_staging/old_openpilot
          mv "${STAGING_ROOT}/finalized" "$DIR"
          cd "$DIR"
          # releases before the openpilot/ move can't swap AGNOS on newer AGNOS, use ours
          [ ! -L system/hardware/tici/agnos.json ] && /data/safe_staging/old_openpilot/openpilot/common/hardware/comma/agnos.py --verify system/hardware/tici/agnos.json && sudo reboot

          echo "Restarting launch script ${LAUNCHER_LOCATION}"
          unset AGNOS_VERSION
          exec "${LAUNCHER_LOCATION}"
        else
          echo "openpilot backup found, not updating"
          # TODO: restore backup? This means the updater didn't start after swapping
        fi
      fi
    fi
  fi

  # handle pythonpath
  ln -sfn "$(pwd)" /data/pythonpath
  export PYTHONPATH="$PWD"

  # submodule package symlinks for PYTHONPATH imports on device.
  # on PC these come from editable installs via pyproject.toml / uv.
  ln -sfn msgq_repo/msgq msgq
  ln -sfn opendbc_repo/opendbc opendbc
  ln -sfn rednose_repo/rednose rednose
  ln -sfn teleoprtc_repo/teleoprtc teleoprtc
  ln -sfn tinygrad_repo/tinygrad tinygrad

  # populate SupportedCars list for manual car selection
  mkdir -p /data/params/d
  python3 ./opendbc/car/hyundai/values.py > /data/params/d/SupportedCars 2>/dev/null || true

  # hardware specific init
  if [ -f /AGNOS ]; then
    agnos_init
  fi

  # persistent Tailscale VPN (/data/tailscale + /data/etc/tailscale backup survives AGNOS updates & reinstalls)
  if [ -f /AGNOS ]; then
    if [ -x "$DIR/tools/tailscale/ensure_tailscale.sh" ]; then
      "$DIR/tools/tailscale/ensure_tailscale.sh" start >/dev/null 2>&1 &
    elif [ -x /data/tailscale/start_tailscale.sh ]; then
      /data/tailscale/start_tailscale.sh >/dev/null 2>&1 &
    fi
  fi

  # write tmux scrollback to a file
  tmux capture-pane -pq -S-1000 > /tmp/launch_log
  if [ -d /data/media/0 ]; then
    mkdir -p /data/media/0/npilot_errors || true
    cp /tmp/launch_log "/data/media/0/npilot_errors/console_$(date +%Y%m%d_%H%M%S).log" 2>/dev/null || true
    ls -1t /data/media/0/npilot_errors/console_*.log 2>/dev/null | tail -n +11 | xargs -r rm -f || true
  fi

  # start manager
  cd openpilot/system/manager
  if [ -f /AGNOS ]; then
    python3 "$DIR/openpilot/common/build_time.py" || true
  fi
  if [ ! -f "$DIR/prebuilt" ]; then
    ./build.py
  fi
  python3 "$DIR/opendbc/car/hyundai/values.py" > /data/params/d/SupportedCars 2>/dev/null || true
  if [ -f /AGNOS ] && command -v taskset >/dev/null 2>&1; then
    # Keep manager and ordinary services on little cores 0-2 so pandad (3),
    # card/controlsd/selfdrived (4), ui (5), camerad/plannerd/radard (6),
    # and modeld (7) stay isolated via their explicit affinities.
    taskset -c 0-2 ./manager.py
  else
    ./manager.py
  fi
  if [ -d /data/media/0 ]; then
    mkdir -p /data/media/0/npilot_errors || true
    tmux capture-pane -pq -S-1000 > "/data/media/0/npilot_errors/console_$(date +%Y%m%d_%H%M%S)_exit.log" 2>/dev/null || true
    ls -1t /data/media/0/npilot_errors/console_*.log 2>/dev/null | tail -n +11 | xargs -r rm -f || true
  fi

  # if broken, keep on screen error
  while true; do sleep 1; done
}

launch
