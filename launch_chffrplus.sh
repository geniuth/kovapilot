#!/usr/bin/env bash

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null && pwd )"

source "$DIR/launch_env.sh"

function agnos_init {
  # TODO: move this to agnos
  sudo rm -f /data/etc/NetworkManager/system-connections/*.nmmeta
  rm -f /data/scons_cache/config.lock

  # set success flag for current boot slot
  sudo abctl --set_success

  # Check if AGNOS update is required
  if [ "$(< /VERSION)" != "$AGNOS_VERSION" ]; then
    AGNOS_PY="$DIR/openpilot/common/hardware/comma/agnos.py"
    MANIFEST="$DIR/openpilot/system/hardware/comma/agnos.json"
    if "$AGNOS_PY" --verify "$MANIFEST"; then
      sudo reboot
    fi
    # KOVA kova_datatmp_1216: the updater is one nuitka file that unpacks itself under /data/tmp
    # (tools/release/pack.sh --onefile-tempdir-spec). A /data/tmp left owned by root (janpoo's comma
    # going from AGNOS 20.6 to 20.8, 2026-12-16) makes every start fail with "failed to open ... for
    # writing", so the AGNOS update never shows. Give /data/tmp back to comma first.
    if [ -d /data/tmp ] && [ ! -w /data/tmp ]; then
      echo "/data/tmp is not writable, giving it to comma for the AGNOS updater"
      sudo chown comma:comma /data/tmp || echo "Could not give /data/tmp to comma"
    fi
    while true; do
      "$DIR/openpilot/common/hardware/comma/updater" "$AGNOS_PY" "$MANIFEST"
    done
  fi
}

function launch {
  # Remove orphaned git lock if it exists on boot
  [ -f "$DIR/.git/index.lock" ] && rm -f "$DIR/.git/index.lock"

  local kova_link_dir kova_link_pin="" kova_link_pin_commit=""
  kova_link_dir="$(git -C "$DIR" rev-parse --absolute-git-dir 2>/dev/null)/kova_link"
  # kova_link_pin: KovaLink picked a commit that is not the head of its branch
  # (janpoo6427 2026-11-30, decision B). While the folder runs that commit no
  # overlay update is swapped in, until KovaLink picks the head again.
  if [ -f "$kova_link_dir/pinned" ]; then
    read -r kova_link_pin_commit _ < "$kova_link_dir/pinned"
    [ -n "$kova_link_pin_commit" ] && [ "$kova_link_pin_commit" = "$(git -C "$DIR" rev-parse HEAD 2>/dev/null)" ] && kova_link_pin=1
  fi
  # kova_auto_update: automatic updates turned off from KovaLink (the stock
  # DisableUpdates param, janpoo6427 2026-12-01 decision A). An overlay update
  # downloaded before that is dropped, not swapped in.
  local kova_updates_off=""
  [ "$(cat "${PARAMS_ROOT:-/data/params}/d/DisableUpdates" 2>/dev/null)" = "1" ] && kova_updates_off=1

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
      if [ -n "$kova_link_pin" ]; then
        echo "Pinned by KovaLink to ${kova_link_pin_commit}, not installing the overlay update"
      elif [ -n "$kova_updates_off" ]; then
        if [ -f "${STAGING_ROOT}/finalized/.overlay_consistent" ]; then
          echo "Automatic updates are off, dropping the downloaded overlay update"
          rm -f "${STAGING_ROOT}/finalized/.overlay_consistent"
        fi
      elif [ -f "${STAGING_ROOT}/finalized/.overlay_consistent" ]; then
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

  # Direct installs can still carry Git LFS's external filter in .git/config.
  if [ -x "$DIR/tools/lfs.sh" ] &&
     [ "$(git -C "$DIR" config --get filter.lfs.process)" = 'git-lfs filter-process' ] &&
     ! git -C "$DIR" lfs version >/dev/null 2>&1; then
    "$DIR/tools/lfs.sh" install || echo "Could not migrate the Git LFS filter"
  fi

  # submodule package symlinks for PYTHONPATH imports on device.
  # on PC these come from editable installs via pyproject.toml / uv.
  ln -sfn msgq_repo/msgq msgq
  ln -sfn opendbc_repo/opendbc opendbc
  ln -sfn rednose_repo/rednose rednose
  ln -sfn teleoprtc_repo/teleoprtc teleoprtc
  ln -sfn tinygrad_repo/tinygrad tinygrad

  # hardware specific init
  if [ -f /AGNOS ]; then
    agnos_init
  fi

  # write tmux scrollback to a file
  tmux capture-pane -pq -S-1000 > /tmp/launch_log

  # After a change from KovaLink (openpilot/kovapilot/gateway/link_switch.py,
  # janpoo6427 2026-11-30): build it and watch openpilot come up; when it does
  # not build or is not up within three minutes, go back to the commit written
  # before the change and start again.
  local kova_link_guard=""
  if [ -f "$kova_link_dir/previous" ]; then
    kova_link_guard="$kova_link_dir/guard.py"
    [ -f "$kova_link_guard" ] || kova_link_guard="$DIR/openpilot/kovapilot/gateway/link_switch.py"
    python3 "$kova_link_guard" mark "$DIR" verifying || echo "Could not mark the KovaLink change"
  fi

  # start manager
  cd openpilot/system/manager
  if [ ! -f "$DIR/prebuilt" ]; then
    if [ -n "$kova_link_guard" ]; then
      if ! KOVA_LINK_BUILD_GUARD=1 ./build.py; then
        echo "The KovaLink change did not build, going back to the previous commit"
        if python3 "$kova_link_guard" rollback "$DIR" buildFailed; then
          cd "$DIR" && exec "$DIR/launch_chffrplus.sh"
        fi
        ./build.py
      fi
    else
      ./build.py
    fi
  fi
  if [ -n "$kova_link_guard" ]; then
    setsid python3 "$kova_link_guard" watch "$DIR" > /tmp/kova_link_watch.log 2>&1 < /dev/null &
  fi
  ./manager.py

  # if broken, keep on screen error
  while true; do sleep 1; done
}

launch
