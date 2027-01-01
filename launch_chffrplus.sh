#!/usr/bin/env bash

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null && pwd )"

source "$DIR/launch_env.sh"

function disable_automatic_git_maintenance {
  # Git fetch/pull can otherwise leave a detached repack running into a drive.
  # Inherit this policy in recovery, web, manager and their Git/submodule workers
  # without changing .git/config (which would invalidate the staging overlay).
  local config_count="${GIT_CONFIG_COUNT:-0}"
  local option
  for option in gc.auto=0 gc.autoDetach=false maintenance.auto=false; do
    export "GIT_CONFIG_KEY_${config_count}=${option%%=*}"
    export "GIT_CONFIG_VALUE_${config_count}=${option#*=}"
    config_count=$((config_count + 1))
  done
  export GIT_CONFIG_COUNT="$config_count"
}

disable_automatic_git_maintenance

# Boot milestones, seconds since the kernel started, one line each in /tmp/carrot_boot_marks (2026-12-21). Reading
# /proc/uptime costs no process, so the marks stay in for comparing boot changes on the device.
CARROT_BOOT_MARKS="${CARROT_BOOT_MARKS:-/tmp/carrot_boot_marks}"
function boot_mark {
  local up rest
  read -r up rest < /proc/uptime 2>/dev/null || return 0
  echo "$up $*" >> "$CARROT_BOOT_MARKS" 2>/dev/null || true
}

# Two boot checks give the same answer until something they depend on changes (2026-12-21, comma 4 on AGNOS 19.8:
# launcher start to manager took 37 s):
# - the bundled Python packages, one python3 start per package: 5-8 s;
# - a full SCons pass with nothing to build: 18 s (SConscripts 9.6 s, dependency checks 7.8 s).
# On AGNOS each check that passes in full is remembered under a fingerprint of its inputs and skipped while the
# fingerprint matches. A changed input, a failed or interrupted check and Rebuild All (it removes the SCons cache,
# which holds the build stamp) all run the full check again.
CARROT_BOOT_CACHE="${CARROT_BOOT_CACHE:-/data/carrot_boot_cache}"

function fingerprint_of {
  # The sha256 of "$@"'s output, or nothing when it fails.
  local out
  out="$( set -o pipefail; "$@" | sha256sum )" || return 1
  echo "${out%% *}"
}

function runtime_dependencies_inputs {
  echo "runtime-dependencies-v1"
  cat /VERSION || return 1
  readlink -f "$(command -v python3)" || return 1
  # The checks themselves: changing a package or version re-runs them.
  declare -f bootstrap_runtime_dependencies ensure_python_package install_runtime_python_package || return 1
  # Installed packages: names, and when each distribution was installed.
  ls -A "$PYDEPS" || return 1
  find "$PYDEPS" -maxdepth 1 \( -name '*.dist-info' -o -name '*.egg-info' \) -printf '%f %T@\n' | sort || return 1
  ls -l "$DIR/third_party/wheels" || return 1
}

# Paths no SConstruct or SConscript reads: the web settings app and its server, the remote worker, docs and the update
# notes. Many updates touch only these, and keying the stamp on the commit made each of them pay a full SCons pass at
# the next boot with nothing to build (2026-12-21 13:12, a web-only update: 14 s behind the build screen). Markdown
# elsewhere stays in: modeld's SConscript depends on every file of tinygrad_repo.
BUILD_IGNORED_PATHS=(
  ':(exclude)openpilot/selfdrive/carrot/web'
  ':(exclude)openpilot/selfdrive/carrot/server'
  ':(exclude)openpilot/selfdrive/carrot/update_notes.json'
  ':(exclude)openpilot/tools/carrot_remote'
  ':(exclude)docs'
)

function build_sources {
  # Every other tracked file by content (index entries, so submodule commits too), uncommitted edits to them by
  # content, and the name of every untracked file among them (all, not just its folder: a new source in an untracked
  # folder must count). Untracked contents are not read: 320 MB of build outputs on a comma 4. Run in the checkout,
  # with pipefail.
  git ls-files -s -- . "${BUILD_IGNORED_PATHS[@]}" | sha256sum || return 1
  git status --porcelain=v1 --untracked-files=all -- . "${BUILD_IGNORED_PATHS[@]}" | sha256sum || return 1
  git diff HEAD --binary --no-ext-diff -- . "${BUILD_IGNORED_PATHS[@]}" | sha256sum || return 1
}

function build_inputs {
  # What decides what SCons builds (SConstruct and the SConscripts read nothing else): the sources it can read, the
  # OS image (compiler, system headers and libraries), bundled packages, the environment the build reads, and the
  # SCons state file, which every build or clean rewrites.
  (
    set -o pipefail
    cd "$DIR" || exit 1
    echo "build-v2"
    build_sources || exit 1
    cat /VERSION || exit 1
    uname -r || exit 1
    ls -A "$PYDEPS" || exit 1
    env | grep -E '^(PATH|PYTHONPATH|SCONS_CACHE_DIR|BUILD_USB_GPU_MODEL|BIG_INTO_SMALL|RELEASE|CERT|DEBUG|ENABLE_SPI|FINAL_PROVISIONING)=' | sort
    stat -c '%n %s %Y' .sconsign.dblite openpilot/common/params_pyx.so openpilot/system/loggerd/loggerd \
      openpilot/system/loggerd/encoderd openpilot/system/camerad/camerad 2>&1
  )
}

function stamp_matches {
  # stamp_matches <stamp file> <inputs function>
  local fp
  [ -f /AGNOS ] || return 1
  fp="$(fingerprint_of "$2")" || return 1
  [ -n "$fp" ] && [ "$(cat "$1" 2>/dev/null)" = "$fp" ]
}

function write_stamp {
  local fp
  [ -f /AGNOS ] || return 0
  fp="$(fingerprint_of "$2")" || { rm -f "$1"; return 0; }
  mkdir -p "$(dirname "$1")" && printf '%s' "$fp" > "$1.tmp" && mv -f "$1.tmp" "$1" || rm -f "$1" "$1.tmp"
}

function cleanup_stale_git_lfs_hooks {
  # Some deployed checkouts still contain hooks installed by git-lfs even
  # though the executable is no longer part of the device image. Those hooks
  # make an otherwise successful pull/checkout fail at the final hook step.
  command -v git-lfs >/dev/null 2>&1 && return

  local git_dir
  local hook
  local hook_path

  git_dir="$(git -C "$DIR" rev-parse --absolute-git-dir 2>/dev/null || true)"
  [ -n "$git_dir" ] || return

  for hook in post-checkout post-commit post-merge pre-push; do
    hook_path="$git_dir/hooks/$hook"
    # Delete only hooks generated by git-lfs. Preserve every unrelated local
    # hook, including similarly named custom hooks.
    if [ -f "$hook_path" ] && grep -q "command -v git-lfs" "$hook_path" && grep -q "git lfs $hook" "$hook_path"; then
      echo "Removing stale git-lfs hook: $hook"
      rm -f -- "$hook_path"
    fi
  done
}

function install_runtime_python_package {
  # uv-created Ubuntu environments may intentionally have no pip module. Use
  # the launcher's interpreter and pydeps target with either installer.
  if python3 -m pip --version > /dev/null 2>&1; then
    python3 -m pip install --disable-pip-version-check --no-input --timeout 15 --retries 2 \
      --target "$PYDEPS" --upgrade "$@"
  elif command -v uv > /dev/null 2>&1; then
    UV_HTTP_TIMEOUT=15 UV_HTTP_RETRIES=2 uv pip install --python "$(command -v python3)" --no-python-downloads \
      --target "$PYDEPS" --upgrade "$@"
  else
    echo "pip is missing; attempting to bootstrap it with ensurepip."
    if python3 -m ensurepip --upgrade && python3 -m pip --version > /dev/null 2>&1; then
      python3 -m pip install --disable-pip-version-check --no-input --timeout 15 --retries 2 \
        --target "$PYDEPS" --upgrade "$@"
    else
      echo "No Python package installer is available. Run tools/setup.sh to prepare the Ubuntu environment."
      return 1
    fi
  fi
}

function ensure_python_package {
  local import_name="$1"
  local package_name="$2"
  local required="${3:-0}"
  local install_dependencies="${4:-0}"
  local wheel_dir="$DIR/third_party/wheels"

  if python3 -c "import ${import_name}" > /dev/null 2>&1; then
    echo "${package_name} already installed."
    return 0
  fi

  echo "${package_name} installing from local wheel."
  if [ "$install_dependencies" = "1" ]; then
    install_runtime_python_package --no-index --find-links "$wheel_dir" "$package_name"
  else
    install_runtime_python_package --no-index --no-deps --find-links "$wheel_dir" "$package_name"
  fi
  if [ "$?" = "0" ] && \
     python3 -c "import ${import_name}" > /dev/null 2>&1; then
    echo "${package_name} installed."
    return 0
  fi

  # Bundled native wheels target AGNOS/aarch64. Desktop Ubuntu may need wheels
  # for another architecture or Python version; allow its installer to fetch
  # compatible packages and dependencies. Vehicle startup stays offline.
  if [ ! -f /TICI ] && [ ! -f /AGNOS ]; then
    echo "${package_name} local installation failed; trying the online package index."
    if install_runtime_python_package "$package_name" && \
       python3 -c "import ${import_name}" > /dev/null 2>&1; then
      echo "${package_name} installed."
      return 0
    fi
  fi

  # Keep the actual import error visible when installation could not repair it.
  python3 -c "import ${import_name}" >&2
  if [ "$required" = "1" ]; then
    echo "Required Python package ${package_name} is unavailable; not starting openpilot."
    return 1
  fi

  echo "Optional Python package ${package_name} is unavailable; continuing without it."
  CARROT_OPTIONAL_DEPENDENCY_MISSING=1
  return 0
}

function bootstrap_runtime_dependencies {
  if ! ensure_python_package serial pyserial 1 || \
     ! ensure_python_package msgpack msgpack 1 || \
     ! ensure_python_package aiohttp aiohttp 1 1 || \
     ! ensure_python_package "aiortc; import av; import pylibsrtp" "aiortc==1.14.0" 1 1 || \
     ! ensure_python_package psutil psutil 1 || \
     ! ensure_python_package crcmod crcmod-plus 1 || \
     ! ensure_python_package jsonrpc json-rpc 1 || \
     ! ensure_python_package qrcode qrcode 1; then
    return 1
  fi

  # Carrot imports external EGL images. Use its locked wheel before SCons and UI startup.
  if [ -f /AGNOS ] && [[ "$(< /VERSION)" == 20.8* ]]; then
    if ! ensure_python_package "importlib.metadata as md; assert md.version('comma-deps-raylib') == '6.0.0.1.post103'; import raylib" \
          "comma-deps-raylib==6.0.0.1.post103" 1; then
      return 1
    fi
  fi

  ensure_python_package brotli brotli 0
  ensure_python_package usb pyusb 0

  # Xiaoge lane/BSD inference uses a pinned, bundled OpenCV wheel. Keep NumPy
  # from AGNOS and install only into pydeps, never the read-only system venv.
  # Prepare it even when ShareData is off so the settings toggle works offline.
  ensure_python_package "cv2; assert cv2.__version__ == '4.13.0'; assert hasattr(cv2.dnn, 'readNetFromONNX')" \
    "opencv-python-headless==4.13.0.92" 0

  # AGNOS 19 follows current comma, which no longer includes the legacy Eigen
  # and libjpeg wrappers used by this branch's rednose and JPEG encoder. Keep
  # those native headers/libraries available from official offline wheels.
  if { [ -f /TICI ] || [ -f /AGNOS ]; } && \
     { ! ensure_python_package eigen eigen 1 || ! ensure_python_package libjpeg libjpeg 1; }; then
    return 1
  fi

  # MPC headers, templates, native libraries and CasADi now come from one wheel.
  if ! ensure_python_package "acados; from acados.acados_template import AcadosOcpSolver; from casadi import SX" \
      "comma-deps-acados==0.2.2.post103" 1; then
    return 1
  fi

  if ! ensure_python_package json11 "comma-deps-json11==20170411.0.post103" 1; then
    return 1
  fi

  # Development checkouts build C++ tests by default, matching SConstruct extras.
  if [ -f "$DIR/.gitattributes" ] && ! ensure_python_package catch2 "comma-deps-catch2==2.13.10.post96" 1; then
    return 1
  fi

  ensure_python_package shapely shapely 0
}

DEPENDENCY_STAMP="$CARROT_BOOT_CACHE/runtime_dependencies.sha256"

function bootstrap_runtime_dependencies_once {
  if stamp_matches "$DEPENDENCY_STAMP" runtime_dependencies_inputs; then
    echo "Python packages unchanged since their last full check; check skipped."
    return 0
  fi
  rm -f "$DEPENDENCY_STAMP"
  CARROT_OPTIONAL_DEPENDENCY_MISSING=0
  bootstrap_runtime_dependencies || return 1
  # An optional package that is still missing keeps being retried every boot, as before.
  [ "$CARROT_OPTIONAL_DEPENDENCY_MISSING" = "1" ] || write_stamp "$DEPENDENCY_STAMP" runtime_dependencies_inputs
}

function show_agnos_update_failure {
  local reason="$1"
  local message

  printf -v message 'AGNOS update paused.\n\n%s\n\nOpen the recovery address shown above (port 6999).\nLog: /data/agnos-updater-ui.log\n\nTap Reboot to try the updater again.' "$reason"
  printf '%s\n' "$message"
  python3 "$DIR/openpilot/system/ui/text.py" "$message" || true
}

# HLPilot boot logo (2026-12-21): AGNOS magic.py draws /usr/comma/bg.png from the read-only root before openpilot
# starts. Put ours there (same wordmark and place as the start screen) and keep comma's once in /data/hlpilot.
# An AGNOS update brings comma's back for one boot; the next start puts ours again. Never blocks startup.
# To get comma's back: touch /data/hlpilot/keep-comma-logo, then copy /data/hlpilot/bg.comma.png over it the same way.
function apply_hlpilot_boot_logo {
  local logo="${loading_logo:-$DIR/openpilot/selfdrive/assets/hlpilot_boot_bg.png}"
  bash "$DIR/openpilot/system/ui/loading/boot_logo.sh" "$logo" || echo "HLPilot boot logo unchanged"
}

# The updater UI and its failure screen import the hardware layer, which needs pyserial. A fresh install (setup URL or
# a clone over SSH) has an empty pydeps, and an OS image such as 19.8-carrot-bt1 has no pyserial of its own; the full
# package bootstrap only runs once the OS is current. The wheel is pure Python, so it also works straight from the
# checkout when it cannot be installed (no installer, or a pydeps this user cannot write).
function ensure_agnos_update_dependencies {
  local wheel

  ensure_python_package serial pyserial 1 && return 0
  for wheel in "$DIR"/third_party/wheels/pyserial-*.whl; do
    [ -f "$wheel" ] || continue
    export PYTHONPATH="$wheel${PYTHONPATH:+:$PYTHONPATH}"
    if python3 -c "import serial" > /dev/null 2>&1; then
      echo "pyserial used from its bundled wheel."
      return 0
    fi
  done
  return 1
}

function agnos_init {
  # TODO: move this to agnos
  sudo rm -f /data/etc/NetworkManager/system-connections/*.nmmeta
  # Cache repair runs under the common cache guard before any Params build.

  # Only a C3 that runs AGNOS 20.8, tries it, or has its packages left (scripts/c3_agnos20.py). It sets up the C3 pins
  # 20.8 leaves out. Until 20.8 is seen working, the slot is not marked good (exit 10, or the script failed) and the
  # 19.8 on the other slot is not touched.
  local c3_trial=0
  if tr -d '\000\r\n' 2>/dev/null < /sys/firmware/devicetree/base/model | grep -qiE '^(comma )?(tici|c3)$' && \
     { [ -f /data/hlpilot/agnos20-c3 ] || [ "$(< /VERSION)" = "20.8-carrot-bt1" ] || \
       [ -f /data/hlpilot/agnos20-c3.packages ]; }; then
    python3 "$DIR/scripts/c3_agnos20.py" boot
    c3_trial=$?
    if [ ! -f /data/hlpilot/agnos20-c3 ] || [ "$(< /VERSION)" = "19.8-carrot-bt1" ]; then
      c3_trial=0
    fi
  fi
  if [ "$c3_trial" = "11" ]; then
    until sudo reboot; do sleep 5; done
    while true; do sleep 1; done
  elif [ "$c3_trial" != "0" ]; then
    (
      exec 9>&-
      unset CARROT_BOOT_LOCK_FD
      exec python3 "$DIR/scripts/c3_agnos20.py" watch > /dev/null 2>&1 < /dev/null
    ) &
  else
    sudo abctl --set_success
  fi

  # TODO: do this without udev in AGNOS
  # udev does this, but sometimes we startup faster
  sudo chgrp gpu /dev/adsprpc-smd /dev/ion /dev/kgsl-3d0
  sudo chmod 660 /dev/adsprpc-smd /dev/ion /dev/kgsl-3d0

  export AGNOS_UPDATE_CONFIRMATION_FILE="${AGNOS_UPDATE_CONFIRMATION_FILE:-/data/agnos-update-confirmed}"

  # Check if AGNOS update is required
  if [ "$c3_trial" = "0" ] && [ "$(< /VERSION)" != "$AGNOS_VERSION" ]; then
    sudo mkdir -p /data/agnos-update-cache && sudo chown -R comma:comma /data/agnos-update-cache 2>/dev/null || true
    # Not fatal here: a verified slot can still be activated without the UI, whose log names a missing package.
    ensure_agnos_update_dependencies || true
    AGNOS_PY="$DIR/openpilot/system/hardware/tici/agnos.py"
    MANIFEST="$DIR/openpilot/system/hardware/tici/agnos.json"
    MODEL="$(tr -d '\000\r\n' 2>/dev/null < /sys/firmware/devicetree/base/model | tr '[:upper:]' '[:lower:]')"
    MODEL="${MODEL#comma }"
    if [ "$MODEL" = "c3" ] || [ "$MODEL" = "tici" ]; then
      MANIFEST="$DIR/openpilot/system/hardware/tici/agnos-tici.json"
    elif [[ ! "$MODEL" =~ ^(tizi|mici|c3x|c4)$ ]]; then
      show_agnos_update_failure "Unknown device model. Cannot select an AGNOS image."
      return 1
    fi
    echo "AGNOS_PY=${AGNOS_PY}"
    echo "MANIFEST=${MANIFEST}"
    echo "MODEL=${MODEL}"

    # A completed inactive slot only needs activation and a reboot. Check this
    # before any network or standalone-UI dependency work.
    if python3 "$AGNOS_PY" --verify "$MANIFEST"; then
      echo "Verified AGNOS update activated; rebooting."
      if sudo reboot; then
        while true; do sleep 1; done
      fi
      show_agnos_update_failure "The updated slot is ready, but the reboot command failed."
      return 1
    fi

    if python3 -c "import jeepney" > /dev/null 2>&1; then
      echo "jeepney already installed."
    else
      echo "Installing the AGNOS updater UI dependency."
      if ! python3 -m pip install --target "$PYDEPS" --upgrade --timeout 15 --retries 2 jeepney; then
        show_agnos_update_failure "The updater UI dependency could not be installed. Check the network, then retry."
        return 1
      fi
    fi

    local AGNOS_UI_LOG="/data/agnos-updater-ui.log"
    local ui_result
    : > "$AGNOS_UI_LOG"
    for attempt in 1 2 3; do
      echo "Starting AGNOS updater UI (${attempt}/3)." | tee -a "$AGNOS_UI_LOG"
      python3 "$DIR/openpilot/system/ui/updater.py" "$AGNOS_PY" "$MANIFEST" 2>&1 | tee -a "$AGNOS_UI_LOG"
      ui_result=${PIPESTATUS[0]}
      echo "AGNOS updater UI exited with status ${ui_result}." | tee -a "$AGNOS_UI_LOG"
      sleep 2
    done

    show_agnos_update_failure "The automatic updater stopped three times. Check the updater log for the failure."
    return 1
  else
    rm -f "$AGNOS_UPDATE_CONFIRMATION_FILE"
    apply_hlpilot_boot_logo || true
  fi
}

function start_carrot_recovery {
  local recovery_script="$DIR/openpilot/selfdrive/carrot/recovery/server.py"
  local py_bin

  [ -f "$recovery_script" ] || return
  py_bin="$(command -v python3 || command -v python || true)"
  [ -n "$py_bin" ] || return

  if command -v pgrep >/dev/null 2>&1 && pgrep -f "openpilot/selfdrive/carrot/recovery/server.py" >/dev/null 2>&1; then
    return
  fi

  echo "Starting carrot recovery server on 6999."
  (cd "$DIR" && "$py_bin" "$recovery_script" --port 6999 >> /tmp/carrot_recovery.log 2>&1 &)
}

function start_carrot_web {
  [ "$CARROT_WEB_EXTERNAL" = "1" ] || return

  local watchdog_script="$DIR/scripts/carrot_web_watchdog.sh"
  local pid_file="${CARROT_WEB_PID_FILE:-/tmp/carrot_web_watchdog.pid}"
  local py_bin

  [ -f "$watchdog_script" ] || return

  # The watchdog survives tmux/openpilot restarts. The pid file can be lost or
  # replaced while that old process is still alive, so also check the process
  # table before starting another watchdog.
  if command -v pgrep >/dev/null 2>&1 && pgrep -f '[c]arrot_web_watchdog[.]sh' >/dev/null 2>&1; then
    return
  fi

  if [ -f "$pid_file" ]; then
    local old_pid
    old_pid="$(cat "$pid_file" 2>/dev/null || true)"
    if [ -n "$old_pid" ] && kill -0 "$old_pid" >/dev/null 2>&1; then
      return
    fi
  fi

  py_bin="$(command -v python3 || command -v python || true)"
  [ -n "$py_bin" ] || return

  echo "Starting external carrot web server on 7000."
  if command -v setsid >/dev/null 2>&1; then
    setsid bash "$watchdog_script" "$DIR" "$py_bin" >> /tmp/carrot_server.log 2>&1 &
  else
    bash "$watchdog_script" "$DIR" "$py_bin" >> /tmp/carrot_server.log 2>&1 &
  fi
}

function start_carrot_remote {
  # Remote access connector (docs/carrot_remote_access_20261129.md). The watchdog idles until remote access is
  # turned on in Carrot web; it runs outside manager like the Carrot web watchdog.
  [ "$CARROT_WEB_EXTERNAL" = "1" ] || return
  local watchdog_script="$DIR/scripts/carrot_remote_watchdog.sh"
  [ -f "$watchdog_script" ] || return
  if command -v pgrep >/dev/null 2>&1 && pgrep -f '[c]arrot_remote_watchdog[.]sh' >/dev/null 2>&1; then
    return
  fi
  if command -v setsid >/dev/null 2>&1; then
    setsid bash "$watchdog_script" >> /tmp/carrot_remote.log 2>&1 &
  else
    bash "$watchdog_script" >> /tmp/carrot_remote.log 2>&1 &
  fi
}

function big_model_artifact_ready {
  python3 -c 'from openpilot.selfdrive.modeld.helpers import active_usbgpu_compiled_path; raise SystemExit(0 if active_usbgpu_compiled_path() is not None else 1)' 2>/dev/null
}

function invalidate_modeld_build_if_needed {
  local stamp_path="$DIR/openpilot/selfdrive/modeld/models/.build_stamp"
  local big_stamp_path="$DIR/openpilot/selfdrive/modeld/models/.big_model_build_stamp"
  local tg_devices_path="$DIR/openpilot/selfdrive/modeld/models/tg_input_devices.json"
  local driving_pkl_path="$DIR/openpilot/selfdrive/modeld/models/driving_tinygrad.pkl"
  local old_stamp
  local old_big_stamp

  MODEL_BUILD_STAMP_VALUE="$(git rev-parse HEAD:openpilot/selfdrive/modeld HEAD:tinygrad_repo HEAD:openpilot/common/file_chunker.py 2>/dev/null | tr '\n' ':')"
  if [ -z "$MODEL_BUILD_STAMP_VALUE" ]; then
    MODEL_BUILD_STAMP_VALUE="$(git rev-parse HEAD 2>/dev/null || true)"
  fi

  old_stamp="$(cat "$stamp_path" 2>/dev/null || true)"
  if [ "$MODEL_BUILD_STAMP_VALUE" != "$old_stamp" ] || [ ! -f "$tg_devices_path" ] || { [ ! -f "$driving_pkl_path" ] && [ ! -f "$driving_pkl_path.chunkmanifest" ]; }; then
    echo "Model/tinygrad inputs changed or artifacts are missing; revalidating with SCons."
    # Keep generated artifacts. SCons tracks the compiler, tinygrad and model
    # dependencies and will rebuild only stale targets. Deleting everything
    # here caused unrelated modeld changes to trigger long full recompiles.
    FORCE_REBUILD=1
  fi

  if [ -n "$BIG_MODEL_SHA" ]; then
    old_big_stamp="$(cat "$big_stamp_path" 2>/dev/null || true)"
    if [ "$BIG_MODEL_SHA" != "$old_big_stamp" ] || ! big_model_artifact_ready; then
      echo "USB eGPU big model changed or needs compilation."
      FORCE_REBUILD=1
    fi
  fi
}

function prepare_big_model_if_needed {
  BIG_MODEL_SHA=""
  unset CARROT_BIG_MODEL_STARTUP_FAILED

  # With an attached eGPU, install this checkout's selection before building or
  # starting modeld. Offline delivery retries here instead of running an old model.
  if ! python3 -c 'from openpilot.selfdrive.modeld.helpers import usbgpu_present; raise SystemExit(0 if usbgpu_present() else 1)' 2>/dev/null; then
    return
  fi

  if ! HL_BOOT_PIPE="${welcome_pipe:-}" flock /tmp/big_model_update.lock python3 -m openpilot.selfdrive.modeld.big_model --prepare-for-startup --retry-network; then
    echo "Selected eGPU model preparation failed; using the internal model this boot."
    export CARROT_BIG_MODEL_STARTUP_FAILED=1
    return
  fi
  BIG_MODEL_SHA="$(python3 -m openpilot.selfdrive.modeld.big_model --active-sha 2>/dev/null || true)"

  # Do not reject compilation from a one-shot 12V check here. During ignition
  # startup the USB bridge can enumerate before switched GPU power and PCIe are
  # ready. Mark the missing target stale and let build_usbgpu_model perform its
  # retrying readiness check while the build screen remains visible.
}

function start_big_model_update {
  local log_path="/tmp/big_model_update.log"
  local lock_path="/tmp/big_model_update.lock"

  if command -v pgrep >/dev/null 2>&1 && pgrep -f '[o]penpilot.selfdrive.modeld.big_model --ensure-if-egpu' >/dev/null 2>&1; then
    return
  fi

  echo "Checking optional eGPU model in background (log: ${log_path})."
  if command -v flock >/dev/null 2>&1; then
    (
      exec 9>"$lock_path"
      flock -n 9 || exit 0
      if command -v ionice >/dev/null 2>&1; then
        PYTHONUNBUFFERED=1 ionice -c 3 nice -n 10 python3 -m openpilot.selfdrive.modeld.big_model --ensure-if-egpu --network-wait-seconds 60 --retry-network
      else
        PYTHONUNBUFFERED=1 nice -n 10 python3 -m openpilot.selfdrive.modeld.big_model --ensure-if-egpu --network-wait-seconds 60 --retry-network
      fi
    ) >> "$log_path" 2>&1 &
  else
    if command -v ionice >/dev/null 2>&1; then
      PYTHONUNBUFFERED=1 ionice -c 3 nice -n 10 python3 -m openpilot.selfdrive.modeld.big_model --ensure-if-egpu --network-wait-seconds 60 --retry-network >> "$log_path" 2>&1 &
    else
      PYTHONUNBUFFERED=1 nice -n 10 python3 -m openpilot.selfdrive.modeld.big_model --ensure-if-egpu --network-wait-seconds 60 --retry-network >> "$log_path" 2>&1 &
    fi
  fi
}

function invalidate_native_build_if_needed {
  local missing=0
  local path

  for path in "$DIR/openpilot/system/loggerd/loggerd" "$DIR/openpilot/system/loggerd/encoderd" "$DIR/openpilot/system/camerad/camerad"; do
    if [ ! -x "$path" ]; then
      echo "Missing native binary: $path"
      missing=1
    fi
  done

  if [ "$missing" = "1" ]; then
    FORCE_REBUILD=1
  fi

  # A prebuilt checkout can retain params_pyx.so from before new keys were
  # added. Check the loaded registry, not just the presence of native binaries.
  if ! python3 "$DIR/openpilot/system/manager/params_check.py"; then
    FORCE_REBUILD=1
  fi
}

# Clear incremental state and cache together to avoid reusing corrupt outputs.
# Cleanup success only permits the next build; it does not prove build success.
# Concurrency protection is provided separately by the common cache guard.
BUILD_STATE_RESET=0

SCONS_CACHE="${SCONS_CACHE_DIR:-/tmp/scons_cache}"
if [ -z "${SCONS_CACHE_DIR:-}" ] && [ -f /TICI ]; then
  SCONS_CACHE="/data/scons_cache"
fi
export SCONS_CACHE_DIR="$SCONS_CACHE"
SCONS_CACHE_GUARD="${SCONS_CACHE}.build.lock"

# Run "$@" holding the SCons cache guard, the flock SConstruct holds for a whole
# build (also taken by build.py's cache pruning and ensure_params_build.sh).
# Exits 75 without running anything if a build is using the cache. The guard
# is opened read-only and is never removed or replaced.
function with_cache_guard {
  (
    if [ -L "$SCONS_CACHE_GUARD" ]; then
      echo "SCons cache guard must not be a symlink; no cleanup performed" >&2
      exit 1
    fi
    if ! { [ -e "$SCONS_CACHE_GUARD" ] || : >> "$SCONS_CACHE_GUARD"; } || [ ! -f "$SCONS_CACHE_GUARD" ] ||
       ! exec 8<"$SCONS_CACHE_GUARD"; then
      echo "Cannot open SCons cache guard; no cleanup performed" >&2
      exit 1
    fi
    if ! flock -n 8; then
      echo "SCons cache is in use; no cleanup performed" >&2
      exit 75
    fi
    "$@"
  )
}

function remove_build_state {
  local target
  # The cache is disposable. One created by another user (e.g. `sudo scons`)
  # cannot be removed as this user, so fall back to sudo before giving up.
  if ! rm -rf "$DIR/.sconsign.dblite" "$DIR/prebuilt" "$SCONS_CACHE"; then
    sudo -n rm -rf "$DIR/.sconsign.dblite" "$DIR/prebuilt" "$SCONS_CACHE"
  fi
  for target in "$DIR/.sconsign.dblite" "$SCONS_CACHE" "$DIR/prebuilt"; do
    if [ -e "$target" ] || [ -L "$target" ]; then
      echo "Build state cleanup incomplete: $target remains" >&2
      return 1
    fi
  done
}

function reset_build_state {
  with_cache_guard remove_build_state || return 1
  BUILD_STATE_RESET=1
  FORCE_REBUILD=1
}

# Both a stale config.lock and an inaccessible cache can cause SConsLockFailure.
# All cache users must follow the same guard protocol. Once this guard is held,
# no cooperating build is using the cache: remove a leftover config.lock
# or discard an unusable cache. Builds that bypass the guard are not protected.
function repair_scons_cache {
  if [ ! -L "$SCONS_CACHE" ] && [ -e "$SCONS_CACHE/config.lock" ] && ! rm -f "$SCONS_CACHE/config.lock"; then
    sudo -n rm -f "$SCONS_CACHE/config.lock"
  fi
  [ -e "$SCONS_CACHE" ] || [ -L "$SCONS_CACHE" ] || return 0
  if [ -L "$SCONS_CACHE" ] || [ ! -d "$SCONS_CACHE" ] || [ ! -O "$SCONS_CACHE" ] || [ ! -w "$SCONS_CACHE" ] ||
     [ ! -x "$SCONS_CACHE" ] || [ -e "$SCONS_CACHE/config.lock" ] ||
     [ -n "$(find "$SCONS_CACHE" -maxdepth 2 ! -user "$(id -un)" -print -quit 2>/dev/null)" ]; then
    echo "SCons cache is not usable by $(id -un); removing $SCONS_CACHE"
    if ! rm -rf "$SCONS_CACHE" 2>/dev/null; then
      sudo -n rm -rf "$SCONS_CACHE"
    fi
    if [ -e "$SCONS_CACHE" ] || [ -L "$SCONS_CACHE" ]; then
      echo "Cannot remove unusable SCons cache: $SCONS_CACHE" >&2
      return 1
    fi
  fi
}

function heal_scons_cache {
  local rc=0
  with_cache_guard repair_scons_cache || rc=$?
  if [ "$rc" = 75 ]; then
    # A cooperating build holds the guard; leave its cache unchanged.
    echo "SCons cache is in use; repair skipped"
    return 0
  fi
  return "$rc"
}

# Persist rebuild requests outside the repository so repository cleanup cannot
# remove them. Request creation must not require a working build environment.
REBUILD_REQUEST="/data/rebuild_all.request"
REBUILD_LOG="/data/rebuild_all.last.log"

function consume_rebuild_request {
  [ -f "$REBUILD_REQUEST" ] || return 0
  # Keep the request if cleanup fails or is interrupted. This function never
  # reboots; successful cleanup consumes it before compilation starts.
  echo "Rebuild All requested: clearing build outputs, build state and cache"
  {
    date
    # Best effort: removes generated outputs. It must not gate the reset below,
    # because the environment it needs may be exactly what is broken.
    if ! (cd "$DIR" && timeout 600 scons -c); then
      echo "scons -c failed; continuing with state/cache reset"
    fi
    if ! reset_build_state; then
      echo "state/cache reset failed; request retained"
      return 1
    fi
    if ! rm -f "$REBUILD_REQUEST" || [ -e "$REBUILD_REQUEST" ] || [ -L "$REBUILD_REQUEST" ]; then
      echo "Cannot consume rebuild request; cleanup will need to be retried"
      return 1
    fi
    echo "state/cache reset done (full build still pending)"
  } > "$REBUILD_LOG" 2>&1
}

function start_manager {
  # A warm start or a long build can leave the launcher on an isolated CPU.
  # Set the manager's initial mask before Python creates threads or forks:
  # ordinary services share CPUs 0-5; camera/model/control keep their explicit
  # affinity overrides. The compiler can still use all eight CPUs separately.
  if [ -f /AGNOS ]; then
    taskset -c 0-5 ./manager.py
  else
    ./manager.py
  fi
}

function run_startup_command {
  "$@" 2>&1 | python3 -m openpilot.common.startup_recovery --capture-log /tmp/carrot_startup_failure.log
  return "${PIPESTATUS[0]}"
}

function end_loading_screen {
  # The launcher owns a per-boot FIFO. The only reader is our loading window.
  local pid="${welcome_pid:-}" dir="${welcome_dir:-}" owns=0
  if [[ "$dir" == /tmp/hl-boot-???????? && -p "$dir/input" ]]; then
    if [[ "$pid" =~ ^[1-9][0-9]*$ && /proc/$pid/fd/0 -ef "$dir/input" ]]; then
      owns=1
    fi
    # Never wait for animation in the launcher. The child finishes one sweep and
    # retires before another display can paint. Failure always closes it immediately.
    if (( owns )) && [[ "${1:-}" == success ]] && : > "$dir/finish"; then
      printf 'build complete pid=%s\n' "$pid" >> /tmp/hlpilot-welcome.log
      return 0
    fi
    unlink "$dir/finish" 2>/dev/null || true
    unlink "$dir/input" 2>/dev/null || true
    if (( owns )); then
      # Only signal our own child. PPid is a separate field in status.
      local key value rest ppid=""
      if [ -r "/proc/$pid/status" ]; then
        while read -r key value rest; do
          if [ "$key" = "PPid:" ]; then ppid="$value"; break; fi
        done 2>/dev/null < "/proc/$pid/status"
      fi
      if [ "$ppid" = "$BASHPID" ]; then
        kill -KILL "$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
      fi
    fi
    rmdir "$dir" 2>/dev/null || true
    printf 'display handoff pid=%s owner=%s\n' "$pid" "$owns" >> /tmp/hlpilot-welcome.log
  fi
  welcome_pid=""
  welcome_dir=""
}

function show_startup_failure {
  end_loading_screen
  local reason="$1"
  # No build/manager can still hold the checkout when the update button runs.
  flock -u 9
  exec 9>&-
  unset CARROT_BOOT_LOCK_FD
  export CARROT_STARTUP_RECOVERY=1
  start_carrot_recovery
  while true; do
    python3 "$DIR/openpilot/system/ui/startup_recovery.py" --reason "$reason" --log /tmp/carrot_startup_failure.log
    echo "Recovery display stopped; checking for a fix without graphics. Web recovery remains on port 6999."
    python3 -m openpilot.common.startup_recovery --repo "$DIR"
    sleep 30
  done
}

function dim_cluster_hud_early {
  # The TURZX HUD shows its own boot logo from power-up until a host command sets its brightness, and cluster_autorun
  # sends one only once manager is up (~50 s into boot). Turn it off now, in the background, without holding up boot
  # or inheriting the repository lock (cluster_boot_dim.py).
  [ -f /AGNOS ] || return 0
  [ -f "$DIR/openpilot/selfdrive/carrot/cluster_boot_dim.py" ] || return 0
  ( cd "$DIR" && PYTHONPATH="$DIR/pydeps:$DIR" exec timeout 30 python3 -m openpilot.selfdrive.carrot.cluster_boot_dim ) \
    > /tmp/cluster_boot_dim.log 2>&1 < /dev/null &
}

function launch {
  boot_mark "launch"
  dim_cluster_hud_early
  # Protect the checkout throughout bootstrap, SCons and manager initialization.
  # The manager releases this inherited flock after init; background web/recovery
  # servers must not inherit it. Never delete the lock file itself.
  export CARROT_REPO_LOCK_PATH="${CARROT_REPO_LOCK_PATH:-/tmp/carrot_repo_update.lock}"
  exec 9>"$CARROT_REPO_LOCK_PATH"
  if ! flock -w 300 9; then
    echo "Another repository operation is still running; launch deferred."
    exec 9>&-
    start_carrot_recovery
    while true; do sleep 1; done
  fi
  export CARROT_BOOT_LOCK_FD=9
  # The launcher owns startup failure display, including Python import errors.
  export CARROT_STARTUP_RECOVERY=1
  cleanup_stale_git_lfs_hooks

  # Check to see if there's a valid overlay-based update available. Conditions
  # are as follows:
  #
  # 1. The DIR init file has to exist, with a newer modtime than anything in
  #    the DIR Git repo. This checks for local development work or the user
  #    switching branches/forks, which should not be overwritten.
  # 2. The FINALIZED consistent file has to exist, indicating there's an update
  #    that completed successfully and synced to disk.

  if [ -f "${DIR}/.overlay_init" ]; then
    find ${DIR}/.git -newer ${DIR}/.overlay_init | grep -q '.' 2> /dev/null
    if [ $? -eq 0 ]; then
      echo "${DIR} has been modified, skipping overlay update installation"
    else
      if [ -f "${STAGING_ROOT}/finalized/.overlay_consistent" ]; then
        if [ ! -d /data/safe_staging/old_openpilot ]; then
          echo "Valid overlay update found, installing"
          LAUNCHER_LOCATION="${BASH_SOURCE[0]}"

          mv $DIR /data/safe_staging/old_openpilot
          mv "${STAGING_ROOT}/finalized" $DIR
          cd $DIR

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
  ln -sfn $(pwd) /data/pythonpath
  PYDEPS="$DIR/pydeps"
  mkdir -p "$PYDEPS"
  export PYTHONPATH="$PYDEPS:$PWD${PYTHONPATH:+:$PYTHONPATH}"

  # Keep recovery access available even when an OS update or source build fails.
  if [ ! -f /data/params/d/GithubSshKeys ]; then
    echo -n openpilot > /data/params/d/GithubUsername
    cat /usr/comma/setup_keys > /data/params/d/GithubSshKeys
  fi
  if [ "$(cat /data/params/d/SshEnabled 2>/dev/null)" != "1" ]; then
    echo -n 1 > /data/params/d/SshEnabled
  fi
  (
    exec 9>&-
    unset CARROT_BOOT_LOCK_FD
    start_carrot_recovery
  )

  # Read only validated, bundled art. Params isn't built yet.
  local loading_logo=""
  if [ -f /AGNOS ]; then
    if [ -f /data/hlpilot/loading/v3/config ]; then
      loading_logo="$(python3 -B "$DIR/openpilot/system/ui/loading/options.py")" || loading_logo=""
    fi
    if ! agnos_init; then
      flock -u 9
      while true; do sleep 1; done
    fi
    # Offline wall-clock floor after any OS update, before dependency/bootstrap
    # or Params SCons work. GPS timed starts only after the main build.
    if ! run_startup_command python3 "$DIR/openpilot/common/build_time.py"; then
      show_startup_failure "System clock correction failed before build"
    fi
  fi

  # AGNOS must be current before installing its matching offline wheels. SCons
  # imports native dependency modules while building Params, so bootstrap them
  # before the first SCons invocation.
  boot_mark "dependencies"
  if ! run_startup_command bootstrap_runtime_dependencies_once; then
    show_startup_failure "Runtime dependency installation failed"
  fi

  # A Rebuild All request and an unusable SCons cache must be handled before the
  # Params build, which shares /data/scons_cache; otherwise a failure there would
  # keep them pending.
  if ! heal_scons_cache; then
    show_startup_failure "SCons cache is unusable and could not be removed: /data/scons_cache"
    return 1
  fi
  if ! consume_rebuild_request; then
    show_startup_failure "Rebuild All cleanup failed; see /data/rebuild_all.last.log"
    return 1
  fi

  # Build Params before any long-running carrot service imports it.
  boot_mark "params build"
  local welcome_pid="" welcome_dir=""
  if [ -n "$loading_logo" ] && \
     welcome_dir="$(mktemp -d /tmp/hl-boot-XXXXXXXX)" && mkfifo -m 600 "$welcome_dir/input"; then
    local welcome_pipe="$welcome_dir/input"
    python3 -B "$DIR/openpilot/system/ui/spinner.py" --loading-boot "$welcome_dir" 9>&- 0<>"$welcome_pipe" >/tmp/hlpilot-welcome.log 2>&1 &
    welcome_pid=$!
  fi
  if ! run_startup_command bash "$DIR/scripts/ensure_params_build.sh"; then
    echo "Params registry build failed, not starting openpilot."
    show_startup_failure "Params registry build failed"
  fi

  # Accept the eGPU model chosen on the carrot web once per real boot (carrot-wip does the same), before the web server
  # and delivery/modeld import big_model: its default manifest is read at import, so a web server started first kept
  # the catalog default for the whole boot and showed the chosen, installed model as not compiled (Codex review
  # 2026-12-02). A failure keeps the default (N16) instead of stopping openpilot from starting.
  flock /tmp/big_model_selection.lock python3 -m openpilot.common.big_model_catalog \
    || echo "eGPU model selection could not be frozen for this boot; the catalog default is used"

  # Export in the parent so manager also knows the external watchdog owns the
  # web server. An export inside the subshell never reaches manager and causes
  # a second carrot_server to crash repeatedly on the occupied port 7000.
  export CARROT_WEB_EXTERNAL="${CARROT_WEB_EXTERNAL:-1}"
  (
    exec 9>&-
    unset CARROT_BOOT_LOCK_FD
    start_carrot_web
    start_carrot_remote
  )


  FORCE_REBUILD=0
  # A reset before the Params build must still force the full build below.
  [ "$BUILD_STATE_RESET" = "1" ] && FORCE_REBUILD=1
  prepare_big_model_if_needed
  invalidate_modeld_build_if_needed
  invalidate_native_build_if_needed


  rm -f openpilot/selfdrive/pandad/*.so
  # write tmux scrollback to a file
  tmux capture-pane -pq -S-1500 > /tmp/launch_log

  # start manager
  cd openpilot/system/manager
  BUILD_STAMP="$SCONS_CACHE/carrot_build_inputs.sha256"
  boot_mark "build"
  if [ "$FORCE_REBUILD" != "1" ] && [ ! -f $DIR/prebuilt ] && [ -z "$BIG_MODEL_SHA" ] && \
     stamp_matches "$BUILD_STAMP" build_inputs; then
    # The eGPU model step of build.py is never skipped: with an eGPU attached BIG_MODEL_SHA is set.
    echo "Sources, OS and build outputs unchanged since the last successful build; SCons skipped."
  elif [ "$FORCE_REBUILD" = "1" ] || [ ! -f $DIR/prebuilt ]; then
    rm -f "$BUILD_STAMP"
    if ! HL_BOOT_PIPE="${welcome_pipe:-}" run_startup_command ./build.py; then
      echo "openpilot build failed, not starting manager."
      show_startup_failure "openpilot build failed"
    fi
    if [ "$FORCE_REBUILD" = "1" ]; then
      mkdir -p "$DIR/openpilot/selfdrive/modeld/models"
      echo -n "$MODEL_BUILD_STAMP_VALUE" > "$DIR/openpilot/selfdrive/modeld/models/.build_stamp"
      if [ -n "$BIG_MODEL_SHA" ] && big_model_artifact_ready; then
        echo -n "$BIG_MODEL_SHA" > "$DIR/openpilot/selfdrive/modeld/models/.big_model_build_stamp"
      fi
    fi
    # Last: the model stamps above are untracked files the build stamp counts.
    write_stamp "$BUILD_STAMP" build_inputs
  fi
  # Never start driving services if a rebuild left the Params registry stale.
  if ! run_startup_command python3 "$DIR/openpilot/system/manager/params_check.py"; then
    echo "Native Params still do not match this checkout; not starting manager."
    show_startup_failure "Native Params do not match this checkout"
  fi
  end_loading_screen success
  start_big_model_update
  boot_mark "manager"
  if ! run_startup_command start_manager; then
    show_startup_failure "Manager failed to start"
  fi
  # Also release if manager failed before reaching main()/initialization.
  flock -u 9
  exec 9>&-

  # if broken, keep on screen error
  while true; do sleep 1; done
}

launch
