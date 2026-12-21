#!/usr/bin/env bash
# Host-level setup for SocialTech Jetsons (AGX Orin / Orin NX / Orin Nano, JetPack 7.2.1).
# Covers what cannot live in the Docker image: kernel modules, udev, systemd units,
# networking, power, remote access. Idempotent: re-running on a configured host changes nothing.
#
#   sudo ./setup_host.sh [robot.conf]           apply, then verify
#   sudo ./setup_host.sh --check [robot.conf]   verify only; exit 1 if anything is missing
#
# Re-run after an L4T/kernel update: gs_usb is rebuilt for the new kernel.
# Interactive steps (hotspot password, Tailscale login, power-mode reboot) only run with a TTY;
# without one they are skipped with instructions.
set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
MODE=apply
if [[ ${1:-} == --check ]]; then MODE=check; shift; fi
CONF=${1:-$HERE/robot.conf}

CAN_IFACE=can_tracer   # gs_usb adapter is renamed to this on every board
CAN_BITRATE=500000     # Tracer base
NVME_DEV=/dev/nvme0n1  # root disk on every board; the heartbeat reads its first 128 KiB (GPT area)
KVER=$(uname -r)
TARGET_USER=${SUDO_USER:-jetson}
OPS_VENV=$(getent passwd "$TARGET_USER" | cut -d: -f6)/venv-ops   # where ops/record_bag.sh looks for it

log()  { printf '\e[1;34m==>\e[0m %s\n' "$*"; }
warn() { printf '\e[1;33m!!\e[0m  %s\n' "$*" >&2; }
die()  { printf '\e[1;31mxx\e[0m  %s\n' "$*" >&2; exit 1; }

[[ $EUID -eq 0 ]] || die "run as root: sudo $0"
[[ -f $CONF ]] || die "missing $CONF (cp $HERE/robot.conf.example $HERE/robot.conf)"
# shellcheck source-path=SCRIPTDIR source=robot.conf.example
source "$CONF"
# Defaults, so an older robot.conf missing newer keys still works (set -u would abort cryptically).
: "${LIVOX_IFACE=}" "${LIVOX_HOST_IP=192.168.1.50}" "${HOTSPOT_SSID=}" "${JOYSTICK_SERIAL=}"
: "${JETSON_CLOCKS=0}" "${TAILSCALE=0}" "${NVME_HEARTBEAT=1}" "${TABLET=0}" "${TABLET_PIN=1234}"
[[ -n ${ROBOT_HOSTNAME:-} ]] || die "ROBOT_HOSTNAME missing in $CONF"

# Validate config: values end up in hostnames, udev rules and nmcli calls.
[[ $ROBOT_HOSTNAME =~ ^[a-z0-9]([a-z0-9-]{0,61}[a-z0-9])?$ ]] || die "bad ROBOT_HOSTNAME: $ROBOT_HOSTNAME"
[[ -z $LIVOX_IFACE || $LIVOX_HOST_IP =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ]] || die "bad LIVOX_HOST_IP: $LIVOX_HOST_IP"
[[ $JOYSTICK_SERIAL =~ ^[A-Za-z0-9_-]*$ ]] || die "bad JOYSTICK_SERIAL: $JOYSTICK_SERIAL"
[[ ${#HOTSPOT_SSID} -le 32 ]] || die "HOTSPOT_SSID longer than 32 chars"
[[ $TABLET_PIN =~ ^[0-9]{4}$ ]] || die "bad TABLET_PIN (4 digits): $TABLET_PIN"

# ── helpers ────────────────────────────────────────────────────────────────

# put PATH [MODE] < content: install only if content differs. Returns 0 if written, 1 if unchanged.
put() {
  local path=$1 mode=${2:-644} tmp
  tmp=$(mktemp)
  cat >"$tmp"
  if [[ -f $path ]] && cmp -s "$tmp" "$path"; then rm -f "$tmp"; return 1; fi
  install -D -m "$mode" "$tmp" "$path"
  rm -f "$tmp"
  log "wrote $path"
}

pkg_installed() { dpkg-query -W -f='${Status}' "$1" 2>/dev/null | grep -q 'install ok installed'; }
in_group()      { id -nG "$TARGET_USER" | grep -qw "$1"; }
nm_con_exists() { nmcli -t -f NAME connection show | grep -qx "$1"; }
power_mode()    { nvpmodel -q | tail -n1; }
# Canonical JSON of a file (key order/whitespace ignored); empty if missing or invalid.
json_norm()     { python3 -c 'import json,sys; print(json.dumps(json.load(open(sys.argv[1])), sort_keys=True))' "$1" 2>/dev/null || true; }

# MAXN id differs per board; prefer MAXN_SUPER (Orin Nano/NX Super) when present.
maxn_id() {
  local id
  id=$(sed -n 's/^< POWER_MODEL ID=\([0-9]*\) NAME=MAXN_SUPER >.*/\1/p' /etc/nvpmodel.conf)
  [[ -n $id ]] || id=$(sed -n 's/^< POWER_MODEL ID=\([0-9]*\) NAME=MAXN >.*/\1/p' /etc/nvpmodel.conf)
  echo "$id"
}

# First onboard NIC of a type, skipping USB gadget, bridges and containers.
first_iface() {
  nmcli -t -f DEVICE,TYPE device | awk -F: -v t="$1" \
    '$2==t && $1 !~ /^(usb|l4tbr|docker|veth|br-|p2p-)/ {print $1; exit}'
}

# ── steps ──────────────────────────────────────────────────────────────────

step_packages() {
  local want=(can-utils systemd-zram-generator python3-venv) missing=() p
  if [[ $NVME_HEARTBEAT == 1 ]]; then want+=(gcc libc6-dev); fi   # the heartbeat is built here, like gs_usb
  if [[ $TAILSCALE == 1 ]]; then
    want+=(tailscale)
    if [[ ! -f /etc/apt/sources.list.d/tailscale.list ]]; then
      curl -fsSL https://pkgs.tailscale.com/stable/ubuntu/noble.noarmor.gpg \
        -o /usr/share/keyrings/tailscale-archive-keyring.gpg
      curl -fsSL https://pkgs.tailscale.com/stable/ubuntu/noble.tailscale-keyring.list \
        -o /etc/apt/sources.list.d/tailscale.list
    fi
  fi
  for p in "${want[@]}"; do pkg_installed "$p" || missing+=("$p"); done
  if ((${#missing[@]})); then
    log "installing ${missing[*]}"
    apt-get update -q
    DEBIAN_FRONTEND=noninteractive apt-get install -y -q "${missing[@]}"
  fi
}

step_hostname() {
  if [[ $(hostname) != "$ROBOT_HOSTNAME" ]]; then
    hostnamectl set-hostname "$ROBOT_HOSTNAME"
    log "hostname -> $ROBOT_HOSTNAME"
  fi
  if grep -q '^127\.0\.1\.1' /etc/hosts; then
    sed -i "s/^127\.0\.1\.1.*/127.0.1.1\t$ROBOT_HOSTNAME/" /etc/hosts
  else
    printf '127.0.1.1\t%s\n' "$ROBOT_HOSTNAME" >>/etc/hosts
  fi
}

step_docker() {
  local cfg=/etc/docker/daemon.json before after g
  command -v docker >/dev/null || die "docker missing (install JetPack's Docker component)"
  command -v nvidia-ctk >/dev/null || die "nvidia-ctk missing (install nvidia-container-toolkit)"
  before=$(json_norm "$cfg")
  # Official tool: merges the nvidia runtime into daemon.json (creating it if absent) and sets it
  # as default. It may reformat the file, so compare content, not bytes: a needless docker restart
  # would kill the running robot stack.
  nvidia-ctk runtime configure --runtime=docker --set-as-default --config="$cfg" >/dev/null 2>&1
  after=$(json_norm "$cfg")
  if [[ $before != "$after" ]]; then log "docker default runtime -> nvidia"; systemctl restart docker; fi
  systemctl enable --quiet docker   # containers with restart: unless-stopped come back at boot
  for g in docker dialout; do
    if ! in_group "$g"; then usermod -aG "$g" "$TARGET_USER"; log "$TARGET_USER added to $g (re-login)"; fi
  done
}

step_zram() {
  if put /etc/systemd/zram-generator.conf <<'EOF'
# Compressed swap in RAM (systemd-zram-generator). Disk /swapfile stays as lower-priority fallback.
[zram0]
zram-size = min(ram / 2, 4096)
compression-algorithm = zstd
EOF
  then systemctl daemon-reload; systemctl restart systemd-zram-setup@zram0.service; fi
  if ! swapon --noheadings --show=NAME | grep -q zram0; then systemctl start dev-zram0.swap; fi
}

# DDS splits a Livox scan (~400 KB) into UDP datagrams; when a socket's receive buffer is full the kernel drops one
# and the whole scan is lost without any warning (Orin Nano, Voxel-SLAM at 1x: 24 % of the scans lost at the 208 KB
# default, 0 % at 64 MB). Cyclone asks for its own buffer (docker/cyclone_uri.sh) but the kernel grants at most rmem_max.
RMEM_MAX=67108864
step_net_buffers() {
  put /etc/sysctl.d/99-socialtech-dds.conf <<EOF || true
net.core.rmem_max = $RMEM_MAX
EOF
  # The file is a floor: never lower a limit the host already has (sysctl -p would apply it at once).
  if (( $(sysctl -n net.core.rmem_max) < RMEM_MAX )); then sysctl -q -p /etc/sysctl.d/99-socialtech-dds.conf; fi
}

# ops/record_bag.sh runs tools/slam_bench/bag_check.py on the host: it needs numpy (system) + rosbags (pip, the version
# the mapper image uses). A venv, because Ubuntu 24.04 marks the system python as externally managed.
ROSBAGS_VERSION=0.11.5
ops_venv_ok() { runuser -u "$TARGET_USER" -- "$OPS_VENV/bin/python3" -c 'import numpy, rosbags.highlevel' 2>/dev/null; }
step_ops_venv() {
  ops_venv_ok && return 0
  log "creating $OPS_VENV (rosbags $ROSBAGS_VERSION)"
  if ! { runuser -u "$TARGET_USER" -- python3 -m venv --system-site-packages "$OPS_VENV" \
         && runuser -u "$TARGET_USER" -- "$OPS_VENV/bin/pip" install -q "rosbags==$ROSBAGS_VERSION"; }; then
    warn "venv-ops not ready (pip needs internet): re-run when online, or as $TARGET_USER: python3 -m venv --system-site-packages $OPS_VENV && $OPS_VENV/bin/pip install rosbags==$ROSBAGS_VERSION"
  fi
}

# The tablet's server (ops/tablet/tablet_host.py): serves the tablet's page on port 8080 of the robot's Wi-Fi and switches the stack's modes with the ops/
# scripts (record_bag.sh, make_map.sh, nav_live.sh), so it runs on the host as TARGET_USER, in venv-ops with the websockets it needs.
WEBSOCKETS_VERSION=15.0.1
tablet_venv_ok() { runuser -u "$TARGET_USER" -- "$OPS_VENV/bin/python3" -c "import websockets; assert websockets.__version__ == '$WEBSOCKETS_VERSION'" 2>/dev/null; }
step_tablet() {
  local repo
  repo=$(dirname "$HERE")
  if [[ $TABLET != 1 ]]; then
    systemctl disable --now --quiet socialtech-tablet.service 2>/dev/null || true
    return 0
  fi
  if ! tablet_venv_ok; then
    log "installing websockets $WEBSOCKETS_VERSION in $OPS_VENV (tablet server)"
    runuser -u "$TARGET_USER" -- "$OPS_VENV/bin/pip" install -q "websockets==$WEBSOCKETS_VERSION" \
      || { warn "websockets not installed (pip needs internet): re-run when online"; return 0; }
  fi
  if put /etc/systemd/system/socialtech-tablet.service <<EOF
[Unit]
Description=SocialTech tablet server (ops/tablet/tablet_host.py): the tablet's page on port 8080 and the robot's modes
After=network-online.target docker.service
Wants=network-online.target docker.service

[Service]
User=$TARGET_USER
WorkingDirectory=$repo
Environment=PYTHONUNBUFFERED=1 TABLET_PIN=$TABLET_PIN
ExecStart=$OPS_VENV/bin/python3 $repo/ops/tablet/tablet_host.py --puerto 8080
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF
  then systemctl daemon-reload; systemctl restart socialtech-tablet.service 2>/dev/null || true; fi
  systemctl enable --now --quiet socialtech-tablet.service
}

symvers_hash() { sha256sum <"/lib/modules/$KVER/build/Module.symvers" | cut -d' ' -f1; }

step_can() {
  local ko=/lib/modules/$KVER/updates/gs_usb.ko d
  [[ -f /lib/modules/$KVER/build/Module.symvers ]] || die "kernel headers missing for $KVER (nvidia-l4t-kernel-headers)"
  # JetPack 7 kernel ships without CONFIG_CAN_GS_USB: build it from the matching stable source.
  # Rebuild also when the kernel ABI changed under the same `uname -r` (an L4T update can keep it):
  # the module is outside any package, so a stale one would survive and refuse to load (modversions).
  if [[ ! -f $ko || $(cat "$ko.symvers" 2>/dev/null) != "$(symvers_hash)" ]]; then
    log "building gs_usb for $KVER"
    d=$(mktemp -d)   # left in /tmp, cleared on reboot
    curl -fsSL -o "$d/gs_usb.c" \
      "https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git/plain/drivers/net/can/usb/gs_usb.c?h=v${KVER%%-*}"
    echo 'obj-m := gs_usb.o' >"$d/Makefile"
    make -s -C "/lib/modules/$KVER/build" M="$d" modules
    install -D -m 644 "$d/gs_usb.ko" "$ko"
    symvers_hash >"$ko.symvers"
    depmod -a "$KVER"
  fi

  # Stable name: kernel numbering differs per board (AGX has 2 native CAN ifaces, NX/Nano 1).
  if put /etc/systemd/network/10-tracer-can.link <<EOF
# AgileX USB-CAN adapter (gs_usb) -> same interface name on every Jetson.
[Match]
Driver=gs_usb

[Link]
Name=$CAN_IFACE
EOF
  then udevadm control --reload; fi

  # Brought up whenever the interface appears (boot or hot-plug), torn down when it goes.
  if put /etc/systemd/system/can-up@.service <<EOF
[Unit]
Description=Bring up CAN interface %i
BindsTo=sys-subsystem-net-devices-%i.device
After=sys-subsystem-net-devices-%i.device

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/sbin/ip link set %i down
ExecStart=/usr/sbin/ip link set %i up type can bitrate $CAN_BITRATE
ExecStop=-/usr/sbin/ip link set %i down

[Install]
WantedBy=sys-subsystem-net-devices-%i.device
EOF
  then systemctl daemon-reload; fi
  systemctl enable --quiet "can-up@$CAN_IFACE.service"
}

# Orin NVMe loses completion MSIs (log: "nvme0: I/O tag N QID Q timeout, completion polled"): the issuer
# blocks for the 30 s request timeout. One read per CPU every 50 ms makes the next IRQ of each queue
# drain the forgotten completion, bounding the stall to ~50 ms. Why and how: host/nvme-heartbeat.c.
step_nvme_heartbeat() {
  local bin=/usr/local/sbin/nvme-heartbeat src=/usr/local/src/nvme-heartbeat.c out restart=0
  if [[ $NVME_HEARTBEAT != 1 ]]; then
    systemctl disable --now --quiet nvme-heartbeat.service 2>/dev/null || true
    return 0
  fi
  if [[ ! -b $NVME_DEV ]]; then warn "no $NVME_DEV: nvme-heartbeat skipped"; return 0; fi
  # The copy in /usr/local/src is the "built" stamp: written last, so a failed build or self-test is retried.
  if ! cmp -s "$HERE/nvme-heartbeat.c" "$src" || [[ ! -x $bin ]]; then
    log "building nvme-heartbeat"
    gcc -O2 -Wall -Wextra -pthread -o "$bin.new" "$HERE/nvme-heartbeat.c"
    # Raw-device read as root, 2 s: fails loudly on an unreadable disk, alignment or io_setup problem.
    out=$(timeout 10 "$bin.new" "$NVME_DEV" 50 2 2>&1) || die "nvme-heartbeat self-test on $NVME_DEV failed: $out"
    [[ -z $(nvme_hb_bad_lines <<<"$out") ]] || die "nvme-heartbeat self-test on $NVME_DEV logged errors: $out"
    mv "$bin.new" "$bin"
    install -D -m 644 "$HERE/nvme-heartbeat.c" "$src"
    restart=1
  fi
  # StartLimitIntervalSec=0: never give up restarting (exit 3 = online CPU set changed, restart to cover it).
  # FIFO 1: the daemon sleeps >99.8 % of the time; a CPU hog must not delay its 50 ms beat.
  if put /etc/systemd/system/nvme-heartbeat.service <<EOF
[Unit]
Description=NVMe heartbeat: one read per CPU every 50 ms (lost-MSI workaround, see host/nvme-heartbeat.c)
DefaultDependencies=no
After=local-fs.target nvpmodel.service
Before=containerd.service docker.service
Conflicts=shutdown.target
Before=shutdown.target
StartLimitIntervalSec=0

[Service]
ExecStart=$bin $NVME_DEV 50 0
Restart=always
RestartSec=1
CPUSchedulingPolicy=fifo
CPUSchedulingPriority=1
NoNewPrivileges=yes

[Install]
WantedBy=multi-user.target
EOF
  then systemctl daemon-reload; restart=1; fi
  systemctl enable --quiet nvme-heartbeat.service
  if ((restart)) || ! systemctl is-active --quiet nvme-heartbeat.service; then systemctl restart nvme-heartbeat.service; fi
}

# Heartbeat = main thread + one worker per online CPU.
nvme_hb_covers_cpus() {
  local pid
  pid=$(systemctl show -p MainPID --value nvme-heartbeat.service)
  [[ $pid -gt 0 ]] && (( $(find "/proc/$pid/task" -mindepth 1 -maxdepth 1 | wc -l) == $(getconf _NPROCESSORS_ONLN) + 1 ))
}

# Lines of the heartbeat log (stdin) that mean it is not protecting: a read failed, could not be submitted or reaped, or
# waited >= 1 s (event=slow_read ms=; queue_full means 32 reads stuck for 1.6 s, and then slow_read may be missing).
nvme_hb_bad_lines() {
  awk -F'ms=' '/event=(read_error|submit_error|getevents_error|queue_full)/ || (/event=slow_read/ && $2 + 0 >= 1000)'
}

# Healing works: the service runs and its log of the last hour has no bad line. A journal that cannot be read fails.
nvme_hb_healing_ok() {
  local log
  systemctl is-active --quiet nvme-heartbeat.service || return 1
  log=$(journalctl -u nvme-heartbeat.service --since -1h -o cat --no-pager) || return 1
  [[ -z $(nvme_hb_bad_lines <<<"$log") ]]
}

step_udev() {
  local reload=0
  if put /etc/udev/rules.d/99-obsensor-libusb.rules <"$HERE/99-obsensor-libusb.rules"; then reload=1; fi
  local joy=/etc/udev/rules.d/99-arduino-joystick.rules
  if [[ -n $JOYSTICK_SERIAL ]]; then
    if put "$joy" <<EOF
SUBSYSTEM=="tty", ATTRS{idVendor}=="2341", ATTRS{idProduct}=="1002", ATTRS{serial}=="$JOYSTICK_SERIAL", SYMLINK+="arduino_joystick", GROUP="dialout", MODE="0660"
EOF
    then reload=1; fi
  elif [[ -f $joy ]]; then
    rm -f "$joy"; reload=1; log "removed $joy (JOYSTICK_SERIAL empty)"
  fi
  if ((reload)); then udevadm control --reload-rules; udevadm trigger --subsystem-match=usb --subsystem-match=tty; fi
}

step_livox() {
  local ifc=$LIVOX_IFACE
  if [[ -z $ifc ]]; then
    # Feature off: free the port (e.g. AGX using its ethernet for internet).
    if nm_con_exists livox; then nmcli connection delete livox >/dev/null; log "removed livox link (LIVOX_IFACE empty)"; fi
    return 0
  fi
  if [[ $ifc == auto ]]; then
    ifc=$(first_iface ethernet)
    [[ -n $ifc ]] || die "no onboard ethernet interface for the Livox"
  fi
  nm_con_exists livox || nmcli connection add type ethernet con-name livox ifname "$ifc" >/dev/null
  # never-default: the lidar subnet must not steal the default route.
  nmcli connection modify livox connection.interface-name "$ifc" \
    connection.autoconnect yes connection.autoconnect-priority 100 \
    ipv4.method manual ipv4.addresses "$LIVOX_HOST_IP/24" ipv4.gateway "" ipv4.never-default yes \
    ipv6.method disabled
}

step_hotspot() {
  local wifi psk=${HOTSPOT_PSK:-}
  if [[ -z $HOTSPOT_SSID ]]; then
    # Feature off: stop the boot-time fallback (the Hotspot connection itself is harmless, autoconnect=no).
    systemctl disable --quiet hotspot-fallback.timer 2>/dev/null || true
    return 0
  fi
  wifi=$(first_iface wifi)
  [[ -n $wifi ]] || die "no Wi-Fi interface for the hotspot"

  if [[ -z $psk && -t 0 ]] && ! nm_con_exists Hotspot; then
    read -rsp "Hotspot password for '$HOTSPOT_SSID' (8-63 chars): " psk; echo
  fi
  # WPA2-PSK passphrases are 8-63 chars; NetworkManager rejects anything else.
  if [[ -n $psk ]] && ((${#psk} < 8 || ${#psk} > 63)); then die "hotspot password must be 8-63 characters"; fi

  local args=(connection.interface-name "$wifi" connection.autoconnect no
    802-11-wireless.ssid "$HOTSPOT_SSID" 802-11-wireless.mode ap 802-11-wireless.band bg
    ipv4.method shared ipv6.method ignore wifi-sec.key-mgmt wpa-psk)
  if [[ -n $psk ]]; then args+=(wifi-sec.psk "$psk"); fi
  if nm_con_exists Hotspot; then
    if [[ -z $psk && -z $(nmcli -s -g 802-11-wireless-security.psk connection show Hotspot) ]]; then
      die "Hotspot connection has no password: re-run with a TTY or 'sudo HOTSPOT_PSK=... $0'"
    fi
    nmcli connection modify Hotspot "${args[@]}"
  else
    [[ -n $psk ]] || die "hotspot needs a password: re-run with a TTY or 'sudo HOTSPOT_PSK=... $0'"
    # One add with every setting: a rejected value leaves nothing behind (no open, half-made AP).
    nmcli connection add type wifi con-name Hotspot ifname "$wifi" ssid "$HOTSPOT_SSID" "${args[@]}" >/dev/null
  fi

  put /usr/local/sbin/hotspot-fallback 755 <<'EOF' || true
#!/bin/sh
# Raise the Hotspot AP when, after boot, no saved client Wi-Fi has connected.
if nmcli -t -f TYPE,NAME connection show --active | grep '^802-11-wireless:' | grep -qv ':Hotspot$'; then
  exit 0
fi
echo "no client Wi-Fi after boot, raising Hotspot" | systemd-cat -t hotspot-fallback
exec nmcli connection up Hotspot
EOF
  put /etc/systemd/system/hotspot-fallback.service <<'EOF' || true
[Unit]
Description=Raise Wi-Fi hotspot if no saved Wi-Fi connected
After=NetworkManager.service

[Service]
Type=oneshot
ExecStart=/usr/local/sbin/hotspot-fallback
EOF
  # Timer, not a sleeping service: a sleep inside a boot service would delay reaching the desktop.
  if put /etc/systemd/system/hotspot-fallback.timer <<'EOF'
[Unit]
Description=Check for client Wi-Fi 45 s after boot

[Timer]
OnBootSec=45

[Install]
WantedBy=timers.target
EOF
  then systemctl daemon-reload; fi
  systemctl enable --quiet hotspot-fallback.timer
}

step_clocks() {
  if [[ $JETSON_CLOCKS != 1 ]]; then
    systemctl disable --now --quiet jetson-clocks.service 2>/dev/null || true
    return 0
  fi
  if put /etc/systemd/system/jetson-clocks.service <<'EOF'
[Unit]
Description=Lock Jetson clocks to max for the current power mode
After=nvpmodel.service

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/bin/jetson_clocks

[Install]
WantedBy=multi-user.target
EOF
  then systemctl daemon-reload; fi
  systemctl enable --now --quiet jetson-clocks.service
}

# SDK Manager's first-boot (cloud-init) leaves passwordless sudo for the default user: anything that
# reaches the robot (Tailscale, hotspot, SSH keys) would get root without a password. Disabled only
# after the user proves they know the password, so nobody gets locked out of sudo.
SUDO_NOPASSWD=/etc/sudoers.d/90-cloud-init-users
step_sudo() {
  if [[ ! -f $SUDO_NOPASSWD ]]; then return 0; fi
  if [[ ! -t 0 ]]; then warn "passwordless sudo still enabled ($SUDO_NOPASSWD): re-run with a TTY to disable it"; return 0; fi
  log "disabling passwordless sudo: enter $TARGET_USER's password to confirm you know it"
  # root can su without a password, so check as the user itself (su to self asks for it).
  if runuser -u "$TARGET_USER" -- su "$TARGET_USER" -c true; then
    mv "$SUDO_NOPASSWD" "$SUDO_NOPASSWD.disabled"   # sudo ignores names with a dot; mv back to revert
    log "passwordless sudo disabled"
  else
    warn "password check failed: passwordless sudo left enabled"
  fi
}

step_tailscale() {
  if [[ $TAILSCALE != 1 ]]; then return 0; fi
  systemctl enable --now --quiet tailscaled
  if tailscale status >/dev/null 2>&1; then return 0; fi
  if [[ -t 0 ]]; then
    log "Tailscale login: open the URL below"
    tailscale up --hostname="$ROBOT_HOSTNAME"
  else
    warn "Tailscale not logged in: run 'sudo tailscale up --hostname=$ROBOT_HOSTNAME'"
  fi
}

# Last on purpose: switching to MAXN requires a reboot that nvpmodel asks for interactively.
step_power_mode() {
  local want cur
  want=$(maxn_id); cur=$(power_mode)
  [[ -n $want ]] || die "no MAXN mode in /etc/nvpmodel.conf"
  if [[ $cur == "$want" ]]; then return 0; fi
  if [[ -t 0 ]]; then
    warn "power mode $cur -> MAXN ($want) needs a reboot; answer YES to reboot now"
    nvpmodel -m "$want" || warn "power mode not changed"
  else
    warn "power mode $cur -> MAXN ($want) needs a reboot: run 'sudo nvpmodel -m $want'"
  fi
}

# ── verification ───────────────────────────────────────────────────────────

FAILS=0
check() {
  local name=$1; shift
  if "$@" >/dev/null 2>&1; then printf '  PASS  %s\n' "$name"
  else printf '  FAIL  %s\n' "$name"; FAILS=$((FAILS + 1)); fi
}

run_checks() {
  log "verifying"
  check "hostname = $ROBOT_HOSTNAME" test "$(hostname)" = "$ROBOT_HOSTNAME"
  check "can-utils installed" pkg_installed can-utils
  check "zram generator installed" pkg_installed systemd-zram-generator
  check "docker default runtime = nvidia" test "$(docker info --format '{{.DefaultRuntime}}')" = nvidia
  check "$TARGET_USER in docker" in_group docker
  check "$TARGET_USER in dialout" in_group dialout
  check "zram swap active" sh -c 'swapon --noheadings --show=NAME | grep -q zram0'
  check "UDP receive buffer limit >= $RMEM_MAX (no silent scan loss)" test "$(sysctl -n net.core.rmem_max)" -ge "$RMEM_MAX"
  check "venv-ops with numpy + rosbags (bag_check)" ops_venv_ok
  check "gs_usb built for current kernel ABI" test "$(cat "/lib/modules/$KVER/updates/gs_usb.ko.symvers" 2>/dev/null)" = "$(symvers_hash)"
  check "gs_usb -> $CAN_IFACE rename rule" test -f /etc/systemd/network/10-tracer-can.link
  check "can-up@$CAN_IFACE enabled" systemctl is-enabled "can-up@$CAN_IFACE.service"
  if [[ $NVME_HEARTBEAT == 1 && -b $NVME_DEV ]]; then
    check "nvme-heartbeat source = built copy" cmp -s "$HERE/nvme-heartbeat.c" /usr/local/src/nvme-heartbeat.c
    check "nvme-heartbeat enabled and active" sh -c 'systemctl is-enabled nvme-heartbeat.service && systemctl is-active nvme-heartbeat.service'
    check "nvme-heartbeat covers every online CPU" nvme_hb_covers_cpus
    check "nvme-heartbeat running, no read >= 1 s in the last hour" nvme_hb_healing_ok
  fi
  check "orbbec udev rules" cmp -s "$HERE/99-obsensor-libusb.rules" /etc/udev/rules.d/99-obsensor-libusb.rules
  if [[ -n $JOYSTICK_SERIAL ]]; then
    check "joystick udev rule" grep -q "$JOYSTICK_SERIAL" /etc/udev/rules.d/99-arduino-joystick.rules
  fi
  if [[ -n $LIVOX_IFACE ]]; then
    check "livox link $LIVOX_HOST_IP/24" test "$(nmcli -g ipv4.addresses connection show livox)" = "$LIVOX_HOST_IP/24"
  fi
  if [[ -n $HOTSPOT_SSID ]]; then
    check "hotspot connection" nm_con_exists Hotspot
    check "hotspot fallback timer enabled" systemctl is-enabled hotspot-fallback.timer
  fi
  if [[ $JETSON_CLOCKS == 1 ]]; then check "jetson-clocks enabled" systemctl is-enabled jetson-clocks.service; fi
  if [[ $TAILSCALE == 1 ]]; then check "tailscale logged in" tailscale status; fi
  if [[ $TABLET == 1 ]]; then
    check "venv-ops with websockets $WEBSOCKETS_VERSION (tablet server)" tablet_venv_ok
    check "socialtech-tablet enabled and active" sh -c 'systemctl is-enabled socialtech-tablet.service && systemctl is-active socialtech-tablet.service'
  fi
  check "no passwordless sudo (cloud-init rule)" test ! -f "$SUDO_NOPASSWD"
  check "power mode = MAXN" test "$(power_mode)" = "$(maxn_id)"
  if ((FAILS)); then warn "$FAILS check(s) failed"; else log "all checks passed"; fi
}

# ── main ───────────────────────────────────────────────────────────────────

if [[ $MODE == apply ]]; then
  step_packages
  step_hostname
  step_docker
  step_zram
  step_net_buffers
  step_ops_venv
  step_can
  step_udev
  step_livox
  step_hotspot
  step_clocks
  step_sudo
  step_tailscale
  step_tablet
  step_nvme_heartbeat   # last: a failed build or self-test dies, and must not skip the steps above (sudo hardening)
fi
run_checks
if [[ $MODE == apply ]]; then step_power_mode; fi
exit $((FAILS > 0))
