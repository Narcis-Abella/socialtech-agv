#!/bin/bash
# Run: bash ops/test_record_bag_vista.sh — VISTA in record_bag.sh (the tablet's live view while recording): off by default, normalised like the other flags,
# SENSOR_H from the newest map's report.json (else 0.53), both forwarded into the container, and inside it FAST-LIO2 + socialtech_tablet's vista_mapeo started
# only with it, below the recorder's priority, before the recorder. The run with fake docker/ip/ping/pgrep needs Linux (/proc, GNU df): skipped elsewhere.
set -u
here=$(cd "$(dirname "$0")" && pwd)
rb="$here/record_bag.sh"
fail=0
bad() { echo "FAIL: $*"; fail=1; }
bash -n "$rb" || bad "record_bag.sh has a syntax error"
fl=$(grep -n 'ros2 run fast_lio fastlio_mapping' "$rb"); vm=$(grep -n 'vista_mapeo.py' "$rb" | grep -v '^[0-9]*:#'); rec=$(grep -n 'ros2 bag record' "$rb" | head -1); chk=$(grep -n 'for t in /livox/lidar /livox/imu' "$rb")
grep -qE '^    if \[ -n "\$VISTA" \]; then' "$rb" || bad "the live view is not started only with VISTA"
[[ $fl == *'nice -n 10'* && $fl == *'fastlio_yaml /tmp/fastlio.yaml'* ]] || bad "FAST-LIO2 is not started with nice -n 10 and the robot's fastlio_yaml: $fl"
[[ $vm == *'nice -n 10'* && $vm == *'altura_sensor:=$SENSOR_H'* ]] || bad "vista_mapeo is not started with nice -n 10 and altura_sensor from SENSOR_H: $vm"
(( ${chk%%:*} < ${fl%%:*} && ${fl%%:*} < ${rec%%:*} && ${vm%%:*} < ${rec%%:*} )) 2>/dev/null || bad "the live view must start after the data check and before the recorder (FAST-LIO2 needs the still phase)"
[[ $fl == *'&'* && $vm == *'&' ]] || bad "FAST-LIO2 and vista_mapeo must run in the background: if they die, the recording goes on"

if [[ -r /proc/net/snmp ]] && df --output=avail -BG / >/dev/null 2>&1; then
  T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
  mkdir -p "$T/bin" "$T/maps/viejo" "$T/maps/nuevo" "$T/sin_mapas"
  cat > "$T/bin/docker" <<'X'
#!/bin/bash
[[ $1 == run ]] || exit 0
printf '%s\n' "$@" > "$ARGS"
for a; do [[ $a == NAME=* ]] && mkdir -p "$BAG_DIR/${a#NAME=}"; done   # the bag folder record_bag.sh looks at afterwards
exit 0
X
  printf '#!/bin/bash\necho "2: eth0    inet 192.168.1.50/24"\n' > "$T/bin/ip"
  printf '#!/bin/bash\nexit 0\n' > "$T/bin/ping"; printf '#!/bin/bash\nexit 1\n' > "$T/bin/pgrep"
  chmod +x "$T/bin/"*
  echo '{"sensor_height_m": 0.4}' > "$T/maps/viejo/report.json"; touch -d '2 days ago' "$T/maps/viejo/report.json"
  echo '{"sensor_height_m": 0.6}' > "$T/maps/nuevo/report.json"
  run() {   # run VISTA MAP_DIR -> the -e lines the fake docker got for VISTA and SENSOR_H (a bag name per case: record_bag.sh refuses one that exists)
    env PATH="$T/bin:$PATH" ARGS="$T/args" BAG_DIR="$T/bags" MAP_DIR="$2" MIN_FREE_GB=0 OPS_PYTHON=/bin/true VISTA="$1" bash "$rb" "b_${1:-x}_${2##*/}" >/dev/null 2>&1 || { echo "record_bag exited $?"; return; }
    grep -E '^(VISTA|SENSOR_H)=' "$T/args" | tr '\n' ' '
  }
  got=$(run "" "$T/maps");          [[ $got == 'VISTA= SENSOR_H= ' ]] || bad "without VISTA: $got"
  got=$(run 0 "$T/maps");           [[ $got == 'VISTA= SENSOR_H= ' ]] || bad "VISTA=0 must be off: $got"
  got=$(run 1 "$T/maps");           [[ $got == 'VISTA=1 SENSOR_H=0.6 ' ]] || bad "VISTA=1 must take the newest map's sensor_height_m: $got"
  got=$(run 1 "$T/sin_mapas");      [[ $got == 'VISTA=1 SENSOR_H=0.53 ' ]] || bad "VISTA=1 without maps: $got"
else
  echo "skip: the run with fake docker needs Linux"
fi
((fail == 0)) && echo "OK: record_bag.sh VISTA"
exit $fail
