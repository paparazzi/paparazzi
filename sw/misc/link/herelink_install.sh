#!/usr/bin/env bash
# Install or update the pprzlink router on the Herelink units connected over USB (adb).
#  - Air unit (Telepathy Air, root): /oem/bin/pprzlink_router_cc and /oem/bin/init.sh, restarted at once.
#    The UART and radio endpoints of an existing init.sh are kept.
#  - Ground unit (handheld): the pprzlink router app (herelink_app), started at once.
# The router and the app are (re)built when their sources changed. Both routers log all frames
# (air: /data/pprzlink_log, 500 MB; ground: the app's folder, 1 GB): --logs copies them to the laptop.
# The Herelink firmware of each unit is compared with CubePilot's latest release: when newer, it asks to flash
# it over USB (as CubePilot's flasher does, with fastboot) instead of the slow update over the radio.
set -e
DIR="$(cd "$(dirname "$0")" && pwd)"
APK="$DIR/herelink_app/pprzlink_router.apk"
PKG=org.paparazziuav.pprzlinkrouter
AIR_LOG=/data/pprzlink_log
AIR_LOG_MB=500
GROUND_LOG=/sdcard/Android/data/$PKG/files/log
FW_URL=https://herelinkfw.cubepilot.org
FW_DIR="$(cd "$DIR/../../.." && pwd)/var/herelink_firmware"
# the partitions in the order of CubePilot's flasher, with their image
FW_PARTS="partition:partition.txt persist:persist.img oem:oem.img boot:boot.img system:system.img
  userdata:userdata.img recovery:recovery.img cache:cache.img misc:misc.img firstboot:firstboot.img
  trustzone:trustzone.img secondboot:secondboot.img"
UART= BAUD= ONLY= SERIAL= BUILD=1 LOGS= VERSIONS=0 FIRMWARE=1 YES=0 NAME=

usage() {
  cat <<EOF
Install or update the pprzlink router on the Herelink units connected over USB.

usage: $(basename "$0") [options]
  --air, --ground   only update this unit (default: every Herelink unit found)
  -s SERIAL         only this adb device
  -u DEVICE         air unit UART (default: from the installed init.sh, else /dev/ttyS2)
  -b BAUD           air unit UART baud rate (default: from the installed init.sh, else 460800)
  --name NAME       ground unit: name of the handheld and of its Wi-Fi hotspot (password kept), e.g. MyDrone-GCS.
                    Without it the name is asked, prefilled with the unit's current one (Enter keeps it)
  --no-build        use the router and app as they are built
  --logs [DIR]      do not update: copy the logs of the routers to DIR
                    (default: var/logs/herelink/DATE), convert them with sw/logalizer/sd2log
  --versions        do not update: show the Herelink firmware of the units and CubePilot's latest release
  --no-firmware     do not check the Herelink firmware. By default, when CubePilot has a newer release for a
                    unit, it asks to flash it over USB first (downloaded to var/herelink_firmware). That
                    writes every partition (as CubePilot's flasher): settings, pairing and activation are
                    reset. Air unit: 7-12 V and one antenna. Ground unit: on adb, or in fastboot (hold
                    Power + D while switching on), then activate and pair it and run this script again.
  -y, --yes         do not ask: flash a newer firmware (not an unrecognized one) and keep the current name
  -h, --help        show this help
EOF
}

while [ $# -gt 0 ]; do
  case $1 in
    --air) ONLY=air ;;
    --ground) ONLY=ground ;;
    -s) SERIAL=$2; shift ;;
    -u) UART=$2; shift ;;
    -b) BAUD=$2; shift ;;
    --name) NAME=$2; shift
            [ -n "$NAME" ] && [ "$(printf %s "$NAME" | wc -c)" -le 32 ] \
              || { echo "--name: 1 to 32 characters" >&2; exit 1; } ;;
    --no-build) BUILD=0 ;;
    --logs) LOGS="$(cd "$DIR/../../.." && pwd)/var/logs/herelink/$(date +%Y%m%d_%H%M%S)"
            if [ -n "$2" ] && [ "${2#-}" = "$2" ]; then LOGS=$2; shift; fi ;;
    --versions) VERSIONS=1 ;;
    --no-firmware) FIRMWARE=0 ;;
    -y|--yes) YES=1 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; usage; exit 1 ;;
  esac
  shift
done

ok()   { echo "  [ OK ] $*"; }
fail() { echo "  [FAIL] $*"; }

# Find the Herelink units: "serial device ... product:telepathy-air" (air) or "product:optimus" (ground)
command -v adb >/dev/null || { echo "adb not found: sudo apt install adb" >&2; exit 1; }
AIR=() GROUND=()
declare -A SEEN=()
# USB before network (adb connect IP:5555): a unit on both is only taken once, over USB
while read -r serial state rest; do
  [ -n "$SERIAL" ] && [ "$serial" != "$SERIAL" ] && continue
  if [ "$state" = device ]; then
    id=$(adb -s "$serial" shell getprop ro.serialno 2>/dev/null | tr -d '\r')
    [ -n "$id" ] && [ -n "${SEEN[$id]}" ] && continue
    [ -n "$id" ] && SEEN[$id]=1
  fi
  case $rest in
    *product:telepathy-air*) kind=air ;;
    *product:optimus*) kind=ground ;;
    *) continue ;;
  esac
  if [ "$state" != device ]; then
    echo "Herelink $kind unit $serial is '$state' (accept the USB debugging prompt, or replug)" >&2
    continue
  fi
  [ -n "$ONLY" ] && [ "$ONLY" != "$kind" ] && continue
  if [ $kind = air ]; then AIR+=("$serial"); else GROUND+=("$serial"); fi
done < <(adb devices -l | tail -n +2 | awk 'NF { print ($1 ~ /:[0-9]+$/ ? 1 : 0), $0 }' | sort -s -k1,1n | cut -d' ' -f2-)

# Units already in fastboot (only to flash the firmware): the product says which unit it is
FB_AIR=() FB_GROUND=()
fb_kind() {
  case $(fastboot -s "$1" getvar product 2>&1 | awk '/^product:/ {print $2; exit}') in
    telepathy-air|fishlink-air) echo air ;;
    optimus|telepathy-gnd|fishlink-gnd) echo ground ;;
  esac
}
if [ $FIRMWARE -eq 1 ] && command -v fastboot >/dev/null; then
  while read -r serial state; do
    [ "$state" = fastboot ] || continue
    [ -n "$SERIAL" ] && [ "$serial" != "$SERIAL" ] && continue
    kind=$(fb_kind "$serial")
    [ -z "$kind" ] && continue
    [ -n "$ONLY" ] && [ "$ONLY" != "$kind" ] && continue
    if [ $kind = air ]; then FB_AIR+=("$serial"); else FB_GROUND+=("$serial"); fi
  done < <(fastboot devices)
fi

if [ ${#AIR[@]} -eq 0 ] && [ ${#GROUND[@]} -eq 0 ] && [ ${#FB_AIR[@]} -eq 0 ] && [ ${#FB_GROUND[@]} -eq 0 ]; then
  echo "No Herelink unit found over adb (adb devices -l)$([ $FIRMWARE -eq 1 ] && echo " or fastboot")" >&2
  exit 1
fi
echo "Found: ${#AIR[@]} air unit(s) ${AIR[*]}, ${#GROUND[@]} ground unit(s) ${GROUND[*]}"
if [ ${#FB_AIR[@]} -gt 0 ] || [ ${#FB_GROUND[@]} -gt 0 ]; then
  echo "       in fastboot: ${#FB_AIR[@]} air unit(s) ${FB_AIR[*]}, ${#FB_GROUND[@]} ground unit(s) ${FB_GROUND[*]}"
fi

# Herelink firmware: the build of a unit (e.g. AU01260317) from its fingerprint, the latest release of CubePilot
fw_name() { [ "$1" = air ] && echo airunit || echo remoteunit; }
fw_build() { adb -s "$1" shell getprop ro.build.fingerprint 2>/dev/null | tr -d '\r' | grep -oE '[A-Z]*U[0-9]{8}' | head -1; }
fw_radio() { adb -s "$1" shell getprop gsm.version.baseband 2>/dev/null | tr -d '\r' | cut -d- -f1; }
fw_latest() { curl -fsS --max-time 20 "$FW_URL/$(fw_name "$1")_last_release_id" | tr -d '\r\n '; }
fw_date() { grep -oE '[0-9]{8}$' <<<"$1"; }   # 01YYMMDD, comparable as a number
# What to do with a unit's firmware: ok, flash (older than the flasher's release), ota (handheld on a regular
# RU release: CubePilot's System Update keeps it current, the flasher's FRU image is only a base for it) or
# base (handheld on that base image: activate it, its System Update then installs the regular release and apps).
# unknown when the build of the unit or CubePilot's release id cannot be read: never flashed without asking.
fw_check() {
  local kind=$1 build=$2 latest=$3 bd ld
  bd=$(fw_date "$build") ld=$(fw_date "$latest")
  if [ $kind = ground ]; then
    case $build in RU*) echo ota; return ;; esac
  fi
  if [ -z "$bd" ] || [ -z "$ld" ]; then echo unknown; return; fi
  if [ "$bd" -ge "$ld" ]; then
    case $kind:$build in ground:FRU*) echo base ;; *) echo ok ;; esac
  else echo flash; fi
}
fw_note() {
  case $1 in
    unknown) echo "version not recognized, not compared" ;;
    ok) echo "up to date" ;;
    ota) echo "regular release, updated by the handheld's own System Update" ;;
    base) echo "flasher base image: activate the handheld, its System Update then installs the regular release" ;;
  esac
}

if [ $VERSIONS -eq 1 ]; then
  for kind in air ground; do
    latest=$(fw_latest $kind) || latest=
    [ $kind = air ] && list=("${AIR[@]}") || list=("${GROUND[@]}")
    [ $kind = air ] && fbl=("${FB_AIR[@]}") || fbl=("${FB_GROUND[@]}")
    for s in "${list[@]}"; do
      build=$(fw_build "$s")
      state="latest ${latest:-unknown (no internet?)}"
      if [ -n "$latest" ]; then
        st=$(fw_check $kind "$build" "$latest")
        [ $st = flash ] && state="UPDATE AVAILABLE: $latest (run this script with the unit on USB)" \
          || state="$(fw_note $st) ($state)"
      fi
      echo "$kind unit $s: firmware ${build:-?}, radio $(fw_radio "$s"), $state"
    done
    for s in "${fbl[@]}"; do echo "$kind unit $s: in fastboot, latest ${latest:-unknown}"; done
  done
  exit 0
fi

# Copy the logs of the routers
if [ -n "$LOGS" ]; then
  for s in "${AIR[@]}"; do
    adb -s "$s" root >/dev/null && timeout 30 adb -s "$s" wait-for-device || { echo "air unit $s: no adb" >&2; continue; }
    mkdir -p "$LOGS/air_$s"
    adb -s "$s" pull "$AIR_LOG/." "$LOGS/air_$s" | tail -1
  done
  for s in "${GROUND[@]}"; do
    mkdir -p "$LOGS/ground_$s"
    adb -s "$s" pull "$GROUND_LOG/." "$LOGS/ground_$s" | tail -1
  done
  echo "Logs in $LOGS"
  exit 0
fi

# Build what is needed
if [ $BUILD -eq 1 ]; then
  make -s -C "$DIR" pprzlink_router_cc
  if [ ${#GROUND[@]} -gt 0 ]; then
    newer=$(find "$DIR/pprzlink_router_cc" "$DIR/herelink_app/src" "$DIR/herelink_app/AndroidManifest.xml" \
      -newer "$APK" 2>/dev/null | head -1)
    if [ ! -f "$APK" ] || [ -n "$newer" ]; then
      for t in javac dalvik-exchange aapt apksigner; do
        command -v $t >/dev/null || { echo "Cannot build the ground unit app, $t is missing:" >&2
          echo "  sudo apt install default-jdk-headless aapt dalvik-exchange apksigner android-sdk-platform-23" >&2; exit 1; }
      done
      "$DIR/herelink_app/build.sh" >/dev/null
    fi
  fi
fi
[ -f "$DIR/pprzlink_router_cc" ] || { echo "$DIR/pprzlink_router_cc is not built (make)" >&2; exit 1; }

update_air() {
  local s=$1 a="adb -s $1" init cur
  echo "Air unit $s"
  # adb restarts as root, the unit reconnects
  if ! { $a root >/dev/null && timeout 30 $a wait-for-device; }; then
    fail "the air unit did not come back after adb root (reconnect its USB cable)"
    return
  fi
  init=$($a shell cat /oem/bin/init.sh 2>/dev/null | tr -d '\r')
  # keep the endpoints of the installed init.sh
  cur=$(grep -o 'uart://[^ ]*' <<<"$init" | head -1)
  local uart=${UART:-$(sed -E 's#uart://([^:]*):.*#\1#' <<<"$cur")}
  local baud=${BAUD:-$(sed -E 's#uart://[^:]*:([0-9]+).*#\1#' <<<"$cur")}
  uart=${uart:-/dev/ttyS2} baud=${baud:-460800}
  local radio=$(grep -o 'udp://[^ ]*' <<<"$init" | head -1)
  radio=${radio:-udp://192.168.0.10:5243:192.168.0.11:5242}

  $a push "$DIR/pprzlink_router_cc" /data/local/tmp/pprzlink_router_cc >/dev/null
  local tmp=$(mktemp)
  cat > "$tmp" <<'EOF'
#!/system/bin/sh
# pprzlink router, installed by herelink_install.sh
# The router gets values for its LINK_STATS on stdin: the radio RSRP measured by the air unit ("Air M" in the
# Herelink app, logged 5 times per second by d2d_config in the radio log, averaged per second), and the temperature.
rsrp() {
  sleep 2
  while pidof pprzlink_router_cc >/dev/null; do
    logcat -b radio -v raw -T 1 -s d2d_config:D
    sleep 1
  done | /bin/busybox awk '/message "RSRP -?[0-9]+"/ {
    match($0, /RSRP -?[0-9]+/); s += substr($0, RSTART + 5, RLENGTH - 5)
    if (++n == 5) { printf "rssi %d\n", s / n; fflush(); s = 0; n = 0 } }'
}
# the hottest temperature sensor, every 10 s
temp() {
  sleep 2
  while pidof pprzlink_router_cc >/dev/null; do
    t=0
    for z in /sys/class/thermal/thermal_zone*/temp; do read v < $z; [ $v -gt $t ] && t=$v; done
    echo "temp $((t / 1000))"
    sleep 10
  done
}
{ rsrp & temp; } | /oem/bin/pprzlink_router_cc -n -p -e uart://@UART@:@BAUD@ -e @RADIO@ -l @LOG@ -L @LOG_MB@ &
EOF
  sed -i "s#@UART@#$uart#; s#@BAUD@#$baud#; s#@RADIO@#$radio#; s#@LOG@#$AIR_LOG#; s#@LOG_MB@#$AIR_LOG_MB#" "$tmp"
  $a push "$tmp" /data/local/tmp/init.sh >/dev/null
  rm -f "$tmp"
  # after a boot the /oem block device is read-only: clear that first. The toybox mount fails on /oem
  # ("busy"), the busybox one works
  if ! $a shell 'set -e
    for p in $(pgrep -f /oem/bin/init.sh) $(pgrep -f d2d_config:D); do [ $p = $$ ] || kill $p 2>/dev/null || true; done
    for p in $(pidof pprzlink_router_cc); do kill $p; done
    blockdev --setrw $(readlink -f /dev/block/platform/soc/by-name/oem)
    /bin/busybox mount -o remount,rw /oem
    mkdir -p /oem/bin
    touch /oem/bin/.rw && rm /oem/bin/.rw
    cp /data/local/tmp/pprzlink_router_cc /data/local/tmp/init.sh /oem/bin/
    chmod 755 /oem/bin/pprzlink_router_cc /oem/bin/init.sh
    rm /data/local/tmp/pprzlink_router_cc /data/local/tmp/init.sh
    sync; /bin/busybox mount -o remount,ro /oem || true
    setprop persist.uart.1.disable 1'; then
    fail "could not write /oem/bin (the old router is stopped: reboot the air unit to start it again)"
    return
  fi
  ok "router and init.sh in /oem/bin: uart://$uart:$baud, $radio, log $AIR_LOG ($AIR_LOG_MB MB)"
  $a shell grep -q /oem/bin/init.sh /system/bin/mass_storage.sh \
    && ok "started at boot (/system/bin/mass_storage.sh)" \
    || fail "not started at boot: /system/bin/mass_storage.sh does not call /oem/bin/init.sh (run /oem/bin/install.sh of the OEM image)"
  $a shell 'nohup sh /oem/bin/init.sh >/dev/null 2>&1 &' ; sleep 1
  if $a shell pidof pprzlink_router_cc >/dev/null; then ok "router running"; else fail "router not running"; fi
}

update_ground() {
  local s=$1 a="adb -s $1" out
  echo "Ground unit $s"
  out=$($a install -r "$APK" 2>&1) || true
  if grep -qE "UPDATE_INCOMPATIBLE|signatures do not match" <<<"$out"; then
    echo "  app installed with another key: reinstalling"
    $a uninstall $PKG >/dev/null
    out=$($a install "$APK" 2>&1) || true
  fi
  grep -q Success <<<"$out" && ok "app installed" || { fail "app not installed: $out"; return; }
  # the radio signal of the handheld is read from the radio log (restart the app so the permission applies)
  if $a shell pm grant $PKG android.permission.READ_LOGS; then ok "radio signal: READ_LOGS granted"
  else fail "radio signal: could not grant READ_LOGS, the handheld's RSSI is not reported"; fi
  $a shell am force-stop $PKG
  $a shell am broadcast -n $PKG/.BootReceiver -f 32 >/dev/null
  sleep 2
  if $a shell ps | grep -q "/oem/bin/pprzlink_router_cc"; then
    fail "an old router from /oem/bin is also running (started by hand): reboot the handheld"
  fi
  if $a shell ps | grep -q "$PKG/files/pprzlink_router"; then ok "router running, log $GROUND_LOG (adb logcat -s pprzlink_router)"
  else fail "router not running: adb -s $s logcat -s pprzlink_router"; fi
  ground_name "$s"
  return 0
}

# Name of the handheld (device name) and of its Wi-Fi hotspot (through the app, the password is kept).
# Asked when the script runs in a terminal, prefilled with the unit's current hotspot name (Enter keeps it,
# a name must be entered when none is set); --name sets it without asking.
# single quotes for the device's shell (adb shell joins the arguments into one command line)
sq() { printf "'%s'" "${1//\'/\'\\\'\'}"; }
hotspot() {   # result data of the app's receiver, $2 the new name (none: only read)
  local out
  out=$(adb -s "$1" shell am broadcast -n $PKG/.HotspotNameReceiver ${2:+--es name "$(sq "$2")"} 2>&1 | tr -d '\r')
  sed -n 's/.*data="\(.*\)".*/\1/p' <<<"$out"
  grep -q 'result=1' <<<"$out"
}
ground_name() {
  local s=$1 cur out name=$NAME
  cur=$(hotspot "$s") || cur=
  case $cur in AndroidAP*) cur= ;; esac   # Android's default: no name set yet
  if [ -z "$name" ] && [ $YES -eq 0 ] && [ -t 0 ]; then
    # prefilled with the unit's name (edit it, or Enter to keep it); without a name one must be entered
    while :; do
      read -r -e -i "$cur" -p "  Name of the handheld and its Wi-Fi hotspot: " name
      if [ -z "$name" ]; then echo "  enter a name"
      elif [ "$(printf %s "$name" | wc -c)" -gt 32 ]; then echo "  at most 32 characters"; cur=$name
      else break; fi
    done
  fi
  if [ -z "$name" ] || [ "$name" = "$cur" ]; then
    [ -n "$cur" ] && ok "name: $cur (kept)"
    return 0
  fi
  adb -s "$s" shell settings put global device_name "$(sq "$name")" && ok "handheld name: $name" \
    || fail "handheld name not set"
  if out=$(hotspot "$s" "$name"); then ok "hotspot name: $out"; else fail "hotspot name not set: $out"; fi
}

# Download CubePilot's latest release of a unit (checked with its md5sum, kept for the next time), print the
# folder of its images
fw_download() {
  local name id tar dir want got
  name=$(fw_name "$1")
  id=$(fw_latest "$1") || { echo "  [FAIL] no latest release from $FW_URL (internet?)" >&2; return 1; }
  tar="$FW_DIR/$name-$id.tar.gz" dir="$FW_DIR/$name-$id"
  mkdir -p "$FW_DIR"
  want=$(curl -fsS --max-time 20 "$FW_URL/$name-$id.tar.gz.md5sum" | awk '{print $1}') \
    || { echo "  [FAIL] no md5sum for $name-$id" >&2; return 1; }
  got=$([ -f "$tar" ] && md5sum "$tar" | awk '{print $1}')
  if [ "$got" != "$want" ]; then
    echo "  downloading $name-$id ($(curl -fsSI "$FW_URL/$name-$id.tar.gz" | awk 'tolower($1) == "content-length:" {printf "%d MB", $2 / 1e6}'))" >&2
    curl -fL --progress-bar -o "$tar.part" "$FW_URL/$name-$id.tar.gz" >&2 || { echo "  [FAIL] download" >&2; return 1; }
    got=$(md5sum "$tar.part" | awk '{print $1}')
    [ "$got" = "$want" ] || { rm -f "$tar.part"; echo "  [FAIL] $name-$id: md5 $got, expected $want" >&2; return 1; }
    mv "$tar.part" "$tar"
    rm -rf "$dir"
  fi
  if [ ! -d "$dir" ]; then
    mkdir -p "$dir.part" && tar -xzf "$tar" -C "$dir.part" && mv "$dir.part" "$dir" \
      || { rm -rf "$dir.part"; echo "  [FAIL] could not extract $tar" >&2; return 1; }
  fi
  local img
  img=$(find "$dir" -name partition.txt -printf '%h\n' | head -1)
  [ -n "$img" ] || { echo "  [FAIL] no partition.txt in $tar" >&2; return 1; }
  echo "$img"
}

# Flash the images of a release on a unit in fastboot, as CubePilot's flasher does, and reboot it
fw_flash() {
  local fs=$1 img=$2 p part file
  for file in boot.img system.img; do
    [ -f "$img/$file" ] || { echo "  [FAIL] no $file in $img: not flashed" >&2; return 1; }
  done
  for p in $FW_PARTS; do
    part=${p%%:*} file=${p#*:}
    [ -f "$img/$file" ] || continue
    echo "  flashing $part ($file)"
    fastboot -s "$fs" flash "$part" "$img/$file" 2>&1 | grep -E 'FAILED|error|Finished|OKAY \[' | tail -1 | sed 's/^/    /'
    [ "${PIPESTATUS[0]}" -eq 0 ] || { echo "  [FAIL] flashing $part: the unit stays in fastboot, run this script again" >&2; return 1; }
  done
  fastboot -s "$fs" reboot >/dev/null 2>&1
}

# Wait until a unit (adb serial) is in fastboot, print its fastboot serial (the same USB serial)
fw_to_fastboot() {
  adb -s "$1" reboot bootloader >/dev/null 2>&1
  local i
  for i in $(seq 60); do
    fastboot devices | awk '{print $1}' | grep -qx "$1" && { echo "$1"; return 0; }
    sleep 1
  done
  echo "  [FAIL] $1 did not come up in fastboot" >&2
  return 1
}

# After a new firmware the air unit's /system has no hook for the router: /system/bin/mass_storage.sh starts
# /oem/bin/init.sh (verity off so /system can be written)
fw_air_hook() {
  local a="adb -s $1" out
  $a root >/dev/null 2>&1; timeout 60 $a wait-for-device
  $a shell grep -q /oem/bin/init.sh /system/bin/mass_storage.sh 2>/dev/null && { ok "boot hook present"; return 0; }
  out=$($a disable-verity 2>&1 || true)
  if grep -qi "reboot" <<<"$out"; then
    echo "  verity disabled, rebooting the air unit"
    $a reboot; sleep 5; timeout 180 $a wait-for-device; sleep 10
    $a root >/dev/null 2>&1; timeout 60 $a wait-for-device
  fi
  if ! $a remount >/dev/null 2>&1; then fail "could not remount /system: no boot hook"; return 1; fi
  $a shell "grep -q /oem/bin/init.sh /system/bin/mass_storage.sh || \
    sed -i '1a [ -x /oem/bin/init.sh ] && /oem/bin/init.sh \&' /system/bin/mass_storage.sh; sync"
  $a shell grep -q /oem/bin/init.sh /system/bin/mass_storage.sh && ok "boot hook added to /system/bin/mass_storage.sh" \
    || { fail "boot hook not added"; return 1; }
}

# Check the firmware of every unit: when CubePilot has a newer release, ask to flash it (downloaded only then).
# Flashed air units get the boot hook and the router below; a flashed ground unit is first activated and paired,
# the app is installed in a next run.
if [ $FIRMWARE -eq 1 ]; then
  todo=()
  for s in "${AIR[@]}"; do todo+=("air adb $s"); done
  for s in "${FB_AIR[@]}"; do todo+=("air fastboot $s"); done
  for s in "${GROUND[@]}"; do todo+=("ground adb $s"); done
  for s in "${FB_GROUND[@]}"; do todo+=("ground fastboot $s"); done
  AIR=() GROUND=()
  declare -A LATEST=()
  for t in "${todo[@]}"; do
    read -r kind how s <<<"$t"
    keep() { [ $how = adb ] || return 0; if [ $kind = air ]; then AIR+=("$s"); else GROUND+=("$s"); fi; }
    [ -n "${LATEST[$kind]}" ] || LATEST[$kind]=$(fw_latest $kind) || LATEST[$kind]=
    latest=${LATEST[$kind]}
    if [ -z "$latest" ]; then
      echo "Herelink $kind unit $s: firmware not checked (no internet?)"; keep; continue
    fi
    if [ $how = adb ]; then
      build=$(fw_build "$s")
      st=$(fw_check $kind "$build" "$latest")
      case $st in
        flash) echo "Herelink $kind unit $s: firmware $build (radio $(fw_radio "$s")), newer release $latest" ;;
        unknown) echo "Herelink $kind unit $s: firmware ${build:-?} (radio $(fw_radio "$s")), $(fw_note $st) with release $latest" ;;
        *) echo "Herelink $kind unit $s: firmware $build, $(fw_note $st)"; keep; continue ;;
      esac
      case $s in *:*)
        echo "  on adb over the network: connect its USB cable to flash it"; keep; continue ;;
      esac
    else
      st=flash
      echo "Herelink $kind unit $s: in fastboot, latest release $latest"
    fi
    # an unrecognized version is only flashed when asked in a terminal, never with -y
    if [ $YES -eq 0 ] || [ $st = unknown ]; then
      if [ ! -t 0 ] || [ $YES -eq 1 ]; then
        echo "  not flashed ($([ $st = unknown ] && echo "unknown version: run without -y in a terminal to flash it" || echo "no terminal to ask, -y flashes it"))"
        keep; continue
      fi
      echo "  (--no-firmware skips this firmware check)"
      read -r -p "  Flash $latest? It resets the unit's settings, pairing and activation [y/N] " ans
      [ "$ans" = y ] || [ "$ans" = Y ] || { echo "  firmware kept"; keep; continue; }
    fi
    command -v fastboot >/dev/null || { fail "fastboot not found: sudo apt install fastboot"; keep; continue; }
    img=$(fw_download $kind) || { keep; continue; }
    fs=$s
    if [ $how = adb ]; then fs=$(fw_to_fastboot "$s") || continue; fi
    fw_flash "$fs" "$img" || continue
    ok "flashed $latest, rebooting"
    if [ $kind = air ]; then
      echo "  waiting for the air unit on adb"
      if timeout 240 adb -s "$s" wait-for-device && sleep 15 && fw_air_hook "$s"; then AIR+=("$s")
      else fail "the air unit is not back on adb: run this script again to install the router"; fi
    else
      echo "  On the handheld: activate it (16-digit key, Wi-Fi), pair it with the air unit and enable USB"
      echo "  debugging again, then run this script again to install the router app and set its name."
    fi
  done
  if [ ${#AIR[@]} -eq 0 ] && [ ${#GROUND[@]} -eq 0 ]; then echo "Done."; exit 0; fi
fi

for s in "${AIR[@]}"; do update_air "$s"; done
for s in "${GROUND[@]}"; do update_ground "$s"; done
echo "Done. Check the link with herelink_check.sh or link_stats.py"
