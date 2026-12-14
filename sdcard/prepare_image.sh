#!/usr/bin/env bash
# Install the HRI payload onto the Duckiebot SD card IMAGE inside WSL, then build a patch of
# only the changed 1 MiB blocks for write_patch.ps1 to put on the physical card.
#
#   sudo bash sdcard/prepare_image.sh unpack    # gz -> sparse raw image, verify SHA-256 of the backup
#   sudo bash sdcard/prepare_image.sh extend    # pad the image with zeros to the full card size (see below)
#   sudo bash sdcard/prepare_image.sh hash      # per-block hashes of the untouched image
#   sudo bash sdcard/prepare_image.sh mount     # loop-mount the APP (ext4) partition read-write
#   sudo bash sdcard/prepare_image.sh inspect   # read-only report: Jetson/L4T, containers, OpenCV, network
#   sudo bash sdcard/prepare_image.sh install   # copy payload + enable duckie-hri-setup.service
#   sudo bash sdcard/prepare_image.sh umount    # unmount + read-only fsck
#   sudo bash sdcard/prepare_image.sh diff      # patch of changed blocks -> $PATCH_DIR
#   sudo bash sdcard/prepare_image.sh clean     # delete the raw image from WSL (frees ~disk)
#
# Why extend: the backup tool read the card by its Windows CHS geometry (63861073920 bytes), so the
# last 3.3 MiB of the card are not in the backup. The GPT and the APP ext4 both end there, so Linux
# will not see the partitions of the short image. On 2026-12-02 that tail was checked to be FREE ext4
# blocks (last block group, all free), so zero padding is exact for the filesystem. write_patch.ps1
# still checks every target block on the real card before writing, the padded tail included.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Windows profile folder as WSL sees it (override: WIN_HOME=/mnt/c/Users/<name>, or set GZ / PATCH_DIR).
_wp="$(/mnt/c/Windows/System32/cmd.exe /c 'echo %USERPROFILE%' 2>/dev/null | tr -d '\r' || true)"
case "$_wp" in [A-Za-z]:\\*) _wp="$(wslpath "$_wp" 2>/dev/null || true)" ;; *) _wp="" ;; esac
WIN_HOME="${WIN_HOME:-$_wp}"
GZ="${GZ:-${WIN_HOME:-/mnt/c/Users/CHANGE_ME}/robo_yedek.img.gz}"
WORK="${WORK:-/var/tmp/duckie-sd}"
IMG="${WORK}/robo.img"
MNT="${WORK}/mnt"
PATCH_DIR="${PATCH_DIR:-${WIN_HOME:-/mnt/c/Users/CHANGE_ME}/duckie_sd_patch}"
DEST_REL="home/duckie/duckie_teleop"
CARD_SIZE="${CARD_SIZE:-63864569856}"   # bytes of the physical card (Get-Disk 1 .Size)

die() { echo "ERROR: $*" >&2; exit 1; }
[ "$(id -u)" = "0" ] || die "run with sudo"
mkdir -p "$WORK" "$MNT"

loopdev() { losetup -j "$IMG" | head -n1 | cut -d: -f1; }

app_part() {  # the APP partition: ext4 labelled APP, else the largest ext4 partition
  local loop="$1" p best="" bestsz=0 sz
  for p in "${loop}"p*; do
    [ "$(blkid -o value -s TYPE "$p" 2>/dev/null)" = "ext4" ] || continue
    [ "$(blkid -o value -s LABEL "$p" 2>/dev/null)" = "APP" ] && { echo "$p"; return; }
    sz=$(blockdev --getsize64 "$p")
    [ "$sz" -gt "$bestsz" ] && { best="$p"; bestsz="$sz"; }
  done
  echo "$best"
}

case "${1:-}" in
unpack)
  [ -f "$GZ" ] || die "backup not found: $GZ"
  [ -f "${GZ}.sha256" ] || die "${GZ}.sha256 missing: is the backup finished (log says DONE)?"
  echo "Free in ${WORK}: $(df -h --output=avail "$WORK" | tail -n1) (image is sparse; actual use < 59.5 GB)"
  echo "Decompressing (sparse)..."
  gzip -dc "$GZ" | dd of="$IMG" bs=4M conv=sparse iflag=fullblock status=progress
  want="$(awk '{print $1}' "${GZ}.sha256")"
  echo "Verifying SHA-256 against the backup log..."
  got="$(sha256sum "$IMG" | awk '{print $1}')"
  [ "$got" = "$want" ] || die "SHA-256 mismatch: image $got vs backup $want"
  echo "OK: image matches the card backup ($got)"
  ;;
extend)
  [ -f "$IMG" ] || die "run unpack first"
  [ -z "$(loopdev)" ] || die "image is attached; run umount first"
  sz=$(stat -c %s "$IMG")
  [ "$sz" -le "$CARD_SIZE" ] || die "image ($sz) is larger than the card ($CARD_SIZE)"
  truncate -s "$CARD_SIZE" "$IMG"
  echo "Image padded from $sz to $CARD_SIZE bytes (+$(( (CARD_SIZE - sz) / 1024 )) KiB of zeros)"
  rm -f "${WORK}/orig.sha1"   # hashes of the short image no longer apply
  ;;
hash)
  [ -f "$IMG" ] || die "run unpack first"
  [ "$(stat -c %s "$IMG")" = "$CARD_SIZE" ] || die "image is not the card size: run extend first"
  [ -z "$(loopdev)" ] || die "image is attached; hash must be taken BEFORE mount"
  python3 "${REPO}/sdcard/blockhash.py" hash "$IMG" "${WORK}/orig.sha1"
  ;;
mount)
  [ -f "${WORK}/orig.sha1" ] || die "run hash first (needed to find changed blocks later)"
  loop="$(loopdev)"; [ -n "$loop" ] || loop="$(losetup -Pf --show "$IMG")"
  sleep 1
  part="$(app_part "$loop")"; [ -n "$part" ] || die "no ext4 partition found in image"
  mountpoint -q "$MNT" || mount -o noatime "$part" "$MNT"
  echo "Mounted $part ($(blkid -o value -s LABEL "$part")) at $MNT"
  ;;
inspect)
  mountpoint -q "$MNT" || die "run mount first"
  R="$MNT"
  echo "L4T      : $(head -n1 "$R/etc/nv_tegra_release" 2>/dev/null || echo unknown)"
  echo "OS       : $(. "$R/etc/os-release" && echo "$PRETTY_NAME")"
  echo "hostname : $(cat "$R/etc/hostname")"
  echo "duckie   : $(grep '^duckie:' "$R/etc/passwd" || echo 'no duckie user')"
  echo "disk     : $(df -h --output=avail,size "$MNT" | tail -n1)"
  echo "--- static IPs mentioned in network config"
  grep -rhoE "192\.168\.[0-9]+\.[0-9]+(/[0-9]+)?" "$R/etc/NetworkManager/system-connections" "$R/etc/netplan" "$R/etc/network" 2>/dev/null | sort -u || true
  echo "--- docker containers (name -> image)"
  for c in "$R"/var/lib/docker/containers/*/config.v2.json; do
    [ -f "$c" ] || continue
    python3 -c "import json,sys;d=json.load(open(sys.argv[1]));print('  %-28s %s' % (d['Name'].strip('/'), d['Config']['Image']))" "$c"
  done | sort
  echo "--- python / cv2 / numpy found in docker layers"
  find "$R/var/lib/docker/overlay2" -maxdepth 7 -type d \( -name cv2 -o -name numpy \) -path '*-packages*' 2>/dev/null \
    | sed -E 's#.*/overlay2/([0-9a-f]{8})[0-9a-f]*/(diff|merged)/#  layer \1: /#' | sort -u | head -n 20
  ls -d "$R"/var/lib/docker/overlay2/*/diff/usr/lib/python3.* 2>/dev/null | sed -E 's#.*/usr/lib/#  #' | sort | uniq -c
  echo "--- existing duckie_teleop files"
  ls -la "$R/home/duckie/" 2>/dev/null | grep -i teleop || echo "  none"
  ;;
install)
  mountpoint -q "$MNT" || die "run mount first"
  R="$MNT"
  uidgid="$(awk -F: '$1=="duckie"{print $3":"$4}' "$R/etc/passwd")"
  [ -n "$uidgid" ] || die "no duckie user in image"
  [ -f "${REPO}/models/res10_300x300_ssd_iter_140000_fp16.caffemodel" ] || die "models missing: run tools/fetch_models.sh"
  D="$R/$DEST_REL"
  mkdir -p "$D/models" "$D/wheels"
  # every server module (teleop, face detection, face identity, ...): hri-setup.sh copies $D/*.py
  install -m 0644 "${REPO}"/server/*.py "${REPO}/tools/duckie_selftest.py" "$D/"
  install -m 0755 "${REPO}/sdcard/hri-setup.sh" "${REPO}/sdcard/hri-test.sh" "$D/"
  # Full source snapshot for reference / laptop tools (models and wheels are already above)
  rm -rf "$D/src"; mkdir -p "$D/src"
  tar -C "$REPO" --exclude=.git --exclude=offline --exclude='*.caffemodel' --exclude=__pycache__ \
      -cf - . | tar -C "$D/src" --no-same-permissions -xf -
  # files from /mnt/c show up as 0777: normalize
  find "$D/src" -type d -exec chmod 0755 {} +
  find "$D/src" -type f -exec chmod 0644 {} +
  chmod 0755 "$D"/src/bin/* "$D"/src/*.sh "$D"/src/*/*.sh
  [ -f "$D/hri.env" ] || install -m 0644 "${REPO}/sdcard/hri.env" "$D/"   # keep edits made on the robot
  install -m 0644 "${REPO}"/models/* "$D/models/"
  install -m 0644 "${REPO}"/offline/wheels/*.whl "$D/wheels/" 2>/dev/null || echo "note: no wheels bundled"
  chown -R "$uidgid" "$D"
  install -m 0644 "${REPO}/sdcard/duckie-hri-setup.service" "$R/etc/systemd/system/duckie-hri-setup.service"
  mkdir -p "$R/etc/systemd/system/multi-user.target.wants"
  ln -sf /etc/systemd/system/duckie-hri-setup.service "$R/etc/systemd/system/multi-user.target.wants/duckie-hri-setup.service"
  # Fixed Ethernet IP for the laptop link (the image had none; see sdcard/hri-ethernet). NM ignores
  # keyfiles that are not root-owned 0600.
  install -m 0600 -o 0 -g 0 "${REPO}/sdcard/hri-ethernet" "$R/etc/NetworkManager/system-connections/hri-ethernet"
  sync
  echo "Ethernet profile: $(grep -E '^address1=' "$R/etc/NetworkManager/system-connections/hri-ethernet") on eth0"
  echo "Installed into /$DEST_REL (owner $uidgid) and enabled duckie-hri-setup.service:"
  ls -la "$D" "$D/models" "$D/wheels"
  ;;
umount)
  loop="$(loopdev)"
  mountpoint -q "$MNT" && { sync; umount "$MNT"; }
  if [ -n "$loop" ]; then
    part="$(app_part "$loop")"
    echo "Read-only filesystem check of $part:"
    e2fsck -fn "$part" || die "fsck reported problems: do NOT write this patch"
    losetup -d "$loop"
  fi
  echo "Unmounted."
  ;;
diff)
  [ -z "$(loopdev)" ] || die "run umount first"
  rm -rf "$PATCH_DIR"
  python3 "${REPO}/sdcard/blockhash.py" diff "$IMG" "${WORK}/orig.sha1" "$PATCH_DIR"
  echo "Next, in an ADMIN PowerShell on Windows:  sdcard\\write_patch.ps1 -Check   then   -Apply"
  ;;
clean)
  [ -z "$(loopdev)" ] || die "run umount first"
  rm -f "$IMG" "${WORK}/orig.sha1"
  echo "Removed raw image. (WSL's virtual disk does not shrink by itself; see docs/KURULUM_PLANI.md)"
  ;;
*)
  sed -n '2,14p' "$0"; exit 1 ;;
esac
