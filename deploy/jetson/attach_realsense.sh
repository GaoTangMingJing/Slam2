#!/usr/bin/env bash
# Run on the Jetson host after plugging in the D435i and before starting its driver.
set -euo pipefail

usb_device=$(lsusb -d 8086:0b3a | awk 'NR == 1 {
    sub(/:$/, "", $4)
    print "/dev/bus/usb/" $2 "/" $4
}') || true
if [[ ! -c "$usb_device" ]]; then
    echo 'No D435i found on the Jetson. Connect it and try again.' >&2
    exit 1
fi

usb_path=$(udevadm info -q path -n "$usb_device")
devices=()
video_count=0
for path in /dev/video[0-9]* /dev/media[0-9]*; do
    [[ -c "$path" ]] || continue
    device_path=$(udevadm info -q path -n "$path")
    [[ "$device_path" == "$usb_path/"* ]] || continue
    devices+=("${path##*/}")
    if [[ "$path" == /dev/video* ]]; then
        video_count=$((video_count + 1))
    fi
done
if (( video_count == 0 )); then
    echo 'D435i video devices are not ready. Try again after USB enumeration.' >&2
    exit 1
fi

docker exec -i --user 0 slam2 bash -s -- "${devices[@]}" <<'CONTAINER'
set -euo pipefail
for device in "$@"; do
    if [[ ! -c "/host-dev/$device" ]] ||
        { [[ -e "/dev/$device" || -L "/dev/$device" ]] &&
          [[ "$(readlink "/dev/$device")" != "/host-dev/$device" ]]; }; then
        echo "Cannot expose /dev/$device in slam2" >&2
        exit 1
    fi
done

for path in /dev/video[0-9]* /dev/media[0-9]*; do
    if [[ -L "$path" && "$(readlink "$path")" == "/host-dev/${path##*/}" ]]; then
        rm -- "$path"
    fi
done
for device in "$@"; do
    ln -s -- "/host-dev/$device" "/dev/$device"
done
printf 'D435i attached to slam2: %s\n' "$*"
CONTAINER
