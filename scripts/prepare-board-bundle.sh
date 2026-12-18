#!/bin/sh
# Assemble installable files on the target RK3568 Ubuntu BSP.
set -eu

if [ "$#" -lt 3 ] || [ "$#" -gt 4 ]; then
    echo "Usage: $0 ARM64_EDGEVISIOND RK356X_MODEL OUTPUT_DIR [MPU6050_MODULE]" >&2
    exit 2
fi
if [ "$(uname -m)" != aarch64 ]; then
    echo "Run this script on the ARM64 board with the matching Rockchip MPP headers" >&2
    exit 1
fi

root=$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)
binary=$1
model=$2
output=$3
module=${4:-}
for asset in "$binary" "$model"; do
    test -r "$asset"
done
if [ -n "$module" ]; then test -r "$module"; fi
test -r /usr/include/rockchip/rk_mpi.h

temp=$(mktemp -d)
trap 'rm -rf -- "$temp"' EXIT
bundle="$temp/bundle"
mkdir -p "$bundle/runtime/lib"
install -m 0755 "$binary" "$bundle/edgevisiond-v7"
install -m 0644 "$model" "$bundle/yolov5s-640-640.rknn"
if [ -n "$module" ]; then
    install -m 0644 "$module" "$bundle/edge_mpu6050.ko"
fi
cp "$root"/deploy/* "$root/rtsp/edgevision_rtsp.py" "$bundle/"
cc -std=gnu11 -O2 -Wall -Wextra -Werror -I/usr/include/rockchip \
    "$root/rtsp/mpp_encoder.c" -lrockchip_mpp -o "$bundle/edgevision-mpp-encode"

(
    cd "$temp"
    apt-get download libgstrtspserver-1.0-0 gir1.2-gst-rtsp-server-1.0
)
for package in "$temp"/*.deb; do
    dpkg-deb -x "$package" "$temp/runtime"
done
cp -a "$temp/runtime/usr/lib/aarch64-linux-gnu/." "$bundle/runtime/lib/"
(
    cd "$bundle"
    find -L . -type f -print0 | LC_ALL=C sort -z | xargs -0 sha256sum > "$temp/SHA256SUMS"
    cp "$temp/SHA256SUMS" .
)
mkdir -- "$output"
cp -a "$bundle/." "$output/"
printf 'Deployment bundle ready: %s\n' "$output"
