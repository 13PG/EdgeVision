#!/bin/sh
# Install the release bundle, or build a deployment using the V6 assets on this board.
set -eu

check=0
if [ "${1:-}" = --check ]; then
    check=1
    shift
fi
if [ "$#" -ne 2 ] || { [ "$check" = 0 ] && [ "$(id -u)" -ne 0 ]; }; then
    echo "Usage: $0 [--check] --bundle CAMERA_DEVICE | V6_HOME CAMERA_DEVICE" >&2
    exit 2
fi

here=$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd)
camera=$2
if [ "$1" = --bundle ]; then
    (cd "$here" && sha256sum -c SHA256SUMS)
    model="$here/yolov5s-640-640.rknn"
    mpp_encoder="$here/edgevision-mpp-encode"
    runtime="$here/runtime/lib"
    legacy_events=${EDGEVISION_MIGRATE_FROM:-}
else
    v6_home=$1
    model="$v6_home/rknn_yolov5_demo_Linux/model/RK356X/yolov5s-640-640.rknn"
    mpp_encoder="$v6_home/edgevision-v6-rtsp/edgevision-mpp-encode"
    runtime="$v6_home/edgevision-v6-rtsp/runtime/usr/lib/aarch64-linux-gnu"
    legacy_events="$v6_home/edgevision-events-v6"
fi
case "$camera" in
    /dev/video*|/dev/v4l/by-id/*) ;;
    *) echo "Expected a V4L2 capture device or its stable by-id link" >&2; exit 2 ;;
esac
case "$camera" in
    *[!a-zA-Z0-9_./:-]*) echo "Unsupported character in camera device path" >&2; exit 2 ;;
esac

for asset in "$here/edgevisiond-v7" "$here/edgevision_rtsp.py" "$here/edgevision-outputs" \
    "$here/edgevision-imu" "$here/edgevision.service" "$here/edgevision-rtsp.service" "$model" "$mpp_encoder" \
    "$runtime/libgstrtspserver-1.0.so.0" "$runtime/girepository-1.0/GstRtspServer-1.0.typelib"; do
    if [ ! -r "$asset" ]; then echo "Missing deployment input: $asset" >&2; exit 1; fi
done
for group in video render i2c; do getent group "$group" >/dev/null; done
if [ "$check" = 1 ]; then
    for program in "$here/edgevisiond-v7" "$mpp_encoder"; do
        links=$(ldd "$program")
        case "$links" in
            *'not found'*) printf '%s\n' "$links" >&2; exit 1 ;;
        esac
    done
    if [ -f "$here/edge_mpu6050.ko" ]; then
        vermagic=$(modinfo -F vermagic "$here/edge_mpu6050.ko")
        test "${vermagic%% *}" = "$(uname -r)"
    fi
    test -c "$camera"
    printf 'Bundle inputs and BSP dependencies verified for %s\n' "$camera"
    exit 0
fi

if systemctl is-active --quiet edgevision.service || systemctl is-active --quiet edgevision-rtsp.service; then
    echo "Stop both EdgeVision services before replacing their installed files" >&2
    exit 1
fi

if ! getent passwd edgevision >/dev/null; then
    useradd --system --user-group --home-dir /var/lib/edgevision --shell /usr/sbin/nologin edgevision
fi
install -d -o root -g root -m 0755 /opt/edgevision/bin /opt/edgevision/model /opt/edgevision/runtime/lib
install -d -o root -g edgevision -m 0750 /etc/edgevision
install -d -o edgevision -g edgevision -m 0750 /var/lib/edgevision

put() {
    temp=$(mktemp "$(dirname -- "$3")/.edgevision.XXXXXX")
    if ! install -m "$1" -o root -g root "$2" "$temp" || ! mv -f -- "$temp" "$3"; then
        rm -f -- "$temp"
        return 1
    fi
}

put 0755 "$here/edgevisiond-v7" /opt/edgevision/bin/edgevisiond
put 0755 "$here/edgevision-outputs" /opt/edgevision/bin/edgevision-outputs
put 0755 "$here/edgevision-imu" /opt/edgevision/bin/edgevision-imu
put 0755 "$mpp_encoder" /opt/edgevision/bin/edgevision-mpp-encode
put 0644 "$here/edgevision_rtsp.py" /opt/edgevision/bin/edgevision_rtsp.py
put 0644 "$model" /opt/edgevision/model/yolov5s-640-640.rknn
cp -a "$runtime/." /opt/edgevision/runtime/lib/
chown -hR root:root /opt/edgevision/runtime

imu=0
if [ -f "$here/edge_mpu6050.ko" ]; then
    vermagic=$(modinfo -F vermagic "$here/edge_mpu6050.ko" || true)
    if [ "${vermagic%% *}" = "$(uname -r)" ]; then
        install -d -o root -g root -m 0755 /opt/edgevision/drivers
        put 0644 "$here/edge_mpu6050.ko" /opt/edgevision/drivers/edge_mpu6050.ko
        imu=1
    else
        echo "MPU6050 module does not match the running kernel; optional IMU disabled" >&2
    fi
fi

if [ ! -e /etc/edgevision/board.env ]; then
    (umask 022; set -C
     printf 'EDGEVISION_CAMERA=%s\nEDGEVISION_MPU6050=%s\n' "$camera" "$imu" > /etc/edgevision/board.env)
fi
if [ ! -e /etc/edgevision/ack-token ]; then
    temp=$(mktemp /etc/edgevision/.ack-token.XXXXXX)
    if ! openssl rand -hex 32 > "$temp" || ! chown root:edgevision "$temp" || \
       ! chmod 0640 "$temp" || ! mv -n -- "$temp" /etc/edgevision/ack-token; then
        rm -f -- "$temp"
        exit 1
    fi
    rm -f -- "$temp"
fi

if [ ! -e /var/lib/edgevision/events ]; then
    copy=$(mktemp -d /var/lib/edgevision/.events.XXXXXX)
    trap 'rm -rf -- "$copy"' EXIT
    if [ -n "$legacy_events" ] && [ -d "$legacy_events" ]; then
        cp -a "$legacy_events/." "$copy/"
    fi
    chown -hR edgevision:edgevision "$copy"
    chmod 0750 "$copy"
    mv -T -- "$copy" /var/lib/edgevision/events
    trap - EXIT
fi

put 0644 "$here/edgevision.service" /etc/systemd/system/edgevision.service
put 0644 "$here/edgevision-rtsp.service" /etc/systemd/system/edgevision-rtsp.service
systemd-analyze verify /etc/systemd/system/edgevision.service /etc/systemd/system/edgevision-rtsp.service
systemctl daemon-reload
