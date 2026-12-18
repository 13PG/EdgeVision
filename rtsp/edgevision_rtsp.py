#!/usr/bin/env python3
"""Publish the monitor's loopback preview as RTSP over TCP using RK3568 MPP."""

import argparse
from contextlib import ExitStack
import logging
import os
from pathlib import Path
import select
import signal
import socket
import subprocess
import threading
import time
import urllib.error
import urllib.request

import gi

gi.require_version("Gst", "1.0")
gi.require_version("GstRtsp", "1.0")
gi.require_version("GstRtspServer", "1.0")
from gi.repository import GLib, Gst, GstRtsp, GstRtspServer


def bounded_number(low, high):
    def parse(text):
        value = int(text)
        if not low <= value <= high:
            raise argparse.ArgumentTypeError(f"expected {low}–{high}")
        return value
    return parse


def frames(stream, expected_size):
    for boundary in iter(lambda: stream.readline(1024), b""):
        if not boundary.startswith(b"--edgevisionframe"):
            continue
        size = 0
        for _ in range(16):
            header = stream.readline(1024)
            if header == b"\r\n":
                break
            if not header or not header.endswith(b"\r\n"):
                raise ValueError("incomplete preview part header")
            if header.lower().startswith(b"content-length:"):
                size = int(header.split(b":", 1)[1])
        else:
            raise ValueError("too many preview part headers")
        if not 0 < size <= 4 * 1024 * 1024 or (expected_size is not None and size != expected_size):
            raise ValueError("invalid preview frame size")
        frame = stream.read(size)
        if len(frame) != size:
            raise ValueError("incomplete preview frame")
        yield frame


def write_frame(pipe_fd, frame, stopping):
    data = memoryview(frame)
    deadline = time.monotonic() + 3
    while data and not stopping.is_set():
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("encoder input stopped accepting frames")
        _, ready, _ = select.select([], [pipe_fd], [], min(0.25, remaining))
        if ready:
            try:
                data = data[os.write(pipe_fd, data):]
            except BlockingIOError:
                continue


def start(stack, command, **pipes):
    process = subprocess.Popen(command, **pipes)

    def stop():
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        for pipe in (process.stdin, process.stdout):
            if pipe is not None:
                pipe.close()

    stack.callback(stop)
    return process


def open_preview(args):
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    formats = ("nv12", "mjpg") if args.input == "auto" else (args.input,)
    for image_format in formats:
        url = f"http://127.0.0.1:{args.preview_port}/stream.{image_format}"
        request = urllib.request.Request(url, headers={"Accept": "multipart/x-mixed-replace"})
        try:
            return opener.open(request, timeout=5), image_format, url
        except urllib.error.HTTPError as error:
            if image_format != "nv12" or args.input != "auto" or error.code != 404:
                raise
            error.close()
    raise RuntimeError("no compatible preview")


def publish(args, relay_port, stopping):
    response, image_format, url = open_preview(args)
    raw = image_format == "nv12"
    with response, ExitStack() as stack:
        decoder = None
        if not raw:
            decoder = start(stack, [
                "gst-launch-1.0", "-q", "fdsrc", "fd=0", "!", "jpegparse",
                "!", "jpegdec", "!", "videoconvert", "!", "videoscale",
                "!", "video/x-raw,format=NV12,width=640,height=480",
                "!", "fdsink", "fd=1", "sync=false",
            ], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        encoder = start(stack, [str(args.encoder), str(args.fps), str(args.bitrate)],
                        stdin=subprocess.PIPE if raw else decoder.stdout, stdout=subprocess.PIPE)
        if decoder:
            decoder.stdout.close()
        relay = start(stack, [
            "gst-launch-1.0", "-q", "fdsrc", "fd=0", "do-timestamp=true",
            "!", "h264parse", "!", "rtph264pay", "pt=96", "config-interval=-1",
            "!", "udpsink", "host=127.0.0.1", f"port={relay_port}", "sync=false", "async=false",
        ], stdin=encoder.stdout)
        encoder.stdout.close()

        fd = (encoder if raw else decoder).stdin.fileno()
        os.set_blocking(fd, False)
        next_frame = 0.0
        interval = 1 / args.fps
        logging.info("已连接监控预览 %s", url)
        expected_size = 640 * 480 * 3 // 2 if raw else None
        for frame in frames(response, expected_size):
            if stopping.is_set():
                return
            for label, process in (("JPEG", decoder), ("MPP", encoder), ("RTP", relay)):
                if process is not None and process.poll() is not None:
                    raise RuntimeError(f"{label} process exited ({process.returncode})")
            now = time.monotonic()
            if now + 0.004 < next_frame:
                continue
            write_frame(fd, frame, stopping)
            next_frame = max(next_frame + interval, now + interval * 0.5)
        raise RuntimeError("monitor preview connection closed")


def supervise(args, relay_port, stopping):
    while not stopping.is_set():
        try:
            publish(args, relay_port, stopping)
        except (OSError, ValueError, RuntimeError) as error:
            if not stopping.is_set():
                logging.warning("视频链路中断，将重试：%s", error)
        stopping.wait(2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preview-port", type=bounded_number(1, 65535), default=8080)
    parser.add_argument("--port", type=bounded_number(1, 65535), default=8554)
    parser.add_argument("--fps", type=bounded_number(1, 12), default=8)
    parser.add_argument("--input", choices=("auto", "nv12", "mjpg"), default="auto")
    parser.add_argument("--bitrate", type=bounded_number(64000, 8000000), default=500000)
    parser.add_argument("--encoder", type=Path,
                        default=Path(__file__).resolve().with_name("edgevision-mpp-encode"))
    args = parser.parse_args()
    args.encoder = args.encoder.resolve()
    if not os.access(args.encoder, os.X_OK):
        parser.error(f"MPP encoder is not executable: {args.encoder}")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", 0))
        relay_port = probe.getsockname()[1]

    Gst.init(None)
    server = GstRtspServer.RTSPServer.new()
    server.set_address("127.0.0.1")
    server.set_service(str(args.port))
    factory = GstRtspServer.RTSPMediaFactory.new()
    factory.set_shared(True)
    factory.set_protocols(GstRtsp.RTSPLowerTrans.TCP)
    factory.set_launch(
        f"( udpsrc address=127.0.0.1 port={relay_port} "
        'caps="application/x-rtp,media=video,encoding-name=H264,payload=96,clock-rate=90000" '
        "! rtph264depay ! h264parse ! rtph264pay name=pay0 pt=96 config-interval=-1 )"
    )
    server.get_mount_points().add_factory("/live", factory)
    pool = server.get_session_pool()
    pool.set_max_sessions(8)

    def cleanup_sessions():
        pool.cleanup()
        return GLib.SOURCE_CONTINUE

    GLib.timeout_add_seconds(5, cleanup_sessions)
    if not server.attach(None):
        raise RuntimeError(f"could not bind 127.0.0.1:{args.port}")

    loop = GLib.MainLoop()
    stopping = threading.Event()

    def stop():
        stopping.set()
        loop.quit()
        return GLib.SOURCE_REMOVE

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        GLib.unix_signal_add(GLib.PRIORITY_DEFAULT, sig, stop)
    worker = threading.Thread(target=supervise, args=(args, relay_port, stopping), name="MPP publisher")
    worker.start()
    logging.info("RTSP 已监听 rtsp://127.0.0.1:%d/live", args.port)
    try:
        loop.run()
    finally:
        stopping.set()
        worker.join()


if __name__ == "__main__":
    main()
