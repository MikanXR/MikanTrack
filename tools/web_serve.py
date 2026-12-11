#!/usr/bin/env python3
"""Serves the browser tracker from the source tree, cross-origin isolated, on localhost.

    python tools/web_serve.py [--port 8817] [--build build-web] [--models <dir> ...] [--release <dir>]
        [--take <recording.jsonl> --reference <native.bin> --out <web.bin> [--vrm <file.vrm>]]
        [--audio <recording.jsonl> --audio-reference <native.json> --audio-out <web.json>]

URL paths:
    /                       web/ (the page loader, the workers, test.html, parity.html)
    /mikantrack_web.*       the module from the web build tree
    /ort/                   deps-web/onnxruntime-web (tools/setup_web.py)
    /webcam_table.json      resources/calibration/webcam_table.json
    /models/                the first --models folder that holds the file, then
                            deps-web/models/ (tools/web_models.py), then models/

With --release, every path is served from that folder alone: a release folder
tools/package_web.py wrote, as a host would serve it.

With --take, the parity page's take:
    /take/info.json         the recorded project, the rig, the frame size and the frame list.
                            The frames and their times are read from --reference, the file
                            --front-camera-datagrams wrote for the take.
    /take/avatar.vrm        the recorded avatar, or --vrm
    /take/frame/<index>     one raw frame decoded to RGBA rows (needs opencv-python)
    POST /take/result       written to --out
    POST /take/summary      printed

With --audio, the parity page's audio clip (parity.html?audio=1):
    /audio/info.json        the recorded project, and the silence that pads the clip onto the
                            live hop grid, read from --audio-reference, the JSON --replay-audio
                            wrote for the recording
    /audio/samples          the recording's audio sidecar as 32-bit floats, mono at 16 kHz
    POST /audio/result      written to --audio-out
"""

import argparse
import json
import mimetypes
import struct
import sys
import wave
from array import array
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

mimetypes.add_type("text/javascript", ".mjs")
mimetypes.add_type("application/wasm", ".wasm")


def read_reference_frames(path):
    data = Path(path).read_bytes()
    if data[:4] != b"MTDG":
        raise SystemExit(f"{path} is not a datagram file")
    frames = []
    offset = 8
    while offset < len(data):
        frame_index, timestamp_ms, packet_count = struct.unpack_from("<qdI", data, offset)
        offset += 20
        for _ in range(packet_count):
            (size,) = struct.unpack_from("<I", data, offset)
            offset += 4 + size
        frames.append({"index": frame_index, "timestampMs": timestamp_ms})
    return frames


class Take:
    def __init__(self, args):
        import cv2  # only a take needs it

        self.cv2 = cv2
        recording = Path(args.take)
        with recording.open("r", encoding="utf-8") as file:
            header = json.loads(file.readline())
        config = header["appConfig"]
        self.frame_dir = recording.with_name(recording.stem + "_frames")
        self.camera_index = int(config.get("frontCamera", {}).get("cameraIndex", 0))
        self.vrm = Path(args.vrm or config["avatar"]["modelPath"])
        rig = self.vrm.with_name(self.vrm.stem + ".mikanrig.json")
        frames = read_reference_frames(args.reference)
        first = cv2.imread(str(self.frame_path(frames[0]["index"])), cv2.IMREAD_COLOR)
        self.info = json.dumps({
            "configJson": json.dumps(config),
            "rigJson": rig.read_text(encoding="utf-8") if rig.exists() else "",
            "width": first.shape[1],
            "height": first.shape[0],
            "frames": frames,
        }).encode()
        self.out = Path(args.out)

    def frame_path(self, frame_index):
        return self.frame_dir / f"cam{self.camera_index}_{frame_index}.jpg"

    def frame_rgba(self, frame_index):
        image = self.cv2.imread(str(self.frame_path(frame_index)), self.cv2.IMREAD_COLOR)
        return self.cv2.cvtColor(image, self.cv2.COLOR_BGR2RGBA).tobytes()


class AudioClip:
    def __init__(self, args):
        recording = Path(args.audio)
        with recording.open("r", encoding="utf-8") as file:
            header = json.loads(file.readline())
        reference = json.loads(Path(args.audio_reference).read_text(encoding="utf-8"))
        with wave.open(str(recording.with_suffix(".wav"))) as clip:
            if clip.getnchannels() != 1 or clip.getsampwidth() != 2 or clip.getframerate() != 16000:
                raise SystemExit("the audio sidecar is not 16-bit mono at 16 kHz")
            pcm = array("h", clip.readframes(clip.getnframes()))
        self.samples = array("f", (value / 32768.0 for value in pcm)).tobytes()
        self.info = json.dumps({
            "configJson": json.dumps(header["appConfig"]),
            "padSamples": reference["alignment"]["padSamples"],
        }).encode()
        self.out = Path(args.audio_out)


def make_handler(args, take, audio):
    model_dirs = [Path(folder) for folder in args.models] + [ROOT / "deps-web" / "models", ROOT / "models"]
    release_dir = Path(args.release).resolve() if args.release else None
    build_dir = (ROOT / args.build).resolve()

    def resolve(url_path):
        if release_dir is not None:
            return release_dir / (url_path[1:] or "test.html")
        if url_path.startswith("/mikantrack_web."):
            return build_dir / url_path[1:]
        if url_path == "/webcam_table.json":
            return ROOT / "resources" / "calibration" / "webcam_table.json"
        if url_path.startswith("/ort/"):
            return ROOT / "deps-web" / "onnxruntime-web" / url_path[5:]
        if url_path.startswith("/models/"):
            for folder in model_dirs:
                if (folder / url_path[8:]).is_file():
                    return folder / url_path[8:]
            return None
        return ROOT / "web" / (url_path[1:] or "test.html")

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format, *arguments):
            pass

        def reply(self, status, body, content_type="application/octet-stream"):
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cross-Origin-Opener-Policy", "same-origin")
            self.send_header("Cross-Origin-Embedder-Policy", "require-corp")
            self.send_header("Cross-Origin-Resource-Policy", "same-origin")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            url_path = self.path.split("?", 1)[0]
            if ".." in url_path:
                return self.reply(400, b"")
            if url_path.startswith("/take/"):
                if take is None:
                    return self.reply(404, b"no take")
                if url_path == "/take/info.json":
                    return self.reply(200, take.info, "application/json")
                if url_path == "/take/avatar.vrm":
                    return self.reply(200, take.vrm.read_bytes())
                if url_path.startswith("/take/frame/"):
                    return self.reply(200, take.frame_rgba(int(url_path[12:])))
                return self.reply(404, b"")
            if url_path.startswith("/audio/"):
                if audio is None:
                    return self.reply(404, b"no audio")
                if url_path == "/audio/info.json":
                    return self.reply(200, audio.info, "application/json")
                if url_path == "/audio/samples":
                    return self.reply(200, audio.samples)
                return self.reply(404, b"")
            path = resolve(url_path)
            if path is None or not path.is_file():
                return self.reply(404, b"not found")
            self.reply(200, path.read_bytes(), mimetypes.guess_type(path.name)[0] or "application/octet-stream")

        def do_POST(self):
            body = self.rfile.read(int(self.headers.get("Content-Length", "0")))
            if take is not None and self.path == "/take/result":
                take.out.write_bytes(body)
                print(f"wrote {take.out} ({len(body)} bytes)", flush=True)
                return self.reply(200, b"")
            if take is not None and self.path == "/take/summary":
                print("summary " + body.decode("utf-8", "replace"), flush=True)
                return self.reply(200, b"")
            if audio is not None and self.path == "/audio/result":
                audio.out.write_bytes(body)
                print(f"wrote {audio.out} ({len(body)} bytes)", flush=True)
                return self.reply(200, b"")
            self.reply(404, b"")

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, default=8817)
    parser.add_argument("--build", default="build-web", help="the web build tree, under the repo root")
    parser.add_argument("--models", action="append", default=[], help="a folder searched for model files")
    parser.add_argument("--release", help="a release folder to serve in place of the source tree")
    parser.add_argument("--take", help="a recording's .jsonl, with its raw frames beside it")
    parser.add_argument("--reference", help="the take's datagram file from --front-camera-datagrams")
    parser.add_argument("--out", help="where the browser's datagram file is written")
    parser.add_argument("--vrm", help="the avatar in place of the recorded one")
    parser.add_argument("--audio", help="a recording's .jsonl, with its audio sidecar beside it")
    parser.add_argument("--audio-reference", help="the recording's JSON from --replay-audio")
    parser.add_argument("--audio-out", help="where the browser's mouth frames are written")
    args = parser.parse_args()
    if args.take and not (args.reference and args.out):
        parser.error("--take needs --reference and --out")

    if args.audio and not (args.audio_reference and args.audio_out):
        parser.error("--audio needs --audio-reference and --audio-out")

    take = Take(args) if args.take else None
    audio = AudioClip(args) if args.audio else None
    server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(args, take, audio))
    print(f"serving http://127.0.0.1:{args.port}/", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
