#!/usr/bin/env python3
"""Show the OAK-D Lite colour camera full screen on the Pi's video output.

OAK-D --USB--> Pi --composite wires--> VTX ~~5.8 GHz~~> EV800 goggles

The picture is written straight to the Linux framebuffer (/dev/fb0), so it
works on a Pi with no desktop (text console). Your user must be in the
"video" group:  sudo usermod -aG video $USER   (then log in again).

    python3 tools/oak_ev800.py                      # OAK-D -> screen
    python3 tools/oak_ev800.py --test               # test picture -> screen
    python3 tools/oak_ev800.py --test --save a.png  # no hardware at all

Options: --fb /dev/fb1 (other screen), --margin 5 (% black border, if the
goggles cut off the edges), --screen-aspect 1.333 (shape of the TV picture).
Ctrl+C to quit. Do not run it while another program is using the OAK-D.
"""
import argparse
import sys
import time
from pathlib import Path

import cv2
import numpy as np

CAM_W, CAM_H, CAM_FPS = 640, 480, 30


def fit_to_screen(frame, width, height, screen_aspect, margin_pct):
    """Black width x height picture with the frame centred, not stretched.

    Analog pixels are not square (PAL is 720x576 shown as 4:3), so the shape
    is worked out on the real screen, not in pixel counts.
    """
    usable = 1.0 - 2.0 * margin_pct / 100.0
    pixel_aspect = screen_aspect / (width / height)    # width / height of a pixel
    frame_aspect = frame.shape[1] / frame.shape[0]
    w = width * usable
    h = w * pixel_aspect / frame_aspect
    if h > height * usable:
        h = height * usable
        w = h * frame_aspect / pixel_aspect
    w, h = int(round(w)), int(round(h))
    screen = np.zeros((height, width, 3), np.uint8)
    x, y = (width - w) // 2, (height - h) // 2
    screen[y:y + h, x:x + w] = cv2.resize(frame, (w, h))
    return screen


def to_framebuffer_bytes(screen, bits_per_pixel, stride):
    """BGR picture -> the framebuffer's byte layout, one row every `stride` bytes."""
    if bits_per_pixel == 32:
        pixels = cv2.cvtColor(screen, cv2.COLOR_BGR2BGRA)
    elif bits_per_pixel == 16:
        pixels = cv2.cvtColor(screen, cv2.COLOR_BGR2BGR565)
    else:
        raise ValueError(f"unsupported framebuffer: {bits_per_pixel} bits per pixel")
    rows = pixels.reshape(screen.shape[0], -1)
    out = np.zeros((screen.shape[0], stride), np.uint8)
    out[:, :rows.shape[1]] = rows
    return out.tobytes()


class Framebuffer:
    def __init__(self, device):
        info = Path("/sys/class/graphics") / Path(device).name
        self.width, self.height = (
            int(v) for v in (info / "virtual_size").read_text().split(","))
        self.bpp = int((info / "bits_per_pixel").read_text())
        self.stride = int((info / "stride").read_text())
        self.file = open(device, "r+b", buffering=0)

    def show(self, screen):
        self.file.seek(0)
        self.file.write(to_framebuffer_bytes(screen, self.bpp, self.stride))


def test_frames():
    """Colour bars with a moving line, to check the screen without a camera."""
    colours = [(255, 255, 255), (0, 255, 255), (255, 255, 0), (0, 255, 0),
               (255, 0, 255), (0, 0, 255), (255, 0, 0), (0, 0, 0)]
    bars = np.zeros((CAM_H, CAM_W, 3), np.uint8)
    for i, colour in enumerate(colours):
        bars[:, i * CAM_W // 8:(i + 1) * CAM_W // 8] = colour
    cv2.rectangle(bars, (0, 0), (CAM_W - 1, CAM_H - 1), (128, 128, 128), 4)
    n = 0
    while True:
        frame = bars.copy()
        x = (n * 8) % CAM_W
        cv2.line(frame, (x, 0), (x, CAM_H), (128, 128, 128), 6)
        yield frame
        n += 1
        time.sleep(1.0 / CAM_FPS)


def oak_frames():
    """Newest OAK-D colour frames. Old frames are dropped, so no lag builds up."""
    import depthai as dai           # here, so --test works without depthai

    while True:
        try:
            with dai.Pipeline() as pipeline:
                camera = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
                queue = camera.requestOutput(
                    (CAM_W, CAM_H), type=dai.ImgFrame.Type.BGR888i, fps=CAM_FPS
                ).createOutputQueue(maxSize=1, blocking=False)
                pipeline.start()
                print("OAK-D running")
                while pipeline.isRunning():
                    yield queue.get().getCvFrame()
        except RuntimeError as error:
            print(f"OAK-D not available: {error}", file=sys.stderr)
        print("trying the OAK-D again in 2 s", file=sys.stderr)
        time.sleep(2.0)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--fb", default="/dev/fb0", help="framebuffer device")
    parser.add_argument("--test", action="store_true", help="colour bars, no camera")
    parser.add_argument("--save", metavar="PNG",
                        help="save one 720x576 screen picture to a file and quit")
    parser.add_argument("--margin", type=float, default=0.0, help="black border, percent")
    parser.add_argument("--screen-aspect", type=float, default=4 / 3,
                        help="width / height of the picture as seen")
    args = parser.parse_args()

    frames = test_frames() if args.test else oak_frames()

    if args.save:
        screen = fit_to_screen(next(frames), 720, 576, args.screen_aspect, args.margin)
        if not cv2.imwrite(args.save, screen):
            sys.exit(f"could not write {args.save}")
        print(f"saved {args.save}")
        return

    try:
        fb = Framebuffer(args.fb)
    except PermissionError:
        sys.exit(f"no permission for {args.fb}: sudo usermod -aG video $USER, log in again")
    except FileNotFoundError:
        sys.exit(f"{args.fb} does not exist (no screen output on this machine?)")
    print(f"{args.fb}: {fb.width}x{fb.height}, {fb.bpp} bit")

    try:
        for frame in frames:
            fb.show(fit_to_screen(frame, fb.width, fb.height,
                                  args.screen_aspect, args.margin))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
