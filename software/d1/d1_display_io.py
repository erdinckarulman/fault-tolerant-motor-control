"""Screen and touch for Device 1.

FbScreen   draws a pygame surface into the SPI framebuffer (/dev/fb1, RGB565) and reads the
           XPT2046 touch controller through evdev. No X server and no desktop are needed.
Touch events are ("up", x, y) in screen pixels: a button acts when the finger lifts.
"""
import glob, json, os, time

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame

CAL_FILE = os.path.expanduser("~/a08_data/touch_cal.json")
TOUCH_NAME = "ADS7846"                        # evdev name of the XPT2046 touch controller
# Same screen model on both kits: --calibrate on the home kit, 05.12.2026. CAL_FILE overrides it if present.
DEFAULT_CAL = {"xmin": 3915.625, "xmax": 189.375, "ymin": 272.25, "ymax": 3789.75,
               "swap_xy": True, "invert_x": False, "invert_y": False}


def find_fb():
    """SPI framebuffer of the piscreen overlay: /dev/fb0 without HDMI, /dev/fb1 with HDMI."""
    for path in sorted(glob.glob("/sys/class/graphics/fb*")):
        name = open(os.path.join(path, "name")).read().strip().lower()
        if "ili" in name or "fb_" in name or "fbtft" in name:
            return "/dev/" + os.path.basename(path)
    raise RuntimeError("no SPI framebuffer found (check dtoverlay=piscreen in config.txt, ls /dev/fb*)")


def load_cal():
    try:
        return {**DEFAULT_CAL, **json.load(open(CAL_FILE))}
    except Exception:
        return dict(DEFAULT_CAL)


class FbScreen:
    BAND = 16                                 # rows per band; only changed bands are written

    def __init__(self):
        os.environ["SDL_VIDEODRIVER"] = "dummy"
        os.environ["SDL_AUDIODRIVER"] = "dummy"
        pygame.display.init()
        pygame.font.init()
        self.dev = find_fb()
        sysdir = "/sys/class/graphics/" + os.path.basename(self.dev)
        w, h = map(int, open(sysdir + "/virtual_size").read().strip().split(","))
        self.bpp = int(open(sysdir + "/bits_per_pixel").read())
        self.stride = int(open(sysdir + "/stride").read())
        if self.bpp != 16:
            raise RuntimeError(f"{self.dev}: {self.bpp} bpp, expected 16")
        self.phys = (w, h)
        self.rot = 0
        if h > w:                                   # portrait framebuffer: draw landscape, rotate on output
            self.rot = 90
            w, h = h, w
        self.size = (w, h)
        self.surface = pygame.Surface(self.size)
        self.s16 = pygame.Surface(self.phys, 0, 16, (0xF800, 0x07E0, 0x001F, 0))
        self.fb = open(self.dev, "r+b", buffering=0)
        self.prev = None
        self._open_touch()

    def _open_touch(self):
        import evdev
        self.ecodes = evdev.ecodes
        self.touch = None
        for p in evdev.list_devices():
            d = evdev.InputDevice(p)
            if TOUCH_NAME.lower() in d.name.lower():
                self.touch = d
                break
        if self.touch is None:
            print("d1_display_io: touch device not found, continuing without touch", flush=True)
        self.cal = load_cal()
        self.raw = [0, 0]

    def raw_to_screen(self, rx, ry):
        c, (w, h) = self.cal, self.size
        if c["swap_xy"]:
            rx, ry = ry, rx
        x = (rx - c["xmin"]) / ((c["xmax"] - c["xmin"]) or 1)    # xmin > xmax means an inverted axis
        y = (ry - c["ymin"]) / ((c["ymax"] - c["ymin"]) or 1)
        if c["invert_x"]:
            x = 1 - x
        if c["invert_y"]:
            y = 1 - y
        return int(min(max(x, 0), 1) * (w - 1)), int(min(max(y, 0), 1) * (h - 1))

    def events(self, raw=False):
        """Touch releases as ("up", x, y) in screen pixels; raw=True (calibration): raw values, no mapping."""
        out = []
        if self.touch is None:
            return out
        e = self.ecodes
        try:
            for ev in self.touch.read():
                if ev.type == e.EV_ABS and ev.code == e.ABS_X:
                    self.raw[0] = ev.value
                elif ev.type == e.EV_ABS and ev.code == e.ABS_Y:
                    self.raw[1] = ev.value
                elif ev.type == e.EV_KEY and ev.code == e.BTN_TOUCH and not ev.value:
                    out.append(("up", *(self.raw if raw else self.raw_to_screen(*self.raw))))
        except BlockingIOError:
            pass
        return out

    def present(self):
        """Convert to RGB565 and write only the bands that changed (SPI is slow on the Pi 1)."""
        src = pygame.transform.rotate(self.surface, self.rot) if self.rot else self.surface
        self.s16.blit(src, (0, 0))
        buf = self.s16.get_buffer().raw
        pitch = self.s16.get_pitch()
        w, h = self.phys
        if pitch != self.stride:
            buf = b"".join(buf[r * pitch:r * pitch + w * 2].ljust(self.stride, b"\0") for r in range(h))
        band = self.BAND * self.stride
        for off in range(0, len(buf), band):
            chunk = buf[off:off + band]
            if self.prev is None or self.prev[off:off + band] != chunk:
                self.fb.seek(off)
                self.fb.write(chunk)
        self.prev = buf

    def close(self):
        self.surface.fill((0, 0, 0))
        self.present()


def calibrate(screen):
    """Touch calibration: tap 3 crosses, the raw values give the scale, the offset and a swapped axis.
    Saves touch_cal.json (read by FbScreen at the next start)."""
    import pygame
    W, H = screen.size
    pts = [(int(W * .1), int(H * .1)), (int(W * .9), int(H * .1)), (int(W * .1), int(H * .9))]
    font, raw = pygame.font.Font(None, 24), []
    for x, y in pts:
        screen.surface.fill((0, 0, 0))
        pygame.draw.line(screen.surface, (255, 255, 255), (x - 12, y), (x + 12, y), 2)
        pygame.draw.line(screen.surface, (255, 255, 255), (x, y - 12), (x, y + 12), 2)
        screen.surface.blit(font.render("Tap the cross (use a stylus)", True, (255, 255, 255)), (W // 4, H // 2))
        screen.present()
        while not (ev := screen.events(raw=True)):
            time.sleep(0.02)
        raw.append(ev[-1][1:])
        time.sleep(0.4)
        screen.events(raw=True)                 # drop the rest of this touch
    (ax, ay), (bx, by), (cx, cy) = raw
    swap = abs(by - ay) > abs(bx - ax)                  # moving right changes raw y -> axes swapped
    if swap:
        ax, ay, bx, by, cx, cy = ay, ax, by, bx, cy, cx
    sx = (bx - ax) / (pts[1][0] - pts[0][0])            # raw units per pixel (negative = inverted)
    sy = (cy - ay) / (pts[2][1] - pts[0][1])
    cal = {"xmin": ax - sx * pts[0][0], "xmax": ax - sx * pts[0][0] + sx * W,
           "ymin": ay - sy * pts[0][1], "ymax": ay - sy * pts[0][1] + sy * H, "swap_xy": swap}
    json.dump(cal, open(CAL_FILE, "w"), indent=1)
    print("saved", CAL_FILE, cal)
    screen.close()                                      # clear the last cross
