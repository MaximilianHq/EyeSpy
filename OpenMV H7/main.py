# face_detection.py

import sensor
import time
import image
import struct
import gc
from pyb import UART

FACE_STEPS = 25
FACE_SF = 1.25
FACE_TH = 0.5

PROFILE_STEPS = 25
PROFILE_SF = 1.25
PROFILE_TH = 0.5

DISTANCE_DETECTION_THRESHOLD = 600
FACE_HEIGHT_MM = 250
FOCAL_LENGTH = 195

########## options ##########
USE_COLOR_CASCADE = True  # False requires sensor.(HQVGA)
ENABLE_UART_COMM = True
PROCESS_FPS = 10
ENABLE_PROFILE_DETECTION = True
ENABLE_DRAW_BOX = True
ENABLE_DRAW_CROSS = True
ENABLE_PRINT_FPS = False

# rst sensor
sensor.reset()

# Sensor settings
sensor.set_contrast(3)
sensor.set_gainceiling(16)
# HQVGA and GRAYSCALE best for face tracking
sensor.set_framesize(sensor.QVGA)
sensor.set_pixformat(sensor.RGB565)

if not USE_COLOR_CASCADE:
    grey_buf = image.Image(sensor.width(), sensor.height(), sensor.GRAYSCALE)

# load haar cascade
face_cascade = image.HaarCascade(
    "/rom/haarcascade_frontalface.cascade", stages=FACE_STEPS
)

# set cascade model options
DETECTORS = [
    {
        "name": "face",
        "cascade": face_cascade,
        "th": FACE_TH,
        "sf": FACE_SF,
        "mirror": False,
    },
]

if ENABLE_PROFILE_DETECTION:

    # load haar cascade
    profile_cascade = image.HaarCascade(
        "haarcascades/haarcascade_profileface.cascade", stages=PROFILE_STEPS
    )

    # set cascade model options
    DETECTORS = [
        {
            "name": "face",
            "cascade": face_cascade,
            "th": FACE_TH,
            "sf": FACE_SF,
            "mirror": False,
        },
        {
            "name": "left",
            "cascade": profile_cascade,
            "th": PROFILE_TH,
            "sf": PROFILE_SF,
            "mirror": False,
        },
        {
            "name": "right",
            "cascade": profile_cascade,
            "th": PROFILE_TH,
            "sf": PROFILE_SF,
            "mirror": True,
        },
    ]

    # initialize mirror img buffer
    mirror_buf = image.Image(sensor.width(), sensor.height(), sensor.GRAYSCALE)

    # create option to resize buffer
    def ensure_mirror_buf(img):
        global mirror_buf
        if (
            mirror_buf.width() != img.width()
            or mirror_buf.height() != img.height()
            or mirror_buf.format() != img.format()
        ):
            mirror_buf = image.Image(img.width(), img.height(), img.format())
        return mirror_buf


print(face_cascade, profile_cascade)

# FPS clock
clock = time.clock()


def detect_features(img):
    """
    Find objects.
    Note: Lower scale factor scales-down the image more and detects smaller objects.
    Higher threshold results in a higher detection rate, with more false positives.
    """

    for d in DETECTORS:
        if not d.get("mirror", False):
            rects = img.find_features(
                d["cascade"], threshold=d["th"], scale_factor=d["sf"]
            )

        elif ENABLE_PROFILE_DETECTION:
            # mirror image
            mirror_buf.replace(image=img, hint=image.HMIRROR)

            rects = mirror_buf.find_features(
                d["cascade"], threshold=d["th"], scale_factor=d["sf"]
            )

            # mirror found rects
            rects = [(img.width() - (x + w), y, w, h) for (x, y, w, h) in rects]

        if rects:  # return
            print(f"{d['name']} profile detected")
            return d["name"], rects

    else:
        print("No objects detected")
        return None, []


def get_error(rect, img_w: int, img_h: int):
    cx = rect[0] + rect[2] // 2
    cy = rect[1] + rect[3] // 2
    err_x = cx - img_w // 2
    err_y = img_h // 2 - cy
    return err_x, err_y


def calibrate_focal_length(known_face_height_mm=250, known_distance_mm=250):
    fl = []
    while True:
        clock.tick()

        # Capture snapshot
        img = sensor.snapshot()
        name, rect = detect_features(img)
        for r in rect:
            face_height_px = r[3]
            if face_height_px > 0:
                f_px = (face_height_px * 10 * known_distance_mm) / known_face_height_mm
                fl.append(f_px)
                if len(fl) > 10:
                    return sum(fl) / len(fl)


distance_history = []


def get_distance(rect):
    face_height_px = rect[3]
    if face_height_px == 0:
        return None

    distance_mm = (FACE_HEIGHT_MM * FOCAL_LENGTH) / face_height_px
    if distance_mm < DISTANCE_DETECTION_THRESHOLD:
        distance_history.append(distance_mm)
        if len(distance_history) > 2:
            distance_history.pop(0)

    return (
        sum(distance_history) / len(distance_history) if len(distance_history) else None
    )


if ENABLE_UART_COMM:
    uart = UART(3, baudrate=9600, timeout_char=200)

    def make_packet(name, err_x, err_y, distance):
        pkt = struct.pack("<BBhhh", ord("$"), ord(name[0]), err_x, err_y, int(distance))
        checksum = sum(pkt[1:]) & 0xFF  # summera alla bytes utom start='$'
        pkt += struct.pack("<B", checksum)
        return pkt


def elapsed(func, *args, **kwargs):
    start = time.ticks_ms()
    func(*args, **kwargs)
    end = time.ticks_ms()
    return time.ticks_diff(end, start)


def eye_spy(img):
    if USE_COLOR_CASCADE:
        name, rect = detect_features(img)
    else:
        grey_buf.replace(image=img, hint=image.GRAYSCALE)
        name, rect = detect_features(grey_buf)

    for r in rect:
        cx = r[0] + r[2] // 2
        cy = r[1] + r[3] // 2

        err_x, err_y = get_error(r, img.width(), img.height())
        distance = get_distance(r)

        if distance:
            print(f"err x: {err_x}, err y: {err_y}, distance: {distance:.2f} mm")
        else:
            print("Incomplete data")

        if ENABLE_UART_COMM and distance:
            pkt = make_packet(name, err_x, err_y, distance)
            uart.write(pkt)
            print(f"TX: {list(pkt)}")

        if ENABLE_DRAW_BOX:
            img.draw_rectangle(r)
        if ENABLE_DRAW_CROSS:
            img.draw_cross(cx, cy, size=8)

    if ENABLE_PRINT_FPS:
        print(clock.fps())


def main():
    PROCESS_INTERVAL = 1000 // PROCESS_FPS
    last_process = 0

    while True:
        clock.tick()
        img = sensor.snapshot()
        now = time.ticks_ms()
        if time.ticks_diff(now, last_process) >= PROCESS_INTERVAL:
            last_process = now
            elapsed_time = elapsed(eye_spy, img)
            print(f"eye_spy took {elapsed_time} ms")

        gc.collect()


if __name__ == "__main__":
    main()
