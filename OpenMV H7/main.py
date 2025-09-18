# face_detection.py

import sensor
import time
import image
import struct
from pyb import UART

FACE_STEPS = 25
FACE_SF = 1.25
FACE_TH = 0.5
PROFILE_STEPS = 25
PROFILE_SF = 1.25
PROFILE_TH = 0.5

########## options ##########
ENABLE_UART_COMM = True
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
sensor.set_pixformat(sensor.GRAYSCALE)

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
    err_y = cy - img_h // 2
    return err_x, err_y


if ENABLE_UART_COMM:
    uart = UART(3, baudrate=9600, timeout_char=200)


while True:
    clock.tick()

    # Capture snapshot
    img = sensor.snapshot()
    name, rect = detect_features(img)

    for r in rect:
        # get center pos
        cx = r[0] + r[2] // 2
        cy = r[1] + r[3] // 2

        err_x, err_y = get_error(r, img.width(), img.height())

        if ENABLE_UART_COMM:
            pkt = struct.pack("<BBhh", ord("$"), ord(name[0]), err_x, err_y)
            uart.write(pkt)
            print(f"TX: {list(pkt)}")

        if ENABLE_DRAW_BOX:
            img.draw_rectangle(r)
        if ENABLE_DRAW_CROSS:
            img.draw_cross(cx, cy, size=8)

    if ENABLE_PRINT_FPS:
        print(clock.fps())
