"""Camera frames for a recording: encode, name and describe - see
recorder-prd.md's "What a recording holds".

Frames come from the camera service's shared memory (shared/frame_ipc.py,
the way aruco reads them) at the camera's full resolution, RGB. They're
scaled down and JPEG-encoded straight away, so a frame waiting for its
nav holds ~50 KB, not 3.7 MB.
"""

import cv2


def encode_jpeg(rgb, width: int, height: int, quality: int) -> bytes:
    if rgb.shape[1] != width or rgb.shape[0] != height:
        rgb = cv2.resize(rgb, (width, height), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise ValueError("JPEG encode failed")
    return buf.tobytes()


def frame_filename(gps_s, mono) -> str:
    """frames/<gps_s>.jpg, millisecond resolution. Before the xNAV has
    given a time offset there's no GPS time, so the Pi time names it
    instead (prefixed, so the two can't be confused)."""
    if gps_s is not None:
        return f"{gps_s:.3f}.jpg"
    return f"mono_{mono:.3f}.jpg"


def frame_record(read: dict, stamp: dict, filename: str, nav, camera: dict) -> dict:
    """One frames.jsonl row. `nav` is NavBuffer.at() for the frame's
    exposure time, or None if it couldn't be interpolated (no xNAV, a
    feed gap) - the frame is kept either way. `camera` is the
    calibration id and extrinsics in force when the recording started."""
    return {
        **stamp,
        "file": f"frames/{filename}",
        "sequence": read.get("sequence"),
        "exposure_us": read.get("exposure_us"),
        "gain": read.get("gain"),
        "source_size": [read.get("width"), read.get("height")],
        "nav": nav,
        **camera,
    }
