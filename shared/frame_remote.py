"""Camera frames from the camera service on another machine - the
client end of camera/app.py's /ws/frames (2026-12-12, vision on hassel).

RemoteFrameReader.read() returns the same dict as frame_ipc.FrameReader
(sequence, timestamp, exposure_us, gain, width, height, frame), so a
reader of shared memory can take either. Differences:
  - read() waits for the next frame rather than returning the latest -
    and asks for the one after as soon as it has it, so the camera's wait
    for that frame overlaps the caller's work on this one (3.3 -> 5 Hz
    on hassel at 5 fps);
  - frame is the JPEG decoded (BGR, the recorder's size), not raw pixels;
  - timestamp is converted to THIS machine's time.monotonic(): the camera
    sends GPS time, and `time_offset()` - this machine's oxts-nav
    connection timeOffset - takes it back. None from read() until both
    ends have an offset, or if the connection drops (the caller's stale-
    frame check then makes a new reader).
"""

import json

import cv2
import numpy as np
from simple_websocket import Client, ConnectionClosed

RECEIVE_TIMEOUT_S = 5.0


class RemoteFrameReader:
    def __init__(self, url, time_offset):
        """url: ws://<camera's machine>:<port>/ws/frames. time_offset: a
        callable giving this machine's timeOffset (or None). Raises
        OSError (ConnectionError) if the camera service isn't there."""
        self._time_offset = time_offset
        self._ws = Client.connect(url)
        self._ws.send("next")

    def read(self):
        try:
            head = self._ws.receive(timeout=RECEIVE_TIMEOUT_S)
            jpeg = self._ws.receive(timeout=RECEIVE_TIMEOUT_S) if head is not None else None
            if jpeg is not None:
                self._ws.send("next")
        except ConnectionClosed:
            return None
        if head is None or jpeg is None:
            return None
        head = json.loads(head)
        offset = self._time_offset()
        if head["gps_time"] is None or offset is None:
            return None
        frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        return {"sequence": head["sequence"], "timestamp": head["gps_time"] - offset,
                "exposure_us": head["exposure_us"], "gain": head["gain"],
                "width": head["width"], "height": head["height"], "frame": frame}

    def close(self):
        self._ws.close()
