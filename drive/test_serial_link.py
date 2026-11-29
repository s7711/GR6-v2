import queue
import time
import unittest

import serial

from serial_link import WRITE_TIMEOUT_S, SerialLink, SerialWriteStalled


class FakeSerial:
    """Serial-shaped stub: readline() blocks up to `timeout` for a queued
    line (mirrors pyserial's own timeout behaviour), returning b"" if
    nothing arrives in time — same as a real idle serial port."""

    def __init__(self, port, baudrate, timeout, write_timeout=None):
        self.queue = queue.Queue()
        self.written = []
        self.timeout = timeout
        self.write_timeout = write_timeout
        self.write_stalls = False  # set True to mimic a USB-stalled write

    def readline(self):
        try:
            return self.queue.get(timeout=self.timeout)
        except queue.Empty:
            return b""

    def write(self, data):
        if self.write_stalls:
            raise serial.SerialTimeoutException("Write timeout")
        self.written.append(data)


def wait_until(predicate, timeout=1.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return False


class TestSerialLink(unittest.TestCase):
    def _make_link(self):
        holder = {}

        def factory(port, baudrate, timeout, write_timeout):
            fake = FakeSerial(port, baudrate, timeout, write_timeout)
            holder["fake"] = fake
            return fake

        link = SerialLink("ignored-port", 115200, serial_factory=factory)
        return link, holder

    def test_read_loop_updates_state_from_telemetry(self):
        link, holder = self._make_link()
        link.start()
        holder["fake"].queue.put(b"EN 10 20\n")
        self.assertTrue(wait_until(lambda: link.snapshot().get("LM_position") == 10))
        self.assertEqual(link.snapshot(), {"LM_position": 10, "RM_position": 20})

    def test_state_accumulates_across_multiple_lines(self):
        link, holder = self._make_link()
        link.start()
        holder["fake"].queue.put(b"EN 1 2\n")
        holder["fake"].queue.put(b"WP 1\n")
        self.assertTrue(wait_until(lambda: link.snapshot().get("pump") is True))
        self.assertEqual(link.snapshot(), {"LM_position": 1, "RM_position": 2, "pump": True})

    def test_fv_line_gets_a_real_timestamp(self):
        link, holder = self._make_link()
        link.start()
        before = time.monotonic()
        holder["fake"].queue.put(b"FV 150 150\n")
        self.assertTrue(wait_until(lambda: "FV_timestamp" in link.snapshot()))
        after = time.monotonic()
        snapshot = link.snapshot()
        self.assertLessEqual(before, snapshot["FV_timestamp"])
        self.assertLessEqual(snapshot["FV_timestamp"], after)

    def test_non_fv_lines_do_not_get_an_fv_timestamp(self):
        link, holder = self._make_link()
        link.start()
        holder["fake"].queue.put(b"EN 1 2\n")
        self.assertTrue(wait_until(lambda: link.snapshot().get("LM_position") == 1))
        self.assertNotIn("FV_timestamp", link.snapshot())

    def test_malformed_line_ignored_without_crashing(self):
        link, holder = self._make_link()
        link.start()
        holder["fake"].queue.put(b"garbage not a telemetry line\n")
        holder["fake"].queue.put(b"EN 5 6\n")
        self.assertTrue(wait_until(lambda: link.snapshot().get("LM_position") == 5))

    def test_send_writes_raw_command(self):
        link, holder = self._make_link()
        link.send("SV 100 100\n")
        self.assertEqual(holder["fake"].written, [b"SV 100 100\n"])


    def test_port_is_opened_with_a_write_timeout(self):
        link, holder = self._make_link()
        self.assertEqual(holder["fake"].write_timeout, WRITE_TIMEOUT_S)

    def test_a_stalled_write_raises_serial_write_stalled(self):
        link, holder = self._make_link()
        holder["fake"].write_stalls = True
        with self.assertRaises(SerialWriteStalled):
            link.send("SV 10 10\n")


if __name__ == "__main__":
    unittest.main()
