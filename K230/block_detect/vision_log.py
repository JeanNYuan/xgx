"""Bounded SD diagnostics; logging failures must not stop perception."""

import os
import time


class VisionLog:
    def __init__(self, path, max_bytes=524288):
        self.path = path
        self.max_bytes = max_bytes
        self.pending = []
        self.last_flush = time.ticks_ms()
        self.last_sample = self.last_flush
        self.last_key = None
        self.errors = 0
        self.event("BOOT", "block-vision-log-v1")
        self.flush(force=True)

    def event(self, kind, detail):
        self.pending.append("%d %s %s\n" % (time.ticks_ms(), kind, detail))
        if len(self.pending) >= 32:
            self.flush(force=True)

    def sample(self, session, detections, sample, sent):
        now = time.ticks_ms()
        key = (
            session.session,
            session.phase,
            session.mode,
            session.middle.count,
            session.middle.color,
            sample.color,
            sample.state,
            sample.aligned,
        )
        if key != self.last_key or time.ticks_diff(now, self.last_sample) >= 250:
            self.event(
                "SAMPLE",
                "sid=%d phase=%d mode=%s target=%s seen=%d lock=%s detections=%r dx=%d dy=%d deg=%d aligned=%d state=%d tx=%r"
                % (
                    session.session,
                    session.phase,
                    session.mode,
                    session.target,
                    session.middle.count,
                    session.middle.color,
                    detections,
                    sample.dx,
                    sample.dy,
                    sample.deg,
                    int(sample.aligned),
                    sample.state,
                    sent,
                ),
            )
            self.last_key = key
            self.last_sample = now
        self.flush()

    def flush(self, force=False):
        now = time.ticks_ms()
        if not self.pending or (not force and time.ticks_diff(now, self.last_flush) < 500):
            return
        try:
            try:
                size = os.stat(self.path)[6]
            except OSError:
                size = 0
            if size >= self.max_bytes:
                try:
                    os.remove(self.path + ".1")
                except OSError:
                    pass
                os.rename(self.path, self.path + ".1")
            with open(self.path, "a") as stream:
                stream.write("".join(self.pending))
                stream.flush()
        except Exception as error:
            self.errors += 1
            if self.errors == 1:
                print("VISION LOG ERROR:", repr(error))
        self.pending = []
        self.last_flush = now
