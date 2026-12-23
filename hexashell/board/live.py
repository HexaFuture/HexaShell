"""Optional local progress for the board. Never request observations or change agent messages."""

import time

from ..kernel.host import brief


class Live:
    def __init__(self, rec, session):
        self.rec, self.session = rec, session
        self.current = {}
        self.last_preview = 0.0

    def source(self, cell, turn, code):
        if cell != self.current.get("cell"):
            self.current = dict(cell=cell, turn=turn, calls=[], started=time.time())
        self.current["code"] = code
        self.save()

    def save(self):
        try:
            self.rec.write_json("live.json", self.current)
        except OSError:
            pass

    def dispatch(self, name, args, kwargs):
        before = self.session.step
        now = time.time()
        call = dict(name=name, args=brief(args, kwargs), t=round(now - self.current["started"], 3))
        self.current["calls"].append(call)
        self.save()
        try:
            return self.session.dispatch(name, args, kwargs)
        finally:
            call["s"] = round(time.time() - now, 3)
            self.current["step_after"] = self.session.step
            self.save()
            # Only the simulators return cached images here. On hardware frames() reads cameras.
            if (self.session.bench in ("robodojo", "robocoliseum") and self.session.step != before
                    and time.monotonic() - self.last_preview > 0.35):
                self.last_preview = time.monotonic()
                try:
                    self.rec.frames(f"move{self.current['cell']:03d}-{len(self.current['calls']):04d}",
                                    self.session.frames())
                except Exception:  # a missing preview must never change a robot call's result
                    pass
