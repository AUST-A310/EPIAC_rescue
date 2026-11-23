"""Bounded asynchronous JSONL logging. Storage stalls cannot delay the UART owner."""

import json
from pathlib import Path
from queue import Full, Queue
from threading import Thread


class DecisionJournal:
    def __init__(self, path, capacity=96):
        self.path = Path(path)
        self.queue = Queue(capacity)
        self.dropped = 0
        self.error = None

    def __enter__(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.file = self.path.open("x", encoding="utf8")
        self.thread = Thread(target=self._writer, name="decision-log", daemon=True)
        self.thread.start()
        return self

    def write(self, event):
        if self.error:
            raise OSError("decision log failed") from self.error
        try:
            self.queue.put_nowait(event)
        except Full:
            self.dropped += 1

    def _writer(self):
        try:
            with self.file:
                while True:
                    item = self.queue.get()
                    if item is None:
                        self.file.write(
                            json.dumps({"event": "end_log", "dropped": self.dropped})
                            + "\n"
                        )
                        return
                    self.file.write(
                        json.dumps(item, ensure_ascii=False, allow_nan=False) + "\n"
                    )
        except Exception as exc:
            self.error = exc

    def __exit__(self, *_):
        import time

        until = time.monotonic() + 3
        while self.thread.is_alive() and time.monotonic() < until:
            try:
                self.queue.put(None, timeout=0.1)
                break
            except Full:
                pass
        self.thread.join(timeout=3)
        if self.error:
            raise OSError("decision log failed") from self.error
        if self.thread.is_alive():
            raise TimeoutError("decision log did not finish; trace may be incomplete")
