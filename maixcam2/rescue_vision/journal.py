"""Bounded asynchronous JSONL logging. Storage stalls cannot delay the UART owner."""

import json
from pathlib import Path
from queue import Full, Queue
from threading import Thread

PRESTART_MESSAGES = {
    "locked": "C 板尚未 READY。保持车体静止，核对动力配置、编码器、IMU 校零和电源状态。",
    "setup_required": "等待推杆回零并释放扭矩。READY 时长按 KEY 至少 2 秒后松开进入 SETUP。",
    "waiting_for_fresh_vision": "等待新鲜的视觉识别。检查镜头视野、模型、帧龄及串口往返时延。",
    "ready_for_key": "起跑条件已满足。准备好后短按并松开 C 板 KEY。",
}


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
                    if item.get("event") == "feedback":
                        # The optional desktop field viewer follows these 5 Hz samples over SSH.
                        self.file.flush()
                    if (
                        item.get("event") == "prestart"
                        and item.get("reason") in PRESTART_MESSAGES
                    ):
                        # Terminal/USB output belongs on this writer thread, outside the wheel loop.
                        print(PRESTART_MESSAGES[item["reason"]], flush=True)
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
