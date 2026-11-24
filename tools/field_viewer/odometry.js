// Board coordinates use signed accumulated wheel counts. Field x is right, y up, yaw CCW.
"use strict";
const FieldOdom = (() => {
  const geometry = Object.freeze({
    leftMm: 65,
    rightMm: 65,
    trackMm: 190,
    leftCpr: 56000,
    rightCpr: 56000,
  });
  const start = Object.freeze({ x: 0.15, y: 0.15, yaw: 0 });
  const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
  const delta = (a, b) => (a - b) | 0;
  const u32 = (n) => Number.isInteger(n) && n >= 0 && n <= 0xffffffff;
  const i32 = (n) => Number.isInteger(n) && n >= -2147483648 && n <= 2147483647;
  const poseOK = (p) => p && [p.x, p.y, p.yaw].every(Number.isFinite);
  function encoder(row) {
    if (!row || !["feedback", "encoder"].includes(row.event)) return null;
    if (!("left_counts" in row && "right_counts" in row)) return null; // Older speed-only logs.
    if (!u32(row.session) || row.session === 0)
      throw Error("编码器记录缺少有效的 C 板会话号");
    if (
      row.encoder_ms === null ||
      row.left_counts === null ||
      row.right_counts === null
    ) {
      return {
        event: "encoder",
        session: row.session,
        encoder_ms: null,
        left_counts: null,
        right_counts: null,
      };
    }
    if (
      !u32(row.encoder_ms) ||
      !i32(row.left_counts) ||
      !i32(row.right_counts)
    ) {
      throw Error("时间戳须为 uint32，左右累计计数须为 int32");
    }
    const { session, encoder_ms, left_counts, right_counts } = row;
    return { event: "encoder", session, encoder_ms, left_counts, right_counts };
  }
  function checkGeometry(g) {
    for (const key of ["leftMm", "rightMm", "trackMm"]) {
      if (!Number.isFinite(g[key]) || g[key] <= 0)
        throw Error("轮径和轮距必须是正数");
    }
    if (![g.leftCpr, g.rightCpr].every((n) => Number.isSafeInteger(n) && n > 0))
      throw Error("每圈计数必须是正整数");
  }
  class Tracker {
    constructor(g = geometry, origin = start, useFix = false) {
      checkGeometry(g);
      if (!poseOK(origin)) throw Error("起始位姿无效");
      this.g = { ...g };
      this.raw = { ...origin };
      this.useFix = useFix;
      this.transform = { x: 0, y: 0, yaw: 0 };
      this.session = null;
      this.previous = null;
      this.distance = 0;
      this.leftSpeed = null;
      this.rightSpeed = null;
      this.uncertain = false;
      this.history = [];
      this.breaks = 0;
      this.fixes = 0;
      this.lastFix = null;
      this.lastFixStatus = "";
    }
    get pose() {
      const p = this.raw,
        t = this.transform,
        c = Math.cos(t.yaw),
        s = Math.sin(t.yaw);
      return {
        x: t.x + c * p.x - s * p.y,
        y: t.y + s * p.x + c * p.y,
        yaw: wrap(t.yaw + p.yaw),
      };
    }
    interrupt() {
      if (!this.uncertain || this.previous !== null) this.breaks++;
      this.previous = null;
      this.history = [];
      this.uncertain = true;
      this.lastFix = null;
      this.leftSpeed = this.rightSpeed = null;
    }
    observe(row) {
      const r = encoder(row);
      if (!r) return "ignored";
      let split = false;
      if (this.session !== null && this.session !== r.session) {
        this.interrupt();
        split = true;
      }
      this.session = r.session;
      if (r.encoder_ms === null) {
        this.interrupt();
        return "invalid";
      }
      const old = this.previous,
        dt = old ? (r.encoder_ms - old.encoder_ms) >>> 0 : 0;
      if (old && (!dt || dt >= 0x80000000)) return "stale";
      let event = split ? "session" : "baseline";
      if (old) {
        const metersL = (this.g.leftMm * Math.PI) / 1000 / this.g.leftCpr;
        const metersR = (this.g.rightMm * Math.PI) / 1000 / this.g.rightCpr;
        const dl = delta(r.left_counts, old.left_counts) * metersL,
          dr = delta(r.right_counts, old.right_counts) * metersR;
        if (
          dt > 350 ||
          Math.abs(dl) > (1.5 * dt) / 1000 + metersL ||
          Math.abs(dr) > (1.5 * dt) / 1000 + metersR
        ) {
          this.interrupt();
          event = dt > 350 ? "gap" : "jump";
        } else {
          const d = (dl + dr) / 2,
            turn = (dr - dl) / (this.g.trackMm / 1000),
            half = turn / 2;
          const arc = half === 0 ? d : (d * Math.sin(half)) / half,
            mid = this.raw.yaw + half;
          this.raw = {
            x: this.raw.x + arc * Math.cos(mid),
            y: this.raw.y + arc * Math.sin(mid),
            yaw: wrap(this.raw.yaw + turn),
          };
          this.distance += Math.abs(d);
          this.leftSpeed = (dl * 1000) / dt;
          this.rightSpeed = (dr * 1000) / dt;
          event = "motion";
        }
      }
      this.previous = r;
      this.history.push({ ms: r.encoder_ms, ...this.raw });
      if (this.history.length > 256) this.history.shift();
      return event;
    }
    cameraFix(f) {
      // Input is an independently validated absolute pose at exposure on the C-board clock.
      // Align the field and odometry frames at exposure; travel since then is retained.
      const reject = (why) => {
        this.lastFixStatus = why;
        return false;
      };
      if (!this.useFix) return reject("视觉校正已关闭");
      if (
        !f ||
        f.session !== this.session ||
        !poseOK(f) ||
        !u32(f.encoder_ms) ||
        !this.previous ||
        this.uncertain
      )
        return reject("会话或位姿基准无效");
      const age = (this.previous.encoder_ms - f.encoder_ms) >>> 0;
      if (
        age > 1000 ||
        (this.lastFix !== null && delta(f.encoder_ms, this.lastFix) <= 0)
      )
        return reject("校正帧过期或重复");
      let at = null;
      for (let i = this.history.length - 1; i >= 0; i--) {
        const a = this.history[i],
          offset = delta(f.encoder_ms, a.ms);
        if (offset < 0) continue;
        if (offset === 0) at = a;
        else if (i + 1 < this.history.length) {
          const b = this.history[i + 1],
            k = offset / ((b.ms - a.ms) >>> 0);
          at = {
            x: a.x + k * (b.x - a.x),
            y: a.y + k * (b.y - a.y),
            yaw: wrap(a.yaw + k * wrap(b.yaw - a.yaw)),
          };
        }
        break;
      }
      if (!at) return reject("曝光时刻缺少邻近轮样本");
      const t = this.transform,
        cx = t.x + Math.cos(t.yaw) * at.x - Math.sin(t.yaw) * at.y;
      const cy = t.y + Math.sin(t.yaw) * at.x + Math.cos(t.yaw) * at.y;
      if (
        Math.hypot(f.x - cx, f.y - cy) > 0.35 ||
        Math.abs(wrap(f.yaw - at.yaw - t.yaw)) > Math.PI / 6
      )
        return reject("校正残差超过 350 mm 或 30°");
      const yaw = wrap(f.yaw - at.yaw);
      this.transform = {
        yaw,
        x: f.x - Math.cos(yaw) * at.x + Math.sin(yaw) * at.y,
        y: f.y - Math.sin(yaw) * at.x - Math.cos(yaw) * at.y,
      };
      this.fixes++;
      this.lastFix = f.encoder_ms;
      this.lastFixStatus = "已对齐曝光时刻";
      return true;
    }
  }
  function demo() {
    const rows = [];
    let l = 0,
      r = 0,
      t = 0;
    function sample() {
      rows.push({
        event: "encoder",
        session: 1,
        encoder_ms: t,
        left_counts: Math.round(l),
        right_counts: Math.round(r),
      });
    }
    const k = 56000 / (0.065 * Math.PI),
      dt = 0.05;
    sample();
    for (const [seconds, v, w] of [
      [2.5, 0.24, 0],
      [2, 0.2, Math.PI / 4],
      [4.4, 0.24, 0],
      [2, 0.19, -Math.PI / 4],
      [2.8, 0.22, 0],
      [1.8, 0.16, Math.PI / 3.6],
      [2, 0.22, 0],
      [1, 0, 0],
    ]) {
      for (let i = 0; i < Math.round(seconds / dt); i++) {
        l += (v - (w * 0.19) / 2) * k * dt;
        r += (v + (w * 0.19) / 2) * k * dt;
        t += 50;
        sample();
      }
    }
    return rows;
  }
  return {
    Tracker,
    geometry,
    start,
    demo,
    encoder,
    checkGeometry,
    wrap,
    delta,
    poseOK,
  };
})();
if (typeof module !== "undefined" && module.exports) module.exports = FieldOdom;
