// Schematic in field metres, red goal at +Y. Geometry follows preliminary task Figure 6.
"use strict";
class FieldMap {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
  }
  pixel(x, y) {
    return [this.left + x * this.scale, this.top + (3 - y) * this.scale];
  }
  point(event) {
    const r = this.canvas.getBoundingClientRect();
    return {
      x: (event.clientX - r.left - this.left) / this.scale,
      y: 3 - (event.clientY - r.top - this.top) / this.scale,
    };
  }
  line(x, y, a, b, color, width = 1) {
    const c = this.ctx;
    c.beginPath();
    c.moveTo(...this.pixel(x, y));
    c.lineTo(...this.pixel(a, b));
    c.strokeStyle = color;
    c.lineWidth = width;
    c.stroke();
  }
  box(x, y, w, h, fill, stroke) {
    const c = this.ctx,
      [u, v] = this.pixel(x, y + h);
    c.fillStyle = fill;
    c.fillRect(u, v, w * this.scale, h * this.scale);
    if (stroke) {
      c.strokeStyle = stroke;
      c.lineWidth = 1;
      c.strokeRect(u, v, w * this.scale, h * this.scale);
    }
  }
  label(x, y, text, color, size = 11, align = "center") {
    const c = this.ctx;
    c.textAlign = align;
    c.textBaseline = "middle";
    c.fillStyle = color;
    c.font = "500 " + size + 'px Inter,"PingFang SC",sans-serif';
    c.fillText(text, ...this.pixel(x, y));
  }
  floor() {
    this.box(0, 0, 3, 3, "#fcfcf7", "#94a79d");
    for (let n = 1; n < 12; n++) {
      const pos = n / 4,
        ink = n % 2 ? "#e7eae1" : "#d3dcd1";
      this.line(pos, 0, pos, 3, ink);
      this.line(0, pos, 3, pos, ink);
    }
    for (let i = 0; i <= 3; i++) {
      this.label(i, -0.1, i.toFixed(1), "#62756e", 10);
      this.label(-0.08, i, i.toFixed(1), "#62756e", 10, "right");
    }
    this.label(3 + 24 / this.scale, 0, "X (m)", "#37564b", 10);
    this.label(
      -6 / this.scale,
      3 + 11 / this.scale,
      "Y (m)",
      "#37564b",
      10,
      "right",
    );
    for (const [id, rx, ry] of [
      [1, false, true],
      [2, true, true],
      [3, false, false],
      [4, true, false],
    ]) {
      const x = rx ? 2.7 : 0,
        y = ry ? 2.7 : 0;
      this.box(x, y, 0.3, 0.3, "#e2ead8", "#aebfa4");
      this.label(x + 0.15, y + 0.15, String(id), "#47603c", 13);
      for (let k = 0; k < 3; k++) {
        const z = 0.35 + 0.11 * k;
        this.box(rx ? 3 - z - 0.06 : z, y, 0.06, 0.3, "#e1e3da", "#c1c7b9");
        this.box(x, ry ? 3 - z - 0.06 : z, 0.3, 0.06, "#e1e3da", "#c1c7b9");
      }
    }
    for (const red of [true, false]) {
      const y = red ? 2.64 : 0,
        innerY = red ? 2.67 : 0.03;
      this.box(1.17, y, 0.66, 0.36, red ? "#b87c77" : "#738fa8");
      this.box(1.2, innerY, 0.29, 0.3, red ? "#eed1c9" : "#d2e3ea");
      this.box(1.51, innerY, 0.29, 0.3, red ? "#eed1c9" : "#d2e3ea");
      this.label(
        1.345,
        y + 0.18,
        red ? "物资" : "伤员",
        red ? "#88433b" : "#3e617a",
        10,
      );
      this.label(
        1.655,
        y + 0.18,
        red ? "伤员" : "物资",
        red ? "#88433b" : "#3e617a",
        10,
      );
    }
    // Each cell corresponds to a 40 mm piece; an injured piece spans two cells.
    const center = ["OOBHOO", "HGGGGB", "BGGGGH", "OOHBOO"];
    const colors = { O: "#dc915d", B: "#3e4844", H: "#8bb8c7", G: "#91ae75" };
    for (let j = 0; j < 4; j++)
      for (let i = 0; i < 6; i++) {
        const kind = center[j][i],
          x = 1.38 + i * 0.04,
          y = 1.54 - j * 0.04;
        if (kind === "O" && i > 0 && center[j][i - 1] === "O") continue;
        if (kind !== "B") {
          this.box(x, y, kind === "O" ? 0.08 : 0.04, 0.04, colors[kind]);
          continue;
        }
        const c = this.ctx,
          [u, v] = this.pixel(x + 0.02, y + 0.02),
          radius = this.scale * 0.02;
        c.save();
        c.translate(u, v);
        c.rotate([0, Math.PI / 2, -Math.PI / 2, Math.PI][j]);
        c.fillStyle = colors.B;
        c.beginPath();
        c.moveTo(0, -radius);
        c.lineTo(radius, radius);
        c.lineTo(-radius, radius);
        c.closePath();
        c.fill();
        c.restore();
      }
  }
  trail(points, color) {
    const c = this.ctx;
    c.beginPath();
    let connected = false;
    for (const p of points) {
      if (p === null) {
        connected = false;
        continue;
      }
      const xy = this.pixel(p.x, p.y);
      if (connected) c.lineTo(...xy);
      else c.moveTo(...xy);
      connected = true;
    }
    c.strokeStyle = color;
    c.lineJoin = "round";
    c.lineCap = "round";
    c.lineWidth = 2.8;
    c.stroke();
  }
  draw(state) {
    const r = this.canvas.getBoundingClientRect();
    if (!r.width || !r.height) return;
    const ratio = Math.min(devicePixelRatio || 1, 3);
    this.canvas.width = Math.round(r.width * ratio);
    this.canvas.height = Math.round(r.height * ratio);
    const c = this.ctx;
    c.setTransform(ratio, 0, 0, ratio, 0, 0);
    const side = Math.min(r.width - 82, r.height - 45);
    this.scale = side / 3;
    this.left = (r.width - side) / 2;
    this.top = (r.height - side) / 2;
    this.floor();
    c.save();
    c.beginPath();
    c.rect(this.left - 1, this.top - 1, side + 2, side + 2);
    c.clip();
    this.trail(state.raw, "#28765f");
    if (state.fused.length) this.trail(state.fused, "#476bb8");
    if (state.located) {
      const p = state.tracker.pose,
        [u, v] = this.pixel(p.x, p.y);
      c.translate(u, v);
      c.rotate(-p.yaw);
      const n = Math.max(8, Math.min(13, this.scale * 0.082));
      c.fillStyle = "#d76632";
      c.strokeStyle = "white";
      c.lineWidth = 2;
      c.beginPath();
      c.moveTo(n * 1.35, 0);
      c.lineTo(-n * 0.82, -n * 0.73);
      c.lineTo(-n * 0.52, 0);
      c.lineTo(-n * 0.82, n * 0.73);
      c.closePath();
      c.fill();
      c.stroke();
    }
    c.restore();
  }
}
