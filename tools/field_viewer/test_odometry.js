// No browser, hardware or npm packages required.
const test = require("node:test"),
  assert = require("node:assert/strict");
const { Tracker, geometry, encoder } = require("./odometry.js");
const origin = { x: 0, y: 0, yaw: 0 };
const sample = (encoder_ms, left_counts, right_counts, session = 9) => ({
  event: "feedback",
  session,
  encoder_ms,
  left_counts,
  right_counts,
});
function close(a, b, eps = 1e-9) {
  assert.ok(Math.abs(a - b) < eps, a + " vs " + b);
}
test("65 mm wheel, four quadrature edges, one wheel turn then reverse", () => {
  const t = new Tracker(geometry, origin);
  t.observe(sample(0, 0, 0));
  t.observe(sample(200, 56000, 56000));
  close(t.pose.x, Math.PI * 0.065);
  close(t.pose.y, 0);
  t.observe(sample(400, 0, 0));
  close(t.pose.x, 0);
  close(t.distance, 2 * Math.PI * 0.065);
});
test("SE(2) arc, unequal wheel sizes and positive left turn", () => {
  const t = new Tracker({ ...geometry, leftMm: 63 }, origin);
  t.observe(sample(0, 0, 0));
  t.observe(sample(200, 28000, 56000));
  const l = (Math.PI * 0.063) / 2,
    r = Math.PI * 0.065,
    a = (r - l) / 0.19,
    R = (r + l) / 2 / a;
  close(t.pose.x, R * Math.sin(a));
  close(t.pose.y, R * (1 - Math.cos(a)));
  close(t.pose.yaw, a);
});
test("encoder and board clock wrap, duplicate, gaps, jumps and a replaced session", () => {
  const t = new Tracker(geometry, origin);
  t.observe(sample(0xfffffff0, 2147483647, 2147483647));
  t.observe(sample(40, -2147483640, -2147483640));
  close(t.pose.x, (9 * Math.PI * 0.065) / 56000);
  assert.equal(t.observe(sample(40, 100, 100)), "stale");
  const before = t.pose;
  assert.equal(t.observe(sample(900, 60, 100)), "gap");
  assert.deepEqual(t.pose, before);
  assert.equal(t.observe(sample(920, 900000, 100)), "jump");
  assert.deepEqual(t.pose, before);
  assert.equal(t.observe(sample(10, 0, 0, 10)), "session");
  assert.deepEqual(t.pose, before);
  assert.ok(t.uncertain);
});
test("invalid acquisition and old speed-only logs cannot invent motion", () => {
  const t = new Tracker(geometry, origin);
  t.observe(sample(0, 0, 0));
  t.observe(sample(null, null, null));
  assert.equal(t.observe(sample(150, 1000, 1000)), "baseline");
  close(t.pose.x, 0);
  assert.equal(encoder({ event: "feedback", wheels_mm_s: [10, 10] }), null);
  assert.throws(() => encoder(sample(11, 2.5, 3)));
});
test("a delayed and angle-bearing camera fix preserves subsequent movement and raw trace", () => {
  const t = new Tracker(geometry, origin, true);
  t.observe(sample(0, 0, 0));
  t.observe(sample(200, 56000, 56000));
  const raw = { ...t.raw },
    a = 0.12,
    d = 0.065 * Math.PI;
  const f = { session: 9, encoder_ms: 100, x: d * 0.5 + 0.02, y: 0.02, yaw: a };
  assert.ok(t.cameraFix(f));
  close(t.pose.x, f.x + (d / 2) * Math.cos(a));
  close(t.pose.y, f.y + (d / 2) * Math.sin(a));
  assert.deepEqual(raw, t.raw);
  assert.equal(t.cameraFix(f), false);
  assert.equal(t.cameraFix({ ...f, encoder_ms: 175, x: 2 }), false);
  t.interrupt();
  assert.equal(t.cameraFix(f), false);
});
