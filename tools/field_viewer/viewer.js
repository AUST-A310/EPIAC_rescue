"use strict";
const $ = (id) => document.getElementById(id);
const M = FieldOdom,
  map = new FieldMap($("field"));
const starts = {
  1: [0.15, 2.85, 0],
  2: [2.85, 2.85, 180],
  3: [0.15, 0.15, 0],
  4: [2.85, 0.15, 180],
};
const state = {
  mode: "demo",
  label: "演示数据",
  g: { ...M.geometry },
  origin: { ...M.start },
  fix: false,
  rows: [],
  times: [],
  index: 0,
  cursor: 0,
  version: 0,
  liveState: "waiting",
  age: null,
  lastSeen: 0,
  gen: null,
  located: false,
  raw: [],
  fused: [],
  playing: false,
  pick: false,
  customNote: "",
  fileName: "",
  timer: 0,
  framePeriod: null,
};
const fmt = (n, d = 0) => (Number.isFinite(n) ? n.toFixed(d) : "—");
function resetMotion() {
  state.tracker = new M.Tracker(state.g, state.origin, state.fix);
  state.raw = [];
  state.fused = [];
  state.index = 0;
  state.located = false;
  state.framePeriod = null;
}
function addPoint(path, p) {
  const tail = path.at(-1);
  if (!tail || Math.hypot(tail.x - p.x, tail.y - p.y) > 0.001)
    path.push({ x: p.x, y: p.y });
}
function breakPath() {
  for (const p of [state.raw, state.fused])
    if (p.length && p.at(-1) !== null) p.push(null);
}
function ingest(r) {
  const tracker = state.tracker;
  if (r.event === "stream_break") {
    tracker.interrupt();
    breakPath();
    return;
  }
  if (r.event === "pose_fix") {
    if (tracker.cameraFix(r)) {
      if (state.fused.length) state.fused.push(null);
      addPoint(state.fused, tracker.pose);
    }
    return;
  }
  const prev = tracker.previous;
  const event = tracker.observe(r);
  if (event === "ignored" || event === "stale") return;
  if (event !== "motion" && event !== "baseline") {
    breakPath();
    state.framePeriod = null;
  }
  if (tracker.previous) {
    state.located = true;
    if (event === "motion" && prev)
      state.framePeriod = (r.encoder_ms - prev.encoder_ms) >>> 0;
    addPoint(state.raw, tracker.raw);
    if (tracker.fixes) addPoint(state.fused, tracker.pose);
  }
}
function message(title, body) {
  $("noteTitle").textContent = title;
  $("note").textContent = body;
}
function update() {
  const t = state.tracker,
    p = t.pose,
    live = state.mode === "live";
  const stale =
    live &&
    (state.age === null ||
      state.age + performance.now() - state.lastSeen > 1000);
  const ended =
    live &&
    ["ended", "offline", "source_error", "missing_counts", "limit"].includes(
      state.liveState,
    );
  const tag =
    state.mode === "demo"
      ? state.playing
        ? "演示播放"
        : "演示暂停"
      : live
        ? ended
          ? {
              ended: "数据源已结束",
              offline: "连接中断",
              source_error: "数据源异常",
              missing_counts: "缺少计数",
              limit: "记录已满",
            }[state.liveState]
          : !state.located
            ? "等候采样"
            : stale
              ? "数据已停更"
              : "实时采样"
        : state.playing
          ? "回放中"
          : "回放暂停";
  $("state").textContent = tag;
  $("sourceBadge").textContent = state.label;
  for (const [id, val, n] of [
    ["x", p.x, 3],
    ["y", p.y, 3],
    ["yaw", (p.yaw * 180) / Math.PI, 1],
    ["distance", t.distance, 3],
  ]) {
    $(id).textContent = state.located
      ? fmt(val, n) + (id === "yaw" ? "°" : id === "distance" ? " m" : "")
      : "—";
  }
  const frame = t.previous;
  $("lc").textContent = frame?.left_counts ?? "—";
  $("rc").textContent = frame?.right_counts ?? "—";
  $("lv").textContent = fmt(
    !stale && !ended && t.leftSpeed !== null ? t.leftSpeed * 1000 : null,
  );
  $("rv").textContent = fmt(
    !stale && !ended && t.rightSpeed !== null ? t.rightSpeed * 1000 : null,
  );
  $("stamp").textContent = frame ? frame.encoder_ms + " ms" : "—";
  $("rate").textContent =
    !stale && !ended && state.framePeriod
      ? fmt(1000 / state.framePeriod, 1) + " Hz"
      : "— Hz";
  $("geom").textContent =
    (state.g.leftMm === state.g.rightMm
      ? state.g.leftMm
      : state.g.leftMm + " / " + state.g.rightMm) +
    " / " +
    state.g.trackMm +
    " mm";
  $("originInfo").textContent =
    "轴心 (" +
    fmt(state.origin.x, 2) +
    ", " +
    fmt(state.origin.y, 2) +
    ") m · " +
    fmt((state.origin.yaw * 180) / Math.PI, 1) +
    "°";
  $("estimator").textContent = t.fixes
    ? "编码器 + 视觉 · " + t.fixes + " 次"
    : "双轮编码器";
  $("fixKey").hidden = !t.fixes;
  $("play").disabled = live;
  $("seek").disabled = live || !state.rows.length;
  $("speed").disabled = live;
  $("save").disabled = !state.rows.length;
  $("play").textContent = live ? "实时" : state.playing ? "暂停" : "播放";
  $("seek").max = Math.max(1, state.rows.length);
  $("seek").value = state.index;
  $("playTime").textContent = live
    ? state.rows.length + " 帧"
    : fmt((state.times[state.index - 1] ?? 0) / 1000, 1) +
      " / " +
      fmt((state.times.at(-1) ?? 0) / 1000, 1) +
      " s";
  for (const [id, mode] of [
    ["demoBtn", "demo"],
    ["liveBtn", "live"],
    ["fileBtn", "file"],
  ])
    $(id).setAttribute("aria-pressed", String(state.mode === mode));
  if (state.pick)
    message("选择轴心位置", "点击地图中车辆所在位置，再填写实际车头方向。");
  else if (state.customNote) message("记录提示", state.customNote);
  else if (t.uncertain)
    message(
      "需要复核位置",
      "采样间断、计数异常或板端会话变化。之后仅累计相对移动。将车停在已知位置，再设置起点。",
    );
  else if (live && (stale || ended || !state.located))
    message(
      tag,
      state.liveState === "missing_counts"
        ? "这版日志只有轮速。请更新上位机代码，或在独占 UART 时使用 encoder_stream。"
        : "未收到连续的新鲜编码器采样。请检查桥接终端、Maix 与 C 板接线。",
    );
  else if (p.x < 0 || p.x > 3 || p.y < 0 || p.y > 3)
    message(
      "估计位置已越界",
      "坐标保留原值。核对起始方向和轮胎是否打滑，再用实测点复位。",
    );
  else if (state.mode === "demo")
    message(
      "演示数据",
      "轨迹由合成双轮计数重建。可拖动时间轴或调整轮距，观察转弯位置的变化。",
    );
  else if (t.lastFixStatus) message("相机校正", t.lastFixStatus);
  else
    message(
      live ? "正在跟踪轮轴中点" : "记录回放",
      state.mode === "file"
        ? state.fileName
        : "车轮空转或车身被搬动会造成漂移。用已知地面点复核位置。",
    );
  map.draw(state);
}
function stopPlay() {
  state.playing = false;
  cancelAnimationFrame(state.timer);
}
function seek(n, paint = true) {
  n = Math.max(0, Math.min(n, state.rows.length));
  if (n < state.index) resetMotion();
  while (state.index < n) ingest(state.rows[state.index++]);
  if (paint) update();
}
function timeline(rows) {
  let old = null,
    elapsed = 0;
  return rows.map((r) => {
    if (r.event === "encoder" && Number.isInteger(r.encoder_ms)) {
      if (old && old.session === r.session) {
        const dt = M.delta(r.encoder_ms, old.encoder_ms);
        if (dt > 0) elapsed += dt;
      }
      old = r;
    }
    return elapsed;
  });
}
function useRows(rows, mode, title) {
  state.version++;
  stopPlay();
  state.mode = mode;
  state.rows = rows;
  state.times = timeline(rows);
  state.label = title;
  state.customNote = "";
  state.pick = false;
  $("field").classList.remove("picking");
  resetMotion();
}
function demo() {
  state.g = { ...M.geometry };
  state.origin = { ...M.start };
  state.fix = false;
  const rows = M.demo();
  useRows(rows, "demo", "演示数据");
  seek(Math.round(rows.length * 0.73));
}
$("demoBtn").onclick = demo;
$("play").onclick = () => {
  if (state.playing) {
    stopPlay();
    update();
    return;
  }
  if (state.index >= state.rows.length) seek(0, false);
  const from = state.times[state.index - 1] ?? 0,
    start = performance.now();
  state.playing = true;
  const speed = Number($("speed").value);
  function frame(now) {
    const limit = from + (now - start) * speed;
    let n = state.index;
    while (n < state.rows.length && state.times[n] <= limit) n++;
    seek(n, false);
    if (state.index >= state.rows.length) stopPlay();
    update();
    if (state.playing) state.timer = requestAnimationFrame(frame);
  }
  state.timer = requestAnimationFrame(frame);
};
$("seek").oninput = () => {
  stopPlay();
  seek(Number($("seek").value));
};
$("speed").onchange = () => {
  if (state.playing) {
    stopPlay();
    $("play").click();
  }
};
function fill() {
  for (const [id, v] of Object.entries({
    ox: state.origin.x,
    oy: state.origin.y,
    oa: (state.origin.yaw * 180) / Math.PI,
    ld: state.g.leftMm,
    rd: state.g.rightMm,
    tw: state.g.trackMm,
    lp: state.g.leftCpr,
    rp: state.g.rightCpr,
  }))
    $(id).value = v;
  $("preset").value = "custom";
  $("useFix").checked = state.fix;
}
let startLive = false;
function settings(wantLive = false) {
  stopPlay();
  startLive = wantLive;
  fill();
  $("applyNote").textContent =
    wantLive || state.mode === "live"
      ? "将车停在已知点。应用后从下一组实时计数开始新轨迹；如需保留当前轮次，请先导出。"
      : "应用后以新参数重算已加载的原始计数。";
  $("settings").showModal();
  update();
}
$("configBtn").onclick = $("originBtn").onclick = () => settings();
$("close").onclick = () => {
  $("settings").close();
  startLive = false;
};
$("preset").onchange = () => {
  const s = starts[$("preset").value];
  if (s) {
    [$("ox").value, $("oy").value, $("oa").value] = s;
  }
};
for (const id of ["ox", "oy", "oa"])
  $(id).oninput = () => {
    $("preset").value = "custom";
  };
$("pick").onclick = () => {
  $("settings").close();
  state.pick = true;
  $("field").classList.add("picking");
  update();
};
$("field").onclick = (e) => {
  if (!state.pick) return;
  const p = map.point(e);
  if (p.x < 0 || p.x > 3 || p.y < 0 || p.y > 3) return;
  $("ox").value = p.x.toFixed(3);
  $("oy").value = p.y.toFixed(3);
  $("preset").value = "custom";
  state.pick = false;
  $("field").classList.remove("picking");
  $("settings").showModal();
  update();
};
$("params").onsubmit = (e) => {
  e.preventDefault();
  const n = (id) => Number($(id).value);
  const g = {
    leftMm: n("ld"),
    rightMm: n("rd"),
    trackMm: n("tw"),
    leftCpr: n("lp"),
    rightCpr: n("rp"),
  };
  try {
    M.checkGeometry(g);
  } catch (err) {
    $("applyNote").textContent = err.message;
    return;
  }
  state.customNote = "";
  state.g = g;
  state.origin = { x: n("ox"), y: n("oy"), yaw: (n("oa") * Math.PI) / 180 };
  state.fix = $("useFix").checked;
  $("settings").close();
  if (startLive || state.mode === "live") {
    startLive = false;
    live();
  } else {
    const i = state.index;
    resetMotion();
    seek(i);
  }
};
$("liveBtn").onclick = () => {
  if (!["http:", "https:"].includes(location.protocol))
    $("connect").showModal();
  else settings(true);
};
$("dismiss").onclick = () => $("connect").close();
async function live() {
  useRows([], "live", "实时编码器");
  state.cursor = 0;
  state.gen = null;
  state.age = null;
  state.liveState = "waiting";
  const v = state.version;
  update();
  function append(row) {
    if (state.rows.length >= 100000) throw Error("limit");
    state.rows.push(row);
    ingest(row);
    state.index = state.rows.length;
  }
  async function tick() {
    let delay = 95;
    try {
      // Start at the current tail. The manually set origin refers to now, not old buffered motion.
      const res = await fetch(
        "/api/frames?after=" +
          (state.gen === null ? Number.MAX_SAFE_INTEGER : state.cursor),
        { cache: "no-store", signal: AbortSignal.timeout(1800) },
      );
      if (!res.ok) throw Error("bridge");
      const d = await res.json();
      if (v !== state.version) return;
      if (
        !Array.isArray(d.rows) ||
        !Number.isSafeInteger(d.latest) ||
        typeof d.generation !== "string"
      )
        throw Error("bridge");
      if (state.gen === null || state.gen !== d.generation) {
        if (state.gen !== null) append({ event: "stream_break" });
        state.gen = d.generation;
        state.cursor = d.latest;
      } else {
        if (d.lost) append({ event: "stream_break" });
        for (const row of d.rows) {
          const r = ["pose_fix", "stream_break"].includes(row.event)
            ? row
            : M.encoder(row);
          if (r) append(r);
        }
        state.cursor = d.cursor;
        if (d.cursor < d.latest) delay = 0;
      }
      state.age = d.age_ms;
      state.lastSeen = performance.now();
      state.liveState = d.state;
      if (state.liveState === "missing_counts") state.age = null;
    } catch (err) {
      if (v !== state.version) return;
      if (err.message === "limit") {
        state.liveState = "limit";
        state.customNote = "已保留十万条记录。请导出后再开始下一轮。";
        update();
        return;
      }
      if (state.liveState !== "offline" && state.rows.length)
        append({ event: "stream_break" });
      state.liveState = "offline";
      state.age = null;
      delay = 800;
    }
    update();
    if (v === state.version) setTimeout(tick, delay);
  }
  tick();
}
$("fileBtn").onclick = () => $("file").click();
$("file").onchange = async () => {
  const file = $("file").files[0];
  $("file").value = "";
  if (!file) return;
  const rows = [];
  let setup = null,
    lineNo = 0,
    old = false,
    synthetic = false;
  try {
    const reader = file.stream().getReader(),
      decoder = new TextDecoder();
    let pending = "";
    function line(s) {
      lineNo++;
      if (!s.trim()) return;
      const r = JSON.parse(s);
      if (r.event === "run_profile" && r.source === "synthetic")
        synthetic = true;
      if (r.event === "viewer_setup") {
        if (rows.length || setup) throw Error("配置头须位于记录开头");
        setup = r;
        return;
      }
      if (r.event === "encoder" || r.event === "feedback") {
        const clean = M.encoder(r);
        if (clean) rows.push(clean);
        else old = true;
      } else if (r.event === "pose_fix" || r.event === "stream_break")
        rows.push(r);
      if (rows.length > 100000) throw Error("单次最多导入十万条采样");
    }
    while (true) {
      const { done, value } = await reader.read();
      if (done) break;
      pending += decoder.decode(value, { stream: true });
      const lines = pending.split("\n");
      pending = lines.pop();
      for (const s of lines) line(s);
    }
    pending += decoder.decode();
    if (pending) line(pending);
    if (!rows.some((r) => r.event === "encoder" && r.encoder_ms !== null))
      throw Error(old ? "旧版日志缺少左右累计计数" : "没有有效的编码器采样");
    if (setup) {
      M.checkGeometry(setup.geometry);
      if (!M.poseOK(setup.origin)) throw Error("起始位姿无效");
    }
    state.g = setup ? { ...setup.geometry } : { ...M.geometry };
    state.origin = setup ? { ...setup.origin } : { ...M.start };
    state.fix = setup?.use_fix === true;
    state.fileName = file.name;
    useRows(
      rows,
      "file",
      setup?.source === "demo" || synthetic ? "演示记录回放" : "记录回放",
    );
    if (!setup)
      state.customNote = "记录未提供起始位姿。请按实车设置起点并复核轮径轮距。";
    seek(1);
    if (!setup) settings();
  } catch (err) {
    state.customNote = "导入失败，第 " + lineNo + " 行附近：" + err.message;
    update();
  }
};
$("save").onclick = () => {
  const head = {
    event: "viewer_setup",
    version: 1,
    source:
      state.mode === "file" && state.label === "演示记录回放"
        ? "demo"
        : state.mode,
    geometry: state.g,
    origin: state.origin,
    use_fix: state.fix,
  };
  const blob = new Blob(
    [[head, ...state.rows].map((row) => JSON.stringify(row) + "\n").join("")],
    { type: "application/x-ndjson" },
  );
  const a = document.createElement("a");
  a.href = URL.createObjectURL(blob);
  a.download =
    "field-" +
    state.mode +
    "-" +
    new Date().toISOString().replace(/[:.]/g, "-") +
    ".jsonl";
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
};
new ResizeObserver(() => {
  if (state.tracker) map.draw(state);
}).observe($("field"));
demo();
