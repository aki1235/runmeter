'use strict';
/*
 * ランメーター Web 版（iPhone のホーム画面に追加して使う）
 * Android 版（RunTracker）と同じ計測ロジック・同じ 3 画面（計測 / コース / 記録）。
 * データはすべてこの端末のブラウザ内（localStorage）に保存し、外には送らない。
 */

/* ========== 定数 ========== */
const MAX_ACCURACY_M = 25;   // これより精度が悪い位置は距離に入れない
const MAX_SPEED_MPS = 12;    // これより速い移動は GPS の飛びとみなす（約 1'23"/km）
const MIN_STEP_M = 3;        // これ未満の移動は止まっているときの揺れとみなす
const GOAL_RADIUS_M = 40;    // ゴール地点からこの距離以内でゴール
const GOAL_FULL_RATIO = 0.9; // 計測距離がコースのこの割合以上なら、通った道は問わない
const GOAL_MIN_RATIO = 0.6;  // 計測距離が短めに出ていても、この割合以上で、コースをたどっていればゴール
const GOAL_COVERAGE = 0.5;   // 「たどった」とみなす、コース上の通過地点の割合（周回を途中で引き返すと半分に届かない）
const COURSE_WIDTH_M = 60;   // コースの線からこの距離以内なら、そこを通ったとみなす
const GPS_GAP_M = 100;       // 続く 2 点がこれ以上離れていたら、その間 GPS が途切れていたとみなす
const MAX_SAVED_POINTS = 800;
const DEFAULT_CENTER = [35.6812, 139.7671]; // 位置が分からないときは東京駅

/* ========== 書式と計算 ========== */
const Fmt = {
  duration(ms) {
    const t = Math.max(0, Math.floor(ms / 1000));
    const h = Math.floor(t / 3600), m = Math.floor((t % 3600) / 60), s = t % 60;
    const p = (n) => String(n).padStart(2, '0');
    return h > 0 ? `${h}:${p(m)}:${p(s)}` : `${p(m)}:${p(s)}`;
  },
  km: (m) => (Math.max(0, m) / 1000).toFixed(2),
  pace(sec) {
    if (sec == null || !isFinite(sec) || sec <= 0 || sec >= 3600) return `--'--"`;
    const s = Math.round(sec);
    return `${Math.floor(s / 60)}'${String(s % 60).padStart(2, '0')}"`;
  },
  avgPace: (ms, m) => (m < 10 ? null : ms / 1000 / (m / 1000)),
  speedPace: (mps) => (mps < 0.5 ? null : 1000 / mps),
  date(ms, withYear = false) {
    const d = new Date(ms), p = (n) => String(n).padStart(2, '0');
    const day = withYear ? `${d.getFullYear()}/${d.getMonth() + 1}/${d.getDate()}` : `${d.getMonth() + 1}月${d.getDate()}日`;
    return `${day}(${'日月火水木金土'[d.getDay()]}) ${p(d.getHours())}:${p(d.getMinutes())}`;
  },
};

const Geo = {
  /** 2 点間の距離（メートル）。点は [緯度, 経度, ...] */
  dist(a, b) {
    const R = 6371008.8, rad = Math.PI / 180;
    const p1 = a[0] * rad, p2 = b[0] * rad, dp = p2 - p1, dl = (b[1] - a[1]) * rad;
    const h = Math.sin(dp / 2) ** 2 + Math.cos(p1) * Math.cos(p2) * Math.sin(dl / 2) ** 2;
    return 2 * R * Math.asin(Math.min(1, Math.sqrt(h)));
  },
  pathLength(pts) {
    let d = 0;
    for (let i = 1; i < pts.length; i++) d += Geo.dist(pts[i - 1], pts[i]);
    return d;
  },
};

/** 1km ごとの通過時刻（スタートからの累計ミリ秒） */
const Splits = {
  add(splits, d0, d1, t0, t1) {
    if (d1 <= d0) return splits;
    const from = Math.floor(d0 / 1000) + 1, to = Math.floor(d1 / 1000);
    if (to < from) return splits;
    const out = splits.slice();
    for (let k = from; k <= to; k++) out.push(t0 + Math.round((t1 - t0) * ((k * 1000 - d0) / (d1 - d0))));
    return out;
  },
  laps: (s) => s.map((t, i) => t - (i === 0 ? 0 : s[i - 1])),
};

/**
 * コースのゴールに着いたか。track は走った点 [緯度, 経度, 区間番号] の列で、最後の点が現在地。
 * GPS の途切れや近道で計測距離はコースより短く出ることがあるので、距離だけでは決めず、
 * 短いときは「コース上の通過地点を十分に通ったか」も見る。
 */
function reachedGoal(course, distanceM, track) {
  const pts = course.points, goal = pts[pts.length - 1], here = track[track.length - 1];
  if (!goal || !here || Geo.dist(here, goal) > GOAL_RADIUS_M) return false;
  const total = courseDistance(course);
  if (distanceM >= total * GOAL_FULL_RATIO) return true;
  if (distanceM < total * GOAL_MIN_RATIO) return false;
  // コースが途中でもゴール付近を通る（2 周するなど）なら、最後の通過と取り違えない距離まで待つ
  if (distanceM < total * (1 + lastPassBeforeGoal(pts, total)) / 2) return false;
  return courseCoverage(pts, total, track) >= GOAL_COVERAGE;
}

/** コースのスタートから m メートル進んだ地点 */
function pointAlong(pts, m) {
  for (let i = 1; i < pts.length; i++) {
    const d = Geo.dist(pts[i - 1], pts[i]);
    if (m <= d && d > 0) {
      const f = m / d;
      return [pts[i - 1][0] + (pts[i][0] - pts[i - 1][0]) * f, pts[i - 1][1] + (pts[i][1] - pts[i - 1][1]) * f];
    }
    m -= d;
  }
  return pts[pts.length - 1];
}

/** 最後の到着より前に、コースがゴール付近を通る位置（0〜1。なければ 0） */
function lastPassBeforeGoal(pts, total) {
  const goal = pts[pts.length - 1], n = Math.max(1, Math.ceil(total / 10));
  const near = (i) => Geo.dist(pointAlong(pts, (total * i) / n), goal) <= GOAL_RADIUS_M;
  let i = n;
  while (i > 0 && near(i)) i--;
  while (i > 0 && !near(i)) i--;
  return i / n;
}

/**
 * コースを 20 等分した通過地点のうち、通ったとみなせる割合。
 * 走った線が近くを通った地点に加え、GPS が途切れた間（点が大きく離れた所）は、
 * 途切れる前の地点から、戻ったときの地点までコースを進んだものとして数える。
 */
function courseCoverage(pts, total, track) {
  const N = 20, marks = [], hit = new Set();
  for (let i = 0; i <= N; i++) marks.push(pointAlong(pts, (total * i) / N));
  const around = (p) => marks.map((_, i) => i).filter((i) => Geo.dist(marks[i], p) <= total / N / 2 + COURSE_WIDTH_M);
  track.forEach((p, j) => {
    const q = j > 0 ? track[j - 1] : p;
    const from = q[2] === p[2] ? q : p;
    marks.forEach((c, i) => { if (!hit.has(i) && distToSegment(c, from, p) <= COURSE_WIDTH_M) hit.add(i); });
    if (Geo.dist(q, p) < GPS_GAP_M) return;
    // 前へ進む組み合わせのうち、いちばん短いものを選ぶ
    let best = null;
    for (const a of around(q)) for (const b of around(p)) if (b > a && (!best || b - a < best[1] - best[0])) best = [a, b];
    if (best) for (let i = best[0]; i <= best[1]; i++) hit.add(i);
  });
  let n = 0;
  for (let i = 1, missed = 0; i <= N; i++) {
    if (i < N && !hit.has(i)) { missed++; continue; }
    // 通っていない部分の両端が同じ場所なら、往復コースを手前で折り返している
    if (missed >= 2 && Geo.dist(marks[i - missed - 1], marks[i]) <= total / N) return 0;
    missed = 0;
    if (i < N) n++;
  }
  return n / (N - 1);
}

/** 点 c から線分 ab までの距離（メートル） */
function distToSegment(c, a, b) {
  const ky = 111195, kx = ky * Math.cos(c[0] * Math.PI / 180);
  const ax = (a[1] - c[1]) * kx, ay = (a[0] - c[0]) * ky;
  const dx = (b[1] - a[1]) * kx, dy = (b[0] - a[0]) * ky;
  const len2 = dx * dx + dy * dy;
  const f = len2 > 0 ? Math.max(0, Math.min(1, -(ax * dx + ay * dy) / len2)) : 0;
  return Math.hypot(ax + dx * f, ay + dy * f);
}

const distCache = new WeakMap();
function courseDistance(c) {
  if (!distCache.has(c.points)) distCache.set(c.points, Geo.pathLength(c.points));
  return distCache.get(c.points);
}
const bestOf = (records) => (records.length ? Math.min(...records.map((r) => r.ms)) : null);

/* ========== 保存（この端末のブラウザ内） ========== */
const KEY = { runs: 'rm.runs', courses: 'rm.courses', selected: 'rm.selected', current: 'rm.current' };

function readJson(k, def) {
  try { const v = localStorage.getItem(k); return v == null ? def : JSON.parse(v); } catch { return def; }
}
function writeJson(k, v) {
  try {
    if (v == null) localStorage.removeItem(k); else localStorage.setItem(k, JSON.stringify(v));
  } catch (e) {
    dialog({ title: '保存できませんでした', body: '端末の空き容量が足りない可能性があります。', actions: [{ label: 'OK' }] });
  }
}

const Store = {
  runs: [],       // {id, startedAt, distanceM, durationMs, splits, points:[[lat,lon,seg]], courseName, courseTimeMs}
  courses: [],    // {id, name, points:[[lat,lon]], records:[{at, ms}]}
  selectedId: null,
  load() {
    this.runs = readJson(KEY.runs, []);
    this.courses = readJson(KEY.courses, []);
    this.selectedId = readJson(KEY.selected, null);
  },
  course(id) { return this.courses.find((c) => c.id === id) || null; },
  saveCourses() { writeJson(KEY.courses, this.courses); },
  saveRuns() { writeJson(KEY.runs, this.runs); },
  select(id) { this.selectedId = id; writeJson(KEY.selected, id); },
  addCourse(name, points) {
    const c = { id: Date.now(), name, points: points.map((p) => [p[0], p[1]]), records: [] };
    this.courses.unshift(c);
    this.saveCourses();
    return c;
  },
  deleteCourse(id) {
    this.courses = this.courses.filter((c) => c.id !== id);
    this.saveCourses();
    if (this.selectedId === id) this.select(null);
  },
  addRecord(id, rec) {
    const c = this.course(id);
    if (!c) return;
    c.records.push(rec);
    this.saveCourses();
  },
  saveRun(s) {
    let pts = s.points;
    if (pts.length > MAX_SAVED_POINTS) {
      const step = Math.ceil(pts.length / MAX_SAVED_POINTS);
      pts = pts.filter((_, i) => i % step === 0 || i === pts.length - 1);
    }
    const run = {
      id: s.startedAt, startedAt: s.startedAt, distanceM: s.distanceM, durationMs: s.accumulatedMs,
      splits: s.splits, points: pts, courseName: s.course ? s.course.name : null, courseTimeMs: s.courseFinishMs,
    };
    this.runs = [run, ...this.runs.filter((r) => r.id !== run.id)];
    this.saveRuns();
  },
  deleteRun(id) {
    this.runs = this.runs.filter((r) => r.id !== id);
    this.saveRuns();
  },
};

/* ========== 計測 ========== */
const Run = {
  s: null,              // 計測中の状態（ページが再読み込みされても続けられるよう保存する）
  acc: null,            // GPS の精度（m）
  speed: 0,             // なめらかにした現在の速度（m/s）
  last: null,           // 最後に距離に入れた位置 {lat, lon, t}
  lastElapsed: 0,
  watchId: null,
  denied: false,

  elapsed(now = Date.now()) {
    const s = this.s;
    if (!s) return 0;
    return s.accumulatedMs + (s.status === 'running' ? now - s.segmentStart : 0);
  },
  persist() {
    writeJson(KEY.current, this.s && { ...this.s, last: this.last, lastElapsed: this.lastElapsed });
  },
  /** ゴールを記録する（自動でも、終了画面から手動でも） */
  markGoal(ms) {
    const s = this.s;
    if (!s || !s.course || s.courseFinishMs != null) return;
    s.courseFinishMs = ms;
    Store.addRecord(s.course.id, { at: s.startedAt, ms });
  },

  start(course) {
    this.last = null;
    this.speed = 0;
    this.denied = false;
    this.s = {
      status: 'running', startedAt: Date.now(), distanceM: 0, accumulatedMs: 0,
      segmentStart: Date.now(), segment: 0, points: [], splits: [],
      course: course ? { id: course.id, name: course.name, points: course.points } : null,
      courseFinishMs: null,
    };
    this.persist();
    this.watch();
    keepAwake(true);
  },
  pause() {
    const s = this.s;
    if (!s || s.status !== 'running') return;
    s.accumulatedMs = this.elapsed();
    s.status = 'paused';
    this.speed = 0;
    this.last = null;
    this.persist();
    keepAwake(false);
  },
  resume() {
    const s = this.s;
    if (!s || s.status !== 'paused') return;
    s.status = 'running';
    s.segmentStart = Date.now();
    s.segment += 1;
    this.persist();
    this.watch();
    keepAwake(true);
  },
  /** 計測を終えて、最終の状態を返す（保存は呼び出し側） */
  finish() {
    const s = this.s;
    if (!s) return null;
    const result = { ...s, accumulatedMs: this.elapsed(), status: 'idle' };
    this.s = null;
    this.last = null;
    this.speed = 0;
    this.persist();
    this.unwatch();
    keepAwake(false);
    return result;
  },
  /** 前回ページを閉じたときに計測中だったら、続きから測る */
  restore() {
    const s = readJson(KEY.current, null);
    if (!s || (s.status !== 'running' && s.status !== 'paused')) return;
    // 最後の位置も引き継ぎ、閉じていた間に進んだ分を（直線で）距離に入れる
    const { last = null, lastElapsed = 0, ...state } = s;
    this.s = state;
    if (state.status === 'running') {
      this.last = last;
      this.lastElapsed = lastElapsed;
      if (!last) state.segment += 1;
      this.watch();
      keepAwake(true);
    }
  },

  watch() {
    if (this.watchId != null || !('geolocation' in navigator)) return;
    this.watchId = navigator.geolocation.watchPosition(
      (p) => this.onPosition(p),
      (e) => this.onError(e),
      { enableHighAccuracy: true, maximumAge: 0, timeout: 30000 },
    );
  },
  unwatch() {
    if (this.watchId != null) navigator.geolocation.clearWatch(this.watchId);
    this.watchId = null;
    this.acc = null;
  },
  onError(e) {
    if (e.code === 1) {
      // 位置の許可がない。始めたばかりの計測は取り消す
      this.denied = true;
      if (this.s && this.s.distanceM === 0) this.finish();
      else this.unwatch();
    }
    refresh();
  },

  onPosition(pos) {
    const { latitude: lat, longitude: lon, accuracy: acc, speed } = pos.coords;
    this.acc = acc;
    this.denied = false;
    const s = this.s;
    if (!s || s.status !== 'running' || acc > MAX_ACCURACY_M) return refresh();
    const loc = { lat, lon, t: pos.timestamp };
    const prev = this.last;
    if (!prev) {
      // 区間の最初の点（距離は足さない）
      this.last = loc;
      this.lastElapsed = this.elapsed();
      s.points.push([lat, lon, s.segment]);
      this.persist();
      return refresh();
    }
    const d = Geo.dist([prev.lat, prev.lon], [lat, lon]);
    const dt = (loc.t - prev.t) / 1000;
    if (dt <= 0) return;
    const v = d / dt;
    if (v > MAX_SPEED_MPS) {
      // 飛び。長く途切れていた後なら、その位置から測り直す
      if (dt > 20) { this.last = loc; this.lastElapsed = this.elapsed(); }
      return refresh();
    }
    const measured = speed != null && speed >= 0 ? speed : v;
    if (d < MIN_STEP_M) {
      this.speed = this.speed * 0.7 + (speed != null && speed >= 0 ? speed : 0) * 0.3;
      return refresh();
    }
    this.last = loc;
    const t1 = this.elapsed(), t0 = this.lastElapsed;
    this.lastElapsed = t1;
    const nd = s.distanceM + d;
    s.splits = Splits.add(s.splits, s.distanceM, nd, t0, t1);
    s.distanceM = nd;
    s.points.push([lat, lon, s.segment]);
    this.speed = this.speed === 0 ? measured : this.speed * 0.7 + measured * 0.3;

    if (s.course && s.courseFinishMs == null && reachedGoal(s.course, nd, s.points)) {
      // ゴール。画面を見ていなくても残るよう、ここで記録する
      this.markGoal(t1);
      chime();
    }
    this.persist();
    refresh();
  },
};

/* 走っている間は画面を消さない（消えると iPhone では GPS が止まるため） */
let wakeLock = null;
async function keepAwake(on) {
  try {
    if (on) {
      if (!wakeLock && 'wakeLock' in navigator) {
        wakeLock = await navigator.wakeLock.request('screen');
        wakeLock.addEventListener('release', () => { wakeLock = null; });
      }
    } else if (wakeLock) {
      await wakeLock.release();
      wakeLock = null;
    }
  } catch { /* 対応していない端末では何もしない */ }
}
document.addEventListener('visibilitychange', () => {
  if (document.visibilityState === 'visible' && Run.s && Run.s.status === 'running') {
    keepAwake(true);
    // 裏に回っている間に止まった GPS が、戻っても再開しないことがあるので、つなぎ直す
    Run.unwatch();
    Run.watch();
  }
});

/* ゴールの合図（音。iPhone は振動に対応していないので音で知らせる） */
let audio = null;
function unlockAudio() {
  try {
    audio = audio || new (window.AudioContext || window.webkitAudioContext)();
    if (audio.state === 'suspended') audio.resume();
  } catch { audio = null; }
}
function chime() {
  if (navigator.vibrate) navigator.vibrate([400, 200, 400, 200, 700]);
  if (!audio) return;
  const t = audio.currentTime;
  [0, 0.35, 0.7].forEach((o, i) => {
    const osc = audio.createOscillator(), g = audio.createGain();
    osc.frequency.value = i === 2 ? 1320 : 880;
    g.gain.setValueAtTime(0.0001, t + o);
    g.gain.exponentialRampToValueAtTime(0.3, t + o + 0.02);
    g.gain.exponentialRampToValueAtTime(0.0001, t + o + 0.3);
    osc.connect(g).connect(audio.destination);
    osc.start(t + o);
    osc.stop(t + o + 0.32);
  });
}

/* ========== 画面の部品 ========== */
const $ = (sel, el = document) => el.querySelector(sel);
const esc = (s) => String(s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));

function dialog({ title, body = '', actions = [] }) {
  const el = document.createElement('div');
  el.className = 'scrim';
  el.innerHTML = `<div class="dialog" role="dialog" aria-modal="true"><h3>${esc(title)}</h3><div class="body">${body}</div><div class="actions"></div></div>`;
  const close = () => el.remove();
  el.addEventListener('click', (e) => { if (e.target === el) close(); });
  for (const a of actions) {
    const b = document.createElement('button');
    b.textContent = a.label;
    if (a.red) b.className = 'red';
    b.addEventListener('click', () => { if (!a.onClick || a.onClick(el) !== false) close(); });
    $('.actions', el).append(b);
  }
  $('#dialog-root').append(el);
  return { el, close };
}

const C = { ink: '#F2F5F7', ground: '#0F1419', lime: '#C6F432', orange: '#FF8A4C', red: '#FF5A5F', muted: '#8D99A6', line: '#2A333D' };

function makeMap(el, interactive) {
  const map = L.map(el, {
    zoomControl: false, dragging: interactive, touchZoom: interactive, doubleClickZoom: interactive,
    scrollWheelZoom: interactive, boxZoom: false, keyboard: false, zoomSnap: 0.5,
  });
  map.attributionControl.setPrefix(false);
  L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png', {
    maxZoom: 19,
    attribution: '© <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a>',
  }).addTo(map);
  map.setView(DEFAULT_CENTER, 16);
  setTimeout(() => map.invalidateSize(), 0);
  return map;
}

/** コース（白）・走った道（ライム）・印を地図に重ねる */
function routeLayer(map) {
  const g = L.layerGroup().addTo(map);
  const line = (pts, color, weight) => L.polyline(pts.map((p) => [p[0], p[1]]), {
    color, weight, lineCap: 'round', lineJoin: 'round', interactive: false,
  }).addTo(g);
  return {
    draw({ course = [], track = [], dots = [] }) {
      g.clearLayers();
      if (course.length > 1) line(course, 'rgba(242,245,247,.6)', 6);
      const segs = new Map();
      for (const p of track) { if (!segs.has(p[2])) segs.set(p[2], []); segs.get(p[2]).push(p); }
      for (const seg of segs.values()) if (seg.length > 1) line(seg, C.lime, 5);
      for (const d of dots) {
        L.circleMarker([d.p[0], d.p[1]], {
          radius: d.r, color: d.ring, weight: 2.5, fillColor: d.fill, fillOpacity: 1, interactive: false,
        }).addTo(g);
      }
    },
  };
}

function fitPoints(map, pts) {
  if (!pts.length) return;
  if (pts.length === 1) map.setView([pts[0][0], pts[0][1]], 17);
  else map.fitBounds(L.latLngBounds(pts.map((p) => [p[0], p[1]])), { padding: [28, 28], maxZoom: 17 });
}

/** 許可済みのときだけ現在地を取る（勝手に許可を求めない） */
async function locateIfAllowed(ask = false) {
  if (!('geolocation' in navigator)) return null;
  if (!ask) {
    try {
      const st = await navigator.permissions.query({ name: 'geolocation' });
      if (st.state !== 'granted') return null;
    } catch { return null; }
  }
  return new Promise((resolve) => {
    navigator.geolocation.getCurrentPosition(
      (p) => resolve([p.coords.latitude, p.coords.longitude]),
      () => resolve(null),
      { enableHighAccuracy: true, timeout: 8000, maximumAge: 60000 },
    );
  });
}

/* ========== 画面の切り替え ========== */
let tab = 'run';
let courseView = { mode: 'list' };
let teardown = null;   // 今の画面の地図やタイマーを片付ける
let viewUpdate = null; // GPS の更新を今の画面に反映する
let leaveGuard = null; // 画面を離れる前の確認（描きかけのコースなど）

function refresh() { if (viewUpdate) viewUpdate(); }

function show(name, opts = {}) {
  if (leaveGuard && !opts.force) {
    const proceed = () => { leaveGuard = null; show(name, opts); };
    if (!leaveGuard(proceed)) return;
  }
  leaveGuard = null;
  if (opts.courseList) courseView = { mode: 'list' };
  if (teardown) teardown();
  teardown = null;
  viewUpdate = null;
  tab = name;
  document.querySelectorAll('.tab').forEach((b) => b.classList.toggle('on', b.dataset.tab === name));
  const root = $('#view');
  root.innerHTML = '';
  if (name === 'run') renderRun(root);
  else if (name === 'course') renderCourse(root);
  else renderHistory(root);
}

/* ========== 計測画面 ========== */
function renderRun(root) {
  root.innerHTML = `
    <div class="scroll">
      <div class="status"><span class="dot" id="st-dot"></span><span class="label" id="st-label"></span><span class="gps" id="gps"></span></div>
      <div class="clock num" id="clock">00:00</div>
      <div class="dist"><span class="num" id="dist">0.00</span><small> km</small></div>
      <div class="stats">
        <div class="stat"><div class="k">平均ペース</div><div class="v num" id="avg"></div></div>
        <div class="stat"><div class="k">現在ペース</div><div class="v num" id="cur"></div></div>
        <div class="stat"><div class="k">今のラップ</div><div class="v num" id="lap"></div></div>
      </div>
      <div id="course-box"></div>
      <div class="map" id="run-map"></div>
      <div class="buttons" id="run-buttons"></div>
      <div class="warn" id="run-warn"></div>
      <div id="run-splits"></div>
    </div>`;
  const map = makeMap($('#run-map'), false);
  const layer = routeLayer(map);
  const keys = {};
  const changed = (k, v) => { if (keys[k] === v) return false; keys[k] = v; return true; };

  function update() {
    const s = Run.s;
    const status = s ? s.status : 'idle';
    const now = Date.now();
    const elapsed = Run.elapsed(now);
    const dist = s ? s.distanceM : 0;
    const splits = s ? s.splits : [];

    const [label, color] = { running: ['計測中', C.lime], paused: ['一時停止中', C.orange], idle: ['スタートできます', C.muted] }[status];
    $('#st-dot').style.background = color;
    $('#st-label').textContent = label;
    $('#st-label').style.color = color;
    const acc = Run.acc;
    const gps = $('#gps');
    if (acc == null) { gps.textContent = 'GPS 待機中'; gps.style.color = C.muted; }
    else {
      gps.textContent = acc <= MAX_ACCURACY_M ? `GPS ±${Math.round(acc)}m` : `GPS 弱い ±${Math.round(acc)}m`;
      gps.style.color = acc <= 10 ? C.lime : acc <= MAX_ACCURACY_M ? C.orange : C.red;
    }
    $('#clock').textContent = Fmt.duration(elapsed);
    $('#dist').textContent = Fmt.km(dist);
    $('#avg').textContent = Fmt.pace(Fmt.avgPace(elapsed, dist));
    $('#cur').textContent = Fmt.pace(status === 'running' ? Fmt.speedPace(Run.speed) : null);
    $('#lap').textContent = Fmt.duration(elapsed - (splits[splits.length - 1] || 0));

    // 走るコースの選択（止まっているとき） / コースの進み具合（走っているとき）
    const selected = Store.course(Store.selectedId);
    const course = status === 'idle' ? selected : s.course;
    if (status === 'idle') {
      if (changed('box', `idle:${selected ? selected.id + ':' + selected.name : '-'}`)) {
        $('#course-box').innerHTML = `
          <div class="card picker" id="picker">
            <div><div class="k">走るコース</div>
            <div class="v">${selected ? `${esc(selected.name)}（${Fmt.km(courseDistance(selected))} km）` : 'コースなし（自由に走る）'}</div></div>
            <span class="change">変更 ▾</span>
          </div>`;
        $('#picker').addEventListener('click', openPicker);
      }
    } else if (course) {
      const left = Math.max(0, courseDistance(course) - dist);
      if (changed('box', `run:${course.id}:${s.courseFinishMs}:${Fmt.km(left)}:${Store.course(course.id)?.records.length}`)) {
        const others = (Store.course(course.id)?.records || []).filter((r) => r.at !== s.startedAt);
        const best = bestOf(others);
        const fin = s.courseFinishMs;
        const ratio = Math.min(1, dist / (courseDistance(course) || 1));
        $('#course-box').innerHTML = fin != null ? `
          <div class="card goal">
            <div class="sub" style="font-size:13px">${esc(course.name)}（${Fmt.km(courseDistance(course))} km）</div>
            <div class="num" style="font-size:26px;font-weight:700;color:var(--lime)">ゴール！ ${Fmt.duration(fin)}</div>
            <div style="font-size:14px">${best == null ? '初めてのタイムを記録しました'
              : fin < best ? `自己ベスト更新！（前のベスト ${Fmt.duration(best)}）`
              : `ベスト ${Fmt.duration(best)} との差 +${Fmt.duration(fin - best)}`}</div>
          </div>` : `
          <div class="card">
            <div class="sub" style="font-size:13px">${esc(course.name)}（${Fmt.km(courseDistance(course))} km）</div>
            <div style="display:flex;align-items:baseline;gap:4px">
              <span>残り</span><span class="num" style="font-size:26px;font-weight:700">${Fmt.km(left)}</span><span class="sub">km</span>
              <span class="sub num" style="margin-left:auto">ベスト ${best == null ? '--:--' : Fmt.duration(best)}</span>
            </div>
            <div class="bar"><div style="width:${(ratio * 100).toFixed(1)}%"></div></div>
            <div class="hint">ゴール地点に着くと自動でタイムを記録します</div>
          </div>`;
      }
    } else if (changed('box', 'none')) $('#course-box').innerHTML = '';

    // 地図
    const pts = s ? s.points : [];
    if (changed('map', `${course ? course.id : '-'}:${pts.length}`)) {
      const cp = course ? course.points : [];
      layer.draw({
        course: cp,
        track: pts,
        dots: [
          cp.length && { p: cp[0], r: 6, fill: C.ink, ring: C.ground },
          cp.length && { p: cp[cp.length - 1], r: 6, fill: C.red, ring: C.ground },
          pts.length && { p: pts[pts.length - 1], r: 7, fill: C.orange, ring: C.ink },
        ].filter(Boolean),
      });
      if (pts.length) map.setView([pts[pts.length - 1][0], pts[pts.length - 1][1]], pts.length === 1 ? 17 : map.getZoom(), { animate: false });
      else if (course) fitPoints(map, cp);
      else locateIfAllowed().then((p) => { if (p && !Run.s) map.setView(p, 16); });
    }

    // ボタン
    if (changed('buttons', status)) {
      const b = $('#run-buttons');
      if (status === 'idle') {
        b.innerHTML = `<button class="big-btn" id="b-start">スタート</button>`;
        $('#b-start').addEventListener('click', () => {
          unlockAudio(); // iPhone はタップした瞬間でないと音を鳴らせるようにできない
          Run.start(Store.course(Store.selectedId));
          refresh();
        });
      } else {
        b.innerHTML = status === 'running'
          ? `<button class="big-btn orange" id="b-pause">一時停止</button><button class="big-btn plain" id="b-stop">終了</button>`
          : `<button class="big-btn" id="b-resume">再開</button><button class="big-btn plain" id="b-stop">終了</button>`;
        $('#b-pause')?.addEventListener('click', () => { Run.pause(); refresh(); });
        $('#b-resume')?.addEventListener('click', () => { unlockAudio(); Run.resume(); refresh(); });
        $('#b-stop').addEventListener('click', askStop);
      }
    }

    if (changed('warn', `${Run.denied}`)) {
      $('#run-warn').innerHTML = Run.denied
        ? '位置情報の許可が必要です。iPhone の「設定」→「プライバシーとセキュリティ」→「位置情報サービス」→「Safari の Web サイト」で「このAppの使用中」を選び、「正確な位置情報」をオンにしてください。'
        : '';
    }
    if (changed('splits', splits.length)) $('#run-splits').innerHTML = splitTable(splits);
  }

  const timer = setInterval(update, 250);
  viewUpdate = update;
  update();
  teardown = () => { clearInterval(timer); map.remove(); };
}

function openPicker() {
  const items = [{ id: null, name: 'コースなし（自由に走る）', sub: '' }].concat(
    Store.courses.map((c) => ({
      id: c.id, name: c.name,
      sub: `${Fmt.km(courseDistance(c))} km ・ ベスト ${bestOf(c.records) == null ? '--:--' : Fmt.duration(bestOf(c.records))}`,
    })),
  );
  const d = dialog({
    title: '走るコース',
    body: items.map((it, i) => `
      <div class="pick ${it.id === Store.selectedId ? 'on' : ''}" data-i="${i}">
        <span class="radio"></span><div><div class="t">${esc(it.name)}</div>${it.sub ? `<div class="sub num" style="font-size:13px">${it.sub}</div>` : ''}</div>
      </div>`).join('') + (Store.courses.length ? '' : '<div class="sub" style="margin-top:8px">コースは「コース」タブで地図に描いて作れます。</div>'),
    actions: [{ label: '閉じる' }],
  });
  d.el.querySelectorAll('.pick').forEach((el) => el.addEventListener('click', () => {
    Store.select(items[Number(el.dataset.i)].id);
    d.close();
    refresh();
  }));
}

function askStop() {
  const s = Run.s;
  if (!s) return;
  const note = s.course ? `<div style="margin-top:8px">${s.courseFinishMs != null
    ? `「${esc(s.course.name)}」のタイム ${Fmt.duration(s.courseFinishMs)} は記録済みです`
    : `「${esc(s.course.name)}」のゴールはまだ検出されていません。走りきった場合は「ゴールとして記録」を押すと、このタイムがコースに残ります`}</div>` : '';
  const elapsed = Run.elapsed(); // 「終了」を押した時点のタイム
  const save = () => { const r = Run.finish(); if (r.accumulatedMs >= 5000) Store.saveRun(r); refresh(); };
  dialog({
    title: '計測を終了しますか？',
    body: `<div class="num">${Fmt.km(s.distanceM)} km ・ ${Fmt.duration(elapsed)}</div>${note}`,
    actions: [
      { label: '続ける' },
      { label: '保存しない', red: true, onClick: () => { Run.finish(); refresh(); } },
      ...(s.course && s.courseFinishMs == null
        ? [{ label: 'ゴールとして記録', onClick: () => { Run.markGoal(elapsed); save(); } }] : []),
      { label: '保存して終了', onClick: save },
    ],
  });
}

function splitTable(splits) {
  if (!splits.length) return '';
  const laps = Splits.laps(splits), best = Math.min(...laps);
  return `<div class="splits"><h4>1km ごとのラップ</h4>${laps.map((lap, i) => `
    <div class="split"><span class="k">${i + 1} km</span>
      <div class="track"><div class="${lap === best ? 'best' : ''}" style="width:${((best / lap) * 100).toFixed(1)}%"></div></div>
      <span class="v num">${Fmt.pace(lap / 1000)}</span></div>`).join('')}</div>`;
}

/* ========== コース画面 ========== */
function renderCourse(root) {
  if (courseView.mode === 'editor') return renderEditor(root);
  if (courseView.mode === 'detail' && Store.course(courseView.id)) return renderDetail(root, Store.course(courseView.id));
  courseView = { mode: 'list' };
  root.innerHTML = `<div class="scroll">
    <button class="primary" id="new-course">＋ 地図でコースを作る</button>
    ${Store.courses.length ? Store.courses.map((c) => {
      const best = bestOf(c.records);
      return `<div class="item" data-id="${c.id}">
        <div class="name">${esc(c.name)}</div>
        <div class="row"><span class="big num">${Fmt.km(courseDistance(c))}</span><span class="sub">&nbsp;km</span>
          <div class="right"><div class="num" style="font-weight:700">${best == null ? 'まだ記録なし' : 'ベスト ' + Fmt.duration(best)}</div>
          <div class="sub">${c.records.length} 回走った</div></div></div>
      </div>`;
    }).join('') : '<div class="empty" style="margin-top:25vh">よく走るコースを地図に描いておくと、<br>距離が分かり、タイムを記録できます。</div>'}
  </div>`;
  $('#new-course').addEventListener('click', () => { courseView = { mode: 'editor' }; show('course'); });
  root.querySelectorAll('.item').forEach((el) => el.addEventListener('click', () => {
    courseView = { mode: 'detail', id: Number(el.dataset.id) };
    show('course');
  }));
}

/** 地図をタップして点を置き、コースを描く */
function renderEditor(root) {
  root.innerHTML = `<div class="full">
    <div class="topbar"><button class="back" id="ed-back">← 戻る</button><span style="flex:1"></span>
      <span class="km"><span class="num" id="ed-km">0.00</span><small> km</small></span></div>
    <div class="map-fill"><div class="map-el" id="ed-map"></div>
      <div class="float-hint" id="ed-hint"></div><button class="chip" id="ed-loc">現在地</button></div>
    <div class="toolbar"><button id="ed-undo">1つ戻す</button><button id="ed-loop">周回にする</button><button class="go" id="ed-save">保存</button></div>
  </div>`;
  const pts = [];
  const map = makeMap($('#ed-map'), true);
  const layer = routeLayer(map);
  const same = (a, b) => a && b && a[0] === b[0] && a[1] === b[1];

  function redraw() {
    layer.draw({
      course: pts,
      dots: pts.map((p, i) => i === 0 ? { p, r: 7, fill: C.ink, ring: C.ground }
        : i === pts.length - 1 ? { p, r: 7, fill: C.orange, ring: C.ground }
        : { p, r: 3.5, fill: C.ink, ring: C.ground }),
    });
    $('#ed-km').textContent = Fmt.km(Geo.pathLength(pts));
    $('#ed-hint').textContent = pts.length ? '走る道に沿って曲がり角ごとにタップ' : 'スタート地点をタップ';
    $('#ed-undo').disabled = !pts.length;
    $('#ed-loop').disabled = pts.length < 2 || same(pts[0], pts[pts.length - 1]);
    $('#ed-save').disabled = pts.length < 2;
  }
  map.on('click', (e) => { pts.push([e.latlng.lat, e.latlng.lng]); redraw(); });
  $('#ed-undo').addEventListener('click', () => { pts.pop(); redraw(); });
  $('#ed-loop').addEventListener('click', () => { pts.push(pts[0].slice()); redraw(); });
  $('#ed-loc').addEventListener('click', async () => { const p = await locateIfAllowed(true); if (p) map.setView(p, 17); });
  $('#ed-back').addEventListener('click', () => { courseView = { mode: 'list' }; show('course'); });
  $('#ed-save').addEventListener('click', () => {
    const d = dialog({
      title: 'コースの名前',
      body: `<div class="num" style="color:var(--lime);font-weight:700">${Fmt.km(Geo.pathLength(pts))} km</div>
        <input id="course-name" maxlength="40" value="${esc('コース ' + (Store.courses.length + 1))}">`,
      actions: [
        { label: 'キャンセル' },
        {
          label: '保存', onClick: () => {
            Store.addCourse($('#course-name', d.el).value.trim() || 'コース', pts);
            courseView = { mode: 'list' };
            show('course', { force: true });
          },
        },
      ],
    });
    $('#course-name', d.el).focus();
  });
  // 描きかけのまま離れるときは確かめる
  leaveGuard = (proceed) => {
    if (!pts.length) return true;
    dialog({
      title: '描いたコースを捨てますか？',
      actions: [{ label: '描き続ける' }, { label: '捨てる', red: true, onClick: () => { courseView = { mode: 'list' }; proceed(); } }],
    });
    return false;
  };
  redraw();
  locateIfAllowed(true).then((p) => { if (p && !pts.length) map.setView(p, 17); });
  teardown = () => map.remove();
}

/** コースの地図・ベストタイム・これまでのタイム */
function renderDetail(root, c) {
  const ranked = c.records.slice().sort((a, b) => a.ms - b.ms);
  const best = ranked[0] ? ranked[0].ms : null;
  const dist = courseDistance(c);
  root.innerHTML = `<div class="full">
    <div class="topbar"><button class="back" id="dt-back">← 一覧</button><span class="title">${esc(c.name)}</span></div>
    <div style="height:240px;flex:none" id="dt-map"></div>
    <div class="scroll" style="flex:1">
      <div class="stats" style="margin-top:12px">
        <div class="stat"><div class="k">距離</div><div class="v num">${Fmt.km(dist)} km</div></div>
        <div class="stat"><div class="k">ベスト</div><div class="v num">${best == null ? '--:--' : Fmt.duration(best)}</div></div>
        <div class="stat"><div class="k">ベストペース</div><div class="v num">${Fmt.pace(best == null ? null : Fmt.avgPace(best, dist))}</div></div>
      </div>
      <div class="buttons" style="padding-bottom:0"><button class="big-btn" id="dt-run">このコースを走る</button></div>
      <div class="section">${ranked.length ? 'タイム（速い順）' : 'まだタイムがありません。スタート地点から走り、ゴール地点に着くと自動でタイムが記録されます。'}</div>
      ${ranked.map((r, i) => `<div class="rec ${i === 0 ? 'best' : ''}">
        <span class="rank">${i + 1}</span><span class="when">${Fmt.date(r.at, true)}</span>
        <div class="time"><div class="num">${Fmt.duration(r.ms)}</div><div class="sub num" style="font-size:13px;font-weight:400">${Fmt.pace(Fmt.avgPace(r.ms, dist))}/km</div></div>
      </div>`).join('')}
      <button class="danger" id="dt-delete">このコースを削除</button>
    </div>
  </div>`;
  const map = makeMap($('#dt-map'), true);
  routeLayer(map).draw({
    course: c.points,
    dots: [{ p: c.points[0], r: 7, fill: C.ink, ring: C.ground }, { p: c.points[c.points.length - 1], r: 7, fill: C.orange, ring: C.ground }],
  });
  setTimeout(() => { map.invalidateSize(); fitPoints(map, c.points); }, 0);
  $('#dt-back').addEventListener('click', () => { courseView = { mode: 'list' }; show('course'); });
  $('#dt-run').addEventListener('click', () => { Store.select(c.id); show('run'); });
  $('#dt-delete').addEventListener('click', () => dialog({
    title: 'コースを削除しますか？',
    body: `「${esc(c.name)}」と、その ${c.records.length} 件のタイムを削除します。元に戻せません。`,
    actions: [{ label: 'キャンセル' }, { label: '削除', red: true, onClick: () => { Store.deleteCourse(c.id); courseView = { mode: 'list' }; show('course'); } }],
  }));
  teardown = () => map.remove();
}

/* ========== 記録画面 ========== */
let openRunId = null;

function renderHistory(root) {
  const runs = Store.runs;
  const total = runs.reduce((a, r) => a + r.distanceM, 0);
  const totalMs = runs.reduce((a, r) => a + r.durationMs, 0);
  root.innerHTML = `<div class="scroll">
    ${runs.length ? `<div class="stats" style="margin-top:8px">
      <div class="stat"><div class="k">合計距離</div><div class="v num">${Fmt.km(total)} km</div></div>
      <div class="stat"><div class="k">回数</div><div class="v num">${runs.length} 回</div></div>
      <div class="stat"><div class="k">合計時間</div><div class="v num">${Fmt.duration(totalMs)}</div></div>
    </div>` : '<div class="empty">まだ記録がありません。<br>「計測」から走ってみましょう。</div>'}
    ${runs.map((r) => `<div class="item" data-id="${r.id}">
      <div class="sub">${Fmt.date(r.startedAt)}</div>
      ${r.courseName ? `<div class="run-tag ${r.courseTimeMs != null ? 'done' : ''}">コース：${esc(r.courseName)}${r.courseTimeMs != null ? ' ・ ゴール ' + Fmt.duration(r.courseTimeMs) : ' ・ 途中まで'}</div>` : ''}
      <div class="row"><span class="big num" style="font-size:32px">${Fmt.km(r.distanceM)}</span><span class="sub">&nbsp;km</span>
        <div class="right"><div class="num" style="font-weight:700;font-size:18px">${Fmt.duration(r.durationMs)}</div>
        <div class="sub num">平均 ${Fmt.pace(Fmt.avgPace(r.durationMs, r.distanceM))}/km</div></div></div>
      ${openRunId === r.id ? `${routeSvg(r.points)}${splitTable(r.splits)}
        <div style="text-align:right"><button class="danger" data-del="${r.id}">この記録を削除</button></div>` : ''}
    </div>`).join('')}
    <div class="section" style="margin-top:28px">バックアップ（機種変更や、ホーム画面のアイコンを消すときに）</div>
    <div class="backup" style="margin-top:0"><button id="bk-export">書き出す</button><button id="bk-import">読み込む</button></div>
    <input type="file" id="bk-file" accept="application/json,.json" hidden>
  </div>`;
  root.querySelectorAll('.item').forEach((el) => el.addEventListener('click', (e) => {
    const del = e.target.closest('[data-del]');
    if (del) {
      const r = runs.find((x) => x.id === Number(del.dataset.del));
      dialog({
        title: '記録を削除しますか？',
        body: `${Fmt.date(r.startedAt)} の ${Fmt.km(r.distanceM)} km を削除します。元に戻せません。`,
        actions: [{ label: 'キャンセル' }, { label: '削除', red: true, onClick: () => { Store.deleteRun(r.id); openRunId = null; show('history'); } }],
      });
      return;
    }
    const id = Number(el.dataset.id);
    openRunId = openRunId === id ? null : id;
    const top = root.querySelector('.scroll').scrollTop;
    show('history');
    $('#view .scroll').scrollTop = top;
  }));
  $('#bk-export').addEventListener('click', exportData);
  $('#bk-import').addEventListener('click', () => $('#bk-file').click());
  $('#bk-file').addEventListener('change', (e) => { const f = e.target.files[0]; if (f) importData(f); e.target.value = ''; });
}

/** 緯度経度をそのまま平面に写して、走った道を描く */
function routeSvg(points) {
  if (!points || points.length < 2) return '';
  const lats = points.map((p) => p[0]), lons = points.map((p) => p[1]);
  const minLat = Math.min(...lats), maxLat = Math.max(...lats), minLon = Math.min(...lons), maxLon = Math.max(...lons);
  const kx = Math.cos(((minLat + maxLat) / 2) * Math.PI / 180);
  const w = Math.max((maxLon - minLon) * kx, 1e-6), h = Math.max(maxLat - minLat, 1e-6);
  const W = 320, H = 200, pad = 14;
  const sc = Math.min((W - 2 * pad) / w, (H - 2 * pad) / h);
  const ox = (W - w * sc) / 2, oy = (H - h * sc) / 2;
  const at = (p) => [(ox + (p[1] - minLon) * kx * sc).toFixed(1), (oy + (maxLat - p[0]) * sc).toFixed(1)];
  const segs = new Map();
  for (const p of points) { if (!segs.has(p[2])) segs.set(p[2], []); segs.get(p[2]).push(at(p).join(',')); }
  const lines = [...segs.values()].filter((s) => s.length > 1).map((s) => s.join(' '));
  const [sx, sy] = at(points[0]), [ex, ey] = at(points[points.length - 1]);
  return `<svg class="route" viewBox="0 0 ${W} ${H}" preserveAspectRatio="xMidYMid meet">
    ${lines.map((l) => `<polyline points="${l}" fill="none" stroke="${C.ground}" stroke-width="9" stroke-linecap="round" stroke-linejoin="round"/>
    <polyline points="${l}" fill="none" stroke="${C.lime}" stroke-width="5" stroke-linecap="round" stroke-linejoin="round"/>`).join('')}
    <circle cx="${sx}" cy="${sy}" r="7" fill="${C.ink}"/><circle cx="${sx}" cy="${sy}" r="4" fill="${C.ground}"/>
    <circle cx="${ex}" cy="${ey}" r="7" fill="${C.orange}"/></svg>`;
}

/* ========== バックアップ ========== */
async function exportData() {
  const d = new Date(), p = (n) => String(n).padStart(2, '0');
  const name = `runmeter-${d.getFullYear()}${p(d.getMonth() + 1)}${p(d.getDate())}.json`;
  const json = JSON.stringify({ app: 'runmeter', version: 1, exportedAt: d.toISOString(), courses: Store.courses, runs: Store.runs });
  const file = new File([json], name, { type: 'application/json' });
  // iPhone では共有シートから「ファイル」や AirDrop に保存できる
  if (navigator.canShare && navigator.canShare({ files: [file] })) {
    try { await navigator.share({ files: [file], title: 'ランメーターのバックアップ' }); return; }
    catch (e) { if (e.name === 'AbortError') return; }
  }
  const a = document.createElement('a');
  a.href = URL.createObjectURL(file);
  a.download = name;
  document.body.append(a);
  a.click();
  setTimeout(() => { URL.revokeObjectURL(a.href); a.remove(); }, 1000);
}

async function importData(file) {
  let data;
  try {
    data = JSON.parse(await file.text());
    if (data.app !== 'runmeter' || !Array.isArray(data.courses) || !Array.isArray(data.runs)) throw new Error();
  } catch {
    dialog({ title: '読み込めませんでした', body: 'ランメーターで書き出したファイルを選んでください。', actions: [{ label: 'OK' }] });
    return;
  }
  // 今のデータは消さずに、足りないものだけ足す
  const newCourses = data.courses.filter((c) => !Store.course(c.id));
  const newRuns = data.runs.filter((r) => !Store.runs.some((x) => x.id === r.id));
  let newRecords = 0;
  for (const c of data.courses) {
    const mine = Store.course(c.id);
    if (mine) newRecords += (c.records || []).filter((r) => !mine.records.some((x) => x.at === r.at)).length;
  }
  if (!newCourses.length && !newRuns.length && !newRecords) {
    dialog({ title: '追加するものはありません', body: 'このファイルの内容はすべて読み込み済みです。', actions: [{ label: 'OK' }] });
    return;
  }
  dialog({
    title: 'バックアップを読み込みますか？',
    body: `コース ${newCourses.length} 件、コースのタイム ${newRecords} 件、走った記録 ${newRuns.length} 件を追加します。今のデータは消えません。`,
    actions: [
      { label: 'キャンセル' },
      {
        label: '読み込む', onClick: () => {
          for (const c of data.courses) {
            const mine = Store.course(c.id);
            if (mine) mine.records.push(...(c.records || []).filter((r) => !mine.records.some((x) => x.at === r.at)));
          }
          Store.courses.push(...newCourses.map((c) => ({ id: c.id, name: c.name, points: c.points, records: c.records || [] })));
          Store.runs = [...Store.runs, ...newRuns].sort((a, b) => b.startedAt - a.startedAt);
          Store.saveCourses();
          Store.saveRuns();
          show('history');
        },
      },
    ],
  });
}

/* ========== 起動 ========== */
Store.load();
Run.restore();
document.querySelectorAll('.tab').forEach((b) => b.addEventListener('click', () => {
  // コースタブをもう一度押したら一覧へ
  show(b.dataset.tab, { courseList: b.dataset.tab === 'course' && tab === 'course' });
}));
show('run');
window.appReady = true; // 起動できた（index.html の失敗表示を止める）
document.getElementById('boot-problem')?.remove();

// ブラウザがデータを勝手に消さないよう頼む（ホーム画面に追加したアプリでは通常認められる）
if (navigator.storage && navigator.storage.persist) navigator.storage.persist().catch(() => {});
// 一度開けば電波がなくても起動できるように
if ('serviceWorker' in navigator && (location.protocol === 'https:' || location.hostname === 'localhost' || location.hostname === '127.0.0.1')) {
  navigator.serviceWorker.register('sw.js').catch(() => {});
}
