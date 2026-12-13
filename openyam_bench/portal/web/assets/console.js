// OpenYAM bench operator console (vanilla ES module, no build step, offline).
// Every POST is JSON, sent once (no retries);
// motion commands carry the connection epoch, this page's client id and a fresh request id.

import * as L from "./lib.js";

const POLL_MS = 160; // ~6 Hz state polling while visible
const POLL_HIDDEN_MS = 1000;
const STALE_MS = 2000; // a state older than this is shown as stale
const HEARTBEAT_MS = 1000;
const DATASETS_MS = 10000;
const MAX_CHAT = 60;
const MAX_EVENTS = 120;

const HW_CHECKLIST = [
  { id: "estop", text: "The hardware stop is within reach and I know where it is: the Devbox's red robot power switch, or your site's physical E-stop." },
  { id: "clear", text: "The workspace around both arms is clear of people and loose objects." },
  { id: "pose", text: "Both arms rest in a pose I checked by eye, and it matches the joint readings. Anvil's homing run (its Activate button) has finished." },
  { id: "present", text: "I will stay at this console and watch the bench while it is armed." },
];

const HW_STOP_TEXT = "This is a software stop, not a safety-rated emergency stop. The hardware stop is the Devbox's red robot power switch, or your site's physical E-stop.";

// ------------------------------------------------------------------ small DOM helpers
const $ = (sel, root = document) => root.querySelector(sel);
const $$ = (sel, root = document) => Array.from(root.querySelectorAll(sel));
const SVGNS = "http://www.w3.org/2000/svg";

function h(tag, attrs, ...kids) {
  const node = document.createElement(tag);
  if (attrs) {
    for (const [k, v] of Object.entries(attrs)) {
      if (v === null || v === undefined || v === false) continue;
      if (k === "class") node.className = v;
      else if (k === "text") node.textContent = v;
      else if (k === "dataset") Object.assign(node.dataset, v);
      else if (k.startsWith("on") && typeof v === "function") node.addEventListener(k.slice(2), v);
      else node.setAttribute(k, v === true ? "" : String(v));
    }
  }
  for (const kid of kids.flat()) {
    if (kid === null || kid === undefined || kid === false) continue;
    node.append(kid instanceof Node ? kid : document.createTextNode(String(kid)));
  }
  return node;
}

function icon(name, cls = "i") {
  const svg = document.createElementNS(SVGNS, "svg");
  svg.setAttribute("class", cls);
  svg.setAttribute("aria-hidden", "true");
  const use = document.createElementNS(SVGNS, "use");
  use.setAttribute("href", `#${name}`);
  svg.append(use);
  return svg;
}

const glyph = (name) => icon(`g-${name}`, "g");

function setText(node, text) {
  if (node && node.textContent !== text) node.textContent = text;
}

function setTone(node, tone) {
  if (!node) return;
  if (tone) {
    if (node.dataset.tone !== tone) node.dataset.tone = tone;
  } else if (node.dataset.tone) {
    delete node.dataset.tone;
  }
}

function setGlyph(svg, name) {
  const use = svg && svg.querySelector("use");
  if (!use) return;
  const href = `#g-${name}`;
  if (use.getAttribute("href") !== href) use.setAttribute("href", href);
}

function setDisabled(node, disabled) {
  if (node && node.disabled !== !!disabled) node.disabled = !!disabled;
}

function setHidden(node, hidden) {
  if (node && node.hidden !== !!hidden) node.hidden = !!hidden;
}

function setAttr(node, name, value) {
  if (!node) return;
  if (value === null || value === undefined) {
    if (node.hasAttribute(name)) node.removeAttribute(name);
  } else if (node.getAttribute(name) !== String(value)) {
    node.setAttribute(name, String(value));
  }
}

function setVar(node, name, value) {
  const v = value === null || value === undefined ? "" : String(value);
  if (node.style.getPropertyValue(name) !== v) node.style.setProperty(name, v);
}

const store = {
  get(k, d) {
    try {
      const v = localStorage.getItem(k);
      return v === null ? d : v;
    } catch {
      return d;
    }
  },
  set(k, v) {
    try {
      localStorage.setItem(k, v);
    } catch {
      /* storage unavailable */
    }
  },
};

const session = {
  get(k, d) {
    try {
      const v = sessionStorage.getItem(k);
      return v === null ? d : JSON.parse(v);
    } catch {
      return d;
    }
  },
  set(k, v) {
    try {
      sessionStorage.setItem(k, JSON.stringify(v));
    } catch {
      /* storage unavailable */
    }
  },
};

// ------------------------------------------------------------------ app state
const S = {
  auth: "unknown", // unknown | required | ok
  st: null, // last /api/state
  okAt: 0,
  reachable: true,
  failMsg: "",
  // Per page load on purpose: the server binds it at arm time, so a reloaded page must arm again.
  client: L.newId(),
  clock: new L.ClockSkew(),
  units: store.get("oy.units", "deg") === "rad" ? "rad" : "deg",
  stepDeg: Number(store.get("oy.step", "1")) || 1,
  view: "console",
  large: L.CAMERAS.includes(store.get("oy.large", "top")) ? store.get("oy.large", "top") : "top",
  teleop: { enabled: false, focused: false, side: "left" },
  inflight: new Set(),
  cams: {},
  datasets: null,
  dsError: "",
  dsLoading: false,
  dsAgain: false,
  dsAt: 0,
  showArchived: false,
  chat: session.get("oy.chat", []),
  chatPending: false,
  janeTask: session.get("oy.janeTask", ""),
  janeSig: "",
  doctor: null,
  doctorHost: "",
  mapDraft: {},
  setupMode: "guided",
  auto: { running: false, cancel: false },
  jointsOk: session.get("oy.jointsOk", ""), // epoch the operator confirmed in Setup step 3
  seq: [], // [ms, seq] samples for the state stream rate
  rec: { id: null, frames: null, at: 0, rate: null },
  hb: { inflight: false, failNotified: false },
  lastCmd: null,
  eventKey: "",
  autoSetupShown: false,
  stepMaxRad: null,
  stateWaiters: [],
};

const D = {}; // cached DOM references, filled in init()

// ------------------------------------------------------------------ API
class ApiError extends Error {
  constructor(status, detail) {
    super(detail);
    this.status = status;
  }
}

async function readError(res) {
  try {
    const j = await res.json();
    if (j && typeof j.detail === "string" && j.detail) return j.detail;
  } catch {
    /* not JSON */
  }
  return `${res.status} ${res.statusText || "error"}`.trim();
}

async function request(method, path, body, { authFlow = false } = {}) {
  let res;
  try {
    res = await fetch(path, {
      method,
      credentials: "same-origin",
      cache: "no-store",
      headers: method === "POST" ? { "Content-Type": "application/json", Accept: "application/json" } : { Accept: "application/json" },
      body: method === "POST" ? JSON.stringify(body ?? {}) : undefined,
    });
  } catch {
    throw new ApiError(0, "The console could not reach the portal. Check that the service is running.");
  }
  if (!res.ok) {
    const detail = await readError(res);
    if (res.status === 401 && !authFlow) setAuth("required");
    throw new ApiError(res.status, detail);
  }
  try {
    return await res.json();
  } catch {
    return {};
  }
}

const post = (path, body, opts) => request("POST", path, body, opts);
const get = (path) => request("GET", path);

// ------------------------------------------------------------------ derived state
function derive() {
  const st = S.st || {};
  const ctl = st.controls || {};
  const now = Date.now();
  const fresh = !!S.st && S.reachable && now - S.okAt < STALE_MS;
  const connected = !!st.connected;
  const armed = !!st.armed;
  const client = ctl.client ?? null;
  const armedHere = armed && (client === null || client === S.client);
  const armedElsewhere = armed && !armedHere;
  const job = st.jane && st.jane.job ? st.jane.job : null;
  const jobRunning = !!job && job.status === "running";
  const stopped = !!st.stopped;
  const hasArms = !!(st.arms && (st.arms.left || st.arms.right));
  const previewHw = !!st.preview && st.mode === "anvil";
  const canMove = fresh && connected && armedHere && !stopped && !jobRunning && !previewHw;
  const moving = { left: st.arms?.left?.mode === "trajectory", right: st.arms?.right?.mode === "trajectory" };
  return { st, ctl, fresh, connected, armed, armedHere, armedElsewhere, job, jobRunning, stopped, hasArms, previewHw, canMove, moving, busy: !!st.busy, sim: L.isSimMode(st.mode) };
}

// ------------------------------------------------------------------ notices
function notice(tone, title, text, { timeout } = {}) {
  const g = glyph(tone === "ok" ? "ok" : tone === "bad" ? "bad" : tone === "warn" ? "warn" : "idle");
  if (tone === "ok" || tone === "warn" || tone === "bad") g.dataset.tone = tone;
  const body = h("div", { class: "notice-text" }, title ? h("strong", { text: title }) : null, text ? h("span", { text }) : null);
  const close = h("button", { type: "button", "aria-label": "Dismiss notice" }, icon("i-x"));
  const node = h("div", { class: "notice", role: tone === "bad" ? "alert" : "status", "data-kind": tone }, g, body, close);
  close.addEventListener("click", () => node.remove());
  D.notices.append(node);
  while (D.notices.children.length > 4) D.notices.firstElementChild.remove();
  const ms = timeout ?? (tone === "bad" ? 0 : 7000);
  if (ms) setTimeout(() => node.remove(), ms);
  return node;
}

function dismissNewestNotice() {
  const last = D.notices.lastElementChild;
  if (last) {
    last.remove();
    return true;
  }
  return false;
}

function setLastCmd(text, tone) {
  S.lastCmd = { text, tone, at: Date.now() };
  setText(D.motionLast, text);
  setTone(D.motionLast, tone === "bad" ? "bad" : null);
}

// ------------------------------------------------------------------ auth
function setAuth(next) {
  if (S.auth === next) return;
  S.auth = next;
  D.app.dataset.auth = next;
  if (next === "required") {
    clearTimeout(pollTimer);
    resetCameras();
    showView("login");
  } else if (next === "ok" && S.view === "login") {
    showView("console");
  }
  renderShell();
}

async function login(key, fromLink) {
  setText(D.loginError, "");
  setDisabled(D.loginSubmit, true);
  try {
    await post("/api/login", { key }, { authFlow: true });
    D.loginKey.value = "";
    S.auth = "unknown";
    D.app.dataset.auth = "unknown";
    showView("console");
    poll();
    loadDatasets();
  } catch (e) {
    S.auth = "required";
    D.app.dataset.auth = "required";
    showView("login");
    if (e.status === 401) setText(D.loginError, fromLink ? "The key in the link was not accepted. Paste the operator key instead." : "That key was not accepted. Check operator.key on the bench computer.");
    else setText(D.loginError, e.message);
  } finally {
    setDisabled(D.loginSubmit, false);
  }
}

// ------------------------------------------------------------------ polling
let pollTimer = 0;
let polling = false;

async function poll() {
  clearTimeout(pollTimer);
  if (polling) return;
  polling = true;
  const t0 = Date.now();
  try {
    const res = await fetch("/api/state", { credentials: "same-origin", cache: "no-store", headers: { Accept: "application/json" } });
    const t1 = Date.now();
    if (res.status === 401) {
      S.reachable = true;
      setAuth("required");
      return;
    }
    if (!res.ok) throw new Error(await readError(res));
    const data = await res.json();
    S.clock.add(res.headers.get("Date"), t0, t1);
    S.reachable = true;
    S.failMsg = "";
    if (S.auth !== "ok") setAuth("ok");
    onState(data, t1);
  } catch (e) {
    S.reachable = false;
    S.failMsg = e && e.message ? e.message : "no response";
    render();
  } finally {
    polling = false;
    if (S.auth !== "required") pollTimer = setTimeout(poll, document.hidden ? POLL_HIDDEN_MS : POLL_MS);
  }
}

function pollSoon() {
  if (S.auth === "required") return;
  clearTimeout(pollTimer);
  pollTimer = setTimeout(poll, 40);
}

function waitForState(pred, timeoutMs) {
  return new Promise((resolve) => {
    if (S.st && pred(S.st)) return resolve(true);
    const w = { pred, resolve };
    S.stateWaiters.push(w);
    setTimeout(() => {
      const i = S.stateWaiters.indexOf(w);
      if (i >= 0) {
        S.stateWaiters.splice(i, 1);
        resolve(false);
      }
    }, timeoutMs);
  });
}

function onState(st, now) {
  const prev = S.st;
  S.st = st;
  S.okAt = now;

  if (prev && prev.epoch && st.epoch && prev.epoch !== st.epoch) {
    for (const c of Object.values(S.cams)) c.shown = -1;
    if (S.teleop.focused) D.teleop.blur();
  }
  if (typeof st.seq === "number") {
    S.seq.push([now, st.seq]);
    while (S.seq.length > 40 || (S.seq.length && now - S.seq[0][0] > 5000)) S.seq.shift();
  }
  trackRecordingRate(st.session, now);

  // Dataset list follows session transitions (start, stop, saved, recovered).
  const ps = prev ? prev.session : null;
  const ns = st.session;
  if (prev && ((ps && !ns) || (!ps && ns) || (ps && ns && (ps.id !== ns.id || ps.status !== ns.status)))) loadDatasets();

  // First connection to hardware that is not live yet: open the guided setup once.
  if (!S.autoSetupShown && st.mode === "anvil" && !st.preview && !st.connected) {
    S.autoSetupShown = true;
    if (S.view === "console") showView("setup", { focus: false });
  } else if (st.connected) {
    S.autoSetupShown = true;
  }

  for (const w of [...S.stateWaiters]) {
    if (w.pred(st)) {
      S.stateWaiters.splice(S.stateWaiters.indexOf(w), 1);
      w.resolve(true);
    }
  }

  for (const name of L.CAMERAS) maybeFetchFrame(name);
  render();
}

function trackRecordingRate(sess, now) {
  if (!sess || !L.isNum(sess.frames)) {
    S.rec = { id: null, frames: null, at: 0, rate: null };
    return;
  }
  const r = S.rec;
  if (r.id !== sess.id || r.frames === null) {
    S.rec = { id: sess.id, frames: sess.frames, at: now, rate: null };
    return;
  }
  const dt = (now - r.at) / 1000;
  if (dt >= 1) {
    const inst = (sess.frames - r.frames) / dt;
    r.rate = r.rate === null ? inst : r.rate * 0.6 + inst * 0.4;
    r.frames = sess.frames;
    r.at = now;
  }
}

// ------------------------------------------------------------------ heartbeat (controls lease)
async function heartbeat() {
  const d = derive();
  if (!d.armedHere || !d.connected || document.visibilityState !== "visible" || S.hb.inflight || S.auth !== "ok") return;
  S.hb.inflight = true;
  try {
    const r = await post("/api/controls/heartbeat", { epoch: d.st.epoch, client: S.client });
    if (S.st && r && typeof r === "object" && "armed" in r) S.st.controls = { ...(S.st.controls || {}), ...r };
    S.hb.failNotified = false;
  } catch (e) {
    if (!S.hb.failNotified) {
      S.hb.failNotified = true;
      notice("bad", "Controls lease lost", `${e.message} Motion is disabled until you arm again.`);
    }
    pollSoon();
  } finally {
    S.hb.inflight = false;
  }
}

// ------------------------------------------------------------------ cameras
function camSnap(name) {
  const list = S.st && Array.isArray(S.st.cameras) ? S.st.cameras : [];
  return list.find((c) => c && c.name === name) || null;
}

function resetCameras() {
  for (const c of Object.values(S.cams)) {
    if (c.url) URL.revokeObjectURL(c.url);
    c.url = null;
    c.shown = -1;
    c.times = [];
    c.img.hidden = true;
    c.img.removeAttribute("src");
  }
}

function maybeFetchFrame(name) {
  const c = S.cams[name];
  const snap = camSnap(name);
  if (!c || !snap || !snap.live || c.inflight || document.hidden || S.auth === "required") return;
  const seq = Number(snap.seq);
  if (!Number.isFinite(seq)) return;
  if (seq < c.shown) c.shown = -1; // camera restarted its counter
  if (seq <= c.shown) return;
  c.inflight = true;
  fetch(`/api/cameras/${encodeURIComponent(name)}.jpg?seq=${seq}`, { credentials: "same-origin", cache: "no-store" })
    .then(async (res) => {
      if (res.status === 401) {
        setAuth("required");
        return;
      }
      if (!res.ok) {
        c.err = res.status === 503 ? "stale" : `HTTP ${res.status}`;
        return;
      }
      const hdr = Number(res.headers.get("x-camera-seq"));
      const blob = await res.blob();
      const url = URL.createObjectURL(blob);
      const probe = new Image();
      probe.src = url;
      try {
        await probe.decode();
      } catch {
        URL.revokeObjectURL(url);
        c.err = "decode";
        return;
      }
      const old = c.url;
      c.img.src = url;
      c.url = url;
      if (old) URL.revokeObjectURL(old); // the element now shows the new frame: release the old blob
      c.shown = Number.isFinite(hdr) && hdr > 0 ? hdr : seq;
      c.err = null;
      c.at = Date.now();
      c.times.push(performance.now());
      if (c.times.length > 90) c.times.splice(0, c.times.length - 90);
      if (c.img.hidden) c.img.hidden = false;
    })
    .catch(() => {
      c.err = "network";
    })
    .finally(() => {
      c.inflight = false;
      renderCam(name);
    });
}

function renderCam(name) {
  const c = S.cams[name];
  if (!c) return;
  const snap = camSnap(name);
  const d = derive();
  const live = !!(snap && snap.live);
  const hasFrame = c.shown >= 0 && !!c.url;
  let msg = "";
  let state = "live";
  if (!S.st) {
    msg = S.auth === "required" ? "Locked" : "Waiting for the portal";
    state = "off";
  } else if (!snap) {
    msg = "This camera is not reported by the backend";
    state = "off";
  } else if (!d.connected) {
    msg = hasFrame ? "Bench disconnected: last frame shown" : "Bench disconnected";
    state = "off";
  } else if (!live) {
    msg = L.isNum(snap.age_ms) ? `Stale: last frame ${L.age(snap.age_ms)} old` : hasFrame ? "Stale: no fresh frame" : "No signal";
    if (snap.detail) msg += `. ${snap.detail}`;
    state = hasFrame || L.isNum(snap.age_ms) ? "stale" : "off";
  } else if (!hasFrame) {
    msg = c.err === "stale" ? "No fresh frame yet" : "Loading the first frame";
    state = "stale";
  } else if (!d.fresh) {
    msg = "Console not updating";
    state = "stale";
  }
  c.fig.classList.toggle("is-stale", state === "stale");
  c.fig.classList.toggle("is-off", state === "off");
  setText(c.msg, msg);

  if (snap && snap.width > 0 && snap.height > 0) setVar(c.frame, "--ar", `${snap.width} / ${snap.height}`);

  const liveEl = c.live;
  const tone = state === "live" ? "ok" : state === "stale" ? "warn" : null;
  const word = state === "live" ? "Live" : state === "stale" ? "Stale" : "No signal";
  if (liveEl.dataset.word !== word) {
    liveEl.dataset.word = word;
    liveEl.replaceChildren(glyph(state === "live" ? "live" : state === "stale" ? "warn" : "idle"), document.createTextNode(word));
  }
  setTone(liveEl, tone);

  const parts = [];
  if (snap && snap.width > 0) parts.push(`${snap.width}\u00d7${snap.height}`);
  if (snap && L.isNum(snap.age_ms) && state !== "off" && d.fresh) parts.push(L.age(snap.age_ms));
  const fps = L.windowRate(c.times, performance.now());
  if (fps !== null && state === "live" && c.fig.classList.contains("is-large")) parts.push(`${fps.toFixed(1)} fps in browser`);
  setText(c.stats, parts.join(" \u00b7 "));
  const tip = snap ? [`Frame ${snap.seq ?? "?"}`, snap.width > 0 ? `${snap.width}\u00d7${snap.height}` : "", L.isNum(snap.age_ms) ? `age ${L.age(snap.age_ms)} (reported by the backend)` : "", fps !== null ? `${fps.toFixed(1)} frames per second shown in this browser (the camera may run faster)` : "", snap.detail || ""].filter(Boolean).join("; ") : null;
  setAttr(c.stats, "title", tip);
  setAttr(c.live, "title", tip);
}

function applyLarge() {
  for (const name of L.CAMERAS) {
    const c = S.cams[name];
    if (c) c.fig.classList.toggle("is-large", name === S.large);
  }
  D.wall.dataset.large = S.large;
}

// ------------------------------------------------------------------ joint tables
function buildJointTables() {
  for (const side of L.SIDES) {
    const t = $(`[data-joints="${side}"]`);
    const head = h(
      "div",
      { class: "jt-row jt-head", role: "row" },
      h("span", { role: "columnheader", text: "Joint" }),
      h("span", { class: "num h-pos", role: "columnheader", "data-h": "pos" }),
      h("span", { class: "h-gauge", role: "columnheader", title: "Position within the vendor reference range (not enforced)", text: "Range" }),
      h("span", { class: "num h-tgt", role: "columnheader", "data-h": "tgt" }),
      h("span", { class: "num h-vel", role: "columnheader", "data-h": "vel" }),
      h("span", { class: "num h-tau", role: "columnheader", text: "Torque N\u00b7m" }),
      h("span", { class: "num", role: "columnheader", text: "Jog" }),
    );
    t.append(head);
    const prefix = side === "left" ? "follower_l_" : "follower_r_";
    for (let j = 1; j <= 6; j++) {
      const mk = (dir) =>
        h(
          "button",
          {
            type: "button",
            class: "jog",
            "data-testid": `jog-${side}-${j}-${dir > 0 ? "plus" : "minus"}`,
            "data-side": side,
            "data-joint": j,
            "data-dir": dir,
            "aria-label": `${side === "left" ? "Left" : "Right"} arm joint ${j} ${dir > 0 ? "plus" : "minus"} one step`,
          },
          icon(dir > 0 ? "i-plus" : "i-minus"),
        );
      const row = h(
        "div",
        { class: "jt-row", role: "row", "data-joint": j },
        h("span", { class: "jt-j", role: "rowheader", title: `${prefix}joint${j}`, text: `J${j}` }),
        h("span", { class: "num jt-pos", role: "cell" }),
        gaugeEl(),
        h("span", { class: "num jt-tgt", role: "cell" }),
        h("span", { class: "num jt-vel", role: "cell", "data-label": "vel" }),
        h("span", { class: "num jt-tau", role: "cell", "data-label": "\u03c4" }),
        h("span", { class: "jt-jog", role: "cell" }, mk(-1), mk(1)),
      );
      t.append(row);
    }
    const g = (action) =>
      h(
        "button",
        { type: "button", class: "jog jog-text", "data-testid": `gripper-${side}-${action}`, "data-grip-side": side, "data-action": action, "aria-label": `${action === "open" ? "Open" : "Close"} ${side} gripper` },
        action === "open" ? "Open" : "Close",
      );
    const grip = h(
      "div",
      { class: "jt-row jt-grip", role: "row" },
      h("span", { class: "jt-j", role: "rowheader", title: `${prefix}finger_joint1 (jaw opening = 2 \u00d7 finger travel)`, text: "Grip" }),
      h("span", { class: "num jt-pos", role: "cell" }),
      gaugeEl(),
      h("span", { class: "num jt-tgt", role: "cell" }),
      h("span", { class: "jt-vel", role: "cell", "data-label": "" }),
      h("span", { class: "num jt-tau", role: "cell", "data-label": "\u03c4" }),
      h("span", { class: "jt-jog", role: "cell" }, g("open"), g("close")),
    );
    t.append(grip);
  }
}

function gaugeEl() {
  return h("span", { class: "gauge", role: "cell", "aria-hidden": "true" }, h("span", { class: "g-ref" }), h("span", { class: "g-zero" }), h("span", { class: "g-tgt" }), h("span", { class: "g-q" }));
}

function paintGauge(node, layout) {
  const set = (cls, varName, v) => {
    const part = node.querySelector(cls);
    if (v === null || v === undefined) part.setAttribute("data-null", "");
    else {
      part.removeAttribute("data-null");
      setVar(part, varName, v.toFixed(4));
    }
  };
  setVar(node, "--a", layout.refA.toFixed(4));
  setVar(node, "--b", layout.refB.toFixed(4));
  const ref = node.querySelector(".g-ref");
  setVar(ref, "--a", layout.refA.toFixed(4));
  setVar(ref, "--b", layout.refB.toFixed(4));
  set(".g-zero", "--z", layout.zero);
  set(".g-tgt", "--t", layout.target);
  set(".g-q", "--v", layout.value);
  node.classList.toggle("is-outside", !!layout.outside);
}

function renderUnitsHead() {
  const au = L.angleUnit(S.units);
  for (const n of $$('[data-h="pos"]')) setText(n, `Position ${au}`);
  for (const n of $$('[data-h="tgt"]')) setText(n, `Target ${au}`);
  for (const n of $$('[data-h="vel"]')) setText(n, `Velocity ${L.rateUnit(S.units)}`);
  for (const b of $$("[data-units]")) setAttr(b, "aria-checked", b.dataset.units === S.units ? "true" : "false");
}

function renderArms(d) {
  const st = d.st;
  D.arms.classList.toggle("is-stale-data", !d.fresh || !d.connected);
  for (const side of L.SIDES) {
    const arm = st.arms ? st.arms[side] : null;
    const panel = $(`.arm[data-side="${side}"]`);
    const rows = $$(`[data-joints="${side}"] .jt-row:not(.jt-head)`);
    setText($('[data-field="mode"]', panel), arm ? `Mode ${arm.mode || "unknown"}${d.moving[side] ? " \u00b7 moving" : ""}` : d.st && S.st ? "No joint state" : "");
    setHidden($('[data-field="teleop"]', panel), !(S.teleop.enabled && S.teleop.side === side));
    const sideOk = d.canMove && !d.moving[side];
    for (let j = 1; j <= 6; j++) {
      const row = rows[j - 1];
      const q = arm ? L.numAt(arm.q, j - 1) : null;
      const tq = arm ? L.numAt(arm.q_target, j - 1) : null;
      const dq = arm ? L.numAt(arm.dq, j - 1) : null;
      const tau = arm ? L.numAt(arm.tau, j - 1) : null;
      const ref = L.JOINT_REF_DEG[j - 1];
      const lay = L.gaugeLayout(q === null ? null : q * L.RAD2DEG, tq === null ? null : tq * L.RAD2DEG, ref[0], ref[1]);
      setText($(".jt-pos", row), L.angle(q, S.units));
      setText($(".jt-tgt", row), L.angle(tq, S.units));
      setText($(".jt-vel", row), L.rate(dq, S.units));
      setText($(".jt-tau", row), L.torque(tau));
      paintGauge($(".gauge", row), lay);
      const jlabel = $(".jt-j", row);
      setText(jlabel, lay.outside ? `J${j}*` : `J${j}`);
      setAttr(
        $(".jt-pos", row),
        "title",
        q === null ? null : `${(q * L.RAD2DEG).toFixed(3)}\u00b0 = ${q.toFixed(5)} rad${tq !== null ? `; target ${(tq * L.RAD2DEG).toFixed(3)}\u00b0 (error ${((tq - q) * L.RAD2DEG).toFixed(3)}\u00b0)` : ""}${lay.outside ? `; outside the vendor reference range ${ref[0]}\u00b0 to ${ref[1]}\u00b0 (not enforced)` : ""}`,
      );
      row.classList.toggle("is-teleop", S.teleop.enabled && S.teleop.side === side);
      for (const b of $$(".jog", row)) setDisabled(b, !sideOk);
    }
    const grip = rows[6];
    const gs = arm && arm.gripper ? arm.gripper : null;
    const open = gs ? L.jawMm(gs.position) : null;
    const tgt = gs ? L.jawMm(gs.target) : null;
    setText($(".jt-pos", grip), open === null ? "\u2013" : `${L.fixed(open, 1)} mm`);
    setText($(".jt-tgt", grip), tgt === null ? "\u2013" : `${L.fixed(tgt, 1)} mm`);
    setText($(".jt-vel", grip), gs ? (gs.grasped ? "Holding" : "Free") : "\u2013");
    setAttr($(".jt-vel", grip), "title", gs ? (gs.grasped ? "Closing but stalled before its target: something is in the jaws" : "Not holding an object") : null);
    setText($(".jt-tau", grip), gs ? L.torque(gs.effort) : "\u2013");
    paintGauge($(".gauge", grip), L.gaugeLayout(open, tgt, L.GRIPPER_REF_MM[0], L.GRIPPER_REF_MM[1]));
    for (const b of $$(".jog", grip)) setDisabled(b, !d.canMove);

    const tcpEl = $(`[data-tcp="${side}"]`);
    const tcp = arm && Array.isArray(arm.tcp) ? arm.tcp : null;
    if (tcp && tcp.length >= 7) {
      const rpy = L.quatToRpy(tcp[3], tcp[4], tcp[5], tcp[6]);
      const key = tcp.map((v) => (L.isNum(v) ? v.toFixed(4) : "x")).join(",") + S.units;
      if (tcpEl.dataset.key !== key) {
        tcpEl.dataset.key = key;
        const a = (v) => (S.units === "rad" ? `${L.fixed(v, 3)}` : `${L.fixed(v * L.RAD2DEG, 1)}\u00b0`);
        tcpEl.replaceChildren(
          h("span", null, h("b", { text: "TCP (world)" }), `x ${L.meters(tcp[0])}  y ${L.meters(tcp[1])}  z ${L.meters(tcp[2])} m`),
          rpy ? h("span", null, h("b", { text: "rpy" }), `${a(rpy[0])}  ${a(rpy[1])}  ${a(rpy[2])}`) : "",
        );
      }
    } else if (tcpEl.dataset.key !== "none") {
      tcpEl.dataset.key = "none";
      tcpEl.replaceChildren(h("span", null, h("b", { text: "TCP (world)" }), "\u2013"));
    }
  }
}

// ------------------------------------------------------------------ header and motion line
function renderShell() {
  const d = derive();
  const st = d.st;
  setText(D.mode, S.st ? L.modeLabel(st.mode, st.preview) : S.auth === "required" ? "Locked" : "Mode unknown");

  // connection
  let cState = "connecting";
  let cText = "Connecting";
  let cTone = null;
  let cGlyph = "idle";
  let cTitle = "";
  if (S.auth === "required") {
    cState = "locked";
    cText = "Locked";
  } else if (!S.reachable) {
    cState = "unreachable";
    cText = "Console unreachable";
    cTone = "bad";
    cGlyph = "bad";
    cTitle = `Last error: ${S.failMsg}`;
  } else if (S.st) {
    const ageMs = Date.now() - S.okAt;
    if (st.connected) {
      cState = "connected";
      cText = ageMs > STALE_MS ? `Connected \u00b7 no update ${L.age(ageMs)}` : "Connected";
      cTone = ageMs > STALE_MS ? "warn" : "ok";
      cGlyph = ageMs > STALE_MS ? "warn" : "ok";
    } else {
      cState = "disconnected";
      cText = "Disconnected";
      cTone = "bad";
      cGlyph = "bad";
    }
    cTitle = [st.detail, st.epoch ? `Connection epoch ${String(st.epoch).slice(0, 12)}` : ""].filter(Boolean).join(" \u00b7 ");
  }
  D.conn.dataset.state = cState;
  setText(D.connText, cText);
  setTone(D.conn, cTone);
  setGlyph(D.conn.querySelector(".g"), cGlyph);
  setAttr(D.conn, "title", cTitle || null);

  // arming
  let aState = "disarmed";
  let aText = "Disarmed";
  let aTone = null;
  let aGlyph = "idle";
  if (d.stopped) {
    aState = "stopped";
    aText = "Stopped";
    aTone = "bad";
    aGlyph = "bad";
  } else if (d.armedHere) {
    aState = "armed";
    aText = "Armed";
    aTone = "warn";
    aGlyph = "armed";
  } else if (d.armedElsewhere) {
    aState = "armed-elsewhere";
    aText = "Armed in another page";
    aTone = "warn";
    aGlyph = "armed";
  }
  D.armchip.dataset.state = aState;
  setText(D.armText, aText);
  setTone(D.armchip, aTone);
  setGlyph(D.armchip.querySelector(".g"), aGlyph);
  const lease = d.ctl.lease_ms;
  setAttr(D.armchip, "title", d.armed && L.isNum(lease) ? `Controls lease ${L.age(lease)} left; renewed every second while this page is visible.` : null);

  // motion
  let mText = "Idle";
  let mState = "idle";
  if (d.jobRunning) {
    mText = "Jane task running";
    mState = "task";
  } else if (d.busy || d.moving.left || d.moving.right) {
    mText = "Moving";
    mState = "moving";
  }
  D.motionchip.dataset.state = mState;
  setText(D.motionText, mText);

  // header buttons
  const authed = S.auth === "ok";
  setHidden(D.btnArm, d.armedHere);
  setHidden(D.btnDisarm, !d.armed);
  setText(D.btnArm, d.armedElsewhere ? "Arm here" : "Arm");
  const armBlock = armBlocker(d);
  setDisabled(D.btnArm, !authed || !!armBlock || S.inflight.has("arm"));
  setAttr(D.btnArm, "title", armBlock || "Confirm the checklist and arm the bench for this page");
  setDisabled(D.btnDisarm, !authed || S.inflight.has("disarm"));
  setDisabled(D.btnReset, !authed || !d.stopped || S.inflight.has("reset"));
  setAttr(D.btnReset, "title", d.stopped ? "Clear the software stop. The bench stays disarmed." : "Reset is needed only after a stop");
  setDisabled(D.btnStop, !authed);

  D.app.classList.toggle("is-stale", !!S.st && !d.fresh);
}

function armBlocker(d) {
  if (!S.st) return "Waiting for the portal";
  if (!d.fresh) return "The console is not receiving fresh state";
  if (d.stopped) return "Stopped: press Reset first";
  if (!d.connected) return "The bench is not connected";
  if (!d.hasArms) return "No live joint readings yet";
  if (d.previewHw) return "Preview never drives hardware";
  if (d.jobRunning) return "A Jane task is still finishing";
  return "";
}

function renderMotion(d) {
  let tone = null;
  let g = "idle";
  let title = "Disarmed";
  let detail = "Arm the bench to enable jog, home and gripper.";
  if (!S.reachable) {
    tone = "bad";
    g = "bad";
    title = "Console unreachable";
    detail = "No response from the portal. Retrying; the readings below are the last ones received.";
  } else if (!S.st) {
    title = "Connecting";
    detail = "Waiting for the first state from the portal.";
  } else if (!d.connected) {
    tone = "bad";
    g = "bad";
    title = "Bench disconnected";
    const det = String(d.st.detail || "Waiting for the backend.").trim();
    detail = /[.!?]$/.test(det) ? det : `${det}.`;
  } else if (d.stopped) {
    tone = "bad";
    g = "bad";
    title = "Stopped";
    detail = "The software stop is latched and holds position. Press Reset, check the bench, then Arm.";
  } else if (d.jobRunning) {
    tone = "warn";
    g = "warn";
    const t = (d.st.jane.tasks || []).find((x) => x.id === d.job.task);
    title = "Jane task running";
    detail = `${t ? t.title : d.job.task}. Operator jog, home and gripper wait until it ends. Stop or Cancel task halts it.`;
  } else if (d.armedHere) {
    tone = "warn";
    g = "armed";
    title = "Armed";
    const mv = L.SIDES.filter((s) => d.moving[s]);
    detail = mv.length ? `Moving: ${mv.join(" and ")} arm.` : "Jog, home and gripper are live. The lease renews every second while this page is visible.";
  } else if (d.armedElsewhere) {
    tone = "warn";
    g = "armed";
    title = "Armed in another page";
    detail = "This page cannot move the arms. Arm here to take over, or Disarm.";
  }
  setHidden(D.motionSetup, !(S.st && !d.connected && d.st.mode === "anvil" && !d.st.preview && S.view === "console"));
  setTone(D.motionLine, tone);
  setGlyph(D.motionLine.querySelector(".g"), g);
  setText(D.motionTitle, title);
  setText(D.motionDetail, detail);
  setDisabled(D.btnHome, !d.canMove || d.moving.left || d.moving.right);
  for (const b of $$("[data-home]")) setDisabled(b, !d.canMove || d.moving[b.dataset.home]);
  renderTeleop(d);
}

// ------------------------------------------------------------------ commands
function motionBody(d, extra) {
  return { epoch: d.st.epoch, client: S.client, request_id: L.newId(), ...extra };
}

async function runOnce(key, fn) {
  if (S.inflight.has(key)) return undefined;
  S.inflight.add(key);
  renderShell();
  try {
    return await fn();
  } finally {
    S.inflight.delete(key);
    renderShell();
    pollSoon();
  }
}

function flash(node) {
  if (!node) return;
  node.classList.add("is-hit");
  setTimeout(() => node.classList.remove("is-hit"), 160);
}

async function jog(side, joint, dir, source) {
  const d = derive();
  const stepText = L.stepLabel(S.stepDeg, S.units);
  const label = `Jog ${side} J${joint} ${dir > 0 ? "+" : "\u2212"}${stepText}`;
  if (!d.canMove || d.moving[side]) {
    setLastCmd(`${label}: not sent. ${d.moving[side] ? `The ${side} arm is still moving.` : motionBlocker(d)}`, "bad");
    return;
  }
  const key = `jog-${side}`;
  if (S.inflight.has(key)) {
    setLastCmd(`${label}: not sent. The previous step is still being sent.`, "bad");
    return;
  }
  flash(source || $(`[data-testid="jog-${side}-${joint}-${dir > 0 ? "plus" : "minus"}"]`));
  const delta = dir * S.stepDeg * L.DEG2RAD;
  await runOnce(key, async () => {
    try {
      await post("/api/controls/jog", motionBody(d, { side, joint, delta }));
      setLastCmd(`${label}: sent.`);
    } catch (e) {
      setLastCmd(`${label}: refused. ${e.message}`, "bad");
    }
  });
}

async function home(side) {
  const d = derive();
  const label = side === "both" ? "Home both arms" : `Home ${side} arm`;
  if (!d.canMove) {
    setLastCmd(`${label}: not sent. ${motionBlocker(d)}`, "bad");
    return;
  }
  await runOnce(`home-${side}`, async () => {
    try {
      await post("/api/controls/home", motionBody(d, { side }));
      setLastCmd(`${label}: sent. The arm${side === "both" ? "s move" : " moves"} to the ready pose.`);
    } catch (e) {
      setLastCmd(`${label}: refused. ${e.message}`, "bad");
    }
  });
}

async function gripper(side, action, source) {
  const d = derive();
  const label = `${action === "open" ? "Open" : "Close"} ${side} gripper`;
  if (!d.canMove) {
    setLastCmd(`${label}: not sent. ${motionBlocker(d)}`, "bad");
    return;
  }
  flash(source || $(`[data-testid="gripper-${side}-${action}"]`));
  await runOnce(`gripper-${side}`, async () => {
    try {
      await post("/api/controls/gripper", motionBody(d, { side, action }));
      setLastCmd(`${label}: sent.`);
    } catch (e) {
      setLastCmd(`${label}: refused. ${e.message}`, "bad");
    }
  });
}

function motionBlocker(d) {
  if (!d.fresh) return "The console is not receiving fresh state.";
  if (!d.connected) return "The bench is not connected.";
  if (d.stopped) return "Stopped: press Reset, then Arm.";
  if (d.jobRunning) return "A Jane task is running.";
  if (d.previewHw) return "Preview never drives hardware.";
  if (d.armedElsewhere) return "Armed in another page: arm here to take over.";
  if (!d.armedHere) return "Arm the bench first.";
  return "";
}

async function stop() {
  const st = S.st || {};
  const body = { client: S.client };
  if (st.epoch) body.epoch = st.epoch;
  setLastCmd("Stop: sending.");
  try {
    const r = await post("/api/controls/stop", body);
    // The server appends its generic stop notice; the console states the kit's hardware stop itself.
    let detail = r && typeof r.detail === "string" && r.detail ? r.detail : "Holding the measured position.";
    if (r && typeof r.notice === "string" && r.notice) detail = detail.replace(r.notice, "").trim();
    setLastCmd(`Stop: sent. ${detail}`);
    notice("warn", "Stopped", `${detail} ${HW_STOP_TEXT}`.trim());
  } catch (e) {
    setLastCmd(`Stop: failed. ${e.message}`, "bad");
    notice("bad", "Stop failed", `${e.message} If the arms are moving, use the hardware stop: the Devbox's red robot power switch, or your site's physical E-stop.`);
  }
  pollSoon();
}

async function reset() {
  const st = S.st || {};
  await runOnce("reset", async () => {
    try {
      const r = await post("/api/controls/reset", { epoch: st.epoch || undefined, client: S.client });
      setLastCmd(`Reset: ${r && r.detail ? r.detail : "stop cleared; still disarmed."}`);
    } catch (e) {
      notice("bad", "Reset failed", e.message);
    }
  });
}

async function disarm() {
  const st = S.st || {};
  await runOnce("disarm", async () => {
    try {
      const r = await post("/api/controls/disarm", { epoch: st.epoch || undefined, client: S.client });
      setLastCmd(`Disarm: ${r && r.detail ? r.detail : "disarmed."}`);
    } catch (e) {
      notice("bad", "Disarm failed", e.message);
    }
  });
}

async function armNow(checklist) {
  const d = derive();
  const block = armBlocker(d);
  if (block) throw new ApiError(0, block);
  const r = await runOnce("arm", () => post("/api/controls/arm", { epoch: d.st.epoch, client: S.client, checklist, request_id: L.newId() }));
  if (r === undefined) throw new ApiError(0, "Arming is already in progress.");
  S.hb.failNotified = false;
  if (S.st) {
    S.st.armed = !!r.armed;
    S.st.controls = { ...(S.st.controls || {}), ...r };
  }
  setLastCmd(`Armed for connection ${String(d.st.epoch || "").slice(0, 12)}. Esc or Stop halts motion.`);
  render();
  heartbeat();
  return r;
}

// ------------------------------------------------------------------ arm dialog and checklists
function checklistItems(d) {
  return d.sim ? [] : HW_CHECKLIST;
}

function fillChecklist(ul, d, prefix) {
  const items = checklistItems(d);
  const sig = items.map((i) => i.id).join(",") + (d.sim ? "sim" : "hw");
  if (ul.dataset.sig !== sig) {
    ul.dataset.sig = sig;
    ul.replaceChildren(
      ...(items.length
        ? items.map((it, i) => h("li", null, h("label", null, h("input", { type: "checkbox", "data-check": it.id, "data-testid": `${prefix}-check-${i}` }), h("span", { text: it.text }))))
        : [h("li", { class: "ack", text: "Nothing physical moves in simulation. Arming enables jog, home, gripper and Jane Run for this connection only, and this page renews the controls lease every second while it is visible." })]),
    );
  }
  return items;
}

function checkedIds(ul) {
  return $$("input[data-check]", ul).filter((i) => i.checked).map((i) => i.dataset.check);
}

function openArmDialog() {
  const d = derive();
  const block = armBlocker(d);
  if (block) {
    notice("warn", "Cannot arm yet", block);
    return;
  }
  const items = fillChecklist(D.armChecklist, d, "arm");
  for (const i of $$("input[data-check]", D.armChecklist)) i.checked = false;
  const host = S.doctor?.host || d.st.doctor?.host;
  const conn = `connection ${String(d.st.epoch).slice(0, 12)}`;
  setText(
    D.armContext,
    d.sim
      ? `${L.modeLabel(d.st.mode, d.st.preview)} \u00b7 ${conn}.`
      : `${L.modeLabel(d.st.mode, d.st.preview)}${host ? ` at ${host}` : ""} \u00b7 ${conn}. The real arms will respond to jog, home, gripper and Jane Run. Confirm each item.`,
  );
  setText(D.armError, "");
  updateArmConfirm();
  D.armOpener = document.activeElement;
  D.armDialog.showModal();
  const first = $("input[data-check]", D.armChecklist);
  (first || D.armConfirm).focus();
  return items;
}

function updateArmConfirm() {
  const all = $$("input[data-check]", D.armChecklist);
  setDisabled(D.armConfirm, all.some((i) => !i.checked) || S.inflight.has("arm"));
}

function closeArmDialog() {
  if (D.armDialog.open) D.armDialog.close();
  const back = D.armOpener && D.armOpener.isConnected && !D.armOpener.hidden ? D.armOpener : D.btnStop;
  if (back && typeof back.focus === "function") back.focus();
}

async function confirmArm() {
  const d = derive();
  const items = checklistItems(d);
  const ids = checkedIds(D.armChecklist);
  if (ids.length < items.length) {
    setText(D.armError, "Confirm every item before arming.");
    return;
  }
  setText(D.armError, "");
  try {
    await armNow(items.length ? ids : ["simulation"]);
    closeArmDialog();
  } catch (e) {
    setText(D.armError, e.message);
  } finally {
    updateArmConfirm();
  }
}

// ------------------------------------------------------------------ keyboard teleop
function renderTeleop(d) {
  setAttr(D.btnTeleop, "aria-pressed", S.teleop.enabled ? "true" : "false");
  setHidden(D.teleop, !S.teleop.enabled);
  if (!S.teleop.enabled) return;
  const side = S.teleop.side === "left" ? "Left" : "Right";
  let title;
  let sub;
  if (!S.teleop.focused) {
    title = `Keyboard teleop paused \u00b7 ${side} arm`;
    sub = "Click here or press Tab to focus, then drive with the keys below. One step per key press; holding a key does not repeat.";
  } else if (!d.canMove) {
    title = `Keyboard focused \u00b7 ${side} arm \u00b7 motion disabled`;
    sub = motionBlocker(d) || "Waiting for the bench.";
  } else {
    title = `Driving the ${side.toLowerCase()} arm`;
    sub = `Each key press sends one ${L.stepLabel(S.stepDeg, S.units)} step. Leaving this area stops listening.`;
  }
  setText(D.teleopTitle, title);
  setText(D.teleopSub, sub);
  setText(D.teleopStep, L.stepLabel(S.stepDeg, S.units));
  D.teleop.classList.toggle("is-focused", S.teleop.focused);
}

function setTeleop(on) {
  S.teleop.enabled = on;
  if (!on && S.teleop.focused) D.teleop.blur();
  render();
  if (on) D.teleop.focus();
}

function onTeleopKey(e) {
  if (e.key === "Escape" || e.ctrlKey || e.metaKey || e.altKey) return;
  const a = L.TELEOP_KEYS[e.code];
  if (!a) return;
  e.preventDefault();
  if (e.repeat) return; // one step per physical press
  flash($(`kbd[data-code="${e.code}"]`, D.teleop));
  if (a.side) {
    S.teleop.side = a.side;
    setLastCmd(`Keyboard target: ${a.side} arm.`);
    render();
  } else if (a.step) {
    stepBy(a.step);
  } else if (a.gripper) {
    gripper(S.teleop.side, a.gripper);
  } else {
    jog(S.teleop.side, a.joint, a.dir);
  }
}

function stepChoices() {
  const max = S.stepMaxRad;
  return L.JOG_STEPS_DEG.filter((deg) => !L.isNum(max) || deg * L.DEG2RAD <= max + 1e-12);
}

function buildStepOptions() {
  const choices = stepChoices();
  if (!choices.includes(S.stepDeg)) S.stepDeg = choices.includes(1) ? 1 : choices[0];
  const sig = choices.join(",") + S.units;
  if (D.jogStep.dataset.sig !== sig) {
    D.jogStep.dataset.sig = sig;
    D.jogStep.replaceChildren(...choices.map((deg) => h("option", { value: String(deg), text: L.stepLabel(deg, S.units) })));
  }
  D.jogStep.value = String(S.stepDeg);
}

function stepBy(dir) {
  const choices = stepChoices();
  const i = Math.max(0, choices.indexOf(S.stepDeg));
  const next = choices[Math.min(choices.length - 1, Math.max(0, i + dir))];
  setStep(next);
}

function setStep(deg) {
  S.stepDeg = deg;
  store.set("oy.step", String(deg));
  buildStepOptions();
  setLastCmd(`Jog step: ${L.stepLabel(deg, S.units)} per press.`);
  render();
}

// ------------------------------------------------------------------ recording
function renderRecord(d) {
  const sess = d.st.session || null;
  const capSvc = d.st.services ? d.st.services.capture : null;
  const capOff = capSvc && capSvc.available === false;
  const active = !!sess;
  let label = "No session";
  let tone = null;
  let g = "idle";
  if (sess) {
    const s = sess.status;
    label = s === "recording" ? "Recording" : s === "saving" ? "Saving" : s === "recovering" ? "Recovering" : s === "error" ? "Error" : s || "Session";
    tone = s === "recording" ? null : s === "error" ? "bad" : "warn";
    g = s === "recording" ? "live" : s === "error" ? "bad" : "warn";
  } else if (capOff) {
    label = "Unavailable";
    tone = "warn";
    g = "warn";
  }
  if (D.recState.dataset.word !== label) {
    D.recState.dataset.word = label;
    const gl = glyph(g);
    if (sess && sess.status === "recording") gl.dataset.tone = "rec";
    D.recState.replaceChildren(gl, document.createTextNode(label));
  }
  setTone(D.recState, tone);
  D.recState.dataset.state = sess ? sess.status || "session" : capOff ? "unavailable" : "idle";

  setDisabled(D.recStart, active || capOff || !d.fresh || !d.connected || S.inflight.has("rec-start"));
  setDisabled(D.recStop, !active || sess.status === "saving" || S.inflight.has("rec-stop"));
  setDisabled(D.recTask, active);
  if (active && document.activeElement !== D.recTask && sess.task && D.recTask.value !== sess.task) D.recTask.value = sess.task;

  setHidden(D.recKv, !active);
  if (active) {
    const kv = (k) => $(`[data-k="${k}"]`, D.recKv);
    setText(kv("id"), sess.id || "\u2013");
    setText(kv("task"), sess.task || "\u2013");
    setText(kv("started"), L.clockTime(sess.started_at));
    setText(kv("elapsed"), L.isNum(sess.started_at) ? L.duration(S.clock.now() - sess.started_at) : "\u2013");
    setText(kv("frames"), L.count(sess.frames));
    setText(kv("gaps"), L.count(sess.gaps));
    setText(kv("rate"), S.rec.rate === null ? "measuring" : `${S.rec.rate.toFixed(1)} frames/s`);
  }
  const note = sess && sess.detail ? sess.detail : capOff ? `Recording is unavailable: ${capSvc.detail || "the capture service is not running"}.` : !d.connected ? "Recording starts once the bench is connected." : "Recording does not need arming. It saves every camera frame with measured joints and commanded targets.";
  setText(D.recDetail, note);
}

async function startRecording() {
  const task = D.recTask.value.trim();
  if (!task) {
    D.recTask.focus();
    setText(D.recDetail, "Name the task before you start, for example the motion being demonstrated.");
    return;
  }
  await runOnce("rec-start", async () => {
    try {
      await post("/api/session/start", { task });
      setLastCmd(`Recording started: ${task}.`);
    } catch (e) {
      notice("bad", "Recording did not start", e.message);
    }
  });
  loadDatasets();
}

async function stopRecording() {
  await runOnce("rec-stop", async () => {
    try {
      await post("/api/session/stop", {});
      setLastCmd("Recording stopped. Saving the dataset.");
    } catch (e) {
      notice("bad", "Recording did not stop", e.message);
    }
  });
  loadDatasets();
}

// ------------------------------------------------------------------ Jane
function janeTasks(d) {
  return d.st.jane && Array.isArray(d.st.jane.tasks) ? d.st.jane.tasks.filter((t) => t && typeof t.id === "string") : [];
}

function renderJane(d) {
  const jane = d.st.jane || {};
  const tasks = janeTasks(d);
  const ready = !!jane.ready;
  const meta = jane.library || jane.harness ? (ready ? "Ready" : "Not ready") : S.st ? "Unavailable" : "";
  if (D.janeIdentity.dataset.word !== meta) {
    D.janeIdentity.dataset.word = meta;
    D.janeIdentity.replaceChildren(meta ? glyph(ready ? "ok" : "warn") : "", document.createTextNode(meta));
  }
  setTone(D.janeIdentity, meta ? (ready ? "ok" : "warn") : null);
  const id = [jane.library, jane.harness].filter(Boolean).join(" \u00b7 ");
  setText(D.janeDetail, id);
  setHidden(D.janeAbout, !jane.detail);
  setText(D.janeAboutText, jane.detail || "");

  // task select: rebuild only when the catalog changes, keep the operator's choice
  const sig = tasks.map((t) => `${t.id}:${t.available ? 1 : 0}:${t.title}`).join("|");
  if (S.janeSig !== sig) {
    S.janeSig = sig;
    const opts = tasks.map((t) => h("option", { value: t.id, disabled: !t.available, text: t.available ? t.title || t.id : `${t.title || t.id} (unavailable)` }));
    if (!opts.length) opts.push(h("option", { value: "", text: S.st ? "No tasks available" : "Loading tasks" }));
    D.janeTask.replaceChildren(...opts);
    const keep = tasks.find((t) => t.id === S.janeTask) || tasks.find((t) => t.available) || tasks[0];
    if (keep) D.janeTask.value = keep.id;
    S.janeTask = keep ? keep.id : "";
  }
  setDisabled(D.janeTask, !tasks.length);
  const sel = tasks.find((t) => t.id === D.janeTask.value) || null;
  const descKey = sel ? `${sel.id}|${sel.description}|${sel.reason}|${sel.available}|${sel.motion}` : "";
  if (D.janeDesc.dataset.key !== descKey) {
    D.janeDesc.dataset.key = descKey;
    const kids = [];
    if (sel) {
      if (sel.description) kids.push(sel.description);
      const kind = sel.kind || sel.source || sel.origin;
      const bits = [];
      if (typeof sel.motion === "boolean") bits.push(sel.motion ? "Moves the arms" : "No arm motion");
      if (kind) bits.push(String(kind));
      if (bits.length) kids.push(h("span", { class: "task-meta", text: bits.join(" \u00b7 ") }));
      if (!sel.available && sel.reason) kids.push(h("span", { class: "why", text: sel.reason }));
    }
    D.janeDesc.replaceChildren(...kids);
  }

  const runBlock = !sel ? "Choose a task." : !sel.available ? "This task is not available." : d.jobRunning ? "A task is already running." : !d.canMove ? motionBlocker(d) : "";
  setDisabled(D.janeRun, !!runBlock || S.inflight.has("jane-run"));
  setText(D.janeRunHint, runBlock && sel ? runBlock : "");
  setDisabled(D.janeCancel, !d.jobRunning || S.inflight.has("jane-cancel"));
  renderJob(d, tasks);
}

function renderJob(d, tasks) {
  const job = d.job;
  setHidden(D.job, !job);
  if (!job) return;
  const st = job.status;
  const word = st === "running" ? (job.cancel_requested ? "Cancelling" : "Running") : st === "succeeded" ? "Succeeded" : st === "failed" ? "Failed" : st === "cancelled" ? "Cancelled" : st || "Unknown";
  const tone = st === "succeeded" ? "ok" : st === "failed" ? "bad" : st === "running" || st === "cancelled" ? "warn" : null;
  const head = $(".job-head", D.job);
  const jg = $(".g", head);
  setTone(jg, tone);
  setGlyph(jg, st === "succeeded" ? "ok" : st === "failed" ? "bad" : st === "running" ? "armed" : "warn");
  const statusEl = $(".job-status", D.job);
  setTone(statusEl, tone);
  setText(statusEl, word);
  D.job.dataset.status = st || "";
  const t = tasks.find((x) => x.id === job.task);
  setText($(".job-task", D.job), t ? t.title : job.task || "");
  let time = "";
  if (L.isNum(job.started_at)) {
    const end = L.isNum(job.finished_at) ? job.finished_at : S.clock.now();
    time = `${L.duration(end - job.started_at)}${st === "running" ? " elapsed" : ""}`;
  }
  setText($(".job-time", D.job), time);
  setText($(".job-detail", D.job), job.detail || "");

  const log = Array.isArray(job.log) ? job.log : [];
  const ol = $(".job-log", D.job);
  const logKey = `${job.id}:${log.length}:${log[log.length - 1] || ""}`;
  if (ol.dataset.key !== logKey) {
    const atBottom = ol.scrollHeight - ol.scrollTop - ol.clientHeight < 24;
    ol.dataset.key = logKey;
    ol.replaceChildren(...log.slice(-200).map((line) => h("li", { text: line })));
    if (atBottom) ol.scrollTop = ol.scrollHeight;
  }

  const ev = job.evidence;
  const det = $(".job-evidence", D.job);
  setHidden(det, !ev);
  if (ev) {
    const evKey = `${job.id}:${job.status}`;
    if (det.dataset.key !== evKey) {
      det.dataset.key = evKey;
      const lines = [];
      if (ev.champion && typeof ev.champion === "object") lines.push(`Decided by the champion: ${ev.champion.label || ev.champion.module || "unnamed"}${ev.champion.library_build ? ` (${ev.champion.library_build})` : ""}`);
      if (ev.routine && typeof ev.routine === "object") lines.push(`Executed by routine ${ev.routine.id || "?"}: ${ev.routine.author || "operator-provided"}`);
      if (Array.isArray(ev.decisions)) lines.push(`Decisions traced: ${ev.decisions.length}`);
      if (L.isNum(ev.attempts)) lines.push(`Attempts: ${ev.attempts}`);
      if (L.isNum(ev.duration_s)) lines.push(`Duration: ${ev.duration_s.toFixed(1)} s`);
      let raw = "";
      try {
        raw = JSON.stringify(ev, null, 2);
      } catch {
        raw = String(ev);
      }
      $("summary", det).textContent = lines.length ? `Evidence \u00b7 ${lines[0]}` : "Evidence";
      $("pre", det).textContent = (lines.length ? `${lines.join("\n")}\n\n` : "") + (raw.length > 60000 ? `${raw.slice(0, 60000)}\n\u2026 (truncated in the browser)` : raw);
    }
  }
}

async function runJane() {
  const d = derive();
  const task = D.janeTask.value;
  if (!task) return;
  if (!d.canMove) {
    notice("warn", "Task not started", motionBlocker(d));
    return;
  }
  await runOnce("jane-run", async () => {
    try {
      await post("/api/jane/run", { task, epoch: d.st.epoch, client: S.client, request_id: L.newId() });
      setLastCmd(`Jane task started: ${D.janeTask.selectedOptions[0]?.textContent || task}.`);
    } catch (e) {
      notice("bad", "Task did not start", e.message);
    }
  });
}

async function cancelJane() {
  await runOnce("jane-cancel", async () => {
    try {
      const r = await post("/api/jane/cancel", {});
      setLastCmd(`Cancel task: ${r && r.detail ? r.detail : "requested."}`);
    } catch (e) {
      notice("bad", "Cancel failed", e.message);
    }
  });
}

// ------------------------------------------------------------------ chat
function renderChat() {
  const items = S.chat.slice(-MAX_CHAT);
  const nodes = items.map((m) => h("li", { class: "msg", dataset: { role: m.role } }, h("span", { class: "msg-who", text: m.role === "you" ? "You" : m.role === "jane" ? "Jane" : "Not delivered" }), h("span", { class: "msg-text", text: m.text })));
  if (S.chatPending) nodes.push(h("li", { class: "msg", dataset: { role: "pending" } }, h("span", { class: "msg-who", text: "Jane" }), h("span", { class: "msg-text", text: "Waiting for a reply\u2026" })));
  D.chatLog.replaceChildren(...nodes);
  D.chatLog.scrollTop = D.chatLog.scrollHeight;
  setDisabled(D.janeSend, S.chatPending);
}

async function sendChat() {
  const message = D.janeChat.value.trim();
  if (!message || S.chatPending) return;
  S.chat.push({ role: "you", text: message, at: Date.now() });
  D.janeChat.value = "";
  S.chatPending = true;
  renderChat();
  try {
    const r = await post("/api/jane/chat", { message });
    S.chat.push({ role: "jane", text: r && typeof r.reply === "string" && r.reply ? r.reply : "(empty reply)", at: Date.now() });
  } catch (e) {
    S.chat.push({ role: "error", text: e.message, at: Date.now() });
  } finally {
    S.chatPending = false;
    S.chat = S.chat.slice(-MAX_CHAT);
    session.set("oy.chat", S.chat);
    renderChat();
  }
}

// ------------------------------------------------------------------ datasets
async function loadDatasets() {
  if (S.auth === "required") return;
  if (S.dsLoading) {
    S.dsAgain = true;
    return;
  }
  S.dsLoading = true;
  try {
    const r = await get("/api/datasets");
    S.datasets = Array.isArray(r) ? r : Array.isArray(r && r.datasets) ? r.datasets : [];
    S.dsError = "";
  } catch (e) {
    S.dsError = e.message;
  } finally {
    S.dsLoading = false;
    S.dsAt = Date.now();
    renderDatasets();
    if (S.dsAgain) {
      S.dsAgain = false;
      loadDatasets();
    }
  }
}

function renderDatasets() {
  const all = Array.isArray(S.datasets) ? S.datasets.filter((x) => x && typeof x.id === "string") : [];
  const list = all.filter((x) => S.showArchived || !x.archived).sort((a, b) => (b.started_at || 0) - (a.started_at || 0));
  const archivedCount = all.filter((x) => x.archived).length;
  setText(D.dsCount, S.datasets === null ? "" : `${all.length - archivedCount} active${archivedCount ? ` \u00b7 ${archivedCount} archived` : ""}`);
  let firstExport = true;
  const nodes = list.map((ds) => {
    const s = ds.status || "unknown";
    const complete = s === "complete";
    const tone = complete ? "ok" : s === "error" ? "bad" : "warn";
    const word = complete ? "Saved" : s === "recording" ? "Recording" : s === "saving" ? "Saving" : s === "recovering" ? "Recovering" : s === "error" ? "Error" : s;
    const exportLink = complete
      ? h("a", { class: "btn btn-sm", href: `/api/datasets/${encodeURIComponent(ds.id)}/export`, download: `${ds.id}.zip`, "data-testid": firstExport ? "export" : null, "data-export-id": ds.id }, icon("i-download"), "Export ZIP")
      : null;
    if (complete) firstExport = false;
    const arch = h(
      "button",
      { type: "button", class: "btn btn-sm btn-ghost", "data-archive-id": ds.id, "data-archived": ds.archived ? "1" : "0", "data-testid": "dataset-archive", disabled: S.inflight.has(`arch-${ds.id}`) || s === "recording" || s === "saving" },
      icon("i-archive"),
      ds.archived ? "Restore" : "Archive",
    );
    const meta = [L.dateTime(ds.started_at), `${L.count(ds.frames)} frames`, `${L.count(ds.gaps)} gaps`, L.bytes(ds.bytes), ds.mode || null].filter(Boolean).join(" \u00b7 ");
    return h(
      "li",
      { class: `ds${ds.archived ? " is-archived" : ""}`, "data-dataset-id": ds.id },
      h("div", { class: "ds-top" }, h("span", { class: "ds-task", text: ds.task || "Untitled task" }), h("span", { class: "ds-status", dataset: { tone } }, glyph(tone === "ok" ? "ok" : tone === "bad" ? "bad" : "warn"), ds.archived ? `${word} \u00b7 archived` : word)),
      h("span", { class: "ds-id", text: ds.id }),
      h("span", { class: "ds-meta", text: meta }),
      ds.detail ? h("span", { class: "ds-detail", text: ds.detail }) : null,
      h("div", { class: "ds-actions" }, exportLink, arch),
    );
  });
  D.datasets.replaceChildren(...nodes);
  let empty = "";
  if (S.dsError) empty = `Could not load datasets: ${S.dsError}`;
  else if (S.datasets === null) empty = "Loading datasets\u2026";
  else if (!all.length) empty = "No datasets yet. Start a recording to create one.";
  else if (!list.length) empty = "All datasets are archived. Turn on Show archived to see them.";
  setText(D.dsEmpty, empty);
  setHidden(D.dsEmpty, !empty);
}

async function archiveDataset(id, archived) {
  await runOnce(`arch-${id}`, async () => {
    try {
      await post(`/api/datasets/${encodeURIComponent(id)}/archive`, { archived });
      setLastCmd(`Dataset ${id} ${archived ? "archived" : "restored"}.`);
    } catch (e) {
      notice("bad", archived ? "Archive failed" : "Restore failed", e.message);
    }
  });
  loadDatasets();
}

// ------------------------------------------------------------------ events
function renderEvents(d) {
  const evs = Array.isArray(d.st.events) ? d.st.events : [];
  const last = evs[evs.length - 1];
  const key = `${evs.length}:${last ? `${last.at}:${last.message}` : ""}`;
  if (key === S.eventKey) return;
  S.eventKey = key;
  const recent = evs.slice(-MAX_EVENTS).reverse();
  D.events.replaceChildren(...recent.map((e) => h("li", null, h("span", { class: "ev-time", title: L.dateTime(e.at), text: L.clockTime(e.at) }), h("span", { class: "ev-msg", text: String(e.message ?? "") }))));
  setText(D.evCount, evs.length ? `${evs.length} total` : "");
  setHidden(D.evEmpty, evs.length > 0);
}

// ------------------------------------------------------------------ setup (commissioning)
function lastDiagnosis(d) {
  return S.doctor || d.st.doctor || null;
}

function stepState(node, state, text) {
  const el = $(".step-state", node);
  const key = `${state}|${text}`;
  if (el.dataset.key !== key) {
    el.dataset.key = key;
    const g = state === "done" ? "ok" : state === "warn" ? "warn" : state === "bad" ? "bad" : "idle";
    el.replaceChildren(glyph(g), document.createTextNode(text));
  }
  el.dataset.state = state;
  setTone(el, state === "done" ? "ok" : state === "warn" ? "warn" : state === "bad" ? "bad" : null);
  node.classList.toggle("is-done", state === "done");
}

function jointChecks(d) {
  const st = d.st;
  const checks = [];
  const now = Date.now();
  const seq = S.seq;
  let rate = null;
  if (seq.length >= 2) {
    const [t0, s0] = seq[0];
    const [t1, s1] = seq[seq.length - 1];
    if (t1 > t0) rate = ((s1 - s0) * 1000) / (t1 - t0);
  }
  const updating = d.connected && d.fresh && rate !== null && rate > 0;
  checks.push({
    status: updating ? "ok" : d.connected ? "warn" : "error",
    name: "Live state stream",
    detail: updating ? `State sequence ${st.seq} advancing at about ${Math.round(rate)} updates/s.` : d.connected ? "The state sequence is not advancing yet." : "The bench is not connected.",
  });
  for (const side of L.SIDES) {
    const arm = st.arms ? st.arms[side] : null;
    const label = side === "left" ? "Left arm" : "Right arm";
    if (!arm) {
      checks.push({ status: "error", name: label, detail: "No joint readings." });
      continue;
    }
    const fields = ["q", "dq", "tau"];
    const bad = [];
    for (const f of fields) {
      const arr = arm[f];
      const n = Array.isArray(arr) ? arr.filter(L.isNum).length : 0;
      if (n !== 6) bad.push(`${f} has ${n} of 6 finite values`);
    }
    const gOk = arm.gripper && L.isNum(arm.gripper.position);
    if (!gOk) bad.push("no gripper position");
    const outside = (Array.isArray(arm.q) ? arm.q : []).map((v, i) => (L.isNum(v) && (v * L.RAD2DEG < L.JOINT_REF_DEG[i][0] || v * L.RAD2DEG > L.JOINT_REF_DEG[i][1]) ? `J${i + 1}` : null)).filter(Boolean);
    checks.push({
      status: bad.length ? "error" : outside.length ? "warn" : "ok",
      name: label,
      detail: bad.length ? bad.join("; ") + "." : `6 joints and the gripper report finite values${outside.length ? `; ${outside.join(", ")} outside the vendor reference range (reference only, check the pose by eye)` : ""}. Mode ${arm.mode || "unknown"}.`,
    });
  }
  const cams = L.CAMERAS.map((n) => camSnap(n));
  const liveN = cams.filter((c) => c && c.live).length;
  checks.push({ status: liveN === 3 ? "ok" : liveN ? "warn" : "error", name: "Cameras", detail: `${liveN} of 3 cameras live (${L.CAMERAS.map((n, i) => `${n} ${cams[i] && cams[i].live ? "live" : "not live"}`).join(", ")}).` });
  void now;
  return checks;
}

function renderChecks(ul, checks) {
  const key = JSON.stringify(checks);
  if (ul.dataset.key === key) return;
  ul.dataset.key = key;
  ul.replaceChildren(
    ...checks.map((c) => {
      const tone = c.status === "ok" ? "ok" : c.status === "warn" ? "warn" : "bad";
      const g = glyph(tone === "ok" ? "ok" : tone === "warn" ? "warn" : "bad");
      g.dataset.tone = tone;
      return h("li", { "data-status": c.status }, g, h("span", { class: "c-name", text: c.name }), c.detail ? h("span", { class: "c-detail", text: c.detail }) : null);
    }),
  );
}

function renderJointTable(d) {
  const wrap = D.jcheck;
  const key = `${S.units}|${JSON.stringify(d.st.arms ? [d.st.arms.left?.q, d.st.arms.right?.q, d.st.arms.left?.tau, d.st.arms.right?.tau, d.st.arms.left?.gripper?.position, d.st.arms.right?.gripper?.position] : null)}`;
  if (wrap.dataset.key === key) return;
  wrap.dataset.key = key;
  const au = L.angleUnit(S.units);
  wrap.replaceChildren(
    ...L.SIDES.map((side) => {
      const arm = d.st.arms ? d.st.arms[side] : null;
      const rows = [];
      for (let j = 1; j <= 6; j++) {
        const q = arm ? L.numAt(arm.q, j - 1) : null;
        const dq = arm ? L.numAt(arm.dq, j - 1) : null;
        const tau = arm ? L.numAt(arm.tau, j - 1) : null;
        const ok = q !== null && dq !== null && tau !== null;
        const g = glyph(ok ? "ok" : "bad");
        g.dataset.tone = ok ? "ok" : "bad";
        rows.push(h("tr", null, h("td", { text: `J${j}` }), h("td", { text: L.angle(q, S.units) }), h("td", { text: L.rate(dq, S.units) }), h("td", { text: L.torque(tau) }), h("td", null, g, h("span", { class: "sr-only", text: ok ? "reading" : "missing" }))));
      }
      const gp = arm && arm.gripper ? L.jawMm(arm.gripper.position) : null;
      const gg = glyph(gp !== null ? "ok" : "bad");
      gg.dataset.tone = gp !== null ? "ok" : "bad";
      rows.push(h("tr", null, h("td", { text: "Grip" }), h("td", { text: gp === null ? "\u2013" : `${L.fixed(gp, 1)} mm` }), h("td", { text: "" }), h("td", { text: arm && arm.gripper ? L.torque(arm.gripper.effort) : "\u2013" }), h("td", null, gg)));
      return h(
        "div",
        { class: "jcheck-arm" },
        h(
          "table",
          null,
          h("caption", { text: side === "left" ? "Left arm (follower_l)" : "Right arm (follower_r)" }),
          h("thead", null, h("tr", null, h("th", { scope: "col", text: "Joint" }), h("th", { scope: "col", text: `Position ${au}` }), h("th", { scope: "col", text: `Velocity ${L.rateUnit(S.units)}` }), h("th", { scope: "col", text: "Torque N\u00b7m" }), h("th", { scope: "col", text: "Reading" }))),
          h("tbody", null, rows),
        ),
      );
    }),
  );
}

function renderDiagnosis(diag) {
  setHidden(D.diag, !diag);
  if (!diag) return;
  const key = JSON.stringify(diag);
  if (D.diag.dataset.key === key) return;
  D.diag.dataset.key = key;
  const checks = Array.isArray(diag.checks) ? diag.checks : [];
  const nErr = checks.filter((c) => c && c.status === "error").length;
  const nWarn = checks.filter((c) => c && c.status === "warn").length;
  const verdict = $(".diag-verdict", D.diag);
  const tone = diag.ready ? "ok" : nErr ? "bad" : "warn";
  const vg = glyph(tone === "ok" ? "ok" : tone === "bad" ? "bad" : "warn");
  vg.dataset.tone = tone;
  verdict.replaceChildren(vg, document.createTextNode(diag.ready ? "Ready to connect" : `Not ready: ${nErr} error${nErr === 1 ? "" : "s"}, ${nWarn} warning${nWarn === 1 ? "" : "s"}`));
  const facts = $(".diag-facts", D.diag);
  const yes = (v) => {
    const g = glyph(v ? "ok" : "bad");
    g.dataset.tone = v ? "ok" : "bad";
    return [g, document.createTextNode(v ? "found" : "not found")];
  };
  facts.replaceChildren(
    ...[h("div", null, h("dt", { text: "Host" }), h("dd", { class: "mono", text: diag.host ? `${diag.host}:${diag.port ?? 9090}` : "none" })),
    h("div", null, h("dt", { text: "Left arm" }), h("dd", null, ...yes(!!(diag.arms && diag.arms.left)))),
    h("div", null, h("dt", { text: "Right arm" }), h("dd", null, ...yes(!!(diag.arms && diag.arms.right)))),
    h("div", null, h("dt", { text: "Camera sources" }), h("dd", { text: String(Array.isArray(diag.topics) ? diag.topics.length : 0) })),
    diag.interface ? h("div", null, h("dt", { text: "Interface" }), h("dd", { class: "mono", text: String(diag.interface) })) : null,
    typeof diag.config_written === "boolean" ? h("div", null, h("dt", { text: "Config" }), h("dd", { text: diag.config_written ? "written" : "not written" })) : null,
    ].filter(Boolean),
  );
  renderChecks(
    $(".checks", D.diag),
    checks.map((c) => ({ status: c.status, name: c.name, detail: c.detail })),
  );
  const cand = Array.isArray(diag.candidates) ? diag.candidates.filter((c) => typeof c === "string") : [];
  const cw = $(".diag-candidates", D.diag);
  setHidden(cw, !cand.length);
  $(".row", cw).replaceChildren(...cand.map((c) => h("button", { type: "button", class: "btn btn-sm", "data-candidate": c, text: c })));
  const topics = L.rankTopics(diag.topics);
  $(".diag-topics summary", D.diag).textContent = `All camera sources (${topics.length})`;
  $(".diag-topics ul", D.diag).replaceChildren(...topics.map((t) => h("li", { text: t })));
  setHidden($(".diag-topics", D.diag), !topics.length);
}

function renderMapSelects(d, diag) {
  const topics = L.rankTopics(diag ? diag.topics : []);
  for (const sel of $$("select[data-cam]", D.mapForm)) {
    const cam = sel.dataset.cam;
    const current = S.mapDraft[cam] ?? (diag && diag.cameras ? diag.cameras[cam] : null) ?? "";
    const opts = [...topics];
    if (current && !opts.includes(current)) opts.unshift(current);
    const sig = opts.join("|");
    if (sel.dataset.sig !== sig) {
      sel.dataset.sig = sig;
      sel.replaceChildren(h("option", { value: "", text: opts.length ? "Not mapped" : "Run checks to list sources" }), ...opts.map((t) => h("option", { value: t, text: t })));
    }
    if (document.activeElement !== sel) sel.value = current || "";
    const snap = camSnap(cam);
    const help = $(`[data-live="${cam}"]`, D.mapForm);
    const seen = diag && diag.camera_live && typeof diag.camera_live === "object" ? diag.camera_live[cam] : undefined;
    const doc = seen === true ? " \u00b7 doctor saw frames" : seen === false ? " \u00b7 doctor saw no frames" : "";
    setText(help, (snap ? (snap.live ? `Live now: ${snap.width}\u00d7${snap.height}, ${L.age(snap.age_ms)} old` : "Not live now") : "Not reported") + doc);
  }
}

function renderSetup(d) {
  const st = d.st;
  const preview = !!st.preview;
  const sim = d.sim;
  const diag = lastDiagnosis(d);
  const docSvc = st.services ? st.services.doctor : null;
  const docOff = preview || (docSvc && docSvc.available === false);

  setText(D.setupLead, preview ? "Preview runs the simulator only. Hardware discovery and setup are off; the checks below still read the live simulated bench." : sim ? "The simulated bench connects on its own. Check the live readings, then arm." : "Bring the bench online: reach the robot, map the cameras, check the joint readings, then arm.");
  for (const b of $$("[data-setup-mode]")) {
    setAttr(b, "aria-checked", b.dataset.setupMode === S.setupMode ? "true" : "false");
    setDisabled(b, docOff && b.dataset.setupMode === "auto");
  }
  setHidden(D.auto, S.setupMode !== "auto" || docOff);
  setDisabled(D.autoRun, S.auto.running || docOff);
  setDisabled(D.autoCancel, !S.auto.running);

  // step 1
  const connNote = $('[data-note="connect"]', D.stepConnect);
  if (docOff) {
    setText(connNote, preview ? "Not available in preview." : `The doctor is unavailable: ${docSvc.detail || "not installed"}.${sim ? " Simulation does not need it." : ""}`);
  } else {
    setText(connNote, sim ? "Simulation does not need hardware checks. Reconnect restarts the simulated backend." : "Runs read-only checks against the robot computer: whether the Anvil web app (port 8026) or the legacy ROS bridge (port 9090) answers, both arms' joint states and the camera sources. Nothing moves.");
  }
  setHidden(D.hostForm, false);
  setHidden(D.activateNote, sim || preview);
  setDisabled(D.doctorProbe, docOff || S.inflight.has("doctor"));
  setDisabled(D.doctorHost, docOff);
  setDisabled(D.btnReconnect, S.inflight.has("reconnect") || S.auth !== "ok");
  if (document.activeElement !== D.doctorHost && !D.doctorHost.value && diag && diag.host && !S.doctorHost) D.doctorHost.value = diag.host;
  renderDiagnosis(docOff ? null : diag);
  if (sim || preview) stepState(D.stepConnect, d.connected ? "done" : "warn", d.connected ? "Simulator connected" : "Simulator not connected");
  else stepState(D.stepConnect, d.connected ? "done" : diag && diag.ready ? "warn" : diag ? "bad" : "todo", d.connected ? "Connected" : diag && diag.ready ? "Ready: reconnect" : diag ? "Needs attention" : "To do");

  // step 2
  const camNote = $('[data-note="cameras"]', D.stepCameras);
  setText(camNote, docOff ? (preview ? "Preview cameras come from the simulator." : "Camera mapping needs the doctor.") : "Pick the source for each camera slot: an Anvil camera name, or a ROS topic on the legacy stack. The doctor suggests a mapping; your choices are kept.");
  setHidden(D.mapForm, !!docOff);
  if (!docOff) renderMapSelects(d, diag);
  setDisabled(D.doctorApply, docOff || S.inflight.has("doctor"));
  const liveN = L.CAMERAS.filter((n) => camSnap(n)?.live).length;
  stepState(D.stepCameras, liveN === 3 ? "done" : liveN ? "warn" : "todo", liveN === 3 ? "3 of 3 live" : `${liveN} of 3 live`);

  // step 3
  const checks = jointChecks(d);
  renderChecks(D.jointChecks, checks);
  renderJointTable(d);
  const confirmed = S.jointsOk && S.jointsOk === st.epoch;
  if (D.jointsConfirm.checked !== !!confirmed) D.jointsConfirm.checked = !!confirmed;
  setDisabled(D.jointsConfirm, !d.connected);
  const checksOk = checks.every((c) => c.status !== "error");
  stepState(D.stepJoints, checksOk && confirmed ? "done" : checksOk ? "todo" : "bad", checksOk && confirmed ? "Confirmed" : checksOk ? "Confirm below" : "Needs attention");

  // step 4
  fillChecklist(D.setupChecklist, d, "setup");
  setText(D.setupArmNote, d.sim ? "Simulation needs no physical checks. Arm when the readings look right." : "Confirm each physical check before arming. Arming applies only to the current connection; a reconnect or restart disarms.");
  const items = checklistItems(d);
  const allChecked = checkedIds(D.setupChecklist).length >= items.length;
  const block = armBlocker(d);
  setDisabled(D.setupArm, !!block || !allChecked || d.armedHere || S.inflight.has("arm"));
  setText(D.setupArm, d.armedHere ? "Armed" : d.armedElsewhere ? "Arm here" : "Arm bench");
  setAttr(D.setupArm, "title", block || (allChecked ? null : "Confirm every item first"));
  stepState(D.stepArm, d.armedHere ? "done" : d.stopped ? "bad" : "todo", d.armedHere ? "Armed" : d.stopped ? "Stopped: reset first" : "To do");

  renderServices(d);
}

function renderServices(d) {
  const svc = d.st.services || {};
  const names = [["runtime", "Runtime"], ["capture", "Recording"], ["jane", "Jane"], ["doctor", "Doctor"]];
  const key = JSON.stringify(svc);
  if (D.services.dataset.key === key) return;
  D.services.dataset.key = key;
  D.services.replaceChildren(
    ...names.map(([k, label]) => {
      const s = svc[k];
      const ok = s && s.available !== false;
      const g = glyph(!s ? "idle" : ok ? "ok" : "warn");
      if (s) g.dataset.tone = ok ? "ok" : "warn";
      const word = !s ? "Unknown" : s.state ? String(s.state) : ok ? "Available" : "Unavailable";
      return h("div", null, h("dt", { text: label }), h("dd", null, g, h("span", { text: word.charAt(0).toUpperCase() + word.slice(1) })), s && s.detail ? h("span", { class: "svc-detail", text: s.detail }) : null);
    }),
  );
}

async function probe(fix) {
  const chk = L.checkHost(D.doctorHost.value);
  if (!chk.ok) {
    setText(D.hostHelp, chk.reason);
    D.hostHelp.dataset.tone = "bad";
    D.doctorHost.focus();
    return null;
  }
  delete D.hostHelp.dataset.tone;
  setText(D.hostHelp, "Leave empty to use the host in the bench config, or enter the tower's private IP address.");
  S.doctorHost = chk.host || "";
  const body = { fix };
  if (chk.host) body.host = chk.host;
  if (fix) {
    const mapping = {};
    for (const sel of $$("select[data-cam]", D.mapForm)) mapping[sel.dataset.cam] = sel.value || null;
    body.mapping = mapping;
  }
  return runOnce("doctor", async () => {
    try {
      const r = await post("/api/doctor", body);
      S.doctor = r;
      if (fix) S.mapDraft = {};
      setLastCmd(`Doctor ${fix ? "fix" : "check"}: ${r && r.ready ? "ready" : "not ready"}.`);
      return r;
    } catch (e) {
      notice("bad", fix ? "Saving the mapping failed" : "Checks failed", e.message);
      return null;
    }
  });
}

async function reconnect() {
  return runOnce("reconnect", async () => {
    try {
      await post("/api/reconnect", {});
      setLastCmd("Reconnect requested. Arm again once the bench is live.");
      return true;
    } catch (e) {
      notice("bad", "Reconnect failed", e.message);
      return false;
    }
  });
}

function autoLog(tone, text) {
  const g = glyph(tone === "ok" ? "ok" : tone === "bad" ? "bad" : tone === "warn" ? "warn" : "idle");
  if (tone) g.dataset.tone = tone;
  D.autoLog.append(h("li", null, g, h("span", { text })));
}

async function runAutoSetup() {
  if (S.auto.running) return;
  S.auto = { running: true, cancel: false };
  D.autoLog.replaceChildren();
  render();
  const cancelled = () => {
    if (S.auto.cancel) {
      autoLog("warn", "Cancelled by the operator.");
      return true;
    }
    return false;
  };
  try {
    autoLog(null, "Running read-only checks.");
    const diag = await probe(false);
    if (!diag || cancelled()) return;
    const errs = (diag.checks || []).filter((c) => c.status === "error");
    for (const c of diag.checks || []) autoLog(c.status === "ok" ? "ok" : c.status === "warn" ? "warn" : "bad", `${c.name}: ${c.detail}`);
    if (!diag.arms || !diag.arms.left || !diag.arms.right) {
      autoLog("bad", "Both arms must be found before setup can continue. Check power, cables and the host, then run again.");
      return;
    }
    const cams = diag.cameras || {};
    const missing = L.CAMERAS.filter((n) => !cams[n]);
    if (missing.length) {
      autoLog("warn", `No unambiguous camera source for ${missing.join(", ")}. Map ${missing.length === 1 ? "it" : "them"} in step 2, then reconnect.`);
      return;
    }
    if (errs.length) {
      autoLog("bad", `${errs.length} check${errs.length === 1 ? "" : "s"} failed. Fix ${errs.length === 1 ? "it" : "them"}, then run again.`);
      return;
    }
    autoLog(null, `Saving the suggested mapping: ${L.CAMERAS.map((n) => `${n} = ${cams[n]}`).join(", ")}.`);
    S.mapDraft = { ...cams };
    renderSetup(derive());
    const fixed = await probe(true);
    if (!fixed || cancelled()) return;
    autoLog(fixed.ready ? "ok" : "warn", fixed.ready ? "Config saved." : "Config saved, but the doctor still reports problems.");
    autoLog(null, "Reconnecting the backend.");
    const ok = await reconnect();
    if (!ok || cancelled()) return;
    const live = await waitForState((s) => s.connected && s.arms && s.arms.left && s.arms.right, 30000);
    if (cancelled()) return;
    if (!live) {
      autoLog("bad", "The bench did not report live joint readings within 30 s. Check the Services list and the events.");
      return;
    }
    autoLog("ok", "Connected with live joint readings.");
    const checks = jointChecks(derive());
    for (const c of checks) autoLog(c.status === "ok" ? "ok" : c.status === "warn" ? "warn" : "bad", `${c.name}: ${c.detail}`);
    autoLog(null, "Next: compare the readings with the physical arms in step 3, then confirm the checklist in step 4 and arm.");
  } finally {
    S.auto.running = false;
    render();
  }
}

// ------------------------------------------------------------------ views
function showView(view, { focus = true } = {}) {
  S.view = view;
  D.app.dataset.view = view;
  setHidden(D.viewConsole, view !== "console");
  setHidden(D.viewSetup, view !== "setup");
  setHidden(D.viewLogin, view !== "login");
  for (const b of $$("[data-view-target]")) setAttr(b, "aria-current", b.dataset.viewTarget === view ? "page" : null);
  if (view !== "console" && S.teleop.focused) D.teleop.blur();
  if (view === "setup") renderSetup(derive());
  if (focus) {
    const target = view === "setup" ? D.setupTitle : view === "login" ? D.loginKey : D.main;
    if (target) target.focus({ preventScroll: false });
  }
}

// ------------------------------------------------------------------ render
function render() {
  renderShell();
  if (S.view === "login" || S.auth === "required") return;
  const d = derive();
  const max = d.ctl.jog_max_step_rad;
  if (L.isNum(max) && max !== S.stepMaxRad) {
    S.stepMaxRad = max;
    buildStepOptions();
  }
  for (const name of L.CAMERAS) renderCam(name);
  renderMotion(d);
  if (S.st) {
    renderArms(d);
    renderRecord(d);
    renderJane(d);
    renderEvents(d);
    if (S.view === "setup") renderSetup(d);
  }
}

// ------------------------------------------------------------------ init and wiring
function cacheDom() {
  Object.assign(D, {
    app: $("#app"),
    mode: $("#mode-label"),
    conn: $("#conn"),
    connText: $("#conn .chip-text"),
    armchip: $("#armchip"),
    armText: $("#armchip .chip-text"),
    motionchip: $("#motionchip"),
    motionText: $("#motionchip .chip-text"),
    btnArm: $("#btn-arm"),
    btnDisarm: $("#btn-disarm"),
    btnReset: $("#btn-reset"),
    btnStop: $("#btn-stop"),
    btnTheme: $("#btn-theme"),
    viewConsole: $("#view-console"),
    viewSetup: $("#view-setup"),
    viewLogin: $("#view-login"),
    main: $("#main"),
    wall: $("#wall"),
    motionLine: $("#motion-line"),
    motionTitle: $("#motion-title"),
    motionDetail: $("#motion-detail"),
    motionLast: $("#motion-last"),
    motionSetup: $("#motion-setup"),
    jogStep: $("#jog-step"),
    btnTeleop: $("#btn-teleop"),
    btnHome: $("#btn-home"),
    teleop: $("#teleop"),
    teleopTitle: $("#teleop-title"),
    teleopSub: $("#teleop-sub"),
    teleopStep: $("#teleop-step"),
    arms: $("#arms"),
    recForm: $("#rec-form"),
    recTask: $("#record-task"),
    recStart: $("#record-start"),
    recStop: $("#record-stop"),
    recState: $("#rec-state"),
    recKv: $("#rec-kv"),
    recDetail: $("#rec-detail"),
    janeIdentity: $("#jane-identity"),
    janeDetail: $("#jane-detail"),
    janeAbout: $("#jane-about"),
    janeAboutText: $("#jane-about-text"),
    janeForm: $("#jane-run-form"),
    janeTask: $("#jane-task"),
    janeDesc: $("#jane-desc"),
    janeRun: $("#jane-run"),
    janeCancel: $("#jane-cancel"),
    janeRunHint: $("#jane-run-hint"),
    job: $("#jane-job"),
    chatLog: $("#chat-log"),
    chatForm: $("#chat-form"),
    janeChat: $("#jane-chat"),
    janeSend: $("#jane-send"),
    datasets: $("#datasets"),
    dsCount: $("#ds-count"),
    dsEmpty: $("#ds-empty"),
    dsRefresh: $("#ds-refresh"),
    dsArchived: $("#ds-archived"),
    events: $("#events"),
    evCount: $("#ev-count"),
    evEmpty: $("#ev-empty"),
    setupTitle: $("#setup-title"),
    setupLead: $("#setup-lead"),
    auto: $("#auto"),
    autoRun: $("#auto-run"),
    autoCancel: $("#auto-cancel"),
    autoLog: $("#auto-log"),
    stepConnect: $("#step-connect"),
    stepCameras: $("#step-cameras"),
    stepJoints: $("#step-joints"),
    stepArm: $("#step-arm"),
    hostForm: $("#host-form"),
    activateNote: $("#activate-note"),
    doctorHost: $("#doctor-host"),
    hostHelp: $("#host-help"),
    doctorProbe: $("#doctor-probe"),
    btnReconnect: $("#btn-reconnect"),
    diag: $("#diag"),
    mapForm: $("#map-form"),
    doctorApply: $("#doctor-apply"),
    jointChecks: $("#joint-checks"),
    jcheck: $("#jcheck"),
    jointsConfirm: $("#joints-confirm"),
    setupChecklist: $("#setup-checklist"),
    setupArmNote: $("#setup-arm-note"),
    setupArm: $("#setup-arm"),
    services: $("#services"),
    loginForm: $("#login-form"),
    loginKey: $("#login-key"),
    loginError: $("#login-error"),
    loginSubmit: $("#login-submit"),
    armDialog: $("#arm-dialog"),
    armChecklist: $("#arm-checklist"),
    armContext: $("#arm-context"),
    armError: $("#arm-error"),
    armConfirm: $("#arm-confirm"),
    armCancel: $("#arm-cancel"),
    notices: $("#notices"),
  });
  for (const name of L.CAMERAS) {
    const fig = $(`#feed-${name}`);
    S.cams[name] = {
      fig,
      frame: $(".feed-frame", fig),
      img: $(".feed-img", fig),
      msg: $(".feed-msg", fig),
      live: $(".feed-live", fig),
      stats: $(".feed-stats", fig),
      shown: -1,
      inflight: false,
      url: null,
      times: [],
      err: null,
      at: 0,
    };
  }
}

const THEMES = ["system", "light", "dark"];

function applyTheme(t) {
  if (t === "light" || t === "dark") document.documentElement.setAttribute("data-theme", t);
  else document.documentElement.removeAttribute("data-theme");
  const label = `Theme: ${t}`;
  setAttr(D.btnTheme, "aria-label", `${label}. Activate to change.`);
  setAttr(D.btnTheme, "title", label);
}

function onGlobalKey(e) {
  if (e.key !== "Escape" || e.repeat) return;
  const d = derive();
  const motionPossible = S.auth === "ok" && (d.armed || d.busy || d.jobRunning || d.moving.left || d.moving.right);
  if (motionPossible) {
    stop();
    return; // a native dialog still closes itself on Escape
  }
  if (!D.armDialog.open) dismissNewestNotice();
}

function wire() {
  // header
  D.btnArm.addEventListener("click", openArmDialog);
  D.btnDisarm.addEventListener("click", disarm);
  D.btnReset.addEventListener("click", reset);
  D.btnStop.addEventListener("click", stop);
  D.btnTheme.addEventListener("click", () => {
    const cur = store.get("oy.theme", "system");
    const next = THEMES[(THEMES.indexOf(cur) + 1) % THEMES.length];
    store.set("oy.theme", next);
    applyTheme(next);
  });
  for (const b of $$("[data-view-target]")) b.addEventListener("click", () => showView(b.dataset.viewTarget));
  document.addEventListener("keydown", onGlobalKey);

  // cameras
  for (const name of L.CAMERAS) {
    $(".feed-enlarge", S.cams[name].fig).addEventListener("click", () => {
      S.large = name;
      store.set("oy.large", name);
      applyLarge();
    });
  }

  // motion
  D.jogStep.addEventListener("change", () => setStep(Number(D.jogStep.value)));
  for (const b of $$("[data-units]")) {
    b.addEventListener("click", () => {
      S.units = b.dataset.units;
      store.set("oy.units", S.units);
      buildStepOptions();
      renderUnitsHead();
      render();
    });
  }
  D.btnHome.addEventListener("click", () => home("both"));
  D.motionSetup.addEventListener("click", () => showView("setup"));
  for (const b of $$("[data-home]")) b.addEventListener("click", () => home(b.dataset.home));
  D.btnTeleop.addEventListener("click", () => setTeleop(!S.teleop.enabled));
  D.teleop.addEventListener("focus", () => {
    S.teleop.focused = true;
    render();
  });
  D.teleop.addEventListener("blur", () => {
    S.teleop.focused = false;
    render();
  });
  D.teleop.addEventListener("keydown", onTeleopKey);
  D.teleop.addEventListener("mousedown", () => D.teleop.focus());
  window.addEventListener("blur", () => {
    if (S.teleop.focused) D.teleop.blur();
  });
  D.arms.addEventListener("click", (e) => {
    const jogBtn = e.target.closest("button[data-joint]");
    if (jogBtn) {
      jog(jogBtn.dataset.side, Number(jogBtn.dataset.joint), Number(jogBtn.dataset.dir), jogBtn);
      return;
    }
    const gb = e.target.closest("button[data-grip-side]");
    if (gb) gripper(gb.dataset.gripSide, gb.dataset.action, gb);
  });

  // recording
  D.recForm.addEventListener("submit", (e) => {
    e.preventDefault();
    startRecording();
  });
  D.recStop.addEventListener("click", stopRecording);

  // Jane
  D.janeForm.addEventListener("submit", (e) => {
    e.preventDefault();
    runJane();
  });
  D.janeTask.addEventListener("change", () => {
    S.janeTask = D.janeTask.value;
    session.set("oy.janeTask", S.janeTask);
    render();
  });
  D.janeCancel.addEventListener("click", cancelJane);
  D.chatForm.addEventListener("submit", (e) => {
    e.preventDefault();
    sendChat();
  });
  D.janeChat.addEventListener("keydown", (e) => {
    if (e.key === "Enter" && !e.shiftKey && !e.isComposing) {
      e.preventDefault();
      sendChat();
    }
  });

  // datasets
  D.dsRefresh.addEventListener("click", loadDatasets);
  D.dsArchived.addEventListener("change", () => {
    S.showArchived = D.dsArchived.checked;
    renderDatasets();
  });
  D.datasets.addEventListener("click", (e) => {
    const b = e.target.closest("button[data-archive-id]");
    if (b) archiveDataset(b.dataset.archiveId, b.dataset.archived !== "1");
  });

  // setup
  for (const b of $$("[data-setup-mode]")) {
    b.addEventListener("click", () => {
      S.setupMode = b.dataset.setupMode;
      renderSetup(derive());
    });
  }
  D.hostForm.addEventListener("submit", (e) => {
    e.preventDefault();
    probe(false);
  });
  D.doctorHost.addEventListener("input", () => {
    delete D.hostHelp.dataset.tone;
  });
  D.btnReconnect.addEventListener("click", reconnect);
  D.mapForm.addEventListener("submit", (e) => {
    e.preventDefault();
    probe(true);
  });
  D.mapForm.addEventListener("change", (e) => {
    const sel = e.target.closest("select[data-cam]");
    if (sel) S.mapDraft[sel.dataset.cam] = sel.value;
  });
  D.diag.addEventListener("click", (e) => {
    const b = e.target.closest("button[data-candidate]");
    if (b) {
      D.doctorHost.value = b.dataset.candidate;
      D.doctorHost.focus();
    }
  });
  D.autoRun.addEventListener("click", runAutoSetup);
  D.autoCancel.addEventListener("click", () => {
    S.auto.cancel = true;
  });
  D.jointsConfirm.addEventListener("change", () => {
    S.jointsOk = D.jointsConfirm.checked && S.st ? S.st.epoch : "";
    session.set("oy.jointsOk", S.jointsOk);
    renderSetup(derive());
  });
  D.setupChecklist.addEventListener("change", () => renderSetup(derive()));
  D.setupArm.addEventListener("click", async () => {
    const d = derive();
    const items = checklistItems(d);
    const ids = checkedIds(D.setupChecklist);
    if (ids.length < items.length) return;
    try {
      await armNow(items.length ? ids : ["simulation"]);
      for (const i of $$("input[data-check]", D.setupChecklist)) i.checked = false;
      notice("ok", "Armed", "Jog, home, gripper and Jane Run are live for this connection.");
    } catch (e) {
      notice("bad", "Arming failed", e.message);
    }
    renderSetup(derive());
  });

  // login
  D.loginForm.addEventListener("submit", (e) => {
    e.preventDefault();
    const key = D.loginKey.value.trim();
    if (key) login(key, false);
  });
  window.addEventListener("hashchange", () => {
    const key = L.parseHashKey(location.hash);
    if (key) {
      history.replaceState(null, "", location.pathname + location.search);
      login(key, true);
    }
  });

  // arm dialog
  D.armChecklist.addEventListener("change", updateArmConfirm);
  D.armCancel.addEventListener("click", closeArmDialog);
  $("#arm-form").addEventListener("submit", (e) => {
    e.preventDefault();
    confirmArm();
  });
  D.armDialog.addEventListener("close", () => setText(D.armError, ""));

  // page visibility: hidden pages stop the lease (operator presence) and frame fetching
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) {
      if (S.teleop.focused) D.teleop.blur();
    } else {
      pollSoon();
      loadDatasets();
    }
  });
}

function tick() {
  // once a second: elapsed times, stale detection when the poll loop is stuck
  if (S.auth === "ok" && S.st) render();
  if (S.auth === "ok" && !document.hidden && S.view === "console" && Date.now() - S.dsAt > DATASETS_MS) loadDatasets();
}

function init() {
  cacheDom();
  applyTheme(store.get("oy.theme", "system"));
  buildJointTables();
  buildStepOptions();
  renderUnitsHead();
  applyLarge();
  renderChat();
  wire();
  render();
  const key = L.parseHashKey(location.hash);
  if (key) {
    // Exchange the installer link key for the http-only cookie; never keep it in the URL or storage.
    history.replaceState(null, "", location.pathname + location.search);
    login(key, true);
  } else {
    poll();
    loadDatasets();
  }
  setInterval(heartbeat, HEARTBEAT_MS);
  setInterval(tick, 1000);
}

init();
