// Pure helpers for the operator console: formatting, gauges, validation, clock skew.
// No DOM access here so these run under Node for unit tests (tests/test_portal_web.py).

export const RAD2DEG = 180 / Math.PI;
export const DEG2RAD = Math.PI / 180;

export const SIDES = ["left", "right"];
export const CAMERAS = ["top", "wrist_l", "wrist_r"];
export const CAMERA_LABELS = { top: "Pole camera", wrist_l: "Left wrist", wrist_r: "Right wrist" };

// Vendor reference ranges (deg) from specs/openyam.yaml (Anvil SDK 2.0.0b4 zero calibration).
// Reference data only: drawn as a band on the joint gauges, never enforced anywhere.
export const JOINT_REF_DEG = [
  [-150, 180],
  [0, 210],
  [0, 230],
  [-95, 95],
  [-90, 90],
  [-135, 105],
];
// Gripper finger_joint1 travel 0..0.05 m per finger (jaw opening 0..100 mm), reference only.
export const GRIPPER_REF_MM = [0, 100];

// Jog step choices in degrees. The controls layer reports its own per-press maximum
// (controls.jog_max_step_rad); choices above it are dropped, nothing is clamped.
export const JOG_STEPS_DEG = [0.1, 0.5, 1, 2, 5, 10];

// Keyboard teleop: physical key codes (layout independent) to actions.
export const TELEOP_KEYS = {
  KeyQ: { joint: 1, dir: 1 }, KeyA: { joint: 1, dir: -1 },
  KeyW: { joint: 2, dir: 1 }, KeyS: { joint: 2, dir: -1 },
  KeyE: { joint: 3, dir: 1 }, KeyD: { joint: 3, dir: -1 },
  KeyR: { joint: 4, dir: 1 }, KeyF: { joint: 4, dir: -1 },
  KeyT: { joint: 5, dir: 1 }, KeyG: { joint: 5, dir: -1 },
  KeyY: { joint: 6, dir: 1 }, KeyH: { joint: 6, dir: -1 },
  KeyO: { gripper: "open" }, KeyC: { gripper: "close" },
  Digit1: { side: "left" }, Digit2: { side: "right" },
  Minus: { step: -1 }, Equal: { step: 1 },
};

export function isNum(v) {
  return typeof v === "number" && Number.isFinite(v);
}

export function numAt(arr, i) {
  if (!Array.isArray(arr)) return null;
  const v = arr[i];
  return isNum(v) ? v : null;
}

const MINUS = "\u2212";

function signed(text) {
  return text.startsWith("-") ? MINUS + text.slice(1) : text;
}

export function fixed(v, digits) {
  if (!isNum(v)) return "\u2013";
  let s = v.toFixed(digits);
  if (/^-0\.?0*$/.test(s)) s = s.slice(1); // no "-0.00"
  return signed(s);
}

// Joint angle (rad in) as display text without unit suffix.
export function angle(rad, units = "deg") {
  if (!isNum(rad)) return "\u2013";
  return units === "rad" ? fixed(rad, 4) : fixed(rad * RAD2DEG, 2);
}

export function angleUnit(units = "deg") {
  return units === "rad" ? "rad" : "\u00b0";
}

export function rate(radPerS, units = "deg") {
  if (!isNum(radPerS)) return "\u2013";
  return units === "rad" ? fixed(radPerS, 3) : fixed(radPerS * RAD2DEG, 1);
}

export function rateUnit(units = "deg") {
  return units === "rad" ? "rad/s" : "\u00b0/s";
}

export function stepLabel(deg, units = "deg") {
  if (units === "rad") return `${fixed(deg * DEG2RAD, 4)} rad`;
  return `${deg}\u00b0`;
}

export function torque(nm) {
  return fixed(nm, 2);
}

export function mm(m) {
  return isNum(m) ? fixed(m * 1000, 1) : "\u2013";
}

export function meters(m) {
  return fixed(m, 3);
}

// Jaw opening in mm from finger_joint1 (m per finger): width = 2 x position.
export function jawMm(position) {
  return isNum(position) ? position * 2000 : null;
}

export function bytes(n) {
  if (!isNum(n) || n < 0) return "\u2013";
  if (n < 1024) return `${n} B`;
  const units = ["KB", "MB", "GB", "TB"];
  let v = n / 1024;
  let i = 0;
  while (v >= 1024 && i < units.length - 1) {
    v /= 1024;
    i += 1;
  }
  return `${v < 10 ? v.toFixed(1) : Math.round(v)} ${units[i]}`;
}

export function count(n) {
  if (!isNum(n)) return "\u2013";
  return Math.round(n).toLocaleString("en-US");
}

// Seconds as H:MM:SS or M:SS.
export function duration(s) {
  if (!isNum(s) || s < 0) return "\u2013";
  const t = Math.floor(s);
  const h = Math.floor(t / 3600);
  const m = Math.floor((t % 3600) / 60);
  const sec = t % 60;
  const mm2 = String(m).padStart(h ? 2 : 1, "0");
  return h ? `${h}:${mm2}:${String(sec).padStart(2, "0")}` : `${mm2}:${String(sec).padStart(2, "0")}`;
}

// Frame or state age in ms as compact text.
export function age(ms) {
  if (!isNum(ms) || ms < 0) return "\u2013";
  if (ms < 1000) return `${Math.round(ms)} ms`;
  if (ms < 60000) return `${(ms / 1000).toFixed(1)} s`;
  if (ms < 3600000) return `${Math.floor(ms / 60000)} min`;
  return `${Math.floor(ms / 3600000)} h`;
}

export function clockTime(unixSeconds) {
  if (!isNum(unixSeconds)) return "\u2013";
  const d = new Date(unixSeconds * 1000);
  return d.toLocaleTimeString("en-US", { hour12: false, hour: "2-digit", minute: "2-digit", second: "2-digit" });
}

export function dateTime(unixSeconds) {
  if (!isNum(unixSeconds)) return "\u2013";
  const d = new Date(unixSeconds * 1000);
  const date = d.toLocaleDateString("en-US", { month: "short", day: "numeric" });
  const time = d.toLocaleTimeString("en-US", { hour12: false, hour: "2-digit", minute: "2-digit" });
  return `${date}, ${time}`;
}

// Quaternion [x, y, z, w] to roll, pitch, yaw (rad), ZYX convention.
export function quatToRpy(x, y, z, w) {
  if (![x, y, z, w].every(isNum)) return null;
  const n = Math.hypot(x, y, z, w);
  if (n === 0) return null;
  x /= n; y /= n; z /= n; w /= n;
  const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
  const sp = 2 * (w * y - z * x);
  const pitch = Math.abs(sp) >= 1 ? Math.sign(sp) * (Math.PI / 2) : Math.asin(sp);
  const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  return [roll, pitch, yaw];
}

// Gauge geometry: positions (0..1) of the reference band, zero, target and measured value.
// The domain always contains every drawn value, so nothing is pinned to an edge.
export function gaugeLayout(value, target, refLo, refHi, pad = 0.06) {
  const vals = [refLo, refHi];
  if (isNum(value)) vals.push(value);
  if (isNum(target)) vals.push(target);
  let lo = Math.min(...vals);
  let hi = Math.max(...vals);
  const span = hi - lo || 1;
  lo -= span * pad;
  hi += span * pad;
  const pos = (v) => (isNum(v) ? (v - lo) / (hi - lo) : null);
  const zero = lo <= 0 && hi >= 0 ? pos(0) : null;
  const outside = isNum(value) && (value < refLo || value > refHi);
  return { refA: pos(refLo), refB: pos(refHi), zero, target: pos(target), value: pos(value), outside, lo, hi };
}

// Host literal check mirrors the server (private, loopback or link-local IP literal; empty = configured host).
export function checkHost(text) {
  const s = String(text ?? "").trim().replace(/^\[|\]$/g, "");
  if (!s) return { ok: true, host: null };
  const v4 = s.match(/^(\d{1,3})\.(\d{1,3})\.(\d{1,3})\.(\d{1,3})$/);
  if (v4) {
    const o = v4.slice(1).map(Number);
    if (o.some((x) => x > 255)) return { ok: false, reason: "Each part of an IPv4 address is 0 to 255." };
    const [a, b] = o;
    const priv = a === 10 || (a === 172 && b >= 16 && b <= 31) || (a === 192 && b === 168) || a === 127 || (a === 169 && b === 254);
    if (!priv) return { ok: false, reason: "Use a private, loopback or link-local address (10.x, 172.16-31.x, 192.168.x, 127.x, 169.254.x)." };
    return { ok: true, host: s };
  }
  if (s.includes(":") && /^[0-9a-fA-F:.]+$/.test(s)) {
    const low = s.toLowerCase();
    const priv = low === "::1" || low.startsWith("fc") || low.startsWith("fd") || low.startsWith("fe8") || low.startsWith("fe9") || low.startsWith("fea") || low.startsWith("feb");
    if (!priv) return { ok: false, reason: "Use a unique-local (fc00::/7), link-local (fe80::/10) or loopback IPv6 address." };
    return { ok: true, host: s };
  }
  return { ok: false, reason: "Enter an IP address literal. Host names and scanning are not accepted here." };
}

// Operator key from an installer link fragment "#key=<key>".
export function parseHashKey(hash) {
  const h = String(hash ?? "").replace(/^#/, "");
  if (!h) return null;
  for (const part of h.split("&")) {
    const [k, ...rest] = part.split("=");
    if (k === "key") {
      const v = rest.join("=");
      try {
        const d = decodeURIComponent(v);
        return d || null;
      } catch {
        return null;
      }
    }
  }
  return null;
}

// Server clock offset from HTTP Date headers (1 s resolution). Median of recent samples.
export class ClockSkew {
  constructor(max = 15) {
    this.samples = [];
    this.max = max;
  }

  // dateHeader: HTTP Date; t0/t1: client Date.now() before/after the request.
  add(dateHeader, t0, t1) {
    const server = Date.parse(dateHeader ?? "");
    if (!Number.isFinite(server)) return;
    const mid = (t0 + t1) / 2;
    this.samples.push(server + 500 - mid);
    if (this.samples.length > this.max) this.samples.shift();
  }

  get offsetMs() {
    if (!this.samples.length) return 0;
    const s = [...this.samples].sort((a, b) => a - b);
    return s[Math.floor(s.length / 2)];
  }

  // Server time now (unix seconds).
  now(clientMs = Date.now()) {
    return (clientMs + this.offsetMs) / 1000;
  }
}

// Frames per second over a trailing window of timestamps (ms).
export function windowRate(times, nowMs, windowMs = 3000) {
  const recent = times.filter((t) => nowMs - t <= windowMs);
  if (recent.length < 2) return null;
  const span = (recent[recent.length - 1] - recent[0]) / 1000;
  return span > 0 ? (recent.length - 1) / span : null;
}

export function modeLabel(mode, preview) {
  const base = mode === "anvil" ? "Hardware \u00b7 Anvil" : mode === "mujoco" ? "Simulation \u00b7 MuJoCo twin" : mode === "mock" ? "Simulation \u00b7 Mock" : mode ? `Mode \u00b7 ${mode}` : "Mode unknown";
  return preview ? `${base} \u00b7 Preview` : base;
}

export function isSimMode(mode) {
  return mode === "mock" || mode === "mujoco";
}

export function newId() {
  if (globalThis.crypto && typeof globalThis.crypto.randomUUID === "function") return globalThis.crypto.randomUUID();
  const b = new Uint8Array(16);
  globalThis.crypto.getRandomValues(b);
  return Array.from(b, (x) => x.toString(16).padStart(2, "0")).join("");
}

// Sort topics so likely camera topics come first, keep everything selectable.
export function rankTopics(topics) {
  const list = Array.isArray(topics) ? topics.filter((t) => typeof t === "string") : [];
  const score = (t) => (/image|cam|compressed/i.test(t) ? 0 : 1);
  return [...new Set(list)].sort((a, b) => score(a) - score(b) || a.localeCompare(b));
}
