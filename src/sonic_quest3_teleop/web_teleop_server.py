"""Interactive Browser & Meta Quest 3 WebXR teleop server wired to 7-DoF IK, URDF limits, Watchdog & Backends."""

from __future__ import annotations

import hmac
import json
import secrets
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Dict, Optional, Tuple

from .backends import SimBackend, TeleopBackend
from .ik_retargeter import G1DualArmRetargeter, rpy_to_quat
from .io_safety import InputValidationError, is_finite_number, parse_json_exact_text
from .protocol import Pose6D, Quest3TeleopFrame
from .watchdog import STATE_ACTIVE, STATE_DAMPING_ESTOP, TeleopRuntimeWatchdog, TeleopWatchdogConfig

MAX_HTTP_BODY_BYTES = 16384
MAX_CONCURRENT_NORMAL_REQUESTS = 16


def _req_finite(raw: Any, label: str) -> float:
    if not is_finite_number(raw):
        raise InputValidationError("NON_FINITE_NUMBER", f"{label} must be a finite number (not bool/NaN/Inf).")
    return float(raw)


def _parse_pose_dict(raw: Any, label: str) -> Pose6D:
    if not isinstance(raw, dict):
        raise InputValidationError("INVALID_POSE", f"{label} must be a JSON object.")
    x = _req_finite(raw.get("x", 0.28), f"{label}.x")
    y = _req_finite(raw.get("y", 0.20 if "left" in label else -0.20), f"{label}.y")
    z = _req_finite(raw.get("z", 0.14), f"{label}.z")
    if any(k in raw for k in ("qx", "qy", "qz", "qw")):
        qx = _req_finite(raw.get("qx", 0.0), f"{label}.qx")
        qy = _req_finite(raw.get("qy", 0.0), f"{label}.qy")
        qz = _req_finite(raw.get("qz", 0.0), f"{label}.qz")
        qw = _req_finite(raw.get("qw", 1.0), f"{label}.qw")
        return Pose6D(x=x, y=y, z=z, qx=qx, qy=qy, qz=qz, qw=qw).normalized()
    roll = _req_finite(raw.get("roll", 0.0), f"{label}.roll")
    pitch = _req_finite(raw.get("pitch", 0.0), f"{label}.pitch")
    yaw = _req_finite(raw.get("yaw", 0.0), f"{label}.yaw")
    qx, qy, qz, qw = rpy_to_quat(roll, pitch, yaw)
    return Pose6D(x=x, y=y, z=z, qx=qx, qy=qy, qz=qz, qw=qw).normalized()


class TeleopSessionController:
    """Thread-safe real-time pipeline: Pose -> 7-DoF IK -> 0.90x URDF Clamp -> Watchdog -> Backend."""

    def __init__(
        self,
        backend: Optional[TeleopBackend] = None,
        retargeter: Optional[G1DualArmRetargeter] = None,
        watchdog_ms: int = 500,
        max_rate_hz: int = 120,
    ) -> None:
        self.retargeter = retargeter or G1DualArmRetargeter()
        self.backend = backend or SimBackend(initial_positions=self.retargeter.default_29dof_targets())
        self.watchdog = TeleopRuntimeWatchdog(
            config=TeleopWatchdogConfig(watchdog_ms=watchdog_ms, max_clock_skew_ms=100, max_rate_hz=max_rate_hz)
        )
        self._lock = threading.RLock()
        self._estop_event = threading.Event()
        self._seq = 0
        self._t0 = time.monotonic()
        self._last_step_t = self._t0
        self._prev_exact = {
            k: v for k, v in self.retargeter.urdf_limits.clamp_joint_targets(
                self.retargeter.default_29dof_targets()
            )["clamped_exact"].items()
        }
        self._last_ik_metrics: Dict[str, Any] = {}
        self._last_decision: Dict[str, Any] = {"state": self.watchdog.state, "action": self.watchdog.state}
        self._last_left_target = Pose6D(0.24, 0.20, 0.14)
        self._last_right_target = Pose6D(0.24, -0.20, 0.14)
        self._last_waist_yaw = 0.0
        self._monitor_stop = threading.Event()
        self._monitor_thread: Optional[threading.Thread] = None

    def _now_ms(self) -> int:
        return int((time.monotonic() - self._t0) * 1000.0) + 1000

    def start(self) -> None:
        self.backend.connect()
        self._monitor_stop.clear()
        self._monitor_thread = threading.Thread(target=self._watchdog_loop, daemon=True)
        self._monitor_thread.start()

    def stop(self) -> None:
        self._monitor_stop.set()
        if self._monitor_thread is not None:
            self._monitor_thread.join(timeout=1.0)
            self._monitor_thread = None
        with self._lock:
            self.backend.close()

    def _watchdog_loop(self) -> None:
        poll_s = max(0.01, min(0.05, self.watchdog.config.watchdog_ms / 4000.0))
        while not self._monitor_stop.wait(poll_s):
            try:
                with self._lock:
                    if self.watchdog.state == STATE_ACTIVE and not self.watchdog.estop_latched:
                        res = self.watchdog.check_timeout(self._now_ms())
                        if res.get("estop_latched"):
                            self._estop_event.set()
                            self._last_decision = res
                            self.backend.damping_estop()
            except Exception:
                self._estop_event.set()
                try:
                    self.watchdog.trigger_damping_estop(reason="watchdog_monitor_exception")
                    self.backend.damping_estop()
                except Exception:
                    pass

    def ingest_pose_payload(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        """Validate pose payload, solve dual-arm IK, enforce URDF 0.90x limits & watchdog, step backend."""
        with self._lock:
            estop_req = payload.get("estop_requested", False)
            if not isinstance(estop_req, bool):
                raise InputValidationError("INVALID_ESTOP", "estop_requested must be boolean.")
            deadman = payload.get("deadman_pressed", False)
            if not isinstance(deadman, bool):
                raise InputValidationError("INVALID_DEADMAN", "deadman_pressed must be boolean.")

            if deadman and ("left_hand" not in payload or "right_hand" not in payload):
                raise InputValidationError(
                    "MISSING_HAND_POSES", "Active deadman_pressed=true frames must provide both left_hand and right_hand."
                )

            left_pose = _parse_pose_dict(payload.get("left_hand", self._last_left_target.to_dict()), "left_hand")
            right_pose = _parse_pose_dict(payload.get("right_hand", self._last_right_target.to_dict()), "right_hand")
            waist_yaw = _req_finite(payload.get("waist_yaw", self._last_waist_yaw), "waist_yaw")

            now_t = time.monotonic()
            dt_s = max(0.005, min(0.25, now_t - self._last_step_t))
            self._last_step_t = now_t
            now_ms = self._now_ms()
            self._seq += 1

            frame = Quest3TeleopFrame(
                seq=self._seq,
                timestamp_ms=now_ms,
                head=Pose6D(0.0, 0.0, 0.5),
                left_hand=left_pose,
                right_hand=right_pose,
                deadman_pressed=deadman,
                estop_requested=estop_req,
                root_vx=_req_finite(payload.get("root_vx", 0.0), "root_vx"),
                root_vy=_req_finite(payload.get("root_vy", 0.0), "root_vy"),
                root_vyaw=_req_finite(payload.get("root_vyaw", 0.0), "root_vyaw"),
            )

            ik_out_holder: Dict[str, Any] = {}

            def _authorize_ik(decision: Dict[str, Any]) -> Dict[str, Any]:
                ik_out = self.retargeter.solve_dual_arm(
                    left_target=left_pose,
                    right_target=right_pose,
                    waist_yaw=waist_yaw,
                    prev_positions=self._prev_exact,
                    dt_s=dt_s,
                )
                ik_out_holder["out"] = ik_out
                return decision

            decision = self.watchdog.ingest_frame(frame, now_ms=now_ms, post_authorize=_authorize_ik)
            self._last_decision = decision

            if self._estop_event.is_set() or decision.get("estop_latched"):
                self._estop_event.set()
                b_state = self.backend.damping_estop()
            elif decision.get("forward") and "out" in ik_out_holder:
                ik_out = ik_out_holder["out"]
                self._prev_exact = ik_out["joint_targets_exact"]
                self._last_ik_metrics = ik_out["metrics"]
                self._last_left_target = left_pose
                self._last_right_target = right_pose
                self._last_waist_yaw = waist_yaw
                try:
                    b_state = self.backend.apply_targets(ik_out["joint_targets"], active=True, dt_s=dt_s)
                except RuntimeError as exc:
                    self._estop_event.set()
                    self._last_decision = self.watchdog.trigger_damping_estop(reason=f"backend_fault:{exc}")
                    b_state = self.backend.damping_estop()
            else:
                b_state = self.backend.apply_targets(
                    {k: float(v) for k, v in self._prev_exact.items()}, active=False, dt_s=dt_s
                )

            return self._build_state_unlocked(b_state)

    def trigger_estop(self, reason: str = "operator_http_estop") -> Dict[str, Any]:
        """Unconditional immediate E-stop (latches lock-free event first, never gated)."""
        self._estop_event.set()
        with self._lock:
            self._last_decision = self.watchdog.trigger_damping_estop(reason=reason)
            b_state = self.backend.damping_estop()
            return self._build_state_unlocked(b_state)

    def reset_estop(self, operator_confirmed: bool = True, deadman_released: bool = True) -> Dict[str, Any]:
        with self._lock:
            cleared = self.watchdog.clear_estop(
                operator_confirmed=operator_confirmed,
                deadman_released=deadman_released,
                reset_ms=self._now_ms(),
            )
            if cleared:
                self._estop_event.clear()
            b_state = self.backend.read_state()
            st = self._build_state_unlocked(b_state)
            st["reset_accepted"] = cleared
            return st

    def get_state(self) -> Dict[str, Any]:
        with self._lock:
            if self.watchdog.state == STATE_ACTIVE and not self.watchdog.estop_latched:
                res = self.watchdog.check_timeout(self._now_ms())
                if res.get("estop_latched"):
                    self._last_decision = res
                    self.backend.damping_estop()
            return self._build_state_unlocked(self.backend.read_state())

    def _build_state_unlocked(self, backend_state: Dict[str, Any]) -> Dict[str, Any]:
        return {
            "watchdog_state": self.watchdog.state,
            "estop_latched": self.watchdog.estop_latched,
            "latch_reason": self.watchdog.latch_reason,
            "seq": self._seq,
            "left_target": self._last_left_target.to_dict(),
            "right_target": self._last_right_target.to_dict(),
            "waist_yaw": round(self._last_waist_yaw, 4),
            "ik_metrics": self._last_ik_metrics,
            "decision": self._last_decision,
            "backend_state": backend_state,
        }


INDEX_HTML = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Unitree G1 29-DoF WebXR &amp; Browser Teleop</title>
<style>
  :root { --bg:#0b1020; --panel:#131b31; --fg:#e5ecff; --muted:#8fa3c7; --accent:#38bdf8; --ok:#22c55e; --warn:#f59e0b; --err:#ef4444; }
  * { box-sizing:border-box; font-family:system-ui,-apple-system,sans-serif; }
  body { margin:0; background:var(--bg); color:var(--fg); padding:16px; }
  h1 { margin:0 0 8px; font-size:20px; }
  .bar { display:flex; gap:10px; flex-wrap:wrap; align-items:center; margin-bottom:14px; }
  .pill { padding:6px 12px; border-radius:999px; font-weight:600; font-size:13px; background:#1e293b; }
  .pill.ACTIVE { background:#14532d; color:#86efac; }
  .pill.DAMPING_ESTOP { background:#7f1d1d; color:#fecaca; }
  .pill.SAFE_HOLD { background:#78350f; color:#fde68a; }
  button { border:0; border-radius:8px; padding:9px 14px; font-weight:600; cursor:pointer; color:#fff; background:#2563eb; }
  button.estop { background:var(--err); font-size:14px; }
  button.warn { background:#475569; }
  button.xr { background:#7c3aed; }
  .grid { display:grid; grid-template-columns:1.1fr 1fr; gap:14px; max-width:1180px; }
  @media (max-width:860px) { .grid { grid-template-columns:1fr; } }
  .card { background:var(--panel); border:1px solid #243252; border-radius:12px; padding:14px; }
  canvas { width:100%; height:360px; background:#070b16; border-radius:8px; display:block; }
  .sliders { display:grid; grid-template-columns:1fr 1fr; gap:12px; }
  label { display:flex; justify-content:space-between; font-size:12px; color:var(--muted); margin-top:6px; }
  input[type=range] { width:100%; accent-color:var(--accent); }
  pre { background:#070b16; padding:10px; border-radius:8px; font-size:12px; color:#93c5fd; overflow:auto; max-height:190px; }
</style>
</head>
<body>
  <h1>Unitree G1 29-DoF Live Teleop (7-DoF IK + URDF 0.90x + Watchdog)</h1>
  <div class="bar">
    <span id="statePill" class="pill SAFE_HOLD">SAFE_HOLD</span>
    <span id="backendPill" class="pill">backend: ...</span>
    <span id="ikPill" class="pill">IK err: -- mm</span>
    <label style="color:#e5ecff;gap:6px;margin:0;align-items:center;">
      <input id="deadman" type="checkbox"> Dead-Man Enable (Stream 20 Hz)
    </label>
    <button id="xrBtn" class="xr">Connect Meta Quest 3 WebXR</button>
    <button id="estopBtn" class="estop">EMERGENCY DAMPING STOP (Space)</button>
    <button id="resetBtn" class="warn">Reset E-Stop</button>
  </div>

  <div class="grid">
    <div class="card">
      <canvas id="view" width="600" height="360"></canvas>
      <p style="font-size:12px;color:var(--muted);margin:8px 0 0;">
        Live pelvis-frame front/side FK projection (Blue = Left Arm, Orange = Right Arm, Green/Red dots = Wrist Targets).
        Close tab or drop connection -> automatic watchdog DAMPING_ESTOP.
      </p>
    </div>
    <div class="card">
      <div class="sliders">
        <div>
          <strong>Left Wrist Target (m / rad)</strong>
          <label>X (fwd) <span id="lxv">0.24</span></label><input id="lx" type="range" min="0.05" max="0.45" step="0.01" value="0.24">
          <label>Y (left) <span id="lyv">0.20</span></label><input id="ly" type="range" min="0.05" max="0.40" step="0.01" value="0.20">
          <label>Z (up) <span id="lzv">0.14</span></label><input id="lz" type="range" min="-0.05" max="0.45" step="0.01" value="0.14">
          <label>Pitch <span id="lpv">0.00</span></label><input id="lp" type="range" min="-1.0" max="1.0" step="0.05" value="0.00">
        </div>
        <div>
          <strong>Right Wrist Target (m / rad)</strong>
          <label>X (fwd) <span id="rxv">0.24</span></label><input id="rx" type="range" min="0.05" max="0.45" step="0.01" value="0.24">
          <label>Y (right) <span id="ryv">-0.20</span></label><input id="ry" type="range" min="-0.40" max="-0.05" step="0.01" value="-0.20">
          <label>Z (up) <span id="rzv">0.14</span></label><input id="rz" type="range" min="-0.05" max="0.45" step="0.01" value="0.14">
          <label>Pitch <span id="rpv">0.00</span></label><input id="rp" type="range" min="-1.0" max="1.0" step="0.05" value="0.00">
        </div>
      </div>
      <label style="margin-top:10px;">Waist Yaw (rad) <span id="wyv">0.00</span></label>
      <input id="wy" type="range" min="-0.8" max="0.8" step="0.02" value="0.00">
      <pre id="hud">Connecting...</pre>
    </div>
  </div>

<script>
const ids = ['lx','ly','lz','lp','rx','ry','rz','rp','wy'];
ids.forEach(id => {
  const el = document.getElementById(id);
  el.addEventListener('input', () => { document.getElementById(id+'v').textContent = Number(el.value).toFixed(2); });
});

const TELEOP_TOKEN = "__TELEOP_AUTH_TOKEN__";
let xrSession = null;
let xrPoseOverride = null;
let xrOrigin = null;
let poseInFlight = false;

async function postJson(url, body) {
  const headers = {'Content-Type':'application/json'};
  if (TELEOP_TOKEN) headers['X-Teleop-Token'] = TELEOP_TOKEN;
  const r = await fetch(url, { method:'POST', headers, body:JSON.stringify(body) });
  return r.json();
}

function drawSkeleton(state) {
  const cv = document.getElementById('view');
  const ctx = cv.getContext('2d');
  ctx.clearRect(0, 0, cv.width, cv.height);
  const bs = state.backend_state || {};
  const lf = bs.left_fk, rf = bs.right_fk;
  if (!lf || !rf) return;

  // Left half: Front view (Y horizontal, Z vertical); Right half: Side view (X horizontal, Z vertical)
  const drawPane = (ox, oy, scale, proj, label) => {
    ctx.strokeStyle = '#1e293b'; ctx.strokeRect(ox - 140, 10, 280, 340);
    ctx.fillStyle = '#94a3b8'; ctx.font = '12px sans-serif'; ctx.fillText(label, ox - 130, 28);
    const P = (v) => { const [u, w] = proj(v); return [ox + u * scale, oy - w * scale]; };
    const line = (a, b, col, lw=4) => {
      const [x1,y1] = P(a), [x2,y2] = P(b);
      ctx.strokeStyle = col; ctx.lineWidth = lw; ctx.beginPath(); ctx.moveTo(x1,y1); ctx.lineTo(x2,y2); ctx.stroke();
    };
    const dot = (a, col, r=5) => {
      const [x,y] = P(a); ctx.fillStyle = col; ctx.beginPath(); ctx.arc(x,y,r,0,Math.PI*2); ctx.fill();
    };
    // Torso
    line([0,0,0], [0,0,0.32], '#64748b', 6);
    line(lf.shoulder, rf.shoulder, '#64748b', 5);
    // Left arm
    line(lf.shoulder, lf.elbow, '#38bdf8', 5);
    line(lf.elbow, lf.wrist, '#0ea5e9', 4);
    line(lf.wrist, lf.ee, '#22c55e', 4);
    // Right arm
    line(rf.shoulder, rf.elbow, '#fb923c', 5);
    line(rf.elbow, rf.wrist, '#f97316', 4);
    line(rf.wrist, rf.ee, '#ef4444', 4);
    // Targets
    const lt = state.left_target, rt = state.right_target;
    if (lt) dot([lt.x, lt.y, lt.z], '#4ade80', 6);
    if (rt) dot([rt.x, rt.y, rt.z], '#f87171', 6);
  };
  drawPane(150, 260, 360, v => [-v[1], v[2]], 'Front View (Pelvis Y-Z)');
  drawPane(450, 260, 360, v => [v[0], v[2]], 'Side View (Pelvis X-Z)');
}

function updateUI(st) {
  const pill = document.getElementById('statePill');
  pill.textContent = st.watchdog_state || 'UNKNOWN';
  pill.className = 'pill ' + (st.watchdog_state || '');
  const bs = st.backend_state || {};
  document.getElementById('backendPill').textContent = `backend: ${bs.backend || '?'} | arm_sdk_w=${bs.arm_sdk_weight ?? '-'}`;
  const m = st.ik_metrics || {};
  document.getElementById('ikPill').textContent = `IK err L=${m.left_pos_err_mm ?? '--'}mm R=${m.right_pos_err_mm ?? '--'}mm (${m.solve_ms ?? '--'}ms)`;
  document.getElementById('hud').textContent = JSON.stringify({
    state: st.watchdog_state,
    latch_reason: st.latch_reason,
    ik_metrics: st.ik_metrics,
    left_ee: bs.left_fk ? bs.left_fk.ee : null,
    right_ee: bs.right_fk ? bs.right_fk.ee : null,
    mujoco_sites: bs.mujoco_sites || null,
  }, null, 2);
  drawSkeleton(st);
}

async function tick() {
  if (poseInFlight) return;
  if (document.visibilityState !== 'visible') {
    document.getElementById('deadman').checked = false;
    xrPoseOverride = null;
  }
  const deadman = document.getElementById('deadman').checked;
  const payload = xrPoseOverride || {
    deadman_pressed: deadman,
    estop_requested: false,
    waist_yaw: Number(document.getElementById('wy').value),
    left_hand: { x:Number(lx.value), y:Number(ly.value), z:Number(lz.value), roll:0, pitch:Number(lp.value), yaw:0 },
    right_hand: { x:Number(rx.value), y:Number(ry.value), z:Number(rz.value), roll:0, pitch:Number(rp.value), yaw:0 },
  };
  poseInFlight = true;
  try {
    const st = await postJson('/api/v1/pose', payload);
    updateUI(st);
  } catch (e) {} finally {
    poseInFlight = false;
  }
}

document.addEventListener('visibilitychange', () => {
  if (document.visibilityState !== 'visible') {
    document.getElementById('deadman').checked = false;
    xrPoseOverride = null;
  }
});

document.getElementById('estopBtn').onclick = async () => {
  document.getElementById('deadman').checked = false;
  xrPoseOverride = null;
  updateUI(await postJson('/api/v1/estop', { reason: 'ui_estop_button' }));
};
document.getElementById('resetBtn').onclick = async () => {
  document.getElementById('deadman').checked = false;
  xrPoseOverride = null;
  updateUI(await postJson('/api/v1/reset', { operator_confirmed: true, deadman_released: true }));
};
window.addEventListener('keydown', (e) => {
  if (e.code === 'Space') { e.preventDefault(); document.getElementById('estopBtn').click(); }
});

// Meta Quest 3 WebXR controller pose bridge (requires Secure Context HTTPS on Quest Browser)
document.getElementById('xrBtn').onclick = async () => {
  if (!navigator.xr) { alert('WebXR not available in this browser — use the interactive sliders above or open over HTTPS in Meta Quest Browser.'); return; }
  try {
    const ok = await navigator.xr.isSessionSupported('immersive-vr');
    if (!ok) { alert('No immersive-vr headset detected — interactive sliders remain active.'); return; }
    xrSession = await navigator.xr.requestSession('immersive-vr', { optionalFeatures: ['local-floor'] });
    const glCanvas = document.createElement('canvas');
    const gl = glCanvas.getContext('webgl2', { xrCompatible: true }) || glCanvas.getContext('webgl', { xrCompatible: true });
    if (gl && typeof XRWebGLLayer !== 'undefined') {
      await xrSession.updateRenderState({ baseLayer: new XRWebGLLayer(xrSession, gl) });
    }
    xrSession.addEventListener('end', () => { xrSession = null; xrPoseOverride = null; xrOrigin = null; });
    const refSpace = await xrSession.requestReferenceSpace('local-floor');
    const onFrame = (t, frame) => {
      if (!xrSession) return;
      xrSession.requestAnimationFrame(onFrame);
      const viewer = frame.getViewerPose(refSpace);
      if (!viewer) { xrPoseOverride = null; return; }
      if (!xrOrigin) {
        const vp = viewer.transform.position;
        xrOrigin = { x: vp.x, y: vp.y - 0.55, z: vp.z };
      }
      let left = null, right = null, squeeze = false;
      for (const src of xrSession.inputSources) {
        if (!src.gripSpace) continue;
        const p = frame.getPose(src.gripSpace, refSpace);
        if (!p) continue;
        const pos = p.transform.position;
        const ori = p.transform.orientation;
        const mapped = {
          x: -(pos.z - xrOrigin.z),
          y: -(pos.x - xrOrigin.x),
          z: (pos.y - xrOrigin.y),
          qx: -ori.z, qy: -ori.x, qz: ori.y, qw: ori.w,
        };
        if (src.handedness === 'left') left = mapped;
        if (src.handedness === 'right') right = mapped;
        if (src.gamepad && src.gamepad.buttons[1] && src.gamepad.buttons[1].pressed) squeeze = true;
      }
      if (left && right) {
        xrPoseOverride = { deadman_pressed: squeeze, estop_requested: false, waist_yaw: 0.0, left_hand: left, right_hand: right };
      } else {
        // Clear immediately on tracking loss so a previously pressed dead-man can never be re-sent
        xrPoseOverride = { deadman_pressed: false, estop_requested: false };
      }
    };
    xrSession.requestAnimationFrame(onFrame);
  } catch (err) { alert('WebXR init error: ' + err); }
};

setInterval(tick, 50);
</script>
</body>
</html>
"""


def create_teleop_http_server(
    controller: TeleopSessionController,
    host: str = "127.0.0.1",
    port: int = 8766,
    auth_token: Optional[str] = None,
) -> ThreadingHTTPServer:
    """Create a ThreadingHTTPServer exposing the browser/WebXR UI and JSON REST control API."""
    req_sem = threading.BoundedSemaphore(MAX_CONCURRENT_NORMAL_REQUESTS)
    rendered_html = INDEX_HTML.replace("__TELEOP_AUTH_TOKEN__", auth_token or "").encode("utf-8")

    class Handler(BaseHTTPRequestHandler):
        timeout = 5.0

        def log_message(self, format: str, *args: Any) -> None:
            return

        def _is_authorized(self) -> bool:
            if not auth_token:
                return True
            supplied = self.headers.get("X-Teleop-Token", "")
            return hmac.compare_digest(supplied, auth_token)

        def _send_json(self, status: int, payload: Dict[str, Any]) -> None:
            raw = json.dumps(payload, ensure_ascii=True, allow_nan=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(raw)

        def _read_json_body(self) -> Dict[str, Any]:
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError as exc:
                raise InputValidationError("INVALID_LENGTH", "Malformed Content-Length header.") from exc
            if length < 0 or length > MAX_HTTP_BODY_BYTES:
                raise InputValidationError("BODY_TOO_LARGE", f"Body length must be in [0, {MAX_HTTP_BODY_BYTES}].")
            if length == 0:
                return {}
            raw = self.rfile.read(length)
            parsed = parse_json_exact_text(raw.decode("utf-8"), source_name="http_body")
            if not isinstance(parsed, dict):
                raise InputValidationError("INVALID_JSON", "Request body must be a JSON object.")
            return parsed

        def do_GET(self) -> None:
            path = self.path.split("?", 1)[0]
            if not req_sem.acquire(blocking=False):
                self._send_json(HTTPStatus.SERVICE_UNAVAILABLE, {"error": "server_busy"})
                return
            try:
                if path in ("/", "/index.html"):
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(rendered_html)))
                    self.end_headers()
                    self.wfile.write(rendered_html)
                    return
                if path == "/api/v1/state":
                    self._send_json(HTTPStatus.OK, controller.get_state())
                    return
                self._send_json(HTTPStatus.NOT_FOUND, {"error": "not_found"})
            finally:
                req_sem.release()

        def do_POST(self) -> None:
            path = self.path.split("?", 1)[0]
            if path == "/api/v1/estop":
                # Unconditional E-stop: bypasses auth & concurrency caps and latches BEFORE reading body!
                st = controller.trigger_estop(reason="http_estop")
                self._send_json(HTTPStatus.OK, st)
                return

            if not req_sem.acquire(blocking=False):
                self._send_json(HTTPStatus.SERVICE_UNAVAILABLE, {"error": "server_busy"})
                return
            try:
                if not self._is_authorized():
                    self._send_json(HTTPStatus.UNAUTHORIZED, {"error": "missing_or_invalid_teleop_token"})
                    return
                body = self._read_json_body()
                if path == "/api/v1/pose":
                    self._send_json(HTTPStatus.OK, controller.ingest_pose_payload(body))
                    return
                if path == "/api/v1/reset":
                    st = controller.reset_estop(
                        operator_confirmed=body.get("operator_confirmed") is True,
                        deadman_released=body.get("deadman_released") is True,
                    )
                    self._send_json(HTTPStatus.OK, st)
                    return
                self._send_json(HTTPStatus.NOT_FOUND, {"error": "not_found"})
            except (InputValidationError, ValueError) as exc:
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
            finally:
                req_sem.release()

    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    return server


def run_sim_demo(
    backend_name: str = "sim",
    steps: int = 40,
    mjcf_path: Optional[str] = None,
) -> Dict[str, Any]:
    """Run an end-to-end headless dual-arm teleop trajectory (IK -> URDF -> Watchdog -> Backend -> E-Stop)."""
    from pathlib import Path as _Path
    from .backends import MujocoBackend

    if not isinstance(steps, int) or isinstance(steps, bool) or steps < 1 or steps > 500:
        raise InputValidationError("INVALID_STEPS", "steps must be an integer in [1, 500].")
    retargeter = G1DualArmRetargeter()
    if backend_name == "mujoco":
        backend: TeleopBackend = MujocoBackend(mjcf_path=_Path(mjcf_path) if mjcf_path else None, headless=True)
    elif backend_name == "sim":
        backend = SimBackend(initial_positions=retargeter.default_29dof_targets())
    else:
        raise InputValidationError("INVALID_BACKEND", f"sim-demo supports 'sim' or 'mujoco', got {backend_name!r}")

    ctrl = TeleopSessionController(backend=backend, retargeter=retargeter, watchdog_ms=250)
    ctrl.start()
    try:
        # Target reachable forward dual-arm wave pose
        left_goal = {"x": 0.28, "y": 0.22, "z": 0.20, "roll": 0.0, "pitch": -0.25, "yaw": 0.0}
        right_goal = {"x": 0.28, "y": -0.22, "z": 0.20, "roll": 0.0, "pitch": -0.25, "yaw": 0.0}
        last_state: Dict[str, Any] = {}
        for i in range(steps):
            alpha = min(1.0, (i + 1) / max(1, steps // 2))
            lp = {
                "x": 0.22 + (left_goal["x"] - 0.22) * alpha,
                "y": 0.20 + (left_goal["y"] - 0.20) * alpha,
                "z": 0.14 + (left_goal["z"] - 0.14) * alpha,
                "roll": 0.0,
                "pitch": left_goal["pitch"] * alpha,
                "yaw": 0.0,
            }
            rp = {
                "x": 0.22 + (right_goal["x"] - 0.22) * alpha,
                "y": -0.20 + (right_goal["y"] + 0.20) * alpha,
                "z": 0.14 + (right_goal["z"] - 0.14) * alpha,
                "roll": 0.0,
                "pitch": right_goal["pitch"] * alpha,
                "yaw": 0.0,
            }
            last_state = ctrl.ingest_pose_payload(
                {"deadman_pressed": True, "estop_requested": False, "waist_yaw": 0.10 * alpha, "left_hand": lp, "right_hand": rp}
            )
            time.sleep(0.02)

        active_snapshot = dict(last_state)
        estop_state = ctrl.trigger_estop("sim_demo_final_estop")
        import math as _math
        l_ee = active_snapshot["backend_state"]["left_fk"]["ee"]
        r_ee = active_snapshot["backend_state"]["right_fk"]["ee"]
        l_track_err_m = _math.sqrt(
            (l_ee[0] - left_goal["x"]) ** 2 + (l_ee[1] - left_goal["y"]) ** 2 + (l_ee[2] - left_goal["z"]) ** 2
        )
        r_track_err_m = _math.sqrt(
            (r_ee[0] - right_goal["x"]) ** 2 + (r_ee[1] - right_goal["y"]) ** 2 + (r_ee[2] - right_goal["z"]) ** 2
        )
        tracking_ok = (l_track_err_m < 0.05) and (r_track_err_m < 0.05)
        return {
            "passed": (
                active_snapshot["watchdog_state"] == STATE_ACTIVE
                and tracking_ok
                and estop_state["watchdog_state"] == STATE_DAMPING_ESTOP
                and estop_state["estop_latched"] is True
            ),
            "backend": backend_name,
            "steps_executed": steps,
            "tracking_err_mm": {
                "left": round(l_track_err_m * 1000.0, 2),
                "right": round(r_track_err_m * 1000.0, 2),
            },
            "ik_metrics": active_snapshot["ik_metrics"],
            "active_backend_state": {
                "left_fk_ee": active_snapshot["backend_state"]["left_fk"]["ee"],
                "right_fk_ee": active_snapshot["backend_state"]["right_fk"]["ee"],
                "mujoco_sites": active_snapshot["backend_state"].get("mujoco_sites"),
                "sim_time_s": active_snapshot["backend_state"].get("sim_time_s"),
                "mujoco_version": active_snapshot["backend_state"].get("mujoco_version"),
            },
            "final_estop_state": estop_state["watchdog_state"],
            "estop_latched": estop_state["estop_latched"],
        }
    finally:
        ctrl.stop()
