/* The same car-following simulation as src/brakeguard/bench/simulate.py, for the web page.
 * The decision comes from the C controller, compiled to WebAssembly. tests/test_web.py
 * compares this file with the Python version, byte by byte. */
const EGO = 0x100, RADAR = 0x200, CAMERA = 0x210;
const STEP_MS = 10;

class WebController {
  constructor(exports, limits) {
    this.x = exports;
    const floats = ['brake_threshold', 'max_brake', 'brake_delay_s', 'warn_lead_s', 'standstill_gap_m',
      'min_ego_speed', 'min_closing', 'blind_max_gap_m'];
    const counts = ['confirm_frames', 'frozen_frames', 'radar_timeout_ms', 'camera_timeout_ms', 'ego_timeout_ms',
      'warn_hold_ms', 'fault_hold_ms', 'blind_ms'];
    new Float32Array(this.x.memory.buffer, this.x.web_floats(), floats.length).set(floats.map(k => limits[k]));
    new Uint32Array(this.x.memory.buffer, this.x.web_counts(), counts.length).set(counts.map(k => limits[k]));
    this.x.web_init();
  }
  bytes(at) { return new Uint8Array(this.x.memory.buffer, at, 8); }
  checksum(id, data) { this.bytes(this.x.web_input()).set(data); return this.x.web_checksum(id); }
  receive(id, data, now) { this.bytes(this.x.web_input()).set(data); return this.x.web_receive(id, now) === 1; }
  step(now) { this.x.web_step(now); return Uint8Array.from(this.bytes(this.x.web_output())); }
}

/* Kalman filter for distance and closing speed, as in tracking/target_filter.py. */
class TargetFilter {
  constructor(gapSigma, closingSigma, accelSigma, driftSigma) {
    this.r = [gapSigma ** 2, closingSigma ** 2]; this.q = accelSigma ** 2; this.drift = driftSigma ** 2; this.s = null;
  }
  update(t, gap, closing) {
    if (!this.s) { this.s = [gap, closing]; this.p = [this.r[0], 0, 0, this.r[1]]; this.t = t; return this.s; }
    const dt = t - this.t; this.t = t;
    const [a, b, c, d] = this.p, e0 = -0.5 * dt * dt, e1 = dt;
    const s0 = this.s[0] - dt * this.s[1], s1 = this.s[1];
    const p00 = a - dt * c - dt * (b - dt * d) + e0 * e0 * this.q + this.drift, p01 = b - dt * d + e0 * e1 * this.q;
    const p10 = c - dt * d + e0 * e1 * this.q, p11 = d + e1 * e1 * this.q;
    const i00 = p00 + this.r[0], i11 = p11 + this.r[1], det = i00 * i11 - p01 * p10;
    const k00 = (p00 * i11 - p01 * p10) / det, k01 = (-p00 * p01 + p01 * i00) / det;
    const k10 = (p10 * i11 - p11 * p10) / det, k11 = (-p10 * p01 + p11 * i00) / det;
    const y0 = gap - s0, y1 = closing - s1;
    this.s = [s0 + k00 * y0 + k01 * y1, s1 + k10 * y0 + k11 * y1];
    this.p = [(1 - k00) * p00 - k01 * p10, (1 - k00) * p01 - k01 * p11,
      -k10 * p00 + (1 - k11) * p10, -k10 * p01 + (1 - k11) * p11];
    return this.s;
  }
}

const clamp = (v, low, high) => Math.min(Math.max(v, low), high);
/* Python rounds halves to the even number; cantools uses that when it encodes. */
function roundEven(v) { const f = Math.floor(v), r = v - f; return r > 0.5 || (r === 0.5 && f % 2 !== 0) ? f + 1 : f; }

class Simulation {
  /* scenario: ego_kmh, lead_kmh, gap_m, lead_decel, lead_brakes_at_s
   * options: enabled, maxDecel, gripKnown, fault: {kind, start_ms}, duration_ms */
  constructor(exports, setup, limits, scenario, options = {}) {
    this.controller = new WebController(exports, limits);
    this.sensors = setup.sensors; this.vehicle = setup.vehicle; this.scenario = scenario;
    this.enabled = options.enabled !== false;
    this.maxDecel = options.maxDecel ?? setup.vehicle.max_decel;
    this.grip = options.gripKnown ? this.maxDecel : 0;
    this.fault = options.fault ?? null;
    this.duration = options.duration_ms ?? 16000;
    this.filter = new TargetFilter(this.sensors.gap_sigma, this.sensors.closing_sigma, this.sensors.accel_sigma,
      this.sensors.gap_drift_sigma);
    this.egoV = scenario.ego_kmh / 3.6; this.leadV = scenario.lead_kmh / 3.6;
    this.gap = scenario.gap_m; this.egoA = 0; this.egoX = 0; this.now = 0;
    this.requests = Array(Math.floor(this.vehicle.brake_delay_ms / STEP_MS)).fill(0);
    this.transit = []; this.counters = { [EGO]: 0, [RADAR]: 0, [CAMERA]: 0 }; this.last = {}; this.held = null;
    this.warnAt = this.brakeAt = null; this.impact = 0; this.done = false; this.closest = Infinity;
    this.decision = this.mode = this.faults = 0; this.ttc = null; this.log = [];
  }
  frame(id, fill) {
    const d = new Uint8Array(8), view = new DataView(d.buffer);
    fill(view, d);
    d[6] = this.counters[id]; this.counters[id] = (this.counters[id] + 1) % 16;
    d[7] = this.controller.checksum(id, d);
    return d;
  }
  deliver(id, data) {
    const f = this.fault;
    if (f && this.now >= f.start_ms) {
      if (f.kind === 'radar_silent' && id === RADAR) return;
      if (f.kind === 'camera_silent' && id === CAMERA) return;
      if (f.kind === 'radar_corrupt' && id === RADAR) { data = data.slice(); data[0] ^= 4; }
      if (f.kind === 'radar_frozen' && id === RADAR && this.held) this.rewrite(id, data = data.slice(), this.held);
      if (f.kind === 'radar_blind' && id === RADAR) this.rewrite(id, data = data.slice(), new Uint8Array(6));
    } else if (id === RADAR) this.held = data.slice(0, 6);
    const accepted = this.controller.receive(id, data, this.now);
    this.last[id] = { data, accepted, now: this.now };
    this.onFrame?.(this.now, id, data);
  }
  rewrite(id, data, body) { data.set(body, 0); data[7] = this.controller.checksum(id, data); }
  step() {
    if (this.done) return;
    const now = this.now, t = now / 1000, dt = STEP_MS / 1000, S = this.sensors, c = this.scenario;
    if (now % S.ego_period_ms === 0) this.transit.push([now, EGO, this.frame(EGO, (v, d) => {
      v.setUint16(0, roundEven(clamp(this.egoV, 0, 655.35) / 0.01), true);
      v.setInt16(2, roundEven(clamp(this.egoA, -327.68, 327.67) / 0.01), true);
      d[4] = roundEven(this.grip / 0.1);
    })]);
    if (now % S.radar_period_ms < STEP_MS) {
      let target = null;
      if (this.gap <= S.range_m) target = this.filter.update(t, this.gap, this.egoV - this.leadV);
      this.transit.push([now + S.latency_ms, RADAR, this.frame(RADAR, (v, d) => {
        if (!target) return;
        v.setUint16(0, roundEven(clamp(target[0], 0, 655.35) / 0.01), true);
        v.setInt16(2, roundEven(clamp(target[1], -327.68, 327.67) / 0.01), true);
        d[4] = 1;
      })]);
    }
    if (now % S.camera_period_ms < STEP_MS) this.transit.push([now + S.latency_ms, CAMERA,
      this.frame(CAMERA, (v, d) => { if (this.gap <= S.range_m) { d[0] = 1; d[1] = roundEven(clamp(Math.max(this.gap, 1), 0, 255)); } })]);
    const arrived = this.transit.filter(m => m[0] <= now);
    this.transit = this.transit.filter(m => m[0] > now);
    for (const [, id, data] of arrived) this.deliver(id, data);

    const status = this.controller.step(now);
    this.status = status;
    this.decision = status[0] & 3; this.mode = status[0] >> 2 & 3; this.faults = status[1];
    const ttc = status[4] | status[5] << 8; this.ttc = ttc === 0xFFFF ? null : ttc / 100;
    if (this.decision === 1 && this.warnAt === null) this.warnAt = t;
    if (this.decision === 2 && this.brakeAt === null) this.brakeAt = t;

    this.requests.push(this.enabled ? (status[2] | status[3] << 8) / 100 : 0);
    const wanted = Math.min(this.requests.shift(), this.maxDecel), ramp = this.vehicle.brake_ramp * dt;
    this.egoA += clamp(-wanted - this.egoA, -ramp, ramp);
    const leadA = t >= (c.lead_brakes_at_s ?? Infinity) ? -(c.lead_decel ?? 0) : 0;
    if (now % 50 === 0) this.log.push({ t, gap: this.gap, ego: this.egoV * 3.6, lead: this.leadV * 3.6 });
    this.gap += (this.leadV - this.egoV) * dt;
    this.egoX += this.egoV * dt;
    this.egoV = Math.max(0, this.egoV + this.egoA * dt);
    if (this.egoV === 0) this.egoA = Math.max(this.egoA, 0);
    this.leadV = Math.max(0, this.leadV + leadA * dt);
    this.closest = Math.min(this.closest, this.gap);
    if (this.gap <= 0) { this.impact = (this.egoV - this.leadV) * 3.6; this.closest = 0; this.done = true; }
    else if (this.egoV === 0 && t > 1) this.done = true;
    this.now += STEP_MS;
    if (this.now >= this.duration) this.done = true;
  }
  finish() { while (!this.done) this.step(); return this; }
}

if (typeof module !== 'undefined') module.exports = { Simulation, WebController, EGO, RADAR, CAMERA };
