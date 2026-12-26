// The car as a machine: forces decide the speed, the speed turns the wheels, the gears turn the motors, and the motor's own data says
// what current and voltage that takes. Units: metres, seconds, newtons, watts; angles in radians.
const TAU = 2 * Math.PI, clamp = (x, a, b) => Math.min(b, Math.max(a, x)), mod = (a, n) => ((a % n) + n) % n;
const smooth = (a, b, x) => { const t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); };

export const CAR = {
  mass: 1828 + 75, turning: 1.04,        // with a driver; wheels, gears and rotors add about 4 % when it speeds up
  drag: .219 * 2.22, air: 1.2, roll: .0095, g: 9.81,
  R: .334, seen: .345,                   // rolling radius of the tire, and the radius it is drawn with
  gear: .975, inverter: .98, extra: 400, // efficiency of the gears and the inverter, watts for lights and computers
  rear: [340, 194e3], front: [219, 137e3], base: 2.875, limit: 8.5,       // torque and power of each motor, wheelbase, most sideways grip (m/s2)
  settle: 24,                            // m/s at which the car needs twice the steering angle of a slow turn
};
/* a short drive that repeats: seconds, km/h to reach, turn of the steering wheel in degrees */
const TOUR = [[0, 0, 0], [1.5, 95, 0], [13, 95, 9], [16, 95, -9], [19, 95, 0], [21, 42, 0], [28, 42, 75], [31.5, 42, -75], [35, 42, 60], [38, 18, 210], [43, 18, -230], [48, 18, 0], [51, 0, 0], [55, 0, 0]];

export class Drive {
  constructor(motion, ratio, field) {
    this.m = motion; this.ratio = ratio; this.f = field; this.t = 0; this.v = 0; this.a = 0; this.want = { v: 0, wheel: 0 }; this.auto = true; this.bench = null;
    this.x = 0; this.y = 0; this.psi = 0; this.wheelAt = 0; this.out = {}; this.kappa = 0; this.steer = [0, 0]; this.slip = 0;
    this.full = TAU * motion.t.travel / motion.t.pin;          // steering wheel from straight ahead to the stop
  }
  /* most acceleration the motors can give at this speed */
  most(v) { const w = Math.max(v, .1) / CAR.R * this.ratio, t = (p) => Math.min(p[0], p[1] / w); return (t(CAR.rear) + t(CAR.front)) * this.ratio * CAR.gear / CAR.R / CAR.mass / CAR.turning - this.resist(v) / CAR.mass; }
  resist(v) { return .5 * CAR.air * CAR.drag * v * v + (v > .02 ? CAR.roll * CAR.mass * CAR.g : 0); }

  /* dt: real seconds; slow: how many times slower the turning is shown */
  step(dt, slow) {
    const m = this.m, s = m.s;
    if (this.bench) {                    // motor on a test stand: speed and torque are set by hand
      const w = this.bench.rpm * TAU / 60; this.v = w / this.ratio * CAR.R; this.a = 0;
    } else {
      this.t += dt; if (this.auto) { const T = this.t % 55; let k = 0; while (k < TOUR.length - 1 && TOUR[k + 1][0] <= T) k++; this.want.v = TOUR[k][1] / 3.6; this.want.wheel = TOUR[k][2] / 360 * TAU; }
      const goal = clamp((this.want.v - this.v) * 1.1, -2.4, Math.min(this.auto ? 3.1 : 4.6, this.most(this.v))); this.a += (goal - this.a) * (1 - Math.exp(-dt * 4)); this.v = Math.max(0, this.v + this.a * dt); if (this.want.v === 0 && this.v < .05) this.v = this.a = 0;
    }
    // steering: the wheel turns at most 1.1 turns a second, and not further than the tires can hold at this speed
    const hold = this.hold(this.v), aim = clamp(this.want.wheel, -hold, hold), rate = dt * 1.1 * TAU * (this.auto ? .45 : 1); this.wheelAt += clamp((aim - this.wheelAt) * (1 - Math.exp(-dt * 7)), -rate, rate); s.rack = this.wheelAt * m.t.pin / TAU;
    this.path(); this.roll(dt / slow); this.torque();
  }
  hold(v) { if (v < 3) return this.full; const k = CAR.limit / (v * v), tan = k * CAR.base * (1 + (v / CAR.settle) ** 2); return Math.min(this.full, Math.atan(tan) / this.gain()); }
  gain() { return .0795; }                // front wheel angle per angle of the steering wheel, near straight ahead
  /* how the car turns: both front wheels point round one centre on the line of the rear axle, and at speed the tires slip a little */
  path() {
    const m = this.m, one = (side) => { const y = side === 'l' ? m.s.rack : -m.s.rack, q = m.upright('f', y, 0), a = 2 * Math.atan2(q[2], q[3]); return side === 'l' ? a : -a; };
    this.steer = [one('l'), one('r')]; const tan = (Math.tan(this.steer[0]) + Math.tan(this.steer[1])) / 2; this.kappa = tan / CAR.base / (1 + (this.v / CAR.settle) ** 2);
  }
  /* how fast a wheel turns, against the middle of the rear axle. slip = 1: the left wheels spin on ice, the right ones stand still */
  pace(n) { const k = this.kappa, front = n[0] === 'f', side = n[1] === 'l' ? 1 : -1; return Math.hypot(1 - k * side * (front ? .798 : .807), front ? k * CAR.base : 0) + side * this.slip; }
  /* turn everything by what dt seconds of driving would turn it */
  roll(dt) {
    const s = this.m.s, k = this.kappa, w = this.v / CAR.R * dt; for (const n in s.turn) s.turn[n] += w * this.pace(n);
    s.rear = (s.turn.rl + s.turn.rr) / 2 * this.ratio; s.front = -(s.turn.fl + s.turn.fr) / 2 * this.ratio;      // each differential turns at the mean of its two wheels
    const d = w * CAR.seen; this.psi += k * d; this.x = mod(this.x + d * Math.cos(this.psi), 100); this.y = mod(this.y + d * Math.sin(this.psi), 100);
  }
  /* which torque each motor gives, and what the battery pays for it */
  torque() {
    const o = this.out, w = this.v / CAR.R * this.ratio, rpm = w * 60 / TAU; let rear, front = 0, brake = 0;
    if (this.bench) rear = this.bench.torque;
    else { const F = CAR.mass * CAR.turning * this.a + this.resist(this.v), T = F * CAR.R / this.ratio * (F > 0 ? 1 / CAR.gear : CAR.gear), help = smooth(90, 320, Math.abs(T)) * .39; rear = T * (1 - help); front = T * help;
      const cap = Math.min(CAR.rear[0], w > 1 ? CAR.rear[1] / w : 1e9); if (rear > cap) { front += rear - cap; rear = cap; } if (this.v < 2 && F < 0) { brake = 1; rear *= this.v / 2; front *= this.v / 2; } }
    const p = this.f ? this.f.point(rear, rpm) : { d: 0, q: 0, torque: rear, volt: 0, copper: 0, iron: 0, tooth: 0, amps: 0 }; if (this.bench) rear = p.torque;
    const mech = rear * w, loss = p.copper + p.iron, el = mech + loss, fr = front * w, elf = fr > 0 ? fr / .93 : fr * .91; const pay = (e) => e > 0 ? e / CAR.inverter : e * CAR.inverter;
    Object.assign(o, { rpm, w, rear, front, brake, point: p, mech, loss, electric: el, battery: pay(el) + pay(elf) + CAR.extra, eff: mech > 0 ? mech / el : mech < 0 ? Math.max(0, el / mech) : 0, wheelTorque: (rear + front) * this.ratio * (rear > 0 ? CAR.gear : 1 / CAR.gear), g: this.v * this.v * this.kappa / CAR.g });
  }
  /* for the floor: where the ground is, and the circle each tire rolls along */
  ground(U) {
    const b = CAR.base / 2, c = Math.cos(this.psi), q = Math.sin(this.psi), k = this.kappa; U.uGround.value.set(this.x + b * c, this.y + b * q, c, q);
    [[b, .798], [b, -.798], [-b, .807], [-b, -.807]].forEach(([x, y], i) => { const vx = 1 - k * y, vy = k * (x + b), n = Math.hypot(vx, vy); U.uTrack.value[i].set(x, y, vx / n, vy / n); U.uBend.value[i] = k / n; });
  }
}
