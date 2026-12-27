// The car as a machine: forces decide the speed, the speed turns the wheels, the gears turn the motors, and the motor's own data says
// what current and voltage that takes. Units: metres, seconds, newtons, watts; angles in radians.
const TAU = 2 * Math.PI, clamp = (x, a, b) => Math.min(b, Math.max(a, x)), mod = (a, n) => ((a % n) + n) % n;
const smooth = (a, b, x) => { const t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); };

/* where x sits in a rising or falling list: index of the left neighbour and how far to the next one */
export function between(list, x) {
  const up = list[1] > list[0]; let i = 0; while (i < list.length - 2 && (up ? x > list[i + 1] : x < list[i + 1])) i++;
  return [i, clamp((x - list[i]) / (list[i + 1] - list[i]), 0, 1)];
}
/* working points: the currents, voltage and losses for any torque and speed */
export class MotorMap {
  constructor(info) { this.m = info; }
  /* what the motor needs for a torque (Nm) at a speed (rpm): currents along d and q, volts, losses */
  point(torque, rpm) {
    const { torque: T, speed: S, rows, cols } = this.m.op, [i, u] = between(T, torque), [j, v] = between(S, Math.abs(rpm)), out = {};
    cols.forEach((name, k) => { out[name] = (rows[i][j][k] * (1 - v) + rows[i][j + 1][k] * v) * (1 - u) + (rows[i + 1][j][k] * (1 - v) + rows[i + 1][j + 1][k] * v) * u; });
    out.amps = Math.hypot(out.d, out.q); return out;
  }
}

export const CAR = {
  mass: 1828 + 75, turning: 1.04,        // with a driver; wheels, gears and rotors add about 4 % when it speeds up
  drag: .219 * 2.22, air: 1.2, g: 9.81,
  roll: [.0105, .00005],                 // drag of tires, brakes and bearings as a share of the weight, and how much that grows per m/s. Fitted to laboratory tests, see checks/measured.mjs
  R: .334, seen: .345,                   // rolling radius of the tire, and the radius it is drawn with
  gear: .975, extra: 250,                // efficiency of the gears, watts for computers, pumps and lights
  rear: [340, 194e3], front: [219, 137e3], base: 2.875, limit: 8.5,       // torque and power of each motor, wheelbase, most sideways grip (m/s2)
  settle: 24,                            // m/s at which the car needs twice the steering angle of a slow turn
};
/* a short drive that repeats: seconds, km/h to reach, turn of the steering wheel in degrees */
const TOUR = [[0, 0, 0], [1.5, 95, 0], [13, 95, 9], [16, 95, -9], [19, 95, 0], [21, 42, 0], [28, 42, 75], [31.5, 42, -75], [35, 42, 60], [38, 18, 210], [43, 18, -230], [48, 18, 0], [51, 0, 0], [55, 0, 0]];

export class Drive {
  /* rear, front: the working points of the two motors, once they are loaded */
  constructor(motion, ratio) {
    this.m = motion; this.ratio = ratio; this.f = null; this.g = null; this.beta = 0; this.t = 0; this.v = 0; this.a = 0; this.want = { v: 0, wheel: 0 }; this.auto = true; this.bench = null;
    this.x = 0; this.y = 0; this.psi = 0; this.wheelAt = 0; this.out = {}; this.kappa = 0; this.steer = [0, 0]; this.slip = 0;
    this.full = TAU * motion.t.travel / motion.t.pin;          // steering wheel from straight ahead to the stop
  }
  /* most acceleration the motors can give at this speed */
  most(v) { const w = Math.max(v, .1) / CAR.R * this.ratio, t = (p) => Math.min(p[0], p[1] / w); return (t(CAR.rear) + t(CAR.front)) * this.ratio * CAR.gear / CAR.R / CAR.mass / CAR.turning - this.resist(v) / CAR.mass; }
  resist(v, car = CAR) { return .5 * car.air * car.drag * v * v + (v > .02 ? (car.roll[0] + car.roll[1] * v) * car.mass * car.g : 0); }

  /* dt: real seconds; slow: how many times slower the turning is shown */
  step(dt, slow) {
    const m = this.m, s = m.s;
    if (this.bench) {                    // motor on a test stand: speed and torque are set by hand
      const w = this.bench.rpm * TAU / 60; this.v = w / this.ratio * CAR.R; this.a = 0;
    } else {
      this.t += dt; if (this.auto) { const T = this.t % 55; let k = 0; while (k < TOUR.length - 1 && TOUR[k + 1][0] <= T) k++; this.want.v = TOUR[k][1] / 3.6; this.want.wheel = TOUR[k][2] / 360 * TAU; }
      const goal = clamp((this.want.v - this.v) * 1.1, -2.4, Math.min(this.auto ? 3.1 : 9, this.most(this.v))); this.a += (goal - this.a) * (1 - Math.exp(-dt * 4)); this.v = Math.max(0, this.v + this.a * dt); if (this.want.v === 0 && this.v < .05) this.v = this.a = 0;
    }
    // steering: the wheel turns at most 1.1 turns a second, and not further than the tires can hold at this speed
    const hold = this.hold(this.v), aim = clamp(this.want.wheel, -hold, hold), rate = dt * 1.1 * TAU * (this.auto ? .45 : 1); this.wheelAt += clamp((aim - this.wheelAt) * (1 - Math.exp(-dt * 7)), -rate, rate); s.rack = this.wheelAt * m.t.pin / TAU;
    this.path(); this.roll(dt / slow); this.torque(); const p = this.out.pointF; if (p) this.beta = mod(this.beta + p.slip * dt / slow, TAU);      // the field in the front motor pulls ahead of its rotor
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
  /* torque of each motor for an acceleration a at speed v. The rear one does the everyday work, the front one helps when much is asked */
  share(v, a, car = CAR) {
    const F = car.mass * car.turning * a + this.resist(v, car), T = F * car.R / this.ratio * (F > 0 ? 1 / car.gear : car.gear), w = v / car.R * this.ratio, help = car.front ? smooth(90, 320, Math.abs(T)) * .39 : 0; let rear = T * (1 - help), front = T * help;
    const cap = Math.min(car.rear[0], w > 1 ? car.rear[1] / w : 1e9); if (Math.abs(rear) > cap) { front += rear - Math.sign(rear) * cap; rear = Math.sign(rear) * cap; } return [rear, front];
  }
  /* what one motor draws for a torque at w rad/s: power at the shaft plus everything that turns into heat in steel, copper and inverter */
  draw(map, torque, w) { const p = map.point(torque, w * 60 / TAU); p.loss = p.copper + p.iron + p.inverter; p.mech = torque * w; p.power = p.mech + p.loss; return p; }
  /* which torque each motor gives, and what the battery pays for it */
  torque() {
    const o = this.out, w = this.v / CAR.R * this.ratio, B = this.bench; let rear = 0, front = 0, brake = 0;
    if (B) { if (B.front) front = B.torque; else rear = B.torque; }
    else { [rear, front] = this.share(this.v, this.a); if (this.v < 2 && rear < 0) { brake = 1; rear *= this.v / 2; front *= this.v / 2; } }
    if (!this.f || !this.g) return Object.assign(o, { rpm: w * 60 / TAU, w, rear, front, brake, point: null });
    const p = this.draw(this.f, rear, w), on = Math.abs(front) > .5 || B?.front, q = on ? this.draw(this.g, front, w) : null; if (B?.front) { front = q.torque; q.mech = front * w; q.power = q.mech + q.loss; } else if (B) { rear = p.torque; p.mech = rear * w; p.power = p.mech + p.loss; }
    const m = B?.front ? q : p; Object.assign(o, { rpm: w * 60 / TAU, w, rear, front, brake, point: p, pointF: q, mech: m.mech, loss: m.loss, battery: p.power + (q ? q.power : 0) + CAR.extra, eff: m.mech > 0 ? m.mech / m.power : m.mech < 0 ? Math.max(0, m.power / m.mech) : 0, wheelTorque: (rear + front) * this.ratio * (rear + front > 0 ? CAR.gear : 1 / CAR.gear), g: this.v * this.v * this.kappa / CAR.g });
  }
  /* for the floor: where the ground is, and the circle each tire rolls along */
  ground(U) {
    const b = CAR.base / 2, c = Math.cos(this.psi), q = Math.sin(this.psi), k = this.kappa; U.uGround.value.set(this.x + b * c, this.y + b * q, c, q);
    [[b, .798], [b, -.798], [-b, .807], [-b, -.807]].forEach(([x, y], i) => { const vx = 1 - k * y, vy = k * (x + b), n = Math.hypot(vx, vy); U.uTrack.value[i].set(x, y, vx / n, vy / n); U.uBend.value[i] = k / n; });
  }
}
