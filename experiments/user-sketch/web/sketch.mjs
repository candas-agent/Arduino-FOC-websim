// what the text of a sketch says: pins, motor, sensor, calls. No compiler here: a name that is not a number or a simple constant stays unknown
const strip = s => s.replace(/\/\*[\s\S]*?\*\/|\/\/[^\n]*|"(?:\\.|[^"\\\n])*"/g, m => m[0] === '"' ? m : m.replace(/[^\n]/g, ' '));
const ESP_A = { A0: 36, A3: 39, A4: 32, A5: 33, A6: 34, A7: 35, SDA: 21, SCL: 22 }, GEN_A = { A0: 14, A1: 15, A2: 16, A3: 17, A4: 18, A5: 19, SDA: 18, SCL: 19 };
export function readSketch(text, board = 'esp32') {
  const s = strip(text), names = { ...(board === 'esp32' ? ESP_A : GEN_A) };
  for (const m of s.matchAll(/^[ \t]*#\s*define\s+(\w+)\s+(.+)$/gm)) names[m[1]] = m[2].trim();
  for (const m of s.matchAll(/\b(?:const|constexpr|static|int|uint8_t|byte|float|double|long)\b[\w\s]*?\b(\w+)\s*=\s*([-\w.]+)\s*;/g)) names[m[1]] ??= m[2];
  const num = (x, d = 0) => { x = String(x ?? '').trim().replace(/^\((.*)\)$/, '$1'); if (/^-?(0x[\da-f]+|\d*\.?\d+(e-?\d+)?)[fuUlL]*$/i.test(x)) return Number(/^0x/i.test(x) ? x : x.replace(/[fuUlL]+$/, '')); return d < 6 && x in names ? num(names[x], d + 1) : NaN; };
  // every "Type name(args)", "Type name = Type(args)"
  const make = re => { const out = []; for (const m of s.matchAll(new RegExp(`\\b(${re})\\s+(\\w+)\\s*(?:=\\s*\\w+\\s*)?\\(([^;]*?)\\)\\s*;`, 'g'))) out.push({ type: m[1], name: m[2], raw: m[3].split(',').map(x => x.trim()), args: m[3].split(',').map(x => num(x)) }); return out; };
  const drivers = make('BLDCDriver3PWM|BLDCDriver6PWM|StepperDriver\\w+'), motors = make('BLDCMotor|StepperMotor|HybridStepperMotor'), sensors = make('MagneticSensor\\w+|HallSensor|Encoder'), senses = make('InlineCurrentSense|LowsideCurrentSense');
  const call = (f, o) => new RegExp(`\\b${o || '\\w+'}\\s*\\.\\s*${f}\\s*\\(`).test(s);
  return { code: s, num, drivers, motors, sensors, senses, call };
}
const ok = x => Number.isInteger(x) && x >= 0;
// the wiring that the sketch describes, as keys of the simulator; what: what the page cannot simulate
export function wiring(sk, board, lang = 'fr') {
  const tr = (fr, en) => lang === 'fr' ? fr : en;
  const w = {}, what = [], d = sk.drivers[0], m = sk.motors[0], s = sk.sensors[0], c = sk.senses[0], set = (k, x) => { if (ok(x)) w[k] = x; };
  if (d?.type === 'BLDCDriver3PWM') { ['pin_a', 'pin_b', 'pin_c', 'pin_en'].forEach((k, i) => set(k, d.args[i])); if (ok(d.args[4])) what.push(tr('trois broches d’activation (la première seule est câblée)', 'three enable pins (only the first one is wired)')); }
  else if (d) what.push(d.type === 'BLDCDriver6PWM' ? tr('un pilote à 6 PWM', 'a 6 PWM driver') : tr('un moteur pas à pas', 'a stepper motor'));
  if (m?.type === 'BLDCMotor' && m.args[0] > 0) w.pp = m.args[0];
  if (sk.motors.length > 1) what.push(tr('un deuxième moteur (le premier seul tourne)', 'a second motor (only the first one turns)'));
  if (s) { const a = s.args, r = s.raw[0] || '';
    if (s.type === 'MagneticSensorI2C') { w.i2c_chip = /AS5600/.test(r) || a[0] === 0x36 ? 1 : /AS5048/.test(r) || a[0] === 0x40 ? 2 : /MT6701/.test(r) || a[0] === 6 ? 3 : 0; if (!w.i2c_chip) { delete w.i2c_chip; what.push(tr('ce capteur I2C', 'this I2C sensor')); } }
    else if (s.type === 'MagneticSensorSPI') { if (/MA7/.test(r)) what.push(tr('le capteur ', 'the sensor ') + r); set('pin_spi_cs', /_SPI/.test(r) ? a[1] : a[0]); }
    else if (s.type === 'HallSensor') ['a', 'b', 'c'].forEach((k, i) => set('pin_hall_' + k, a[i]));
    else if (s.type === 'Encoder') { set('pin_enc_a', a[0]); set('pin_enc_b', a[1]); w.ppr = a[2]; set('pin_enc_i', a[3]); }
    else what.push(tr('le capteur ', 'the sensor ') + s.type); }
  if (c?.type === 'InlineCurrentSense') { const mv = /^\d+$/.test(c.raw[0]) && c.args[0] >= 1, o = mv ? 1 : 2; w.cs_gain = mv ? c.args[0] / 1000 : c.args[0] * c.args[1]; ['a', 'b', 'c'].forEach((k, i) => set('pin_cs_' + k, c.args[o + i])); if (board === 'esp32') { w.cs_vref = 3.3; w.cs_mid = 1.65; } }
  else if (c) what.push(tr('la mesure de courant sous les transistors (low-side)', 'low-side current sensing'));
  return { w, what };
}
