// What happened, in plain words from the text of the sketch and from what the simulated motor did.
// Each message: kind ok | bad | note, title, text, and maybe fix {label, ino | command}
const fmt = x => (Math.abs(x) < 10 ? x.toFixed(1) : x.toFixed(0)).replace(/^-0\.0$/, '0.0');
const insert = (ino, re, line) => { const m = re.exec(ino); return m ? ino.slice(0, m.index + m[0].length) + line + ino.slice(m.index + m[0].length) : null; };
const LOOP = /\bvoid\s+loop\s*\(\s*(?:void)?\s*\)\s*\{/;
export function measure(r) {
  const { c, n } = r, i0 = Math.max(0, n - 1000), q = k => c[k].subarray(i0), max = a => a.reduce((m, x) => Math.max(m, x), -1e9), min = a => a.reduce((m, x) => Math.min(m, x), 1e9), mean = a => a.reduce((s, x) => s + x, 0) / (a.length || 1);
  let s = 0; while (s < n && c.t[s] < r.setup + .05) s++;  // the first loop() centres the PWM
  const from = k => c[k].subarray(r.setup < 0 ? 0 : s), span = a => a.length ? max(a) - min(a) : 0, w = q('w'), sp = mean(w);
  const peak = Math.max(...['ia', 'ib', 'ic'].map(k => Math.max(max(c[k]), -min(c[k]))));
  return { speed: sp, ripple: Math.sqrt(mean(w.map(x => (x - sp) ** 2))), travel: span(from('angle')), setupTravel: s ? span(c.angle.subarray(0, s)) : 0, swing: ['da', 'db', 'dc'].map(k => span(from(k))), level: ['da', 'db', 'dc'].map(k => max(from(k))), anyPwm: ['da', 'db', 'dc'].map(k => max(c[k])), enabled: n ? c.en[n - 1] > 0 : false, wasEnabled: max(c.en) > 0, peak, fast: Math.max(max(from('w')), -min(from('w'))) };
}
const compileHelp = err => {
  const e = /sketch\.ino:(\d+):\d+: (?:fatal )?error: (.*)/.exec(err), at = e ? `Line ${e[1]}. ` : '', m = e?.[2] || '';
  let x;
  if (x = /'([^']+)' file not found/.exec(m)) return at + `This page does not know the library “${x[1]}”. It only has SimpleFOC, Wire and SPI: remove that part of the sketch to try it here.`;
  if (x = /undeclared identifier '(\w+)'/.exec(m)) return at + `The name “${x[1]}” does not exist: a typo, a capital letter, or the line that defines it is missing.`;
  if (/unknown type name '(\w+)'/.test(m)) return at + `The type “${/'(\w+)'/.exec(m)[1]}” does not exist: check its name and the #include lines.`;
  if (x = /no member named '(\w+)' in '([\w:]+)'/.exec(m)) return at + `“${x[1]}” does not exist in ${x[2]}. The name may have changed between two versions of SimpleFOC.`;
  if (/expected ';'/.test(m)) return at + 'A semicolon is missing at the end of a line.';
  if (/expected '}'|extraneous closing brace/.test(m)) return at + 'A brace is missing, or there is one too many.';
  if (/no matching (constructor|function|member function)/.test(m)) return at + 'The values between the parentheses are not what this function expects.';
  if (/is ambiguous/.test(m)) return at + 'Two functions accept these values. Write decimal numbers with an f, for example 0.01f and 50.0f.';
  if (/undefined symbol: user_setup|undefined symbol: user_loop/.test(err)) return 'The setup() or loop() function is missing.';
  if (x = /undefined symbol: ([^\n]+)/.exec(err)) return `“${x[1]}” is declared but not written anywhere, or does not exist in this page.`;
  return at + 'The compiler message is below.';
};
export function explain({ ino, sk, what = [], wire, fixed = {}, err, r, board, commands = [], motor }) {
  const ADD = 'Add the line and run again', out = [], say = (kind, title, text, fix) => out.push({ kind, title, text, fix }), name = sk.motors[0]?.name || 'motor';
  if (!r) { say('bad', 'The sketch does not compile', compileHelp(err || '')); return out; }
  for (const x of what) say('note', 'Not simulated', `This page cannot simulate ${x} yet. The result says nothing about that part.`);
  const log = r.serial, has = (f, o) => sk.call(f, o), d = sk.drivers[0], s = sk.sensors[0], m = measure(r), esp = board === 'esp32';
  const angle = /MotionControlType\s*::\s*angle|ControlType\s*::\s*angle/.test(sk.code), openloop = /(velocity|angle)_openloop/.test(sk.code), pins = ['pin_a', 'pin_b', 'pin_c'], turns = m.travel > .3 && (Math.abs(m.speed) > .2 || m.fast > 1);
  const noPwm = m.swing.every(x => x < .01);
  if (r.crash) { say('bad', 'The sketch crashed', 'It did something impossible, like reading outside an array or calling an object that does not exist.'); return out; }
  if (r.exit === 3 || r.setup < 0) say('bad', 'setup() never ends', 'The sketch is still waiting after 20 seconds. Look for a while loop that waits for something, like a message or a successful init.');
  if (r.exit === 4) say('bad', 'The sketch is stuck', 'A loop keeps running and never lets time pass.');
  // the start
  if (!sk.motors.length) say('bad', 'No motor in the sketch', 'There is no BLDCMotor in it.');
  if (/driver not init/i.test(log) || d && sk.motors.length && !has('init', d.name)) {
    const line = d && !has('init', d.name) ? insert(ino, new RegExp(`(?=[ \\t]*${name}\\s*\\.\\s*linkDriver\\s*\\()`), `  ${d.name}.init();\n`) : null;
    say('bad', 'The driver is not initialised', d && !has('init', d.name) ? `${d.name}.init() is never called. It must come before ${name}.init().` : `The motor refused to start because the driver was not ready. Check that driver.init() comes before ${name}.init() and that its pins are allowed.`, line && { label: ADD, ino: line });
  } else if (d && sk.motors.length && !has('linkDriver')) say('bad', 'The driver is not linked to the motor', `${name}.linkDriver(&${d.name}) is missing.`);
  else if (sk.motors.length && !has('init', name)) say('bad', 'The motor is not initialised', `${name}.init() is never called.`);
  const bad = esp ? pins.map((k, i) => d?.args[i]).filter(p => p >= 34 && p <= 39) : [];
  if (bad.length) say('bad', 'These pins cannot drive anything', `On an ESP32, pins 34 to 39 are inputs only. The sketch puts a PWM on ${[...new Set(bad)].join(', ')}: choose other pins.`);
  // what is missing in loop()
  const noLoop = sk.motors.length && !has('loopFOC');
  if (noLoop) say('bad', `${name}.loopFOC() is never called`, openloop ? 'Since SimpleFOC 2.4.0 it is needed in open loop too. Without it, no voltage reaches the motor and no message says so.' : 'It computes and applies the voltages. Without it, the motor gets nothing.', (x => x && { label: ADD, ino: x })(insert(ino, LOOP, `\n  ${name}.loopFOC();`)));
  if (sk.motors.length && !has('move')) say('bad', `${name}.move() is never called`, 'It gives the motor its target.', (x => x && { label: ADD, ino: x })(insert(ino, LOOP, `\n  ${name}.move();`)));
  if (sk.motors.length && !openloop && !has('initFOC')) say('bad', `${name}.initFOC() is never called`, 'Without this call, the sketch does not know how the sensor is placed relative to the motor.');
  if (!openloop && s && !has('linkSensor')) say('bad', 'The sensor is not linked to the motor', `${name}.linkSensor(&${s.name}) is missing.`);
  if (!openloop && s && !has('init', s.name)) say('bad', 'The sensor is not initialised', `${s.name}.init() is never called.`);
  if (!openloop && !s && sk.motors.length && !/GenericSensor|Sensor\s*\*/.test(sk.code)) say('bad', 'This mode needs a sensor', 'The sketch asks for closed-loop control (torque, velocity or angle) without a position sensor. To turn without a sensor, choose MotionControlType::velocity_openloop.');
  // pins: the program against the wires
  const wrong = pins.filter((k, i) => k in fixed && d && Number.isFinite(d.args[i]) && +fixed[k] !== d.args[i]), L = { pin_a: 'A', pin_b: 'B', pin_c: 'C' };
  if (wrong.length) say('bad', 'The PWM pins are not the ones that are wired', wrong.map(k => `phase ${L[k]}: ${d.args[pins.indexOf(k)]} in the sketch, ${fixed[k]} on the board`).join('; ') + '.');
  const en = d?.args[3];
  if ('pin_en' in fixed && d && !m.wasEnabled && en !== +fixed.pin_en) say('bad', 'The power stage is not enabled', Number.isFinite(en) ? `The sketch enables pin ${en}, the board expects pin ${fixed.pin_en}. The PWM comes out, but the motor gets nothing.` : `The sketch gives no enable pin, the board expects pin ${fixed.pin_en}.`);
  // alignment with the sensor
  if (/Failed to notice movement/i.test(log)) { const i2c = s?.type === 'MagneticSensorI2C', sda = 'pin_sda' in fixed;
    say('bad', 'The sensor did not see the motor move', m.setupTravel > .05 ? 'The motor moved during the alignment, but the sensor reading did not change. ' + (i2c ? sda ? `The sensor is wired to pins ${fixed.pin_sda} (SDA) and ${fixed.pin_scl} (SCL): Wire.begin(${fixed.pin_sda}, ${fixed.pin_scl}) is needed before ${s.name}.init().` : 'Check the SDA and SCL pins, the address and Wire.begin().' : 'Check its pins and its type.') : 'The motor did not move during the alignment: check the PWM pins, the enable pin and voltage_sensor_align.'); }
  else if (/PP check: fail/i.test(log)) say('bad', 'The number of pole pairs looks wrong', `The sketch says ${sk.motors[0]?.args[0]}. The motor has ${wire.pp ?? motor.pp}.`);
  else if (/Init FOC fail|Align error/i.test(log)) say('bad', 'The alignment failed', 'The motor stays stopped as long as initFOC() fails. Read the messages below.');
  else if (fixed.pp && sk.motors[0]?.args[0] > 0 && +fixed.pp !== sk.motors[0].args[0]) say('bad', 'The number of pole pairs is different', `The sketch says ${sk.motors[0].args[0]}, the motor has ${fixed.pp}.`);
  // the movement
  const found = out.some(x => x.kind === 'bad'), target = commands.length || /\btarget\w*\s*=\s*-?\s*(?!0*\.?0*f?\s*;)[\d.]/.test(sk.code), vl = /\.\s*voltage_limit\s*=\s*([\d.]+)/.exec(sk.code.replace(new RegExp(`\\b${d?.name}\\s*\\.\\s*voltage_limit[^;]*;`, 'g'), ''));
  if (!turns && !found) {
    if (!m.enabled) say('bad', 'The power stage is off', 'The PWM may come out, but the output is disabled at the end of the run. Look for a call to disable().');
    else if (noPwm && /commander|command|Commander/.test(sk.code) && !commands.length) { const c = /\.\s*add\s*\(\s*'(\w)'/.exec(sk.code)?.[1] || 'T'; say('note', 'The motor is waiting for a target', `The sketch starts with a target of zero and waits for a serial command, like ${c}5.`, { label: `Send ${c}5 and run again`, command: `0.5 ${c}5` }); }
    else if (noPwm) say('bad', 'The voltage does not change', target ? 'The PWM stays the same. Check the target given to move() and the limits.' : 'The target seems to be zero: give a value to move().');
    else if (openloop) say('bad', 'The motor does not follow', `The voltage turns, but the motor loses step${vl ? ` with voltage_limit = ${vl[1]} V` : ''}. Try a slower target, or a slightly higher voltage limit while watching the current.`);
    else say('note', 'The motor hardly moves', 'The sketch drives it, but it stays in place. Check the target, the limits and the tuning.');
  }
  if (turns) {
    const shaky = m.ripple > Math.max(3, Math.abs(m.speed) * .5) && !angle;
    if (shaky) say('bad', 'The motor moves but shakes', `Its speed varies by ${fmt(m.ripple)} rad/s around ${fmt(m.speed)}. ` + (openloop ? 'In open loop, this means that it loses step: go slower or accelerate more gently.' : 'The PID_velocity and LPF_velocity settings probably do not suit this motor.'));
    else if (found) say('note', 'The motor moved anyway', `Speed at the end: ${fmt(m.speed)} rad/s.`);
    else say('ok', angle ? 'The motor moves' : `The motor turns at ${fmt(m.speed)} rad/s`, !angle ? `${fmt(m.speed * 60 / 2 / Math.PI)} turns per minute. Highest current: ${fmt(m.peak)} A.` : `It moved by ${fmt(m.travel)} rad. Highest current: ${fmt(m.peak)} A.`);
  }
  if (m.peak > motor.imax) say('bad', 'The current is too high', `Up to ${fmt(m.peak)} A. This type of motor gets hot above about ${motor.imax} A: lower voltage_limit${/foc_current/.test(sk.code) ? ' or current_limit' : ''}.`);
  if (!has('useMonitoring') && !/SimpleFOCDebug\s*::\s*enable/.test(sk.code)) say('note', 'SimpleFOC cannot tell you what is wrong', `Add ${name}.useMonitoring(Serial) after Serial.begin(): the library will print its errors.`);
  return out.sort((a, b) => 'bad ok note'.indexOf(a.kind) - 'bad ok note'.indexOf(b.kind));
}
