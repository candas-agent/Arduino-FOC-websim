// Page test of the virtual bench (web/index.html + simfw_*.js) in headless Chromium: the scenarios that found bugs
// in the page, as pass / fail checks. Serves the folder itself; exit code 1 on any failure.
//   node test/page_test.js web                   (needs the playwright package and its Chromium)
// Run by .github/workflows/pages.yml after the page build. About 3 min.
const http = require('http'), fs = require('fs'), path = require('path');
const { chromium, devices } = require('playwright');

const DIR = path.resolve(process.argv[2] || path.join(__dirname, 'web'));
const TYPES = {'.html': 'text/html', '.js': 'text/javascript', '.wasm': 'application/wasm', '.css': 'text/css'};
let fails = 0, checks = 0;
function check(ok, what, got) {
  checks++; if (!ok) fails++;
  console.log((ok ? 'ok   ' : 'FAIL ') + what + (got !== undefined ? '  [' + got + ']' : ''));
}

function serve() {
  return new Promise(ok => {
    const s = http.createServer((q, r) => {
      const f = path.join(DIR, decodeURIComponent(q.url.split(/[?#]/)[0]).replace(/^\/+/, '') || 'index.html');
      if (!f.startsWith(DIR)) { r.writeHead(403); r.end(); return; }
      fs.readFile(f, (e, d) => { if (e) { r.writeHead(404); r.end(); return; }
        r.writeHead(200, {'Content-Type': TYPES[path.extname(f)] || 'application/octet-stream'}); r.end(d); });
    });
    s.listen(0, '127.0.0.1', () => ok(s));
  });
}

let URL, browser;
const errors = [];
async function open(hash, phone = false) {
  const c = await browser.newContext(phone ? {...devices['iPhone 13']} : {viewport: {width: 1400, height: 900}});
  const p = await c.newPage();
  p.on('pageerror', e => errors.push(hash + ': ' + e.message));
  p.on('console', m => { if (m.type() === 'error') errors.push(hash + ': ' + m.text()); });
  await p.goto(URL + '#' + hash);
  await p.waitForSelector('#app:not([hidden])', {timeout: 20000}); await p.waitForTimeout(800);
  // every signal on: values in the list beside the graph (desktop)
  if (!phone) await p.evaluate(() => document.querySelectorAll('#ssig input[data-s]').forEach(i => { if (!i.checked) i.click(); }));
  return p;
}
const cmd = async (p, c) => { await p.fill('#cmd', c); await p.press('#cmd', 'Enter'); };
const logText = p => p.locator('#log').innerText();
// read-out: firmware values (0.1 s means) and the true values of the model
function sig(p) {
  return p.evaluate(() => {
    const o = {}, $ = id => document.getElementById(id);
    document.querySelectorAll('#ssig .sv').forEach(e => { const k = e.id.slice(3), t = $('st_' + k);
      o[k] = e.textContent; const m = t && /true (-?[0-9.]+)/.exec(t.textContent); if (m) o['t_' + k] = +m[1]; });
    o.en = /Disable/.test($('sen').textContent); o.ban = $('ban').offsetParent !== null ? $('bant').textContent : '';
    o.mc = $('smc').value; o.mt = $('smt').value; o.sens = $('ssens').value;
    o.bad = (document.body.innerText.match(/NaN|Infinity|undefined/g) || []).join(','); return o;
  });
}
// mean of the true velocity over ms
async function vel(p, ms = 2000, k = 10) {  // mean of k instantaneous true velocities over ms
  let a = 0, n = 0, last;
  for (let i = 0; i < k; i++) { await p.waitForTimeout(ms / k); last = await sig(p); if (last.t_west === last.t_west) { a += last.t_west; n++; } }
  if (last.bad) check(false, 'no NaN / undefined in the page', last.bad);
  return {...last, v: n ? a / n : NaN};
}
const near = (x, t, tol) => Math.abs(x - t) <= tol;

async function main() {
  const server = await serve(); URL = `http://127.0.0.1:${server.address().port}/index.html`;
  browser = await chromium.launch();
  let p, r;

  // 1. every sensor starts, page safety cuts off at the start-up, closed loop velocity reaches the target
  for (const s of ['hall', 'hallraw', 'encoder', 'magnetic', 'magi2c', 'maganalog', 'magpwm', 'sensorless', 'hall&board=f103', 'hall&board=esc1', 'encoder&board=esc1', 'sensorless&board=esc1']) {
    p = await open(s);
    check(/Ready/.test(await logText(p)), `${s}: firmware started`);
    if (s === 'encoder') check(!(await p.$('#ssig input[data-s="hall"]')), 'encoder: no Halls signal in the graph list');
    if (s === 'hall') {
      await p.click('#ctabs button[data-c="gen"]'); await p.waitForTimeout(300);
      const f = await p.evaluate(() => ['XS', 'XI'].map(c => document.querySelector(`#cgen input[data-c="${c}"]`).value).join(','));
      check(f === '0,0', 'hall: overspeed and overcurrent cuts off at the start-up (XS0 XI0)', f);
    }
    if (s === 'hall') {  // start-up of the page: motor view first, torque mode 0.3 A, the wheel turns
      const v0 = await p.evaluate(() => document.querySelector('#views button.on').dataset.v + ' ' + document.querySelector('#views button').dataset.v);
      r = await vel(p, 2000);
      check(v0 === 'mech mech' && r.mc === '0' && r.mt === '2' && r.en && r.v > 1, 'start-up: motor view first and shown, torque mode MT2 MC0 0.3 A, wheel turning', `${v0} MC${r.mc} MT${r.mt} ${r.v.toFixed(2)}`);
      const ls = await p.evaluate(() => document.getElementById('stat').textContent), lk = /loop ([0-9.]+) kHz/.exec(ls);
      check(lk && near(+lk[1], 16.7, 1), 'status shows the firmware loop rate (ESC1 ~16.7 kHz)', ls);
      // Halls signal: the code read by the firmware (1..6), lanes A B C under the curves; not offered without halls
      const hc = new Set(); for (let i = 0; i < 6; i++) { hc.add((await sig(p)).hall); await p.waitForTimeout(150); }
      check([...hc].every(h => /^[1-6] \([01]{3}\)$/.test(h)) && hc.size > 1, 'graph: Halls signal shows the hall code and changes', [...hc].join(' | '));
      // half-bridge view: one PWM period of the model, 3 rows, each high side on for about its duty
      await p.click('#views button[data-v="hb"]'); await p.waitForTimeout(800);
      const hb = await p.evaluate(() => { const s = document.getElementById('hb'); return {vis: s.getBoundingClientRect().height > 100, paths: s.querySelectorAll('path.nv').length, txt: s.textContent}; });
      check(hb.vis && hb.paths >= 3 && /40\.0 µs/.test(hb.txt) && /dead time 0\.37 µs/.test(hb.txt) && /I bus -?[0-9.]+ A · (zero|active|dead)/.test(hb.txt), 'half-bridge view (ESC1): one 40 µs period, 3 node voltages, dead time 0.37 µs (0.80 - 0.43), bus current and bridge state', `${hb.vis} ${hb.paths} ${hb.txt.slice(0, 200)}`);
      // Freeze keeps the period while the simulation runs on; Live renews it (twice a second)
      const nodeV = () => p.evaluate(() => [...document.querySelectorAll('#hb path.nv')].map(e => e.getAttribute('d')).join());
      await p.click('#hbfz'); const f0 = await nodeV(); await p.waitForTimeout(1500); const f1 = await nodeV();
      await p.click('#hbfz'); await p.waitForTimeout(1500); const f2 = await nodeV();
      check(f0 === f1 && f1 !== f2, 'half-bridge view: Freeze keeps the period, Live renews it');
      await p.click('#views button[data-v="mech"]');
      // polar views: rings of speed / iq / id on the wheel turn (cross-section) and on the
      // electrical turn (vectors), fed while the wheel turns; off again: the drawing as before (its legend, no rings)
      const pstate = () => p.evaluate(() => ({m: document.querySelectorAll('#mpol path').length, e: document.querySelectorAll('#vpol path').length,
        leg: document.getElementById('legp').hidden ? '' : document.getElementById('legp').innerText, lm: document.getElementById('legm').hidden, lv: document.getElementById('legv').hidden}));
      await p.click('#spol'); await p.waitForTimeout(2500); const pm = await pstate();
      check(pm.m === 3 && /Speed ±[0-9.]+ rad\/s/.test(pm.leg) && /Stalls [0-9]+/.test(pm.leg) && pm.lm, 'polar view, cross-section: 3 rings on the wheel turn, legend with the ring scales', `${pm.m} ${pm.leg.slice(0, 40)}`);
      await p.click('#spol'); await p.waitForTimeout(300); const pm2 = await pstate();
      check(pm2.m === 0 && !pm2.lm && pm2.leg === '', 'polar view off: cross-section and its legend as before', pm2.m);
      await p.click('#views button[data-v="vec"]'); await p.click('#spol'); await p.waitForTimeout(2500); const pe = await pstate();
      check(pe.e === 3 && /iq ±[0-9.]+ A/.test(pe.leg) && pe.lv, 'polar view, vectors: 3 rings on the electrical turn', `${pe.e} ${pe.leg.slice(0, 40)}`);
      await p.click('#spol'); await p.waitForTimeout(300); const pe2 = await pstate();
      check(pe2.e === 0 && !pe2.lv && pe2.leg === '', 'polar view off: vectors and their legend as before', pe2.e);
      await p.click('#views button[data-v="mech"]');
      // Limits pop-up (Target card): same firmware values as the General tab, the limits of the mode marked
      await p.click('#slim'); await p.fill('#lim input[data-c=MLC]', '1.5'); await p.press('#lim input[data-c=MLC]', 'Enter'); await p.waitForTimeout(300);
      const l1 = await p.evaluate(() => [document.querySelector('#cgen input[data-c=MLC]').value, [...document.querySelectorAll('#lim span.act')].map(e => e.dataset.l).join('')]);
      await p.selectOption('#smc', '2'); await p.waitForTimeout(300);
      const l2 = await p.evaluate(() => [...document.querySelectorAll('#lim span.act')].map(e => e.dataset.l).join(''));
      await cmd(p, 'MC0'); await p.fill('#lim input[data-c=MLC]', '2'); await p.press('#lim input[data-c=MLC]', 'Enter');
      await p.mouse.click(5, 790); await p.waitForTimeout(200);
      const l3 = await p.evaluate(() => [document.getElementById('lim').hidden, document.querySelector('#cgen input[data-c=MLC]').value]);
      check(l1[0] === '1.5' && l1[1] === 'c' && l2 === 'cv' && l3[0] && l3[1] === '2', 'Limits pop-up: MLC sent and read back, torque marks current, angle marks velocity + current, closes outside', `${l1} ${l2} ${l3}`);
      // Tuning pop-up: the PID of the active loops, sent with an explicit PID letter
      await p.click('#stun'); await p.waitForTimeout(200);
      const t0 = await p.evaluate(() => [...document.querySelectorAll('#tun .pt>span')].map(e => e.textContent).filter(Boolean).join(','));
      await p.selectOption('#smc', '1'); await p.waitForTimeout(300);
      const t1 = await p.evaluate(() => [...document.querySelectorAll('#tun .pt>span')].map(e => e.textContent).filter(Boolean).join(','));
      const vp0 = await p.evaluate(() => document.querySelector('#tun input[data-pid=V][data-f=P]').value);
      await p.fill('#tun input[data-pid=V][data-f=P]', '0.25'); await p.press('#tun input[data-pid=V][data-f=P]', 'Enter'); await p.waitForTimeout(300);
      const vp1 = await p.evaluate(() => document.querySelector('#tun input[data-pid=V][data-f=P]').value);
      await p.fill('#tun input[data-pid=V][data-f=P]', vp0); await p.press('#tun input[data-pid=V][data-f=P]', 'Enter'); await cmd(p, 'MC0');
      check(t0 === 'Current q,Current d' && t1 === 'Velocity,Current q,Current d' && vp1 === '0.25', 'Tuning pop-up: rows of the active loops (torque FOC: q, d; velocity: + velocity), MVP sent and read back', `${t0} | ${t1} | ${vp1}`);
      // Load pop-up: the model load torque
      await p.click('#sload'); await p.waitForTimeout(200);
      const tn = await p.evaluate(() => document.getElementById('tun').hidden);
      await p.evaluate(() => { const r = document.getElementById('ldr'); r.value = 0.1; r.dispatchEvent(new Event('input')); });
      const ld = await p.evaluate(() => [/[#&]tl=([0-9.]+)/.exec(location.hash)?.[1], document.getElementById('sload').textContent]);
      await p.click('#ld0'); await p.waitForTimeout(100);
      const ld0 = await p.evaluate(() => /[#&]tl=/.test(location.hash) ? 'set' : 0);
      await p.keyboard.press('Escape'); await p.waitForTimeout(100);
      check(tn && near(+ld[0], 0.1, 1e-6) && ld[1] === 'Load •' && ld0 === 0 && await p.evaluate(() => document.getElementById('pload').hidden), 'Load pop-up: sets the load torque (one pop-up at a time, No load, Escape closes)', `${tn} ${ld} ${ld0}`);
    }
    // from the torque start (0.3 A) to velocity: the speed dips for ~1 s while the velocity PI integral builds up
    // (sensorless GD32: 4.1-4.7 rad/s mean over that second): steady state measured after it
    await cmd(p, 'MC1'); await cmd(p, 'M5'); await p.waitForTimeout(1000); r = await vel(p, 3000);
    // sensorless from standstill (ESC1, the default board): a start succeeds or not with the instant of the command, about
    // 2 times in 3 with the models 0.5.0 and 0.6.0 (24 native runs each): one start in 4 is enough
    for (let k = 1; k < 4 && s === 'sensorless' && r.en && !r.ban && !near(r.v, 5, 0.5); k++) {
      console.log(`     sensorless: start ${k} failed  [${r.v.toFixed(2)}]`);
      await p.context().close(); p = await open(s);
      await cmd(p, 'MC1'); await cmd(p, 'M5'); await p.waitForTimeout(1000); r = await vel(p, 3000);
    }
    // ESC1 sensorless velocity start from standstill: uncertain in the model (board description); torque start below
    if (s === 'sensorless&board=esc1') check(r.en && !r.ban, `${s}: M5 -> runs without fault (start not checked)`, r.v.toFixed(2));
    else check(r.en && !r.ban && near(r.v, 5, 0.5), `${s}: M5 -> true velocity 5 rad/s`, r.v.toFixed(2));
    if (s === 'hallraw') { await cmd(p, 'S'); await p.waitForTimeout(300); check(/hall mode: 5/.test(await logText(p)), 'hallraw: HallSensor alone (ST5)'); }
    await p.context().close();
  }

  // 2. voltage / DC current torque control kept in closed loop (simulator); Cq not measured in voltage mode
  p = await open('encoder'); await cmd(p, 'MC1');
  for (const mt of ['0', '1']) {
    await p.selectOption('#smt', mt); await p.waitForTimeout(500); await cmd(p, 'M5'); r = await vel(p, 2500);
    check(r.mt === mt && r.mc === '1' && near(r.v, 5, 0.5), `encoder: MT${mt} kept in closed loop velocity, 5 rad/s`, `MT${r.mt} MC${r.mc} ${r.v.toFixed(2)}`);
    if (mt === '0') check(r.miq === '–', 'encoder: Cq shown as "–" in voltage mode', r.miq);
  }

  // 2b. newer SimpleFOC dev features: estimated_current torque, modulation choice, angle without cascade, current PI
  // auto-tuning, feed-forward inputs; per leg dead time of the model (link parameter, read back from the model)
  { const q = await open('encoder&dta=0.0000003&dsb=-0.0000001');
    await q.click('#ctabs button[data-c="pwm"]'); await q.waitForTimeout(200);
    const leg = await q.evaluate(() => ['dta', 'dsb', 'dtc'].map(k => document.getElementById('o_' + k).textContent).join(','));
    check(leg === '0.30 µs,-0.10 µs,0.00 µs', 'PWM tab: per leg dead time / edge shift sliders, values from the link', leg);
    await cmd(q, 'MC1'); await q.selectOption('#smt', '3'); await q.waitForTimeout(300); await cmd(q, 'M5'); r = await vel(q, 2500);
    check(r.mt === '3' && r.mc === '1' && near(r.v, 5, 0.5), 'encoder: MT3 (estimated current) in closed loop velocity, 5 rad/s', `MT${r.mt} MC${r.mc} ${r.v.toFixed(2)}`);
    await q.selectOption('#smt', '2');
    for (const m of ['0', '3', '1']) {
      await q.selectOption('#smod', m); r = await vel(q, 2000);
      const mv = await q.evaluate(() => document.getElementById('smod').value);
      check(mv === m && r.en && !r.ban && near(r.v, 5, 0.6), `modulation MWT${m} read back, still 5 rad/s (ESC1 shunts)`, `${mv} ${r.v.toFixed(2)}`);
    }
    // library defect (ae7b3ad): sine and space vector PWM do not switch on the phase a trapezoid left floating, the motor
    // can then stay without torque at standstill; enabling the driver again switches every phase on
    await cmd(q, 'ME0'); await q.waitForTimeout(200); await cmd(q, 'ME1'); await q.waitForTimeout(1000);
    await q.selectOption('#smc', '5'); await q.waitForTimeout(400);
    const a0 = parseFloat((await sig(q)).ang), lg = await logText(q);
    const gp = /angle P and D set/.test(lg) && /> MAP[0-9.]+/.test(lg) && /> MAD[0-9.]+/.test(lg);
    await cmd(q, 'M' + (a0 + 6.283).toFixed(3)); await q.waitForTimeout(2500); r = await sig(q);
    check(gp && r.mc === '5' && r.en && !r.ban && near(parseFloat(r.ang), a0 + 6.283, 0.3), 'Angle (no cascade): page sets P and D, one turn step reached', `${gp} ${a0.toFixed(2)} -> ${r.ang}`);
    await q.selectOption('#smc', '1'); await q.waitForTimeout(300);
    await cmd(q, 'MAP'); await cmd(q, 'MAD'); await q.waitForTimeout(300);
    const pr = [...(await logText(q)).matchAll(/PID angle\| [PD]: (-?[0-9.]+)/g)].slice(-2).map(m => +m[1]).join(',');
    check(pr === '20,0', 'leaving Angle (no cascade) restores the angle P and D', pr);
    await q.click('#ctabs button[data-c="gen"]'); await q.waitForTimeout(200);
    await q.fill('#cgen input[data-c="MFC"]', '200'); await q.press('#cgen input[data-c="MFC"]', 'Enter');
    await q.fill('#cgen input[data-c="XW"]', '1.5'); await q.press('#cgen input[data-c="XW"]', 'Enter'); await q.waitForTimeout(500);
    const fc = /Tunned PI params for BW \[Hz\]: 200/.test(await logText(q)), xw = await q.evaluate(() => document.querySelector('#cgen input[data-c="XW"]').value);
    check(fc && xw === '1.5', 'Device tab: current PI auto-tuning (MFC200) and velocity feed-forward XW read back', `${fc} ${xw}`);
    await q.context().close(); }

  // 2c. stepper motor (own builds: StepperMotor, 4PWM, inline current sense): a hall link falls back to the encoder,
  // closed loop velocity on the encoder and on the magnetic sensor, no half-bridge view, inverter tabs hidden
  // (nema17h: the same motor on a three phase driver, HybridStepperMotor)
  for (const h of ['hall&motor=nema17', 'magnetic&motor=nema17', 'hall&motor=nema17h', 'magi2c&motor=nema17h']) {
    const q = await open(h);
    const st = await q.evaluate(() => [document.getElementById('ssens').value, document.querySelector('#views [data-v=hb]').hidden,
      document.querySelector('#ssens option[value=hall]').disabled].join(','));
    const lg = await logText(q);
    check(/Ready/.test(lg) && /PP check: OK/.test(lg) && st === (h[0] === 'h' ? 'encoder' : h.split('&')[0]) + ',true,true', `${h}: stepper build started and aligned, halls greyed out, no half-bridge view`, st);
    await cmd(q, 'MC1'); await cmd(q, 'M5'); r = await vel(q, 2500);
    check(r.en && !r.ban && near(r.v, 5, 0.5), `${h}: stepper velocity 5 rad/s`, r.v.toFixed(2));
    if (h[0] === 'h') {
      await q.click('#ctabs button[data-c="pwm"]'); await q.waitForTimeout(200);
      const pw = await q.evaluate(() => [...document.querySelectorAll('#model label > span')].map(x => x.textContent.replace(' ↻', '')).join(','));
      check(pw === 'PWM frequency,Loop time,Loop jitter', 'stepper: PWM tab without the inverter parameters', pw);
      await q.selectOption('#smotor', 'wheel'); await q.waitForTimeout(6000);
      const back = await q.evaluate(() => [document.querySelector('#views [data-v=hb]').hidden, document.querySelector('#ssens option[value=hall]').disabled].join(','));
      check(back === 'false,false' && /board=esc1&motor=wheel/.test(q.url()), 'motor back to the hub wheel: half-bridge view and halls back', `${back} ${q.url().split('#')[1]}`);
    }
    await q.context().close();
  }

  // 2d. hybrid: no trapezoid offered, one kept from another motor is dropped, two or three measured phases; angle
  // without cascade gets finite gains (torque constant of the stepper)
  { const q = await open('encoder&motor=wheel');
    await cmd(q, 'MWT2'); await q.selectOption('#smotor', 'nema17h'); await q.waitForTimeout(5000);
    const o = await q.evaluate(() => [...document.getElementById('smod').options].map(x => +x.disabled).join(''));
    await cmd(q, 'MC1'); await cmd(q, 'M5'); r = await vel(q, 2500);
    const mv = await q.evaluate(() => document.getElementById('smod').value);
    check(o === '0011' && mv === '1' && r.en && near(r.v, 5, 0.5), 'hybrid: trapezoids greyed out, MWT2 of the hub motor not kept, 5 rad/s', `${o} MWT${mv} ${r.v.toFixed(2)}`);
    await q.click('#ctabs button[data-c="cs"]'); await q.fill('#m_csn', '2'); await q.waitForTimeout(5000); r = await vel(q, 2500);
    check(/csn=2/.test(q.url()) && r.en && near(r.v, 5, 0.5), 'hybrid: 2 measured phases, 5 rad/s', r.v.toFixed(2));
    await q.selectOption('#smc', '5'); await q.waitForTimeout(500);
    check(/> MAP[0-9.]+/.test(await logText(q)) && !/NaN/.test(await logText(q)), 'stepper: Angle (no cascade) gains are numbers');
    await q.context().close(); }

  // 2e. magnetic interfaces: the time of a reading lengthens the loop (I2C clock), the settings of each interface only,
  // a menu setting restarts and goes in the link, the faults (unplugged: the true speed collapses; plugged back: runs)
  { const q = await open('magi2c'), khz = () => q.evaluate(() => { const m = /loop ([0-9.]+) (k?)Hz/.exec(document.getElementById('stat').textContent); return m[1] * (m[2] ? 1 : 1e-3); });
    const ids = () => q.evaluate(() => [...document.querySelectorAll('#model [id^=m_]')].map(x => x.id.slice(2)).join(','));
    await q.click('#ctabs button[data-c="sensor"]'); await q.waitForTimeout(1500);
    const i1 = await ids(), k1 = await khz();
    await q.selectOption('#m_i2c_hz', '1000'); await q.waitForTimeout(5000); const k2 = await khz();
    check(i1 === 'i2c_chip,i2c_hz,sensor_rev,mag_offset,mag_ecc', 'I2C: its own settings in the Sensor tab', i1);
    check(near(k1, 1.85, 0.15) && near(k2, 9.2, 0.8) && /i2c_hz=1e\+?0?6|i2c_hz=1000000/.test(q.url()), 'I2C: loop ~1.9 kHz at 100 kHz, ~9 kHz at 1 MHz, in the link', `${k1} ${k2} ${q.url().split('#')[1]}`);
    await cmd(q, 'MC1'); await cmd(q, 'M5'); await q.waitForTimeout(1000); const v0 = (await vel(q, 1500)).v;
    await q.click('#model button[data-fault="plug"]'); await q.waitForTimeout(1500); const v1 = (await vel(q, 1000)).v;
    await q.click('#model button[data-fault="plug"]'); await q.waitForTimeout(3000); const v2 = (await vel(q, 1500)).v;
    check(near(v0, 5, 0.5) && Math.abs(v1) < 1 && near(v2, 5, 0.5), 'I2C unplugged: the motor stops; plugged back: 5 rad/s again', [v0, v1, v2].map(x => x.toFixed(2)).join(' '));
    await q.selectOption('#ssens', 'maganalog'); await q.waitForTimeout(4000); const i2 = await ids();
    await q.selectOption('#ssens', 'magpwm'); await q.waitForTimeout(4000); const i3 = await ids();
    check(i2 === 'an_bits,an_noise,an_us,sensor_rev,mag_offset,mag_ecc' && i3 === 'mag_pwm_hz,mag_pwm_err,mag_pwm_irq,sensor_rev,mag_offset,mag_ecc', 'analog and PWM: their own settings', `${i2} | ${i3}`);
    await q.context().close(); }

  // 3. a sensor change keeps the control (loop, torque mode, target, enable); a restart keeps firmware settings
  await cmd(p, 'MLU8'); await cmd(p, 'XS30'); await cmd(p, 'M9'); await p.waitForTimeout(1000);
  await p.selectOption('#ssens', 'hall'); await p.waitForTimeout(4000); r = await vel(p, 2000);
  check(r.sens === 'hall' && r.mt === '1' && r.mc === '1' && r.en && near(r.v, 9, 0.7), 'sensor change keeps MT1 MC1 M9 enabled', `${r.sens} MT${r.mt} MC${r.mc} en ${r.en} ${r.v.toFixed(2)}`);
  await cmd(p, 'ME0'); await p.click('#srst'); await p.waitForTimeout(4000); r = await sig(p);
  await p.click('#ctabs button[data-c="gen"]'); await p.waitForTimeout(300);
  const g = await p.evaluate(() => ['MLU', 'XS'].map(c => document.querySelector(`#cgen input[data-c="${c}"]`).value).join(','));
  check(!r.en && g === '8,30', 'Restart keeps the disable and MLU8 XS30', `en ${r.en} ${g}`);

  // 4. overcurrent cut at the set threshold, banner with that value, Re-arm
  await cmd(p, 'ME1'); await cmd(p, 'MT2'); await cmd(p, 'XI1'); await cmd(p, 'MLU6'); await cmd(p, 'M20'); await p.waitForTimeout(1500);
  await cmd(p, 'M-20'); await p.waitForTimeout(2000); r = await sig(p);
  check(!r.en && /> 1 A/.test(r.ban), 'XI1: overcurrent cut, banner "> 1 A"', r.ban);
  await cmd(p, 'XI0'); await p.click('#rearm'); await p.waitForTimeout(2500); r = await sig(p);
  check(r.en && !r.ban, 'Re-arm enables again', `en ${r.en}`);

  // 5. supply OFF: board off; ON: same target, running again
  await cmd(p, 'M5'); await p.waitForTimeout(1500); await p.click('#pon'); await p.waitForTimeout(800);
  const off = await p.evaluate(() => document.getElementById('dB').textContent);
  await p.click('#pon'); await p.waitForTimeout(4000); r = await vel(p, 2000);
  check(/^0\.0/.test(off) && r.en && near(r.v, 5, 0.5), 'supply OFF -> 0 V, ON -> running at the same target', `${off}, ${r.v.toFixed(2)}`);
  await p.context().close();

  // 6. boards and motors: a link of the former F103 sensor opens that board and motor on the hall build; a board
  // change applies its preset (ESC1: firmware supply 12 V, 25 kHz) and keeps the sensor
  p = await open('f103');
  let bm = await p.evaluate(() => [document.getElementById('sboard').value, document.getElementById('smotor').value, document.getElementById('ssens').value, location.hash].join(' '));
  check(/^f103 wheel6427 hall #hall&board=f103&motor=wheel6427/.test(bm), 'link #f103 -> board f103, motor wheel6427, hall', bm);
  await cmd(p, 'MC1'); await cmd(p, 'M5'); r = await vel(p, 3000);
  check(near(r.v, 5, 0.6) && near(parseFloat(r.west), r.v, 0.6), 'f103: firmware and true velocity agree at 5 rad/s', `fw ${r.west} true ${r.v.toFixed(2)}`);
  await p.selectOption('#sboard', 'esc1'); await p.waitForTimeout(5000);
  bm = await p.evaluate(() => location.hash);
  const lg6 = await logText(p);
  check(/board=esc1/.test(bm) && /Vbus measured \[V\]: 1[12]\./.test(lg6), 'board change -> ESC1 preset (12 V), in the link', bm);
  await cmd(p, 'M5'); r = await vel(p, 3000);
  check(r.sens === 'hall' && near(r.v, 5, 0.6), 'ESC1 + hall: M5 -> 5 rad/s', r.v.toFixed(2));
  await p.context().close();
  // ESC1 sensorless in torque mode from standstill (worked on the real board): starts with the loop jitter
  p = await open('sensorless&board=esc1');
  await p.selectOption('#smc', '0'); await cmd(p, 'M1'); r = await vel(p, 3000);
  check(r.sens === 'sensorless' && r.mc === '0' && r.v > 3, 'ESC1 sensorless, torque 1 A from standstill: starts', r.v.toFixed(2));
  // R_ds_on: own value on the ESC1 (shunts), one value with the sense resistance on the R_ds_on boards
  // current read across the MOSFETs (checkbox, Current sense): checked = R_ds_on is the sense resistance (no shunt slider)
  const rdsUi = async q => { await q.click('#ctabs button[data-c=board]'); const a = await q.evaluate(() => !!document.getElementById('m_rds'));
    await q.click('#ctabs button[data-c=cs]'); const b = await q.evaluate(() => [document.getElementById('m_rds_sense').checked, !!document.getElementById('m_shunt')]); return [a, ...b].join(' '); };
  const re1 = await rdsUi(p); await p.context().close();
  p = await open('hall&board=f103'); const re2 = await rdsUi(p);
  await p.click('#m_rds_sense'); await p.waitForTimeout(1500); const re3 = await p.evaluate(() => [!!document.getElementById('m_shunt'), /rds_sense=0/.test(location.hash)].join(' '));
  await p.context().close();
  check(re1 === 'true false true' && re2 === 'true true false' && re3 === 'true true', 'Current sense: ESC1 shunt, F103 read across the MOSFETs (R_ds_on), unchecking shows the shunt', `${re1} | ${re2} | ${re3}`);

  // 6b. a blocking command (SA: alignment, delay() inside) is replayed: the motor is seen to move
  p = await open('hall');
  await cmd(p, 'ME0'); await p.waitForTimeout(3000); await cmd(p, 'SA');  // after the hall velocity timeout: no stale velocity
  let seen = false, wmax = 0;
  for (let i = 0; i < 25; i++) { await p.waitForTimeout(150); const s = await p.evaluate(() => document.getElementById('stat').textContent); r = await sig(p);
    if (/replay/.test(s)) { seen = true; if (r.t_west === r.t_west) wmax = Math.max(wmax, Math.abs(r.t_west)); } }
  check(seen && wmax > 0.1, 'SA: alignment replayed, the motor moves', `replay ${seen}, |w| max ${wmax.toFixed(2)}`);
  await p.waitForTimeout(2000);
  const lg = await logText(p), z = /zero el. angle: ([0-9.]+)/.exec(lg.slice(lg.lastIndexOf('Alignment done')));
  check(z && near(+z[1], 2.0944, 0.01), 'SA at standstill: zero 2.0944', z && z[1]);
  await p.context().close();

  // 6c. custom command sequence: re-centre the current offsets (waits, XO at standstill), control restored
  p = await open('hall&offa=0.05&noise=0');
  await cmd(p, 'MC1'); await cmd(p, 'M5'); await p.waitForTimeout(2000);
  for (const x of await p.$$('#cc button[data-k]')) if ((await x.textContent()).startsWith('Re-centre')) { await x.click(); break; }
  await p.waitForTimeout(5000); r = await vel(p, 2000);
  const xo = /offset error removed \[A\]: a (-?[0-9.]+) b (-?[0-9.]+)/.exec(await logText(p));
  check(xo && near(+xo[1], 0.05, 0.01) && near(+xo[2], 0, 0.01), 'Re-centre offsets: offset a removed at standstill', xo && xo.slice(1).join(' '));
  check(r.mc === '1' && r.mt === '2' && r.en && near(r.v, 5, 0.5), 'Re-centre offsets: control restored (MC1 MT2 M5 enabled)', `MC${r.mc} MT${r.mt} ${r.v.toFixed(2)}`);
  await p.context().close();

  // 6d. library: official SimpleFOC dev only, in XR1, no dead-time fields
  p = await open('hall');
  await p.click('#ctabs button[data-c="gen"]'); await p.waitForTimeout(300);
  const li = await p.evaluate(() => ({slib: !!document.getElementById('slib'), dt: !document.querySelector('#cgen input[data-c="DT"]').hidden}));
  check(!li.slib && !li.dt && /plain SimpleFOC mode: 1/.test(await logText(p)), 'library: SimpleFOC dev only, XR1, dead-time fields hidden', JSON.stringify(li));
  await p.context().close();

  // 7. phone layout: every pane and view without horizontal overflow
  p = await open('hall', true);
  // against the screen width: a too wide element also widens the layout viewport (innerWidth), the browser zooms out
  const ov = () => p.evaluate(() => Math.max(document.documentElement.scrollWidth, innerWidth) - screen.width);
  // a tap that cannot reach its button (covered, off screen) is a failure, not a crash
  const tap = async (sel, what) => { try { await p.tap(sel, {timeout: 5000}); return true; } catch (e) { check(false, `phone: ${what} can be tapped`); return false; } };
  // read-only console in the free space under the motor view; the page fits the screen; a tap opens the console sheet
  const mn = await p.evaluate(() => [document.getElementById('mini').hidden, document.getElementById('minilog').textContent.length, document.documentElement.scrollHeight - innerHeight]);
  // the output scrolls with a visible bar; new lines do not move it while the user reads higher up
  const ms = await p.evaluate(async () => { const m = document.getElementById('minilog'), w = t => new Promise(r => setTimeout(r, t));
    const b = m.nextElementSibling.firstChild.getBoundingClientRect(), bar = b.height >= 28 && b.width >= 6 && b.right <= innerWidth, end = () => m.scrollHeight - m.clientHeight - m.scrollTop < 8, a = end();
    m.scrollTop = 0; await w(200); logLine('test line 1\n'); await w(600); const up = m.scrollTop === 0 && !m.textContent.includes('test line 1');
    m.scrollTop = m.scrollHeight; await w(800); return [m.scrollHeight > m.clientHeight, bar, a, up, end() && m.textContent.includes('test line 1')]; });
  check(ms.every(x => x), 'phone: firmware output scrolls (visible bar), stays in place while scrolled up, follows at the end', ms.join(' '));
  if (await tap('#minicmd', 'bottom console')) { await p.waitForTimeout(300); }
  const mn2 = await p.evaluate(() => [document.getElementById('sheet').hidden, document.activeElement.id]);
  await tap('#sheet .popx', 'console close'); await p.waitForTimeout(200);
  check(!mn[0] && mn[1] > 100 && mn[2] <= 0 && !mn2[0] && mn2[1] === 'cmd', 'phone: firmware output under the motor view, page fits the screen, tap opens the console', `${mn} ${mn2}`);
  // no bottom bar: every setting is in a pop-up or a sheet; console in a sheet (>_), Sensor zero in the sensor sheet
  check(await p.evaluate(() => getComputedStyle(document.getElementById('pnav')).display === 'none' && document.getElementById('ppanes').offsetParent === null), 'phone: no panel bar, no panes');
  for (const g of ['supply', 'board', 'motor', 'sensor']) { if (!await tap(`.gear[data-sheet=${g}]`, `${g} sheet`)) continue; await p.waitForTimeout(300);
    const o = await ov(), x = await p.evaluate(() => [!!document.querySelector('#sheet #szero'), !!document.querySelector('#sheet #cmd')]);
    check(o <= 1 && (g !== 'sensor' || x[0]) && (g !== 'console' || x[1]), `phone: ${g} sheet fits the width` + (g === 'sensor' ? ', has Sensor zero' : g === 'console' ? ', has the command line' : ''), `${o} ${x}`);
    await tap('#sheet .popx', `${g} close`); await p.waitForTimeout(200); }
  if (await tap('#minicmd', 'console')) { await p.fill('#cmd', '?'); await p.press('#cmd', 'Enter'); await p.waitForTimeout(400);
    const t = await p.evaluate(() => document.getElementById('log').textContent.length); await tap('#sheet .popx', 'console close');
    check(t > 200, 'phone: console sheet sends a command', t); }
  if (await tap('#slim', 'Limits')) { await p.waitForTimeout(300);
    const r = await p.evaluate(() => { const b = document.getElementById('lim').getBoundingClientRect(); return [document.getElementById('lim').hidden, b.left, b.right, innerWidth, b.bottom <= innerHeight]; });
    check(!r[0] && r[1] >= 0 && r[2] <= r[3] + 1 && r[4], 'phone: Limits pop-up opens and fits the screen', r.map(x => typeof x === 'number' ? x.toFixed(0) : x).join(' '));
    await tap('#lim .popx', 'Limits close'); }
  if (await tap('.ctl .gear[data-sheet=board]', 'Board settings')) { await p.waitForTimeout(300);
    const r = await p.evaluate(() => { const sh = document.getElementById('sheet'), b = sh.getBoundingClientRect();
      return [sh.hidden, [...document.querySelectorAll('#ctabs button')].map(x => x.dataset.c).join(','), sh.contains(document.getElementById('cfgC')), b.left >= 0 && b.right <= innerWidth + 1]; });
    await tap('#sheet .popx', 'sheet close'); await p.waitForTimeout(200);
    const back = await p.evaluate(() => !document.getElementById('sheet').contains(document.getElementById('cfgC')) && document.getElementById('sheet').hidden);
    const su = await tap('#pset', 'Supply settings') && await p.evaluate(() => [...document.querySelectorAll('#ctabs button')].map(x => x.dataset.c).join(',') + ' ' + [...document.querySelectorAll('#model input[type=range]')].map(x => x.id.slice(2)).join(','));
    if (su) await tap('#sheet .popx', 'Supply close');
    check(su === 'supply vbus,isrc', 'phone: Supply ⚙ opens the supply tab only (no board parameter)', su);
    check(!r[0] && r[1] === 'board,pwm,cs' && r[2] && r[3] && back, 'phone: Board ⚙ opens the board tabs in a sheet that fits, closing puts the card back', `${r} back ${back}`); }
  if (await tap('#stun', 'PID')) { await p.waitForTimeout(300);
    const r = await p.evaluate(() => { const t = document.getElementById('tun'), b = t.getBoundingClientRect(); return [t.hidden, t.querySelectorAll('.pt b').length, b.left >= 0 && b.right <= innerWidth + 1]; });
    check(!r[0] && r[1] === 5 && r[2], 'phone: PID pop-up opens with P, I, Tf then D, Ramp and fits', r.join(' ')); await tap('#tun .popx', 'PID close'); }

  // sensor sheet of the new magnetic sensors: menus, buttons, long names
  for (const h of ['magi2c&motor=nema17h', 'magpwm']) {
    const q = await open(h, true); await q.tap('.gear[data-sheet=sensor]'); await q.waitForTimeout(400);
    const o = await q.evaluate(() => { const w = innerWidth, out = [...document.querySelectorAll('#sheet select, #sheet button, #sheet input')].filter(e => { const b = e.getBoundingClientRect(); return b.width && (b.left < 0 || b.right > w + 1); }).map(e => e.id);
      return [Math.max(document.documentElement.scrollWidth, innerWidth) - screen.width, out.join()]; });
    check(o[0] <= 1 && !o[1], `phone: sensor sheet of ${h} fits the width`, o); await q.context().close();
  }
  for (const v of ['mech', 'vec', 'hb', 'graph']) { if (!await tap(`#views button[data-v=${v}]`, `view ${v}`)) continue; await p.waitForTimeout(300); const o = await ov(); check(o <= 1, `phone: view ${v} fits the width`, o); }
  await p.context().close();

  check(errors.length === 0, 'no page error', errors.slice(0, 3).join(' | '));
  await browser.close(); server.close();
  console.log(`${checks - fails}/${checks} checks passed`);
  process.exit(fails ? 1 : 0);
}
main().catch(e => { console.error(e); process.exit(1); });
