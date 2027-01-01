// What happened, in plain words (French, as the page), from the text of the sketch and from what the simulated motor did.
// Each message: kind ok | bad | note, title, text, and maybe fix {label, ino | command}
const fmt = x => (Math.abs(x) < 10 ? x.toFixed(1) : x.toFixed(0)).replace('.', ',').replace(/^-0,0$/, '0,0');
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
  const e = /sketch\.ino:(\d+):\d+: (?:fatal )?error: (.*)/.exec(err), at = e ? `Ligne ${e[1]}. ` : '', m = e?.[2] || '';
  let x;
  if (x = /'([^']+)' file not found/.exec(m)) return at + `La page ne connaît pas la bibliothèque « ${x[1]} ». Elle n’a que SimpleFOC, Wire et SPI : retire cette partie du programme pour l’essayer ici.`;
  if (x = /undeclared identifier '(\w+)'/.exec(m)) return at + `Le nom « ${x[1]} » n’existe pas : une faute de frappe, une majuscule, ou une ligne qui le définit et qui manque.`;
  if (/unknown type name '(\w+)'/.test(m)) return at + `Le type « ${/'(\w+)'/.exec(m)[1]} » n’existe pas : vérifie son nom et les lignes #include.`;
  if (x = /no member named '(\w+)' in '([\w:]+)'/.exec(m)) return at + `« ${x[1]} » n’existe pas dans ${x[2]}. Le nom a peut-être changé entre deux versions de SimpleFOC.`;
  if (/expected ';'/.test(m)) return at + 'Il manque un point-virgule à la fin d’une ligne.';
  if (/expected '}'|extraneous closing brace/.test(m)) return at + 'Une accolade manque ou est en trop.';
  if (/no matching (constructor|function|member function)/.test(m)) return at + 'Les valeurs entre parenthèses ne correspondent pas à ce que cette fonction attend.';
  if (/is ambiguous/.test(m)) return at + 'Deux fonctions conviennent aux valeurs données. Écris les nombres à virgule avec un f, par exemple 0.01f et 50.0f.';
  if (/undefined symbol: user_setup|undefined symbol: user_loop/.test(err)) return 'Il manque la fonction setup() ou loop().';
  if (x = /undefined symbol: ([^\n]+)/.exec(err)) return `« ${x[1]} » est annoncé mais n’est écrit nulle part, ou n’existe pas dans la page.`;
  return at + 'Le message du compilateur est en dessous.';
};
export function explain({ ino, sk, what = [], wire, fixed = {}, err, r, board, commands = [], motor }) {
  const out = [], say = (kind, title, text, fix) => out.push({ kind, title, text, fix }), name = sk.motors[0]?.name || 'motor';
  if (!r) { say('bad', 'Le programme ne compile pas', compileHelp(err || '')); return out; }
  for (const x of what) say('note', 'Pas simulé', `La page ne sait pas encore simuler ${x}. Le résultat ne vaut pas pour cette partie.`);
  const log = r.serial, has = (f, o) => sk.call(f, o), d = sk.drivers[0], s = sk.sensors[0], m = measure(r), esp = board === 'esp32';
  const angle = /MotionControlType\s*::\s*angle|ControlType\s*::\s*angle/.test(sk.code), openloop = /(velocity|angle)_openloop/.test(sk.code), pins = ['pin_a', 'pin_b', 'pin_c'], turns = m.travel > .3 && (Math.abs(m.speed) > .2 || m.fast > 1);
  const noPwm = m.swing.every(x => x < .01);
  if (r.crash) { say('bad', 'Le programme s’est arrêté', 'Il a fait une opération impossible, comme lire en dehors d’un tableau ou appeler un objet qui n’existe pas.'); return out; }
  if (r.exit === 3 || r.setup < 0) say('bad', 'setup() ne se termine pas', 'Le programme attend encore après 20 secondes. Cherche une boucle while qui attend quelque chose, comme un message ou une initialisation réussie.');
  if (r.exit === 4) say('bad', 'Le programme est bloqué', 'Une boucle tourne sans jamais laisser passer le temps.');
  // the start
  if (!sk.motors.length) say('bad', 'Aucun moteur dans le programme', 'Je ne trouve pas de BLDCMotor.');
  if (/driver not init/i.test(log) || d && sk.motors.length && !has('init', d.name)) {
    const line = d && !has('init', d.name) ? insert(ino, new RegExp(`(?=[ \\t]*${name}\\s*\\.\\s*linkDriver\\s*\\()`), `  ${d.name}.init();\n`) : null;
    say('bad', 'Le pilote n’est pas initialisé', d && !has('init', d.name) ? `${d.name}.init() n’est jamais appelé. Il doit venir avant ${name}.init().` : `Le moteur a refusé de démarrer parce que le pilote n’était pas prêt. Vérifie que driver.init() vient avant ${name}.init() et que ses broches sont permises.`, line && { label: 'Ajouter la ligne et rejouer', ino: line });
  } else if (d && sk.motors.length && !has('linkDriver')) say('bad', 'Le pilote n’est pas relié au moteur', `Il manque ${name}.linkDriver(&${d.name}).`);
  else if (sk.motors.length && !has('init', name)) say('bad', 'Le moteur n’est pas initialisé', `${name}.init() n’est jamais appelé.`);
  const bad = esp ? pins.map((k, i) => d?.args[i]).filter(p => p >= 34 && p <= 39) : [];
  if (bad.length) say('bad', 'Ces broches ne peuvent rien commander', `Sur un ESP32, les broches 34 à 39 lisent seulement. Le programme met une PWM sur ${[...new Set(bad)].join(', ')} : choisis d’autres broches.`);
  // what is missing in loop()
  const noLoop = sk.motors.length && !has('loopFOC');
  if (noLoop) say('bad', 'motor.loopFOC() n’est jamais appelé'.replace('motor', name), openloop ? 'Depuis SimpleFOC 2.4.0, il le faut aussi en boucle ouverte. Sans lui, aucune tension n’arrive au moteur et aucun message ne le dit.' : 'C’est lui qui calcule et applique les tensions. Sans lui, le moteur ne reçoit rien.', (x => x && { label: 'Ajouter la ligne et rejouer', ino: x })(insert(ino, LOOP, `\n  ${name}.loopFOC();`)));
  if (sk.motors.length && !has('move')) say('bad', `${name}.move() n’est jamais appelé`, 'C’est lui qui donne la consigne au moteur.', (x => x && { label: 'Ajouter la ligne et rejouer', ino: x })(insert(ino, LOOP, `\n  ${name}.move();`)));
  if (sk.motors.length && !openloop && !has('initFOC')) say('bad', `${name}.initFOC() n’est jamais appelé`, 'Sans cet appel, le programme ne sait pas comment le capteur est placé par rapport au moteur.');
  if (!openloop && s && !has('linkSensor')) say('bad', 'Le capteur n’est pas relié au moteur', `Il manque ${name}.linkSensor(&${s.name}).`);
  if (!openloop && s && !has('init', s.name)) say('bad', 'Le capteur n’est pas initialisé', `${s.name}.init() n’est jamais appelé.`);
  if (!openloop && !s && sk.motors.length && !/GenericSensor|Sensor\s*\*/.test(sk.code)) say('bad', 'Ce mode a besoin d’un capteur', 'Le programme demande un asservissement (couple, vitesse ou angle) sans capteur de position. Pour tourner sans capteur, choisis MotionControlType::velocity_openloop.');
  // pins: the program against the wires
  const wrong = pins.filter((k, i) => k in fixed && d && Number.isFinite(d.args[i]) && +fixed[k] !== d.args[i]), L = { pin_a: 'A', pin_b: 'B', pin_c: 'C' };
  if (wrong.length) say('bad', 'Les broches PWM ne sont pas celles du câblage', wrong.map(k => `phase ${L[k]} : ${d.args[pins.indexOf(k)]} dans le programme, ${fixed[k]} sur la carte`).join(' ; ') + '.');
  const en = d?.args[3];
  if ('pin_en' in fixed && d && !m.wasEnabled && en !== +fixed.pin_en) say('bad', 'L’étage de puissance n’est pas activé', Number.isFinite(en) ? `Le programme active la broche ${en}, la carte attend la ${fixed.pin_en}. La PWM sort, mais le moteur ne reçoit rien.` : `Le programme ne donne pas de broche d’activation, la carte attend la ${fixed.pin_en}.`);
  // alignment with the sensor
  if (/Failed to notice movement/i.test(log)) { const i2c = s?.type === 'MagneticSensorI2C', sda = 'pin_sda' in fixed;
    say('bad', 'Le capteur n’a pas vu le moteur bouger', m.setupTravel > .05 ? 'Le moteur a bougé pendant l’alignement, mais la lecture du capteur n’a pas changé. ' + (i2c ? sda ? `Le capteur est branché sur les broches ${fixed.pin_sda} (SDA) et ${fixed.pin_scl} (SCL) : il faut Wire.begin(${fixed.pin_sda}, ${fixed.pin_scl}) avant ${s.name}.init().` : 'Vérifie les broches SDA et SCL, l’adresse et Wire.begin().' : 'Vérifie ses broches et son type.') : 'Le moteur n’a pas bougé pendant l’alignement : vérifie les broches PWM, la broche d’activation et voltage_sensor_align.'); }
  else if (/PP check: fail/i.test(log)) say('bad', 'Le nombre de paires de pôles semble faux', `Le programme dit ${sk.motors[0]?.args[0]}. Le moteur en a ${wire.pp ?? motor.pp}.`);
  else if (/Init FOC fail|Align error/i.test(log)) say('bad', 'L’alignement a échoué', 'Le moteur reste arrêté tant que initFOC() échoue. Lis les messages en dessous.');
  else if (fixed.pp && sk.motors[0]?.args[0] > 0 && +fixed.pp !== sk.motors[0].args[0]) say('bad', 'Le nombre de paires de pôles est différent', `Le programme dit ${sk.motors[0].args[0]}, le moteur en a ${fixed.pp}.`);
  // the movement
  const found = out.some(x => x.kind === 'bad'), target = commands.length || /\btarget\w*\s*=\s*-?\s*(?!0*\.?0*f?\s*;)[\d.]/.test(sk.code), vl = /\.\s*voltage_limit\s*=\s*([\d.]+)/.exec(sk.code.replace(new RegExp(`\\b${d?.name}\\s*\\.\\s*voltage_limit[^;]*;`, 'g'), ''));
  if (!turns && !found) {
    if (!m.enabled) say('bad', 'L’étage de puissance est coupé', 'La PWM sort peut-être, mais la sortie est désactivée à la fin de l’essai. Cherche un appel à disable().');
    else if (noPwm && /commander|command|Commander/.test(sk.code) && !commands.length) { const c = /\.\s*add\s*\(\s*'(\w)'/.exec(sk.code)?.[1] || 'T'; say('note', 'Le moteur attend une consigne', `Le programme démarre avec une consigne nulle et attend une commande série, comme ${c}5.`, { label: `Envoyer ${c}5 et rejouer`, command: `0.5 ${c}5` }); }
    else if (noPwm) say('bad', 'La tension ne change pas', target ? 'La PWM reste fixe. Vérifie la consigne donnée à move() et les limites.' : 'La consigne semble nulle : donne une valeur à move().');
    else if (openloop) say('bad', 'Le moteur ne suit pas', `La tension tourne, mais le moteur décroche${vl ? ` avec voltage_limit = ${vl[1]} V` : ''}. Essaie une consigne plus lente, ou une limite de tension un peu plus haute en surveillant le courant.`);
    else say('note', 'Le moteur ne bouge presque pas', 'Le programme le commande, mais il reste en place. Vérifie la consigne, les limites et les réglages.');
  }
  if (turns) {
    const shaky = m.ripple > Math.max(3, Math.abs(m.speed) * .5) && !angle;
    if (shaky) say('bad', 'Le moteur bouge mais vibre', `Sa vitesse varie de ${fmt(m.ripple)} rad/s autour de ${fmt(m.speed)}. ` + (openloop ? 'En boucle ouverte, c’est le signe qu’il décroche : va moins vite ou accélère plus doucement.' : 'Les réglages PID_velocity et LPF_velocity ne vont sans doute pas avec ce moteur.'));
    else if (found) say('note', 'Le moteur a quand même bougé', `Vitesse à la fin : ${fmt(m.speed)} rad/s.`);
    else say('ok', angle ? 'Le moteur bouge' : `Le moteur tourne à ${fmt(m.speed)} rad/s`, !angle ? `${fmt(m.speed * 60 / 2 / Math.PI)} tours par minute. Courant le plus fort : ${fmt(m.peak)} A.` : `Il a bougé de ${fmt(m.travel)} rad. Courant le plus fort : ${fmt(m.peak)} A.`);
  }
  if (m.peak > motor.imax) say('bad', 'Le courant est trop fort', `${fmt(m.peak)} A au maximum. Ce type de moteur chauffe au-delà de ${motor.imax} A environ : baisse voltage_limit${/foc_current/.test(sk.code) ? ' ou current_limit' : ''}.`);
  if (!has('useMonitoring') && !/SimpleFOCDebug\s*::\s*enable/.test(sk.code)) say('note', 'SimpleFOC ne peut pas dire ce qui ne va pas', `Ajoute ${name}.useMonitoring(Serial) après Serial.begin() : la bibliothèque écrira ses erreurs.`);
  return out.sort((a, b) => 'bad ok note'.indexOf(a.kind) - 'bad ok note'.indexOf(b.kind));
}
