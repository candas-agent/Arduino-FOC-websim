// the motors of the simulator (tests/motors.yaml), without their pole pairs: those of the sketch unless the person writes others
export const MOTORS = {
  gimbal: { name: 'Nacelle 2804, 12 V', en: 'Gimbal 2804, 12 V', vbus: 12, pp: 7, imax: 2, R: 5, L: 2e-3, kv: 100, J: 2e-5, tc: .002, B: 1e-5 },
  disc: { name: 'Nacelle avec un disque, 12 V', en: 'Gimbal with a disc, 12 V', vbus: 12, pp: 11, imax: 2, R: 5, L: 2e-3, kv: 100, J: 1e-4, tc: .002, B: 1e-5 },
  drone: { name: 'Drone 2306, 16 V', en: 'Drone 2306, 16 V', vbus: 16, pp: 7, imax: 20, R: .06, L: 15e-6, kv: 1700, J: 1e-5, tc: 2e-4, B: 1e-7 },
  hub: { name: 'Roue d’hoverboard, 26 V', en: 'Hoverboard wheel, 26 V', vbus: 26, pp: 15, imax: 15, R: .155, L: .4e-3, kv: 17.17, J: 5.8e-3, tc: .17, B: 3e-3 },
};
export const motorCfg = k => { const { name, en, imax, ...m } = MOTORS[k]; return m; };
