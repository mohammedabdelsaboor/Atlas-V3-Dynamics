// Poses and motions for the viewer, ported line-for-line from the project's own
// scripts so the GUI, the README maths and the robot code all agree.

const TAU = 2 * Math.PI;

// --- Static poses: src/atlas_description/scripts/control_atlas.py (PREDEFINED_POSES)
const CLI_STAND = {
  back_bkx: 0.0, back_bky: 0.0, back_bkz: 0.0, neck_ry: 0.0,
  l_leg_hpz: 0.0, l_leg_hpx: 0.0, l_leg_hpy: -0.2, l_leg_kny: 0.4, l_leg_aky: -0.2, l_leg_akx: 0.0,
  r_leg_hpz: 0.0, r_leg_hpx: 0.0, r_leg_hpy: -0.2, r_leg_kny: 0.4, r_leg_aky: -0.2, r_leg_akx: 0.0,
  l_arm_shy: 0.3, l_arm_shx: -1.3, l_arm_ely: 1.5, l_arm_elx: 0.5, l_arm_wry: 0.0, l_arm_wrx: 0.0,
  r_arm_shy: 0.3, r_arm_shx: 1.3, r_arm_ely: 1.5, r_arm_elx: -0.5, r_arm_wry: 0.0, r_arm_wrx: 0.0,
};

export const POSES = {
  zero: {},
  stand: CLI_STAND,
  crouch: {
    back_bkx: 0.0, back_bky: 0.1, back_bkz: 0.0, neck_ry: 0.1,
    l_leg_hpz: 0.0, l_leg_hpx: 0.0, l_leg_hpy: -0.5, l_leg_kny: 1.0, l_leg_aky: -0.5, l_leg_akx: 0.0,
    r_leg_hpz: 0.0, r_leg_hpx: 0.0, r_leg_hpy: -0.5, r_leg_kny: 1.0, r_leg_aky: -0.5, r_leg_akx: 0.0,
    l_arm_shy: 0.3, l_arm_shx: -1.2, l_arm_ely: 1.5, l_arm_elx: 0.8, l_arm_wry: 0.0, l_arm_wrx: 0.0,
    r_arm_shy: 0.3, r_arm_shx: 1.2, r_arm_ely: 1.5, r_arm_elx: -0.8, r_arm_wry: 0.0, r_arm_wrx: 0.0,
  },
  t_pose: {
    l_arm_shx: -1.57, r_arm_shx: 1.57,
  },
  // The CLI applies 'wave' on top of the current pose; here it goes on top of 'stand'.
  wave: {
    ...CLI_STAND,
    r_arm_shy: -0.8, r_arm_shx: 1.4, r_arm_ely: 0.5, r_arm_elx: -1.5, r_arm_wrx: 0.5,
  },
};

// --- Gait: src/atlas_description/scripts/atlas_walk.py (compute_gait_angles) = README §5
export const GAIT_STAND = {
  back_bkx: 0.0, back_bky: 0.0, back_bkz: 0.0, neck_ry: 0.0,
  l_leg_hpz: 0.0, l_leg_hpx: 0.0, l_leg_hpy: -0.25, l_leg_kny: 0.50, l_leg_aky: -0.25, l_leg_akx: 0.0,
  r_leg_hpz: 0.0, r_leg_hpx: 0.0, r_leg_hpy: -0.25, r_leg_kny: 0.50, r_leg_aky: -0.25, r_leg_akx: 0.0,
  l_arm_shy: 0.3, l_arm_shx: -1.2, l_arm_ely: 1.5, l_arm_elx: 0.5, l_arm_wry: 0.0, l_arm_wrx: 0.0,
  r_arm_shy: 0.3, r_arm_shx: 1.2, r_arm_ely: 1.5, r_arm_elx: -0.5, r_arm_wry: 0.0, r_arm_wrx: 0.0,
};

export const GAIT_DEFAULTS = { T: 1.2, L: 0.10, h: 0.04 };   // atlas_walk.py CLI defaults

/** Joint angles at time t. mode: 'step' (march in place) or 'walk'. */
export function gaitAngles(t, mode, T, L, h) {
  const phase = (((t % T) + T) % T) / T;
  const a = { ...GAIT_STAND };

  // 1. lateral sway (ZMP reasoning), README §5.2
  const sway = 0.025 * Math.sin(TAU * phase);
  a.l_leg_hpx = -sway; a.r_leg_hpx = -sway;
  a.l_leg_akx = sway;  a.r_leg_akx = sway;

  // 2. arm counter-swing, README §5.5
  const arm = 0.35 * Math.sin(TAU * phase);
  a.l_arm_ely = GAIT_STAND.l_arm_ely + arm;
  a.r_arm_ely = GAIT_STAND.r_arm_ely - arm;
  a.l_arm_shy = GAIT_STAND.l_arm_shy - arm * 0.4;
  a.r_arm_shy = GAIT_STAND.r_arm_shy + arm * 0.4;

  // 3. stepping: swing-foot lift (§5.3) + sagittal pitch (§5.4)
  const fwd = mode === 'walk' ? L : 0.0;
  let lLift, rLift, lPitch, rPitch, s;
  if (phase < 0.5) {
    s = phase / 0.5;
    rLift = h * Math.sin(Math.PI * s); lLift = 0.0;
    rPitch = fwd * Math.sin(TAU * s - Math.PI) * 0.5; lPitch = -rPitch * 0.3;
  } else {
    s = (phase - 0.5) / 0.5;
    lLift = h * Math.sin(Math.PI * s); rLift = 0.0;
    lPitch = fwd * Math.sin(TAU * s - Math.PI) * 0.5; rPitch = -lPitch * 0.3;
  }
  a.l_leg_hpy = GAIT_STAND.l_leg_hpy - lPitch - lLift * 1.8;
  a.l_leg_kny = GAIT_STAND.l_leg_kny + lLift * 3.6;
  a.l_leg_aky = GAIT_STAND.l_leg_aky + lPitch - lLift * 1.8;
  a.r_leg_hpy = GAIT_STAND.r_leg_hpy - rPitch - rLift * 1.8;
  a.r_leg_kny = GAIT_STAND.r_leg_kny + rLift * 3.6;
  a.r_leg_aky = GAIT_STAND.r_leg_aky + rPitch - rLift * 1.8;

  return { angles: a, phase, swing: phase < 0.5 ? 'right' : 'left' };
}

// --- Phase 1 posture schedule: control/scripts/phase1_stand_squat.py (targets(t)).
// Only the reference posture is replayed here; the balance controller needs physics.
export const PHASE1_PERIOD = 12.0;

export function phase1Angles(t) {
  t = ((t % PHASE1_PERIOD) + PHASE1_PERIOD) % PHASE1_PERIOD;
  const a = { ...GAIT_STAND };              // make_mjcf.py 'stand' keyframe = same angles
  let stage = 'hold';
  if (t >= 2.0 && t < 8.0) {                // squat down and back up
    const s = 0.5 * (1.0 - Math.cos(TAU * (t - 2.0) / 6.0));
    for (const side of ['l', 'r']) {
      a[`${side}_leg_hpy`] += -0.30 * s;
      a[`${side}_leg_kny`] += 2 * 0.30 * s;
      a[`${side}_leg_aky`] += -0.30 * s;
    }
    stage = 'squat';
  } else if (t >= 8.0) {                    // gentle lateral weight shift
    const r = 0.05 * Math.sin(TAU * (t - 8.0) / 4.0);
    a.l_leg_hpx += r; a.r_leg_hpx += r;
    stage = 'sway';
  }
  return { angles: a, phase: t / PHASE1_PERIOD, stage };
}
