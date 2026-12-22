// Atlas v3 interactive kinematics viewer.
// Loads the project's own URDF + STL meshes, builds the kinematic tree in three.js,
// and lets you pose, animate and inspect the robot in the browser.

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { toCreasedNormals } from 'three/addons/utils/BufferGeometryUtils.js';
import { POSES, GAIT_DEFAULTS, gaitAngles, phase1Angles, PHASE1_PERIOD } from './motions.js';

const $ = (sel) => document.querySelector(sel);
const params = new URLSearchParams(location.search);
const DEG = 180 / Math.PI;
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const ease = (k) => (k < 0.5 ? 4 * k * k * k : 1 - Math.pow(-2 * k + 2, 3) / 2);

// Where the robot description lives: the GitHub Pages bundle first, then a repo checkout.
const LAYOUTS = [
  { urdf: './atlas_v3.urdf', meshes: './meshes/' },
  { urdf: '../src/atlas_description/urdf/atlas_v3.urdf', meshes: '../src/atlas_description/meshes_v3/' },
];

// UI order of the 28 actuated joints, proximal to distal.
const GROUPS = [
  { title: 'Torso & neck', joints: ['back_bkz', 'back_bky', 'back_bkx', 'neck_ry'] },
  { title: 'Left arm', joints: ['l_arm_shy', 'l_arm_shx', 'l_arm_ely', 'l_arm_elx', 'l_arm_wry', 'l_arm_wrx'] },
  { title: 'Right arm', joints: ['r_arm_shy', 'r_arm_shx', 'r_arm_ely', 'r_arm_elx', 'r_arm_wry', 'r_arm_wrx'] },
  { title: 'Left leg', joints: ['l_leg_hpz', 'l_leg_hpx', 'l_leg_hpy', 'l_leg_kny', 'l_leg_aky', 'l_leg_akx'] },
  { title: 'Right leg', joints: ['r_leg_hpz', 'r_leg_hpx', 'r_leg_hpy', 'r_leg_kny', 'r_leg_aky', 'r_leg_akx'] },
];
const PART = { bk: 'back', hp: 'hip', kn: 'knee', ak: 'ankle', sh: 'shoulder', el: 'elbow', wr: 'wrist' };
const AXIS = { x: 'roll', y: 'pitch', z: 'yaw' };
const friendly = (name) => {
  const suffix = name.split('_').pop();
  const part = name === 'neck_ry' ? 'neck' : (PART[suffix.slice(0, -1)] ?? suffix);
  return `${part} ${AXIS[suffix.slice(-1)] ?? ''}`;
};

// [key in POSES, chip label]. control_atlas.py calls the arms-down posture "t_pose";
// the true arms-out T shape is the zero configuration.
const POSE_CHIPS = [['zero', 'Zero (arms out)'], ['stand', 'Stand'], ['crouch', 'Crouch'], ['t_pose', 'Arms down'], ['wave', 'Wave']];
const MOTION_CHIPS = [['walk', 'Walk'], ['step', 'Step in place'], ['phase1', 'Phase 1 squat']];
// Recorded runs from experiments/ (viewer/replays/<key>.json): base pose + joint angles.
const REPLAY_CHIPS = [['jump', 'Jump'], ['push', 'Push recovery'], ['walk_mujoco', 'Walk (MuJoCo)'], ['walk_plan', 'Walking plan']];
const REPLAY_HOLD = 1.0;     // s the last frame is held before the run loops
const REPLAY_NOTE = 'Pelvis pose and joint angles recorded by the experiment scripts, played back as recorded.';

const COLORS = { ok: 0x39d98a, bad: 0xff6b6b, accent: 0xffb020 };
const PALETTE = {
  frame: { color: 0x8a939f, metalness: 0.55, roughness: 0.38 },   // pelvis, torso
  limb: { color: 0x40464f, metalness: 0.45, roughness: 0.42 },    // thighs, shins, arms
  joint: { color: 0x262a31, metalness: 0.35, roughness: 0.5 },    // hip/ankle housings
  end: { color: 0x17191d, metalness: 0.1, roughness: 0.78 },      // feet, hands
  head: { color: 0x59616c, metalness: 0.3, roughness: 0.34 },
};
const paletteFor = (link) => (
  /foot|hand/.test(link) ? 'end'
    : /head/.test(link) ? 'head'
      : /pelvis|torso/.test(link) ? 'frame'
        : /uleg|lleg|uarm|larm|farm|scap|clav/.test(link) ? 'limb' : 'joint');

// ---------------------------------------------------------------- capture hooks
// Dev-only: used to render the README images. Inert unless ?capture= is set.
const CAPTURE = params.get('capture');
const devPost = (path, body) => fetch(path, { method: 'POST', body }).catch(() => {});
if (CAPTURE) {
  addEventListener('error', (e) => devPost('/__log__', `error: ${e.message} @ ${e.filename}:${e.lineno}`));
  addEventListener('unhandledrejection', (e) => devPost('/__log__', `rejection: ${e.reason?.stack ?? e.reason}`));
  if (CAPTURE === 'shot' || CAPTURE === 'frames') {   // hold the load event until capture is done
    const hold = document.createElement('img');
    hold.src = `/__wait__?${Date.now()}`;
    hold.style.display = 'none';
    document.body.append(hold);
  }
}

// ---------------------------------------------------------------- renderer & scene
const canvas = $('#scene');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: !!CAPTURE });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.05;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;

const BG = 0x0d0f13;
const scene = new THREE.Scene();
scene.background = new THREE.Color(BG);
scene.fog = new THREE.Fog(BG, 7, 20);
const pmrem = new THREE.PMREMGenerator(renderer);
scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
scene.environmentIntensity = 0.55;

const camera = new THREE.PerspectiveCamera(36, 1, 0.05, 60);
const controls = new OrbitControls(camera, canvas);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.minDistance = 0.7;
controls.maxDistance = 9;
controls.maxPolarAngle = Math.PI * 0.495;
controls.autoRotateSpeed = 0.9;
const VIEW = { az: 32, el: 12, dist: 3.9, target: new THREE.Vector3(0, 0.88, 0) };

scene.add(new THREE.HemisphereLight(0xdde6ff, 0x1a1d24, 0.75));
const key = new THREE.DirectionalLight(0xffffff, 2.5);
key.position.set(3.2, 6, 2.6);
key.castShadow = true;
key.shadow.mapSize.set(2048, 2048);
Object.assign(key.shadow.camera, { left: -2.4, right: 2.4, top: 2.4, bottom: -2.4, near: 1, far: 15 });
key.shadow.bias = -0.0004;
key.shadow.normalBias = 0.02;
scene.add(key);
const rim = new THREE.DirectionalLight(0xa9c8ff, 1.2);
rim.position.set(-4, 3.2, -3);
scene.add(rim);

const ground = new THREE.Mesh(
  new THREE.CircleGeometry(30, 96),
  new THREE.MeshStandardMaterial({ color: 0x14171c, roughness: 0.96, metalness: 0 }));
ground.rotation.x = -Math.PI / 2;
ground.receiveShadow = true;
scene.add(ground);
const grid = new THREE.GridHelper(24, 50, 0x3b4251, 0x222731);
grid.material.transparent = true;
grid.material.opacity = 0.6;
grid.position.y = 0.0006;
scene.add(grid);

// URDF is Z-up; three.js is Y-up. Everything robot-related lives under `world`.
const world = new THREE.Group();
world.rotation.x = -Math.PI / 2;
scene.add(world);

// ---------------------------------------------------------------- overlays: CoM + support polygon
const overlay = new THREE.Group();
scene.add(overlay);
const MAXP = 16;
const hullLine = new THREE.LineLoop(
  new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAXP * 3), 3)),
  new THREE.LineBasicMaterial({ color: COLORS.ok, transparent: true, opacity: 0.95 }));
const hullFill = new THREE.Mesh(
  new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAXP * 9), 3)),
  new THREE.MeshBasicMaterial({ color: COLORS.ok, transparent: true, opacity: 0.14, side: THREE.DoubleSide, depthWrite: false }));
const comBall = new THREE.Mesh(
  new THREE.SphereGeometry(0.032, 24, 16),
  new THREE.MeshBasicMaterial({ color: COLORS.accent, depthTest: false, transparent: true }));
comBall.renderOrder = 20;
const comLine = new THREE.Line(
  new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(new Float32Array(6), 3)),
  new THREE.LineDashedMaterial({ color: COLORS.accent, dashSize: 0.035, gapSize: 0.025, depthTest: false, transparent: true, opacity: 0.85 }));
comLine.renderOrder = 19;
const comMark = new THREE.Mesh(
  new THREE.RingGeometry(0.022, 0.04, 40),
  new THREE.MeshBasicMaterial({ color: COLORS.ok, side: THREE.DoubleSide, transparent: true, depthWrite: false }));
comMark.rotation.x = -Math.PI / 2;
for (const o of [hullLine, hullFill, comMark]) o.position.y = 0.003;
overlay.add(hullFill, hullLine, comLine, comBall, comMark);

// ---------------------------------------------------------------- URDF
function parseURDF(xml) {
  const doc = new DOMParser().parseFromString(xml, 'application/xml');
  if (doc.querySelector('parsererror')) throw new Error('URDF is not valid XML');
  const robot = doc.documentElement;
  const kids = (el, tag) => [...(el?.children ?? [])].filter((c) => c.tagName === tag);
  const kid = (el, tag) => kids(el, tag)[0] ?? null;
  const vec = (el, attr, def) => (el?.getAttribute(attr) ?? def).trim().split(/\s+/).map(Number);

  const links = new Map();
  for (const l of kids(robot, 'link')) {
    const visuals = kids(l, 'visual').map((v) => {
      const o = kid(v, 'origin');
      const shape = kid(v, 'geometry')?.firstElementChild;
      return shape && {
        xyz: vec(o, 'xyz', '0 0 0'), rpy: vec(o, 'rpy', '0 0 0'), type: shape.tagName,
        file: shape.getAttribute('filename'), scale: vec(shape, 'scale', '1 1 1'),
      };
    }).filter(Boolean);
    const ie = kid(l, 'inertial');
    const inertial = ie && {
      mass: Number(kid(ie, 'mass')?.getAttribute('value') ?? 0),
      xyz: vec(kid(ie, 'origin'), 'xyz', '0 0 0'),
    };
    links.set(l.getAttribute('name'), { visuals, inertial });
  }
  const joints = kids(robot, 'joint').map((j) => {
    const lim = kid(j, 'limit');
    return {
      name: j.getAttribute('name'), type: j.getAttribute('type'),
      parent: kid(j, 'parent').getAttribute('link'), child: kid(j, 'child').getAttribute('link'),
      xyz: vec(kid(j, 'origin'), 'xyz', '0 0 0'), rpy: vec(kid(j, 'origin'), 'rpy', '0 0 0'),
      axis: vec(kid(j, 'axis'), 'xyz', '1 0 0'),
      lower: Number(lim?.getAttribute('lower') ?? -Math.PI), upper: Number(lim?.getAttribute('upper') ?? Math.PI),
    };
  });
  return { name: robot.getAttribute('name'), links, joints };
}

function buildTree(urdf) {
  const linkGroups = new Map();
  for (const name of urdf.links.keys()) {
    const g = new THREE.Group();
    g.name = name;
    linkGroups.set(name, g);
  }
  const joints = new Map();
  const parentJoint = new Map();
  for (const J of urdf.joints) {
    const origin = new THREE.Group();          // fixed joint frame (URDF <origin>, rpy = Rz·Ry·Rx)
    origin.position.fromArray(J.xyz);
    origin.quaternion.setFromEuler(new THREE.Euler(J.rpy[0], J.rpy[1], J.rpy[2], 'ZYX'));
    const motion = new THREE.Group();          // rotates about the joint axis
    origin.add(motion);
    motion.add(linkGroups.get(J.child));
    linkGroups.get(J.parent).add(origin);
    const rec = { ...J, origin, motion, axisV: new THREE.Vector3().fromArray(J.axis).normalize(), angle: 0 };
    joints.set(J.name, rec);
    parentJoint.set(J.child, rec);
  }
  const rootName = [...urdf.links.keys()].find((n) => !parentJoint.has(n));
  return { root: linkGroups.get(rootName), rootName, linkGroups, joints, parentJoint };
}

async function loadRobot(onProgress) {
  let found = null;
  for (const L of LAYOUTS) {
    try {
      const r = await fetch(L.urdf);
      if (r.ok) { found = { xml: await r.text(), meshBase: L.meshes }; break; }
    } catch { /* try the next layout */ }
  }
  if (!found) throw new Error(`Could not load atlas_v3.urdf (tried ${LAYOUTS.map((l) => l.urdf).join(', ')})`);

  const urdf = parseURDF(found.xml);
  const tree = buildTree(urdf);
  const loader = new STLLoader();
  const cache = new Map();
  const meshes = [];
  const visuals = [...urdf.links].flatMap(([link, L]) => L.visuals.filter((v) => v.type === 'mesh').map((v) => ({ link, v })));
  let done = 0;
  await Promise.all(visuals.map(async ({ link, v }) => {
    const url = found.meshBase + v.file.split('/').pop().replace(/\.[^.]+$/, '') + '.stl';
    if (!cache.has(url)) {
      cache.set(url, loader.loadAsync(url).then((g) => {
        const geo = toCreasedNormals(g, THREE.MathUtils.degToRad(32));
        geo.computeBoundingBox();
        geo.computeBoundingSphere();
        return geo;
      }));
    }
    const geo = await cache.get(url);
    const mat = new THREE.MeshStandardMaterial({ ...PALETTE[paletteFor(link)], emissive: 0x000000 });
    const mesh = new THREE.Mesh(geo, mat);
    mesh.position.fromArray(v.xyz);
    mesh.quaternion.setFromEuler(new THREE.Euler(v.rpy[0], v.rpy[1], v.rpy[2], 'ZYX'));
    mesh.scale.fromArray(v.scale);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    mesh.userData.link = link;
    tree.linkGroups.get(link).add(mesh);
    meshes.push(mesh);
    onProgress(++done, visuals.length);
  }));
  return { urdf, ...tree, meshes };
}

// ---------------------------------------------------------------- state
const state = {
  mode: 'manual',            // 'manual' | 'walk' | 'step' | 'phase1'
  paused: false,
  t: 0,
  speed: 1,
  gait: { ...GAIT_DEFAULTS },
  harness: false,
  harnessY: 0,
  mirror: false,
  activePose: null,
  info: null,                // last motion sample (phase, swing, stage)
  replay: null,              // loaded replay while mode === 'replay'
};
const replayCache = new Map();
const follow = { x: 0 };     // camera shift along x applied by a following replay
let robot = null;
let JOINT_ORDER = [];
let tween = null;            // pose-to-pose transition
let blend = null;            // manual-to-motion transition
const feet = [];
const inertials = [];
let totalMass = 0;
const home = { left: new THREE.Vector3(), right: new THREE.Vector3(), both: new THREE.Vector3() };
const com = new THREE.Vector3();
const _v = new THREE.Vector3();
const _box = new THREE.Box3();
const meshesByLink = new Map();
const axesHelpers = [];

// ---------------------------------------------------------------- joints
function setJoint(name, q) {
  const J = robot.joints.get(name);
  if (!J) return;
  J.angle = clamp(q, J.lower, J.upper);
  J.motion.quaternion.setFromAxisAngle(J.axisV, J.angle);
}
const currentPose = () => Object.fromEntries(JOINT_ORDER.map((n) => [n, robot.joints.get(n).angle]));
const applyPose = (pose) => { for (const n of JOINT_ORDER) setJoint(n, pose[n] ?? 0); };
const lerpPose = (a, b, k) => Object.fromEntries(JOINT_ORDER.map((n) => [n, (a[n] ?? 0) + ((b[n] ?? 0) - (a[n] ?? 0)) * k]));
function mirrorOf(name) {
  const m = /^([lr])_(.*)$/.exec(name);
  if (!m) return null;
  return { name: `${m[1] === 'l' ? 'r' : 'l'}_${m[2]}`, sign: /[xz]$/.test(name) ? -1 : 1 };
}
function userSetJoint(name, q) {
  stopMotion();
  tween = null;
  state.activePose = null;
  setJoint(name, q);
  if (state.mirror) {
    const m = mirrorOf(name);
    if (m) setJoint(m.name, m.sign * robot.joints.get(name).angle);
  }
  refreshChips();
}
function goToPose(key) {
  stopMotion();
  tween = { from: currentPose(), to: { ...POSES[key] }, t: 0, dur: 0.6 };
  state.activePose = key;
  refreshChips();
}

// ---------------------------------------------------------------- motions
function startMotion(mode) {
  if (state.mode === mode) return;
  leaveReplay();
  blend = { from: currentPose(), t: 0, dur: 0.5 };
  tween = null;
  state.mode = mode;
  state.t = 0;
  state.paused = false;
  state.activePose = null;
  refreshChips();
}
function stopMotion() {
  if (state.mode === 'manual') return;
  leaveReplay();
  state.mode = 'manual';
  state.info = null;
  blend = null;
  refreshChips();
}
function motionSample(t) {
  return state.mode === 'phase1' ? phase1Angles(t) : gaitAngles(t, state.mode, state.gait.T, state.gait.L, state.gait.h);
}
function anchorMode() {
  if (state.mode === 'walk' || state.mode === 'step') return state.info?.swing === 'right' ? 'left' : 'right';
  if (state.mode === 'phase1') return 'both';
  return null;
}


// ---------------------------------------------------------------- recorded runs
async function loadReplay(key) {
  if (replayCache.has(key)) return replayCache.get(key);
  const r = await fetch(`./replays/${key}.json`);
  if (!r.ok) throw new Error(`replays/${key}.json: HTTP ${r.status}`);
  const data = await r.json();
  data.key = key;
  data.jointIdx = data.joints.map((n) => (robot.joints.has(n) ? n : null));
  replayCache.set(key, data);
  return data;
}

async function startReplay(key) {
  if (state.mode === 'replay' && state.replay?.key === key) return;
  let data;
  try {
    if (!replayCache.has(key) && !CAPTURE) toast('Loading recorded run');
    data = await loadReplay(key);
  } catch (err) {
    toast(`Could not load the recorded run (${err.message})`);
    return;
  }
  leaveReplay();
  tween = null;
  blend = null;
  state.mode = 'replay';
  state.replay = data;
  state.t = 0;
  state.paused = false;
  state.activePose = null;
  // rest the feet on the floor in the first frame (both feet are down there) and
  // keep that height for the whole run, so flight phases show
  world.position.set(0, 0, 0);
  applyReplayFrame(data, 0);
  world.updateMatrixWorld(true);
  let minY = Infinity;
  for (const f of feet) minY = Math.min(minY, _box.setFromObject(f, true).min.y);
  data.ground = -minY;
  buildFootprints(data);
  $('#replay-note').textContent = data.source;
  refreshChips();
}

function leaveReplay() {
  if (state.mode !== 'replay') return;
  state.replay = null;
  robot.root.position.set(0, 0, 0);
  robot.root.quaternion.identity();
  footprints.clear();
  pushArrow.visible = false;
  $('#replay-note').textContent = REPLAY_NOTE;
}

const _qa = new THREE.Quaternion();
const _qb = new THREE.Quaternion();
function applyReplayFrame(data, t) {
  const F = data.frames;
  const f = clamp(t * data.rate_hz, 0, F.length - 1);
  const i = Math.min(Math.floor(f), Math.max(0, F.length - 2));
  const a = F.length > 1 ? f - i : 0;
  const A = F[i], B = F[Math.min(i + 1, F.length - 1)];
  const mix = (k) => A[k] + (B[k] - A[k]) * a;
  robot.root.position.set(mix(0), mix(1), mix(2));
  _qa.set(A[4], A[5], A[6], A[3]);
  _qb.set(B[4], B[5], B[6], B[3]);
  robot.root.quaternion.slerpQuaternions(_qa, _qb, a);
  data.jointIdx.forEach((n, k) => { if (n) setJoint(n, mix(7 + k)); });
}

// time shown for the loop clock t: the run, then the last frame held briefly
function replayTime(data, t) {
  const span = data.duration_s + REPLAY_HOLD;
  return Math.min(((t % span) + span) % span, data.duration_s);
}

function replayPhase(data, t) {
  return data.phases.find((p) => t >= p.t0 && t < p.t1)?.label ?? data.phases.at(-1)?.label ?? '';
}

// footprints of a planned walk, drawn on the floor
const footprints = new THREE.Group();
scene.add(footprints);
const footMat = new THREE.MeshBasicMaterial({ color: 0x8d95a3, transparent: true, opacity: 0.22, depthWrite: false });
function buildFootprints(data) {
  footprints.clear();
  if (!data.footprints?.length || !data.sole_size) return;
  const geo = new THREE.PlaneGeometry(data.sole_size[0], data.sole_size[1]);
  for (const [x, y] of data.footprints) {
    const m = new THREE.Mesh(geo, footMat);
    m.rotation.x = -Math.PI / 2;
    m.position.set(x, 0.002, -y);       // URDF (x, y) on the floor -> three (x, -z)
    footprints.add(m);
  }
}

// push arrow: drawn at the CoM for a while after each recorded push
const PUSH_SHOW = 0.35;
const pushArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0.48, COLORS.bad, 0.11, 0.07);
for (const part of [pushArrow.line, pushArrow.cone]) { part.material.depthTest = false; part.renderOrder = 21; }
pushArrow.visible = false;
scene.add(pushArrow);
function updatePushArrow(data, t) {
  const p = data.pushes?.find((q) => t >= q.t && t < q.t + PUSH_SHOW);
  pushArrow.visible = !!p;
  if (!p) return;
  const dir = new THREE.Vector3(p.direction[0], p.direction[2], -p.direction[1]).normalize();
  pushArrow.setDirection(dir);
  pushArrow.position.copy(com).addScaledVector(dir, -0.6);
}

function updateFollow(dt) {
  let target = 0;
  if (state.mode === 'replay' && state.replay.follow) target = robot.root.getWorldPosition(_v).x;
  const dx = (target - follow.x) * (1 - Math.exp(-dt * 4));
  follow.x += dx;
  camera.position.x += dx;
  controls.target.x += dx;
}

// ---------------------------------------------------------------- kinematics, CoM, support
function soleCenter(foot, out) { return out.copy(foot.userData.soleCenter).applyMatrix4(foot.matrixWorld); }

function anchorFeet(mode) {
  // Keep the stance foot (or both feet) planted where it stands in the nominal pose.
  const target = home[mode];
  if (mode === 'both') {
    soleCenter(feet[0], _v);
    const c = soleCenter(feet[1], new THREE.Vector3()).add(_v).multiplyScalar(0.5);
    world.position.x += target.x - c.x;
    world.position.z += target.z - c.z;
  } else {
    const c = soleCenter(feet[mode === 'left' ? 0 : 1], _v);
    world.position.x += target.x - c.x;
    world.position.z += target.z - c.z;
  }
}

function groundFeet() {
  let minY = Infinity;
  for (const f of feet) minY = Math.min(minY, _box.setFromObject(f, true).min.y);
  world.position.y -= minY;
}

function computeCoM(out) {
  out.set(0, 0, 0);
  for (const I of inertials) out.addScaledVector(_v.copy(I.local).applyMatrix4(I.obj.matrixWorld), I.mass);
  return out.divideScalar(totalMass);
}

function convexHull(pts) {
  if (pts.length < 3) return pts.slice();
  const p = pts.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const half = (list) => {
    const out = [];
    for (const q of list) {
      while (out.length >= 2 && cross(out[out.length - 2], out[out.length - 1], q) <= 0) out.pop();
      out.push(q);
    }
    out.pop();
    return out;
  };
  return half(p).concat(half(p.slice().reverse()));
}

// Signed distance from a point to a convex CCW polygon's boundary (+ inside).
function polygonMargin(hull, x, z) {
  let m = Infinity;
  for (let i = 0; i < hull.length; i++) {
    const [ax, az] = hull[i];
    const [bx, bz] = hull[(i + 1) % hull.length];
    const len = Math.hypot(bx - ax, bz - az) || 1;
    m = Math.min(m, ((bx - ax) * (z - az) - (bz - az) * (x - ax)) / len);
  }
  return m;
}

function supportPolygon() {
  const pts = [];
  const contact = [];
  for (const f of feet) {
    const corners = f.userData.sole.map((c) => c.clone().applyMatrix4(f.matrixWorld));
    const touching = Math.min(...corners.map((c) => c.y)) < 0.012;
    contact.push(touching);
    if (touching) for (const c of corners) pts.push([c.x, c.z]);
  }
  return { hull: convexHull(pts), contact };
}

function drawSupport(sp) {
  const n = sp.hull.length;
  const line = hullLine.geometry.attributes.position;
  sp.hull.forEach(([x, z], i) => line.setXYZ(i, x, 0, z));
  line.needsUpdate = true;
  hullLine.geometry.setDrawRange(0, n);
  const fill = hullFill.geometry.attributes.position;
  for (let i = 1; i < n - 1; i++) {
    const tri = [sp.hull[0], sp.hull[i], sp.hull[i + 1]];
    tri.forEach(([x, z], k) => fill.setXYZ((i - 1) * 3 + k, x, 0, z));
  }
  fill.needsUpdate = true;
  hullFill.geometry.setDrawRange(0, Math.max(0, n - 2) * 3);
  hullFill.geometry.computeBoundingSphere();
  hullLine.geometry.computeBoundingSphere();

  comBall.position.copy(com);
  const cl = comLine.geometry.attributes.position;
  cl.setXYZ(0, com.x, com.y, com.z);
  cl.setXYZ(1, com.x, 0.003, com.z);
  cl.needsUpdate = true;
  comLine.computeLineDistances();
  comMark.position.set(com.x, 0.004, com.z);
}

let lastSupport = null;
function updateKinematics() {
  world.updateMatrixWorld(true);
  if (state.mode === 'replay') {
    world.position.set(0, state.replay.ground, 0);
  } else if (state.harness) {
    world.position.y = state.harnessY;
  } else {
    const anchor = anchorMode();
    if (anchor) { anchorFeet(anchor); world.updateMatrixWorld(true); }
    groundFeet();
  }
  world.updateMatrixWorld(true);
  computeCoM(com);
  const sp = supportPolygon();
  sp.margin = sp.hull.length >= 3 ? polygonMargin(sp.hull, com.x, com.z) : null;
  const color = sp.margin !== null && sp.margin >= 0 ? COLORS.ok : COLORS.bad;
  for (const m of [hullLine.material, hullFill.material, comMark.material]) m.color.setHex(color);
  drawSupport(sp);
  lastSupport = sp;
}

// ---------------------------------------------------------------- UI
const rows = new Map();
function buildUI() {
  const poses = $('#poses');
  for (const [key, label] of POSE_CHIPS) {
    const b = document.createElement('button');
    b.className = 'chip';
    b.textContent = label;
    b.title = `control_atlas.py pose "${key}"`;
    b.dataset.pose = key;
    b.onclick = () => goToPose(key);
    poses.append(b);
  }
  const anims = $('#anims');
  for (const [key, label] of MOTION_CHIPS) {
    const b = document.createElement('button');
    b.className = 'chip';
    b.innerHTML = `${label}<span class="play">▶</span>`;
    b.dataset.motion = key;
    b.onclick = () => (state.mode === key ? stopMotion() : startMotion(key));
    anims.append(b);
  }
  const runs = $('#replays');
  for (const [key, label] of REPLAY_CHIPS) {
    const b = document.createElement('button');
    b.className = 'chip';
    b.innerHTML = `${label}<span class="play">▶</span>`;
    b.dataset.replay = key;
    b.onclick = () => (state.mode === 'replay' && state.replay?.key === key ? stopMotion() : startReplay(key));
    runs.append(b);
  }
  $('#replay-note').textContent = REPLAY_NOTE;
  for (const bar of document.querySelectorAll('.phasebar')) {
    const scrub = (ev) => {
      if (state.mode !== 'replay') return;
      const r = bar.getBoundingClientRect();
      state.t = clamp((ev.clientX - r.left) / r.width, 0, 1) * state.replay.duration_s;
    };
    bar.addEventListener('pointerdown', (ev) => { scrub(ev); bar.setPointerCapture(ev.pointerId); });
    bar.addEventListener('pointermove', (ev) => { if (ev.buttons) scrub(ev); });
  }

  const host = $('#joint-groups');
  const known = new Set(GROUPS.flatMap((g) => g.joints));
  const extra = [...robot.joints.values()].filter((J) => J.type !== 'fixed' && !known.has(J.name)).map((J) => J.name);
  const groups = extra.length ? [...GROUPS, { title: 'Other', joints: extra }] : GROUPS;
  JOINT_ORDER = groups.flatMap((g) => g.joints).filter((n) => robot.joints.has(n));
  groups.forEach((g, gi) => {
    const det = document.createElement('details');
    det.className = 'group';
    if (gi === 3) det.open = true;   // left leg open by default
    det.innerHTML = `<summary>${g.title}<span class="count">${g.joints.length} DOF</span></summary><div class="group-body"></div>`;
    const body = det.querySelector('.group-body');
    for (const name of g.joints) {
      const J = robot.joints.get(name);
      if (!J) continue;
      const row = document.createElement('div');
      row.className = 'jrow';
      row.innerHTML = `<div class="name">${friendly(name)}<code>${name}</code></div><output>0.0°</output>
        <input type="range" min="${J.lower}" max="${J.upper}" step="0.001" value="0"
          title="${name}: ${(J.lower * DEG).toFixed(0)}° … ${(J.upper * DEG).toFixed(0)}°" aria-label="${name}">`;
      const input = row.querySelector('input');
      input.addEventListener('input', () => userSetJoint(name, Number(input.value)));
      rows.set(name, { row, input, out: row.querySelector('output'), last: NaN, details: det });
      body.append(row);
    }
    host.append(det);
  });

  const bindParam = (id, fmt, get, set) => {
    const input = $(`#p-${id}`);
    const out = $(`#o-${id}`);
    input.value = get();
    const show = () => {
      out.textContent = fmt(Number(input.value));
      input.style.setProperty('--p', `${((input.value - input.min) / (input.max - input.min)) * 100}%`);
    };
    show();
    input.addEventListener('input', () => { set(Number(input.value)); show(); });
  };
  bindParam('T', (v) => `${v.toFixed(2)} s`, () => state.gait.T, (v) => {
    state.t *= v / state.gait.T;           // keep the gait phase continuous
    state.gait.T = v;
  });
  bindParam('L', (v) => `${v.toFixed(3)} m`, () => state.gait.L, (v) => { state.gait.L = v; });
  bindParam('h', (v) => `${v.toFixed(3)} m`, () => state.gait.h, (v) => { state.gait.h = v; });
  bindParam('speed', (v) => `${v.toFixed(2)}×`, () => state.speed, (v) => { state.speed = v; });

  $('#playpause').onclick = togglePause;
  $('#zero-all').onclick = () => goToPose('zero');
  $('#t-com').onchange = (e) => { overlay.visible = e.target.checked; };
  $('#t-axes').onchange = (e) => { for (const a of axesHelpers) a.visible = e.target.checked; };
  $('#t-mirror').onchange = (e) => { state.mirror = e.target.checked; };
  $('#t-harness').onchange = (e) => { state.harness = e.target.checked; state.harnessY = world.position.y; };
  $('#t-rotate').onchange = (e) => { controls.autoRotate = e.target.checked; };
  $('#t-wire').onchange = (e) => { for (const m of robot.meshes) m.material.wireframe = e.target.checked; };
  $('#copy-pose').onclick = copyPose;
  $('#share').onclick = shareLink;
  $('#reset-view').onclick = () => setView(VIEW);
  $('#collapse').onclick = () => togglePanel(false);
  $('#reopen').onclick = () => togglePanel(true);
  $('#h-mass').textContent = `${totalMass.toFixed(1)} kg`;
  refreshChips();
}

function refreshChips() {
  for (const b of document.querySelectorAll('[data-pose]')) b.classList.toggle('active', state.activePose === b.dataset.pose);
  for (const b of document.querySelectorAll('[data-motion]')) b.classList.toggle('active', state.mode === b.dataset.motion);
  for (const b of document.querySelectorAll('[data-replay]')) b.classList.toggle('active', state.mode === 'replay' && state.replay?.key === b.dataset.replay);
  for (const bar of document.querySelectorAll('.phasebar')) bar.classList.toggle('scrub', state.mode === 'replay');
  const gait = state.mode === 'walk' || state.mode === 'step';
  for (const id of ['T', 'L', 'h']) $(`#p-${id}`).closest('.param').classList.toggle('off', !gait);
  $('#playpause').textContent = state.paused ? '▶ play' : '❚❚ pause';
  $('#playpause').disabled = state.mode === 'manual';
}

function togglePause() {
  if (state.mode === 'manual') return;
  state.paused = !state.paused;
  refreshChips();
}

function togglePanel(show) {
  $('#panel').classList.toggle('hidden', !show);
  $('#reopen').classList.toggle('show', !show);
  resize();
}

function syncUI() {
  for (const [name, r] of rows) {
    const q = robot.joints.get(name).angle;
    if (Math.abs(q - r.last) < 1e-5) continue;
    r.last = q;
    r.input.value = q;
    r.out.textContent = `${(q * DEG).toFixed(1)}°`;
    r.input.style.setProperty('--p', `${((q - r.input.min) / (r.input.max - r.input.min)) * 100}%`);
  }

  // phase bar
  const fill = $('#phase-fill');
  if (state.mode === 'replay') {
    const R = state.replay;
    const tt = replayTime(R, state.t);
    fill.style.width = `${(tt / R.duration_s) * 100}%`;
    $('#phase-left').textContent = `t ${tt.toFixed(2)} / ${R.duration_s.toFixed(1)} s`;
    $('#phase-right').textContent = replayPhase(R, tt);
  } else if (state.mode === 'walk' || state.mode === 'step') {
    const { phase, swing } = state.info ?? { phase: 0, swing: 'right' };
    fill.style.width = `${phase * 100}%`;
    $('#phase-left').textContent = `φ ${phase.toFixed(2)}`;
    $('#phase-right').textContent = swing === 'right' ? 'R swing · L stance' : 'L swing · R stance';
  } else if (state.mode === 'phase1') {
    const tt = ((state.t % PHASE1_PERIOD) + PHASE1_PERIOD) % PHASE1_PERIOD;
    fill.style.width = `${(tt / PHASE1_PERIOD) * 100}%`;
    $('#phase-left').textContent = `t ${tt.toFixed(1)} / ${PHASE1_PERIOD} s`;
    $('#phase-right').textContent = state.info?.stage ?? '';
  } else {
    fill.style.width = '0%';
    $('#phase-left').textContent = 'manual';
    $('#phase-right').textContent = 'pick a motion to animate';
  }

  // HUD (URDF frame: x forward, y left, z up)
  const modeText = state.mode === 'replay' ? `recorded · ${state.replay.label}`
    : { manual: 'manual', walk: 'gait · walk', step: 'gait · step', phase1: 'Phase 1 schedule' }[state.mode];
  $('#h-mode').textContent = state.paused && state.mode !== 'manual' ? `${modeText} (paused)` : modeText;
  robot.root.getWorldPosition(_v);
  $('#h-pelvis').textContent = `${_v.y.toFixed(3)} m`;
  $('#h-com').textContent = `${com.x.toFixed(3)}, ${(-com.z).toFixed(3)}, ${com.y.toFixed(3)}`;
  const sp = lastSupport;
  const [l, r] = sp.contact;
  $('#h-support').textContent = l && r ? 'double' : l ? 'single · left' : r ? 'single · right' : 'none';
  const dot = $('#h-dot');
  if (sp.margin === null) {
    dot.classList.add('bad');
    $('#h-stab').textContent = state.harness ? 'harnessed · feet off the ground' : 'no support polygon';
  } else if (sp.margin >= 0) {
    dot.classList.remove('bad');
    $('#h-stab').textContent = `CoM inside support · margin ${(sp.margin * 100).toFixed(1)} cm`;
  } else {
    dot.classList.add('bad');
    $('#h-stab').textContent = `CoM outside support by ${(-sp.margin * 100).toFixed(1)} cm`;
  }
}

function toast(msg) {
  const t = $('#toast');
  t.textContent = msg;
  t.classList.add('show');
  clearTimeout(toast.timer);
  toast.timer = setTimeout(() => t.classList.remove('show'), 1800);
}

async function copyText(text, okMsg) {
  try {
    await navigator.clipboard.writeText(text);
    toast(okMsg);
  } catch {
    window.prompt('Copy:', text);
  }
}
function copyPose() {
  const body = JOINT_ORDER.map((n) => `    "${n}": ${robot.joints.get(n).angle.toFixed(3)},`).join('\n');
  copyText(`POSE = {\n${body}\n}\n`, 'Pose copied as a Python dict');
}
function shareLink() {
  const q = JOINT_ORDER.map((n) => Number(robot.joints.get(n).angle.toFixed(3))).join(',');
  const url = `${location.origin}${location.pathname}#q=${q}`;
  history.replaceState(null, '', `#q=${q}`);
  copyText(url, 'Link to this pose copied');
}

// ---------------------------------------------------------------- picking & dragging
const raycaster = new THREE.Raycaster();
const ndc = new THREE.Vector2();
const tooltip = $('#tooltip');
let hovered = null;
let drag = null;

function pick(ev) {
  const rect = canvas.getBoundingClientRect();
  ndc.set(((ev.clientX - rect.left) / rect.width) * 2 - 1, -((ev.clientY - rect.top) / rect.height) * 2 + 1);
  raycaster.setFromCamera(ndc, camera);
  return raycaster.intersectObjects(robot.meshes, false)[0]?.object.userData.link ?? null;
}

function highlight(link, on) {
  for (const m of meshesByLink.get(link) ?? []) {
    m.material.emissive.setHex(on ? COLORS.accent : 0x000000);
    m.material.emissiveIntensity = on ? 0.28 : 0;
  }
  const J = robot.parentJoint.get(link);
  if (J && rows.has(J.name)) rows.get(J.name).row.classList.toggle('hot', on);
}

function setHovered(link) {
  if (link === hovered) return;
  if (hovered) highlight(hovered, false);
  hovered = link;
  if (hovered) highlight(hovered, true);
  canvas.style.cursor = link && robot.parentJoint.get(link)?.type === 'revolute' ? 'grab' : '';
}

function showTooltip(ev, link) {
  if (!link) { tooltip.style.display = 'none'; return; }
  const J = robot.parentJoint.get(link);
  const movable = J && J.type === 'revolute';
  tooltip.innerHTML = `<div class="t">${link}</div>${movable
    ? `<div class="j">${J.name} = ${(J.angle * DEG).toFixed(1)}° &nbsp;[${(J.lower * DEG).toFixed(0)}°, ${(J.upper * DEG).toFixed(0)}°]</div><div class="h">drag to rotate · click to find slider</div>`
    : '<div class="j">floating base (root link)</div>'}`;
  tooltip.style.display = 'block';
  const x = Math.min(ev.clientX + 16, innerWidth - tooltip.offsetWidth - 8);
  const y = Math.min(ev.clientY + 16, innerHeight - tooltip.offsetHeight - 8);
  tooltip.style.left = `${x}px`;
  tooltip.style.top = `${y}px`;
}

function revealJoint(name) {
  const r = rows.get(name);
  if (!r) return;
  r.details.open = true;
  r.row.scrollIntoView({ block: 'center', behavior: 'smooth' });
  r.row.classList.add('flash');
  setTimeout(() => r.row.classList.remove('flash'), 900);
}

function bindPointer() {
  canvas.addEventListener('pointerdown', (ev) => {
    if (ev.button !== 0) return;
    const link = pick(ev);
    const J = link && robot.parentJoint.get(link);
    if (!J || J.type !== 'revolute') return;
    controls.enabled = false;               // capture-phase: runs before OrbitControls
    canvas.setPointerCapture(ev.pointerId);
    drag = { J, link, x: ev.clientX, y: ev.clientY, a0: J.angle, moved: false };
    canvas.style.cursor = 'grabbing';
  }, { capture: true });

  canvas.addEventListener('pointermove', (ev) => {
    if (drag) {
      const d = (drag.y - ev.clientY) + (ev.clientX - drag.x) * 0.5;
      if (Math.abs(d) > 2) drag.moved = true;
      if (drag.moved) userSetJoint(drag.J.name, drag.a0 + d * 0.009);
      showTooltip(ev, drag.link);
      return;
    }
    if (ev.buttons) { showTooltip(ev, null); return; }   // orbiting
    const link = pick(ev);
    setHovered(link);
    showTooltip(ev, link);
  });

  const end = (ev) => {
    if (!drag) return;
    if (!drag.moved) revealJoint(drag.J.name);
    drag = null;
    controls.enabled = true;
    canvas.releasePointerCapture?.(ev.pointerId);
    canvas.style.cursor = hovered ? 'grab' : '';
  };
  canvas.addEventListener('pointerup', end);
  canvas.addEventListener('pointercancel', end);
  canvas.addEventListener('pointerleave', () => { if (!drag) { setHovered(null); showTooltip(null, null); } });
}

addEventListener('keydown', (e) => {
  if (e.target.closest?.('input, textarea') && e.key !== ' ') return;
  if (e.key === ' ') { e.preventDefault(); togglePause(); }
  else if (e.key === 'r' || e.key === 'R') setView(VIEW);
  else if (e.key === 'h' || e.key === 'H') togglePanel($('#panel').classList.contains('hidden'));
});

// ---------------------------------------------------------------- camera & sizing
function setView({ az, el, dist, target }) {
  const a = THREE.MathUtils.degToRad(az);
  const e = THREE.MathUtils.degToRad(el);
  camera.position.set(
    target.x + dist * Math.cos(e) * Math.cos(a),
    target.y + dist * Math.sin(e),
    target.z + dist * Math.cos(e) * Math.sin(a));
  controls.target.copy(target);
  controls.update();
  follow.x = 0;
}

// World extent (m) kept in view around VIEW.target: the robot is ~1.9 m tall and ~1.1 m
// wide with its arms down, plus a margin. Only phones and narrow windows need to zoom out.
const FIT = { h: 2.1, w: 1.5 };

function resize(w = innerWidth, h = innerHeight, updateStyle = true) {
  renderer.setSize(w, h, updateStyle);
  camera.aspect = w / h;
  // frame the robot in the part of the screen the UI leaves free: beside the panel on
  // wide screens, between the title card and the bottom sheet on phones
  const panel = $('#panel');
  const panelShown = CAPTURE !== 'frames' && !document.body.classList.contains('clean')
    && !panel.classList.contains('hidden');
  let left = 0, right = w, top = 0, bottom = h;
  if (panelShown && w > 760) right = w - panel.offsetWidth - 16;
  else if (panelShown) {
    top = $('#brand').getBoundingClientRect().bottom;
    bottom = h - panel.offsetHeight - 8;
  }
  const offX = w / 2 - (left + right) / 2, offY = h / 2 - (top + bottom) / 2;
  if (offX || offY) camera.setViewOffset(w, h, offX, offY, w, h);
  else camera.clearViewOffset();
  // zoom out (never in) until FIT fits that region at the default camera distance
  const pxPerM = h / (2 * VIEW.dist * Math.tan(THREE.MathUtils.degToRad(camera.fov / 2)));
  camera.zoom = Math.min(1, (bottom - top) / (FIT.h * pxPerM), (right - left) / (FIT.w * pxPerM));
  camera.updateProjectionMatrix();
}

// ---------------------------------------------------------------- frame loop
function step(dt) {
  if (state.mode === 'replay') {
    if (!state.paused) state.t += dt * state.speed;
    applyReplayFrame(state.replay, replayTime(state.replay, state.t));
  } else if (state.mode !== 'manual') {
    if (!state.paused) state.t += dt * state.speed;
    const s = motionSample(state.t);
    let pose = s.angles;
    if (blend) {
      blend.t += dt;
      const k = ease(Math.min(1, blend.t / blend.dur));
      pose = lerpPose(blend.from, pose, k);
      if (k >= 1) blend = null;
    }
    applyPose(pose);
    state.info = s;
  } else if (tween) {
    tween.t += dt;
    const k = ease(Math.min(1, tween.t / tween.dur));
    applyPose(lerpPose(tween.from, tween.to, k));
    if (k >= 1) tween = null;
  }
  updateKinematics();
  if (state.mode === 'replay') updatePushArrow(state.replay, replayTime(state.replay, state.t));
  updateFollow(dt);
}

const clock = new THREE.Clock();
function loop() {
  const dt = Math.min(clock.getDelta(), 0.05);
  step(dt);
  syncUI();
  controls.update();
  renderer.render(scene, camera);
  requestAnimationFrame(loop);
}

// ---------------------------------------------------------------- boot
async function main() {
  resize();
  addEventListener('resize', () => !CAPTURE && resize());
  setView(VIEW);

  const bar = $('#loader-bar');
  robot = await loadRobot((done, total) => {
    bar.style.width = `${(done / total) * 100}%`;
    $('#loader-text').textContent = `Loading meshes ${done} / ${total}`;
  });
  world.add(robot.root);

  for (const m of robot.meshes) {
    if (!meshesByLink.has(m.userData.link)) meshesByLink.set(m.userData.link, []);
    meshesByLink.get(m.userData.link).push(m);
  }
  for (const [name, L] of robot.urdf.links) {
    if (L.inertial?.mass > 0) {
      inertials.push({ obj: robot.linkGroups.get(name), mass: L.inertial.mass, local: new THREE.Vector3().fromArray(L.inertial.xyz) });
      totalMass += L.inertial.mass;
    }
  }
  for (const side of ['l_foot', 'r_foot']) {
    const f = meshesByLink.get(side)?.[0];
    if (!f) throw new Error(`foot mesh '${side}' missing`);
    const bb = f.geometry.boundingBox;
    f.userData.sole = [[bb.min.x, bb.min.y], [bb.max.x, bb.min.y], [bb.max.x, bb.max.y], [bb.min.x, bb.max.y]]
      .map(([x, y]) => new THREE.Vector3(x, y, bb.min.z));
    f.userData.soleCenter = new THREE.Vector3((bb.min.x + bb.max.x) / 2, (bb.min.y + bb.max.y) / 2, bb.min.z);
    feet.push(f);
  }
  for (const J of robot.joints.values()) {
    if (J.type !== 'revolute') continue;
    const arrow = new THREE.ArrowHelper(J.axisV, new THREE.Vector3(), 0.15, COLORS.accent, 0.035, 0.022);
    for (const part of [arrow.line, arrow.cone]) { part.material.depthTest = false; part.renderOrder = 15; }
    arrow.visible = false;
    J.origin.add(arrow);
    axesHelpers.push(arrow);
  }

  buildUI();

  // nominal foot positions (gait stand pose, base at the origin) used to plant the feet
  applyPose(motionSampleAt0());
  world.updateMatrixWorld(true);
  soleCenter(feet[0], home.left);
  soleCenter(feet[1], home.right);
  home.both.copy(home.left).add(home.right).multiplyScalar(0.5);

  // initial state: URL hash pose > ?pose= > ?anim= > default (walk)
  const fromHash = /^#q=([-\d.,e]+)$/.exec(location.hash);
  const hashVals = fromHash?.[1].split(',').map(Number);
  if (hashVals && hashVals.length === JOINT_ORDER.length && hashVals.every(Number.isFinite)) {
    applyPose(Object.fromEntries(JOINT_ORDER.map((n, i) => [n, hashVals[i]])));
  } else if (params.get('pose') && POSES[params.get('pose')]) {
    applyPose(POSES[params.get('pose')]);
    state.activePose = params.get('pose');
  } else {
    const reduced = matchMedia('(prefers-reduced-motion: reduce)').matches;
    const anim = params.get('anim') ?? (reduced ? null : 'walk');
    applyPose(POSES.stand);
    if (anim && ['walk', 'step', 'phase1'].includes(anim)) {
      state.mode = anim;
      state.activePose = null;
    } else if (anim && REPLAY_CHIPS.some(([k]) => k === anim)) {
      await startReplay(anim);
    }
  }
  for (const k of ['T', 'L', 'h']) if (params.has(k)) state.gait[k] = Number(params.get(k));
  if (params.has('speed')) state.speed = Number(params.get('speed'));
  if (params.has('t')) {             // start the motion at time t (frozen there when not capturing)
    state.t = Number(params.get('t'));
    if (!CAPTURE) state.paused = true;
  }
  if (params.get('com') === '0') { overlay.visible = false; $('#t-com').checked = false; }
  if (params.get('axes') === '1') { $('#t-axes').checked = true; for (const a of axesHelpers) a.visible = true; }
  if (params.get('ui') === '0') document.body.classList.add('clean');
  if (!CAPTURE || CAPTURE === 'shot') resize();   // apply the panel-aware view offset
  const view = {
    az: Number(params.get('az') ?? VIEW.az), el: Number(params.get('el') ?? VIEW.el),
    dist: Number(params.get('dist') ?? VIEW.dist), target: VIEW.target,
  };
  setView(view);
  refreshChips();
  step(0);
  syncUI();
  bindPointer();

  if (CAPTURE) $('#loader').remove();          // no fade-out in captures
  else $('#loader').classList.add('done');

  if (CAPTURE === 'frames') return captureFrames(view);
  if (CAPTURE === 'shot') return captureShot();
  loop();
}
function motionSampleAt0() { return gaitAngles(0, 'step', GAIT_DEFAULTS.T, 0, 0).angles; }

// Dev-only: render deterministic frames for the README GIF and POST them to the capture server.
async function captureFrames(view) {
  const n = Number(params.get('n') ?? 36);
  const fps = Number(params.get('fps') ?? 15);
  const w = Number(params.get('cw') ?? 960);     // capture size (h is the gait step height)
  const h = Number(params.get('ch') ?? 540);
  const spin = Number(params.get('spin') ?? 0);
  renderer.setPixelRatio(1);
  resize(w, h, false);
  const t0 = state.t;
  for (let i = 0; i < n; i++) {
    state.t = t0 + (i / fps) * state.speed;
    state.paused = true;
    blend = null;
    step(0);
    if (spin) setView({ ...view, az: view.az + (spin * i) / n });
    renderer.render(scene, camera);
    await devPost(`/__frame__?name=${String(i).padStart(3, '0')}`, renderer.domElement.toDataURL('image/png'));
  }
  await fetch('/__done__');
  await fetch('/__ready__');           // let the headless browser finish and exit
}

// Dev-only: swap the WebGL canvas for an <img> (headless screenshots skip WebGL) and release the load event.
async function captureShot() {
  for (let i = 0; i < 3; i++) renderer.render(scene, camera);
  syncUI();
  const img = $('#snapshot');
  img.src = renderer.domElement.toDataURL('image/png');
  await img.decode();
  img.style.display = 'block';
  canvas.style.visibility = 'hidden';
  await fetch('/__ready__');
}

main().catch((err) => {
  console.error(err);
  $('#loader-text').textContent = 'Could not start the viewer';
  $('#loader-err').textContent = String(err?.message ?? err);
  if (CAPTURE) devPost('/__log__', `fatal: ${err?.stack ?? err}`);
});
