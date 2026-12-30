// 픽앤플레이스 앱 — 디지털 트윈. /api/twin이 준 베이스 좌표(mm)로 작업 범위·로봇·그리퍼·카메라·찍은 사진·물체·경로·놓을 곳을 한 화면에 3D로 그린다.
// 그림만 그린다. 로봇은 「로봇 자세 읽기」(/api/test/robot, 움직이지 않음)를 누를 때만 접속한다.
import * as THREE from "three";
import { OrbitControls } from "./vendor/OrbitControls.js";

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);  // 로봇 베이스처럼 Z가 위

const COLORS = { target: "#c2410c", other: "#5b7a8c", robot: "#3c4a55", tool: "#0f6c80", camera: "#6b3fa0", path: "#0f6c80", slot: "#1d6b3a", ws: "#8a98a3", jaw: "#26262b", body: "#8f99a1", guide: "#1a73d9", bad: "#b3261e" };
const view = document.getElementById("twin-view");
const legend = document.getElementById("twin-legend");
const box = document.getElementById("twin-notice");
const photoBox = document.getElementById("twin-photo");

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(window.devicePixelRatio);
renderer.setClearColor("#f7f9fa");
view.append(renderer.domElement);
const scene = new THREE.Scene();
const sun = new THREE.DirectionalLight("#ffffff", 1.4);
sun.position.set(300, -600, 1500);
scene.add(new THREE.HemisphereLight("#ffffff", "#c9d2d8", 2.2), sun);
const eye = new THREE.PerspectiveCamera(40, 1, 10, 20000);
const controls = new OrbitControls(eye, renderer.domElement);
controls.addEventListener("change", render);
controls.enableZoom = false;  // 한 페이지 안의 그림이라, 누르기 전에는 휠이 페이지를 내리게 둔다
view.addEventListener("pointerdown", () => { controls.enableZoom = true; });
view.addEventListener("pointerleave", () => { controls.enableZoom = false; });
const JAW_FRAMES = 30;  // 턱을 닫거나 여는 데 쓰는 화면 수 (60 Hz 화면에서 0.5초)
let world = new THREE.Group();
let tool = null;  // 손가락 끝(그리퍼가 없으면 툴 끝) 표시. 「로봇 자세 읽기」·「경로 재생」이 옮긴다
let gripper = null;  // { group, tip, arms, shape }: 플랜지에 붙어 움직이는 그리퍼, 플랜지에서 본 손가락 끝 좌표계, 턱 세 개의 부품, /api/twin의 gripper
let wristCam = null;  // { body, text, local }: 손목 카메라. 6번 축 앞 링크에 붙어 로봇과 함께 움직인다
let held = null;  // { box, text, at, yaw, up, homeInv }: 목표 상자와 글자 판, 찍힌 자리. 「경로 재생」이 손가락 끝에 붙여 옮긴다
let cut = null;  // { hole, patch, alphaMap }: 펼친 사진에서 목표 물체를 들어낸 자리를 덮는 판, 목표 물체만 남긴 사진 조각(상자와 함께 옮겨진다)
const tipFrame = new THREE.Matrix4();  // 지금 손가락 끝(그리퍼가 없으면 플랜지) 좌표계
const scratch = new THREE.Matrix4();
let photo = null;  // 작업대에 펼쳐 그린 사진
let seen = [];  // 찍힌 범위의 네 귀퉁이. 보는 자리를 잡을 때 쓴다
let data = null;
let model = null;  // 화면 속 HCR-3A: { dh, links: 링크 메쉬 7개 }. /api/twin/robot에서 처음 한 번 받는다
let floorZ = 0;  // 작업대 높이
let farOnly = new THREE.Group();  // 전체로 볼 때만 보이는 것: 경로 선과 번호
let nearOnly = new THREE.Group();  // 집는 자리·놓는 자리를 가까이 볼 때만 보이는 것: 턱 번호
let playing = false;
let drawn = 0;  // 다시 그린 횟수. 재생 중에 다시 그리면 앞 재생을 그만둔다

/** 글자가 겹치지 않게 한다. 중요한 글자(rank가 작은 것)부터 자리를 주고, 겹치는 글자는 숨긴다. 「로봇 작업」 화면에는 옮길 물건, 칸, 벽·상자 이름만 보인다. */
function tidyLabels() {
  const simple = Boolean(view.closest("#twin-home-operator")), w = view.clientWidth, h = view.clientHeight, all = [], taken = [];
  const shown = (o) => !o || (o.visible && shown(o.parent));
  world.traverse((o) => { if (o.isSprite) { o.visible = true; if (shown(o.parent)) all.push(o); } });
  eye.updateMatrixWorld();
  all.sort((a, b) => a.userData.rank - b.userData.rank).forEach((s) => {
    const at = s.getWorldPosition(new THREE.Vector3()).project(eye), k = h / (4 * Math.tan((eye.fov * Math.PI) / 360));
    const x = ((at.x + 1) * w) / 2, y = ((1 - at.y) * h) / 2, dx = s.scale.x * k + 2, dy = s.scale.y * k + 1;
    s.visible = !(simple && s.userData.rank > 1) && !taken.some((t) => Math.abs(t.x - x) < t.dx + dx && Math.abs(t.y - y) < t.dy + dy);
    if (s.visible) taken.push({ x, y, dx, dy });
  });
}

function render() {
  tidyLabels();
  renderer.render(scene, eye);
}

function resize() {
  if (!view.clientWidth) return;  // 다른 탭을 보는 동안에는 숨어 있다. 다시 보이면 ResizeObserver가 부른다
  const w = view.clientWidth, h = Math.max(120, view.clientHeight);  // 담긴 칸을 꽉 채운다
  renderer.setSize(w, h);
  eye.aspect = w / h;
  eye.updateProjectionMatrix();
  render();
}

const v3 = (p) => new THREE.Vector3(p[0], p[1], p[2]);
const mat = (color, extra = {}) => new THREE.MeshStandardMaterial({ color, roughness: 0.7, ...extra });

function line(points, color, dashed = false) {
  const geometry = new THREE.BufferGeometry().setFromPoints(points);
  const material = dashed ? new THREE.LineDashedMaterial({ color, dashSize: 18, gapSize: 10 }) : new THREE.LineBasicMaterial({ color });
  const l = new THREE.Line(geometry, material);
  if (dashed) l.computeLineDistances();
  return l;
}

/** 글자 판(항상 화면을 보고, 멀어져도 같은 크기). px는 그림 높이 560 px일 때 글자 판 높이. */
function label(text, at, color = "#16222b", px = 18, rank = 3) {
  const c = document.createElement("canvas");
  const g = c.getContext("2d");
  const font = '600 44px "Segoe UI", "Malgun Gothic", sans-serif';
  g.font = font;
  c.width = Math.ceil(g.measureText(text).width) + 28;
  c.height = 64;
  g.font = font;
  g.fillStyle = "rgba(255,255,255,0.88)";
  g.fillRect(0, 0, c.width, c.height);
  g.fillStyle = color;
  g.textBaseline = "middle";
  g.fillText(text, 14, 34);
  const texture = new THREE.CanvasTexture(c);
  texture.colorSpace = THREE.SRGBColorSpace;
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture, depthTest: false, sizeAttenuation: false }));
  const height = (px * 2 * Math.tan((eye.fov * Math.PI) / 360)) / 560;
  s.scale.set((height * c.width) / c.height, height, 1);
  s.position.copy(at);
  s.renderOrder = 10;
  s.userData.rank = rank;  // 0이 가장 중요하다
  return s;
}

function tableZ(d) {
  const t = d.base_target && d.base_target.table_z_mm;
  return Number.isFinite(t) ? t : d.box[2][0] - 30;  // 작업대 Z를 모르면 작업 범위 바닥 조금 아래
}

function addWorkspace(d, z0) {
  const [x, y, z] = d.box;
  const corners = [[x[0], y[0]], [x[1], y[0]], [x[1], y[1]], [x[0], y[1]], [x[0], y[0]]];
  world.add(line(corners.map(([a, b]) => new THREE.Vector3(a, b, z[0])), COLORS.ws, true));
  world.add(line(corners.map(([a, b]) => new THREE.Vector3(a, b, z[1])), COLORS.ws, true));
  corners.slice(0, 4).forEach(([a, b]) => world.add(line([new THREE.Vector3(a, b, z[0]), new THREE.Vector3(a, b, z[1])], COLORS.ws, true)));
  world.add(label("작업 범위", new THREE.Vector3(x[1], y[1], z[1] + 30), COLORS.ws, 15));
  const span = Math.max(x[1], -x[0], y[1], -y[0], 400) * 2.4;
  const floor = new THREE.GridHelper(span, Math.round(span / 100), "#b9c4cb", "#dde3e7");
  floor.rotation.x = Math.PI / 2;
  floor.position.set((x[0] + x[1]) / 2 - 150, 0, z0);
  world.add(floor);
}

/** 「설정 → 벽·상자」에서 그린 것. */
function addBoxes(boxes, z0) {
  boxes.forEach((b) => {
    const shape = new THREE.Shape(b.corners.map(([x, y]) => new THREE.Vector2(x, y))), high = Math.max(5, b.top_mm - z0);
    const body = new THREE.Mesh(new THREE.ExtrudeGeometry(shape, { depth: high, bevelEnabled: false }), mat("#c98a2b", { transparent: true, opacity: 0.35 }));
    body.position.z = z0;
    const mid = [0, 1].map((k) => b.corners.reduce((sum, c) => sum + c[k], 0) / b.corners.length);
    world.add(body, label(b.name, new THREE.Vector3(mid[0], mid[1], z0 + high + 25), "#8a5a00", 16, 1));
  });
}

async function loadModel() {
  if (model) return model;
  const reply = await (await fetch("/api/twin/robot")).json();
  if (!reply.ok) return null;
  const links = reply.links.map((l) => {
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(l.v, 3));
    g.setIndex(l.f);
    g.computeVertexNormals();
    const m = new THREE.Mesh(g, mat("#d3d7dc", { metalness: 0.15, roughness: 0.55 }));
    m.matrixAutoUpdate = false;
    return m;
  });
  model = { dh: reply.dh, links };
  return model;
}

/** robot_sim robot_view.link_frames와 같은 DH 계산: 관절값(°) 6개 → 받침과 링크 6개의 자리(4×4 7개). 마지막이 플랜지. */
function linkFrames(dh, q) {
  const frames = [new THREE.Matrix4()];
  dh.forEach(([a, alpha, d], i) => {
    const t = (q[i] * Math.PI) / 180, cq = Math.cos(t), sq = Math.sin(t), ca = Math.cos(alpha), sa = Math.sin(alpha);
    const step = new THREE.Matrix4().set(cq, -sq * ca, sq * sa, a * cq, sq, cq * ca, -cq * sa, a * sq, 0, sa, ca, d, 0, 0, 0, 1);
    frames.push(frames[frames.length - 1].clone().multiply(step));
  });
  return frames;
}

function addRobot(d) {
  world.add(new THREE.AxesHelper(180), label("로봇 베이스 (0, 0, 0)", new THREE.Vector3(0, -120, 80), COLORS.robot));
  tool = new THREE.Mesh(new THREE.SphereGeometry(10, 20, 14), mat(COLORS.tool));
  world.add(tool);
  gripper = null;
  if (!(model && d.home_joints)) return;
  world.add(...model.links);
  if (d.gripper) addGripper(d.gripper);
}

/** motion path_sim.add_gripper와 같은 모양: 몸체(어림 기둥), 다 벌린 세 턱, 손가락 끝에서 각 턱으로 가는 파란 선, 턱 안쪽 면이 닿는 파란 원 둘(벌림, 닫음). */
function addGripper(g) {
  const group = new THREE.Group(), r = g.open_mm / 2, len = g.jaw_length_mm, arms = [];
  group.matrixAutoUpdate = false;
  if (g.length_mm > len) {  // 몸체: 플랜지 면에서 턱이 시작하는 곳까지
    const body = new THREE.Mesh(new THREE.CylinderGeometry(g.closed_mm / 2 + g.thick_mm, g.closed_mm / 2 + g.thick_mm, g.length_mm - len, 24), mat(COLORS.body));
    body.rotation.x = Math.PI / 2;  // 기둥 축을 도구 Z축으로
    body.position.z = -(g.length_mm + len) / 2;
    group.add(body);
  }
  for (let n = 0; n < 3; n += 1) {
    const arm = new THREE.Group();
    arm.rotation.z = (-(g.jaw_offset_deg + n * 120) * Math.PI) / 180;  // 끝단이 아래를 보면 도구 Z축이 베이스 Z축과 반대라 부호를 바꾼다(motion jaw_angles)
    const jaw = new THREE.Mesh(new THREE.BoxGeometry(g.thick_mm, g.width_mm, len), mat(COLORS.jaw));
    jaw.position.set(r + g.thick_mm / 2, 0, -len / 2);  // 안쪽 면이 벌린 원에 닿는다
    const foot = new THREE.Mesh(new THREE.BoxGeometry(r + g.thick_mm, g.width_mm, 4), mat(COLORS.body));
    foot.position.set((r + g.thick_mm) / 2, 0, -len - 2);
    const guide = line([new THREE.Vector3(), new THREE.Vector3(r, 0, 0)], COLORS.guide);
    arm.add(jaw, foot, guide);
    arms.push({ jaw, foot, guide });
    group.add(arm);
  }
  [g.open_mm, g.closed_mm].forEach((d) => {
    const ring = [];
    for (let k = 0; k <= 48; k += 1) ring.push(new THREE.Vector3((d / 2) * Math.cos((k * Math.PI) / 24), (d / 2) * Math.sin((k * Math.PI) / 24), 0));
    group.add(line(ring, COLORS.guide));
  });
  group.add(label("그리퍼", new THREE.Vector3(0, 0, -g.length_mm / 2), COLORS.jaw, 14));
  world.add(group);
  gripper = { group, tip: new THREE.Matrix4().set(...g.tip.flat()), arms, shape: g };
}

/** 세 턱의 안쪽 면을 가운데에서 r mm인 자리로 옮긴다. 「경로 재생」이 턱을 닫고 열 때 쓴다. */
function setJaws(r) {
  const g = gripper.shape, open = g.open_mm / 2;
  gripper.arms.forEach(({ jaw, foot, guide }) => {
    jaw.position.x = r + g.thick_mm / 2;
    foot.scale.x = (r + g.thick_mm) / (open + g.thick_mm);
    foot.position.x = (r + g.thick_mm) / 2;
    guide.scale.x = r / open;
  });
}

function setJoints(q, what) {
  const frames = linkFrames(model.dh, q);
  model.links.forEach((m, i) => {
    m.matrix.copy(frames[i]);
    m.matrixWorldNeedsUpdate = true;
  });
  const end = frames[6].clone();
  if (gripper) {
    gripper.group.matrix.copy(end.multiply(gripper.tip));
    gripper.group.matrixWorldNeedsUpdate = true;
  }
  if (wristCam) {
    wristCam.body.matrix.multiplyMatrices(frames[5], wristCam.local);
    wristCam.body.matrixWorldNeedsUpdate = true;
    wristCam.text.position.setFromMatrixPosition(wristCam.body.matrix).z += 80;
  }
  tipFrame.copy(end);
  const p = new THREE.Vector3().setFromMatrixPosition(end);
  placeTool([p.x, p.y, p.z], what);
}

function placeTool(pose, what) {
  tool.visible = Boolean(pose);
  if (!pose) return;
  tool.position.set(pose[0], pose[1], pose[2]);
  if (tool.userData.text && tool.userData.what === what) {  // 재생 중에는 글자 판을 다시 만들지 않고 옮기기만
    tool.userData.text.position.set(pose[0], pose[1], pose[2] + 70);
    return;
  }
  if (tool.userData.text) {
    world.remove(tool.userData.text);
    tool.userData.text.material.map.dispose();
  }
  tool.userData.text = label(`${gripper ? "손가락 끝" : "툴 끝"} · ${what}`, new THREE.Vector3(pose[0], pose[1], pose[2] + 70), COLORS.tool, 18, 2);
  world.add(tool.userData.text);
  tool.userData.what = what;
}

/** 목표 상자를 찍힌 자리로 되돌린다. */
function resetHeld() {
  if (!held) return;
  held.box.position.copy(held.at);
  held.box.rotation.set(0, 0, held.yaw);
  held.text.position.copy(held.at).z += held.up;
  if (cut) placePatch(null);
}

/** 사진 조각을 목표 상자가 찍힌 자리에서 지금 자리(4×4)까지 옮겨진 만큼 옮긴다. null이면 찍힌 자리. */
function placePatch(boxNow) {
  if (boxNow) cut.patch.matrix.multiplyMatrices(boxNow, held.homeInv);
  else cut.patch.matrix.identity();
  cut.patch.matrixWorldNeedsUpdate = true;
}

/** 「경로 재생」의 화면마다 [관절값, 이름, 턱 안쪽 면의 반지름 mm, 목표 상자를 붙여 옮기는가].
 * 그리퍼는 실제 동작과 같은 경유점(grip_at, release_at)에 멈춰서 닫고 연다. 닫는 자리는 화면 속 목표 상자의 짧은 변에 닿는 곳이고,
 * 목표가 없으면 다 닫은 원이다. 실제 턱이 멈추는 자리와 다를 수 있다. 목표 상자는 다 닫은 뒤부터 열기 시작할 때까지 붙어 간다. */
function playFrames(open) {
  const stops = [data.home_joints, ...data.path_joints, data.home_joints];
  const names = ["촬영 대기 자세", ...data.path.slice(0, data.path_joints.length).map((p, i) => `${i + 1} ${p.name}`), "촬영 대기 자세"];
  const g = gripper && gripper.shape, target = data.objects.find((o) => o.target);
  const shut = g ? Math.min(open, Math.max(g.closed_mm / 2, target ? target.short_mm / 2 : 0)) : 0;
  const frames = [];
  let r = open, hold = false;
  for (let s = 1; s < stops.length; s += 1) {
    const a = stops[s - 1], b = stops[s];
    const count = Math.max(12, Math.ceil(Math.max(...a.map((v, i) => Math.abs(b[i] - v))) / 1.5));
    for (let k = 1; k <= count; k += 1) frames.push([a.map((v, i) => v + ((b[i] - v) * k) / count), names[s], r, hold]);
    const at = s <= data.path_joints.length ? s : 0;  // stops[s]는 경유점 s번이다. 마지막은 되돌아가는 촬영 대기 자세라 번호가 없다
    const to = !g ? r : at === data.grip_at ? shut : at === data.release_at ? open : r;
    const name = to === r ? names[s] : `${names[s]} · 그리퍼 ${to < r ? "닫기" : "열기"}`;
    if (at === data.release_at) hold = false;
    if (to !== r) for (let k = 1; k <= JAW_FRAMES; k += 1) frames.push([b, name, r + ((to - r) * k) / JAW_FRAMES, hold]);
    if (at === data.grip_at) hold = Boolean(held);
    r = to;
    for (let k = 0; k < 15; k += 1) frames.push([b, name, r, hold]);  // 경유점에서 잠깐 멈춘다
  }
  return frames;
}

/** 촬영 대기 자세 → 경유점 1~6 → 촬영 대기 자세를 관절값을 고르게 바꿔 가며 보여 준다. 화면 속 로봇, 그리퍼, 목표 상자만 움직인다.
 * 끝나면 목표 상자는 놓은 자리에 남고, 「다시 그리기」나 다음 재생이 찍힌 자리로 되돌린다. */
function play() {
  if (playing || !model || !data.home_joints || !data.path_joints.length) return;
  const open = gripper ? gripper.shape.open_mm / 2 : 0, frames = playFrames(open);
  resetHeld();
  playing = true;
  document.getElementById("twin-play").disabled = true;
  let at = "", n = 0, rel = null;  // rel: 집은 순간 손가락 끝에서 본 목표 상자
  const started = drawn;
  const step = () => {
    if (started !== drawn) return;
    const [q, name, r, hold] = frames[n];
    setJoints(q, name);
    if (at !== name) window.dispatchEvent(new CustomEvent("twin-at", { detail: parseInt(at = name, 10) || 0 }));
    if (gripper) setJaws(r);
    if (hold) {
      if (!rel) {
        held.box.updateMatrix();
        rel = tipFrame.clone().invert().multiply(held.box.matrix);
      }
      scratch.multiplyMatrices(tipFrame, rel).decompose(held.box.position, held.box.quaternion, held.box.scale);
      held.text.position.copy(held.box.position).z += held.up;
      if (cut) placePatch(scratch);
    }
    render();
    n += 1;
    if (n < frames.length) return requestAnimationFrame(step);
    if (gripper) setJaws(open);  // 닿지 않는 경유점 때문에 여는 자리 전에 끝나도 벌린 채로 돌아온다
    if (hold) resetHeld();  // 놓기 전에 끝났으면 찍힌 자리로
    render();
    playing = false;
    document.getElementById("twin-play").disabled = false;
    writeLegend(data);
    window.dispatchEvent(new Event("twin-done"));
  };
  requestAnimationFrame(step);
}

/** 카메라 몸체, 찍은 범위(사진 네 귀퉁이로 가는 선), 작업대에 펼친 사진. 범위와 사진은 촬영 대기 자세에서 찍은 자리에 그대로 둔다. */
function addCamera(d, z0) {
  wristCam = null;
  seen = [];
  const cam = d.camera;
  if (!cam) return;
  const p = v3(cam.position), look = v3(cam.look).normalize(), down = v3(cam.up).negate().normalize();
  const right = new THREE.Vector3().crossVectors(down, look).normalize();
  const tv = Math.tan((cam.fov_deg * Math.PI) / 360), th = tv * cam.aspect;
  const ray = (a, b) => look.clone().addScaledVector(right, a * th).addScaledVector(down, b * tv);  // 사진 안 자리(−1~1)로 가는 방향
  const corners = [[-1, -1], [1, -1], [1, 1], [-1, 1]];
  const onTable = corners.every(([a, b]) => ray(a, b).z < -0.05);  // 사진 네 귀퉁이가 모두 작업대에 닿는가
  const hit = (a, b) => {
    const r = ray(a, b);
    return p.clone().addScaledVector(r, onTable ? (z0 - p.z) / r.z : 400);  // 작업대까지, 아래를 보지 않으면 400 mm
  };
  const c = seen = corners.map(([a, b]) => hit(a, b));
  c.forEach((q) => world.add(line([p, q], COLORS.camera)));
  world.add(line([...c, c[0]], COLORS.camera), label("찍힌 범위", c[3].clone().add(new THREE.Vector3(0, 0, 12)), COLORS.camera, 14));
  if (onTable && d.photo) addPhoto(d.photo, hit, d.photo_fill);
  const body = new THREE.Mesh(new THREE.BoxGeometry(90, 60, 50), mat(COLORS.camera));
  body.matrixAutoUpdate = false;
  body.matrix.makeBasis(right, down, look).setPosition(p);
  const text = label(cam.on_wrist ? "카메라 (손목)" : "카메라 (고정)", p.clone().add(new THREE.Vector3(0, 0, 80)), COLORS.camera, 18, 2);
  world.add(body, text);
  if (cam.on_wrist && model && d.home_joints) {  // 촬영 대기 자세에서 6번 축 앞 링크가 본 카메라 자리
    wristCam = { body, text, local: linkFrames(model.dh, d.home_joints)[5].invert().multiply(body.matrix) };
  }
}

/** 찍은 사진을 작업대 높이에 펼친다. 사진 안 자리마다 카메라에서 나간 선이 작업대와 만나는 곳에 놓는다.
 * fill(들어낸 자리를 덮을 색)이 있으면 목표 물체 마스크로 사진을 둘로 나눠 그린다: 들어낸 자리를 덮는 판과, 상자와 함께 옮겨질 물체 조각. */
function addPhoto(name, hit, fill) {
  const n = 8, positions = [], uvs = [], index = [];
  for (let j = 0; j <= n; j += 1) {
    for (let i = 0; i <= n; i += 1) {
      const q = hit(-1 + (2 * i) / n, -1 + (2 * j) / n);
      positions.push(q.x, q.y, q.z + 0.6);  // 바닥 눈금 바로 위
      uvs.push(i / n, 1 - j / n);
    }
  }
  for (let j = 0; j < n; j += 1) {
    for (let i = 0; i < n; i += 1) {
      const a = j * (n + 1) + i, b = a + n + 1;
      index.push(a, b, a + 1, a + 1, b, b + 1);
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
  g.setAttribute("uv", new THREE.Float32BufferAttribute(uvs, 2));
  g.setIndex(index);
  const map = new THREE.TextureLoader().load(`/api/image/${name}?t=${Date.now()}`, render);
  map.colorSpace = THREE.SRGBColorSpace;
  photo = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ map, side: THREE.DoubleSide, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }));  // 바닥 눈금 선이 사진 위로 비치지 않게
  world.add(photo);
  if (!fill) return;
  const alphaMap = new THREE.TextureLoader().load(`/api/image/mask?t=${Date.now()}`, render);
  const over = (look, lift) => new THREE.Mesh(g, new THREE.MeshBasicMaterial({ ...look, alphaMap, alphaTest: 0.5, side: THREE.DoubleSide, polygonOffset: true, polygonOffsetFactor: lift, polygonOffsetUnits: lift }));
  cut = { hole: over({ color: fill }, -4), patch: over({ map }, -6), alphaMap };  // 마스크 안쪽만 그린다. 사진 위에 판, 그 위에 조각
  cut.patch.matrixAutoUpdate = false;
  world.add(cut.hole, cut.patch);
}

function addObjects(objects, z0) {
  held = null;
  objects.forEach((o) => {
    const h = Math.max(5, o.z_top_mm - z0);
    const color = o.target ? COLORS.target : COLORS.other;
    const m = new THREE.Mesh(shapeOf(o.long_mm ?? o.size_mm * 1.4, o.short_mm ?? o.size_mm * 0.7, h, o.round), mat(color, { transparent: !o.target, opacity: o.target ? 1 : 0.8 }));
    m.position.set(o.x_mm, o.y_mm, z0 + h / 2);
    m.rotation.z = (o.yaw_deg * Math.PI) / 180;
    const text = label(o.name || o.class, new THREE.Vector3(o.x_mm, o.y_mm, z0 + h + 25), color, o.target ? 20 : 13, o.target ? 0 : 4);
    world.add(m, text);
    m.updateMatrix();
    if (o.target) held = { box: m, text, at: m.position.clone(), yaw: m.rotation.z, up: h / 2 + 25, homeInv: m.matrix.clone().invert() };
  });
}

/** 물체 모양: 상자, 둥근 물체면 원기둥(축이 Z). */
function shapeOf(long, short, h, round) {
  if (!round) return new THREE.BoxGeometry(long, short, h);
  const r = (long + short) / 4;
  return new THREE.CylinderGeometry(r, r, h, 32).rotateX(Math.PI / 2);
}

/** 집는 자리와 놓는 자리마다 물체 bbox 테두리와 세 턱. 옅은 판은 벌린 턱이 내려가는 곳, 진한 판은 닫혀서 물체에 닿는 곳, 선은 그 사이 길이다. 빨강은 문제가 있는 턱이다. */
function addGrasp(grasp, g) {
  if (!grasp || !g) return;
  [grasp.pick, grasp.place].forEach((spot, i) => {
    const b = spot.box, h = Math.max(5, b.height_mm || b.z_top_mm - floorZ), turn = (b.yaw_deg * Math.PI) / 180;
    const shape = shapeOf(b.long_mm, b.short_mm, h, b.round), at = new THREE.Vector3(b.x_mm, b.y_mm, b.z_top_mm - h / 2);
    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(shape), new THREE.LineBasicMaterial({ color: COLORS.jaw }));
    edges.position.copy(at);
    edges.rotation.z = turn;
    world.add(edges);
    if (i) {  // 놓는 자리에는 물체가 아직 없으니 비치는 모양으로
      const ghost = new THREE.Mesh(shape, mat(COLORS.target, { transparent: true, opacity: 0.35, depthWrite: false }));
      ghost.position.copy(at);
      ghost.rotation.z = turn;
      world.add(ghost);
    }
    spot.jaws.forEach((jaw) => {
      const color = jaw.state === "ok" ? COLORS.guide : COLORS.bad, a = (jaw.deg * Math.PI) / 180, open = g.open_mm / 2;
      const out = (r, z) => new THREE.Vector3(spot.x_mm + r * Math.cos(a), spot.y_mm + r * Math.sin(a), z);
      const pad = (r, opacity) => {
        const m = new THREE.Mesh(new THREE.BoxGeometry(g.thick_mm, g.width_mm, g.jaw_length_mm), mat(color, { transparent: true, opacity, depthWrite: false }));
        m.position.copy(out(r + g.thick_mm / 2, spot.z_mm + g.jaw_length_mm / 2));
        m.rotation.z = a;
        world.add(m);
      };
      pad(open, 0.3);
      pad(jaw.touch_mm, 0.85);
      world.add(line([out(open, spot.z_mm), out(jaw.touch_mm, spot.z_mm)], color));
      nearOnly.add(label(`턱 ${jaw.no}`, out(open + g.thick_mm + 22, spot.z_mm + g.jaw_length_mm), color, 20, 1));
    });
  });
}

function addPath(path) {
  if (!path.length) return;
  farOnly.add(line(path.map((p) => new THREE.Vector3(p.x_mm, p.y_mm, p.z_mm)), COLORS.path));
  path.forEach((p, i) => {
    const s = new THREE.Mesh(new THREE.SphereGeometry(10, 16, 12), mat(COLORS.path));
    s.position.set(p.x_mm, p.y_mm, p.z_mm);
    farOnly.add(s, label(String(i + 1), new THREE.Vector3(p.x_mm + 24, p.y_mm, p.z_mm + 18), COLORS.path, 14));
  });
}

/** 클래스마다 놓을 곳 한 자리. 이번에 놓을 자리는 세 턱과 물체 모양(addGrasp)이 함께 보인다. 진한 표시는 이미 물체를 놓은 자리다. */
function addPlaces(places, slot) {
  places.filter((p) => !p.problem).forEach((p) => {
    const color = slot && slot.key === p.key ? COLORS.target : COLORS.slot, at = new THREE.Vector3(p.x_mm, p.y_mm, floorZ + 1);
    const spot = new THREE.Mesh(new THREE.PlaneGeometry(60, 60), mat(color, { transparent: true, opacity: p.used ? 0.85 : 0.35, side: THREE.DoubleSide }));
    spot.position.copy(at);
    world.add(spot, label(`${p.name}${p.used ? " 놓음" : ""}`, new THREE.Vector3(p.x_mm, p.y_mm, p.z_mm + 50), COLORS.slot, 17, 1));
  });
}

/** 로봇, 카메라, 작업 범위, 물체, 놓을 곳이 모두 화면에 들어오게 보는 자리를 잡는다. */
function aim(d, z0) {
  farOnly.visible = true;
  nearOnly.visible = false;
  const [x, y, z] = d.box, fit = new THREE.Box3();
  const add = (a, b, c) => fit.expandByPoint(new THREE.Vector3(a, b, c));
  add(0, 0, z0);
  add(x[0], y[0], z0);
  add(x[1], y[1], z[1]);
  if (d.camera) add(...d.camera.position);
  seen.forEach((q) => fit.expandByPoint(q));
  if (model && d.home_joints) linkFrames(model.dh, d.home_joints).forEach((m) => fit.expandByPoint(new THREE.Vector3().setFromMatrixPosition(m)));
  d.objects.forEach((o) => add(o.x_mm, o.y_mm, o.z_top_mm));
  d.places.filter((p) => !p.problem).forEach((p) => add(p.x_mm, p.y_mm, p.z_mm));
  const ball = fit.getBoundingSphere(new THREE.Sphere());
  const half = Math.atan(Math.tan((eye.fov * Math.PI) / 360) * Math.min(1, eye.aspect));  // 좁은 쪽 화각의 절반
  const far = (ball.radius / Math.sin(half)) * 0.85;  // 공으로 어림한 크기라 조금 당겨 본다
  controls.target.copy(ball.center);
  eye.position.copy(ball.center).addScaledVector(new THREE.Vector3(-0.25, -0.85, 0.5).normalize(), far);
  eye.far = Math.max(20000, far * 4);
  eye.updateProjectionMatrix();
  controls.update();
}

/** 집는 자리나 놓는 자리를 거의 바로 위에서 가까이 본다. */
function aimAt(spot) {
  farOnly.visible = false;
  nearOnly.visible = true;
  controls.target.set(spot.x_mm, spot.y_mm, spot.z_mm);
  eye.position.set(spot.x_mm - 40, spot.y_mm - 110, spot.z_mm + 330);
  controls.update();
  render();
  view.scrollIntoView({ block: "center" });
}

const fmt = (a) => a.map((n) => Number(n).toFixed(1)).join(", ");

const JAW_STATE = { ok: "", wide: " (물체 위로 내려감)", miss: " (닿지 않음)", near: " (열 때 옆 물체에 닿을 수 있음)" };

/** 표에 낼 한 줄: 물체 bbox 크기와 턱마다 방향, 가운데에서 닿는 곳까지의 거리. */
function graspText(spot) {
  const jaws = spot.jaws.map((j) => `턱 ${j.no} ${j.deg}° 방향 ${j.touch_mm} mm${JAW_STATE[j.state]}`).join(", ");
  return `가운데 (${fmt([spot.x_mm, spot.y_mm])}), 손가락 끝 Z ${fmt([spot.z_mm])} mm · 물체 ${fmt([spot.box.long_mm])} × ${fmt([spot.box.short_mm])} mm · 닿는 곳: ${jaws}`;
}

function writeLegend(d) {
  const target = d.objects.find((o) => o.target), g = gripper && d.gripper;
  const rows = [
    [gripper ? "로봇 손가락 끝" : "로봇 툴 끝", tool.visible ? `${fmt([tool.position.x, tool.position.y, tool.position.z])} mm (${tool.userData.what})` : "촬영 대기 자세가 저장되어 있지 않습니다"],
    ["그리퍼", g ? `길이 ${g.length_mm} mm(플랜지 면 → 손가락 끝) · 첫 턱 방향 ${g.jaw_offset_deg}°(도구 X축에서) · 턱 안쪽 원 ${g.open_mm} mm(벌림), ${g.closed_mm} mm(닫음) · 경로 재생 때 ${d.grip_at}번에서 닫고 ${d.release_at}번에서 엽니다` : "그리지 않았습니다"],
    ["카메라", d.camera ? `${fmt(d.camera.position)} mm · 보는 방향 ${fmt(d.camera.look)} · ${d.camera.on_wrist ? "손목 카메라(촬영 대기 자세의 자리. 경로 재생 때 로봇과 함께 움직입니다)" : "고정 카메라"}` : "T_base_cam.json을 읽지 못했습니다"],
    ["찍힌 범위", photo ? `찍은 사진을 작업대 높이에 펼쳤습니다. 높이가 있는 물체는 사진에서 바깥쪽으로 밀려 보입니다${cut ? ". 경로 재생 때 사진 속 목표 물체도 함께 옮겨집니다" : ""}` : "사진이 없거나 카메라가 아래를 보지 않아 테두리만 그렸습니다"],
    ["물체", `${d.objects.length}개${target ? ` · 목표 ${target.class} (${fmt([target.x_mm, target.y_mm, target.z_top_mm])}) mm` : ""}`],
    ...(d.grasp ? [["집는 자리", `${graspText(d.grasp.pick)} · 보정 (${fmt(d.grasp.shift_mm)}) mm를 더한 자리`], ["놓는 자리", graspText(d.grasp.place)]] : []),
    ["경로", d.path.length ? `경유점 ${d.path.length}개${d.slot ? ` → 놓을 곳 ${d.slot.name}` : ""}` : "아직 만들지 않았습니다"],
  ];
  legend.replaceChildren(...rows.map(([k, v]) => {
    const tr = document.createElement("tr");
    const th = document.createElement("th"), td = document.createElement("td");
    th.scope = "row";
    th.textContent = k;
    td.textContent = v;
    tr.append(th, td);
    return tr;
  }));
}

function show(kind, text) {
  box.className = `notice ${kind}`;
  box.textContent = text;
  box.hidden = !text;
}

async function load() {
  let reply;
  try {
    reply = await (await fetch("/api/twin")).json();
  } catch {
    reply = { ok: false, reason: "앱 서버에 연결하지 못했습니다." };
  }
  if (!reply.ok) return show("fail", reply.reason);
  drawn += 1;
  playing = false;
  document.getElementById("twin-play").disabled = false;
  data = reply;
  scene.remove(world);
  if (photo) {
    photo.material.map.dispose();
    photo.geometry.dispose();
    photo = null;
    if (cut) cut.alphaMap.dispose();
    cut = null;
  }
  world = new THREE.Group();
  farOnly = new THREE.Group();
  nearOnly = new THREE.Group();
  world.add(farOnly, nearOnly);
  scene.add(world);
  const z0 = floorZ = tableZ(data);
  await loadModel();
  addWorkspace(data, z0);
  addBoxes(data.obstacles || [], z0);
  addRobot(data);
  addCamera(data, z0);
  if (model && data.home_joints) setJoints(data.home_joints, "촬영 대기 자세");
  else placeTool(data.home, "촬영 대기 자세(저장값)");  // 로봇 모양을 그릴 수 없으면 툴 끝만
  addObjects(data.objects, z0);
  addPath(data.path);
  addGrasp(data.grasp, data.gripper);
  addPlaces(data.places, data.slot);
  ["pick", "place"].forEach((key) => { document.getElementById(`twin-${key}`).disabled = !data.grasp; });
  photoBox.hidden = !data.photo;
  if (data.photo) photoBox.querySelector("img").src = `/api/image/${data.photo}?t=${Date.now()}`;
  writeLegend(data);
  show("info", data.notes.join(" "));
  resize();
  aim(data, z0);
  render();
}

async function readRobot() {
  const reply = await (await fetch("/api/test/robot", { method: "POST", headers: { "Content-Type": "application/json" }, body: "{}" })).json();
  if (!reply.ok) return show("fail", reply.reason);
  if (model && data.real) setJoints(reply.joints_deg, "지금 자세");  // 실제 장비: 로봇이 준 관절값 그대로
  else placeTool(reply.tool_pose, "지금 자세");
  writeLegend(data);
  show("ok", "로봇 자세를 읽었습니다. 로봇은 움직이지 않았습니다.");
  render();
}

/** 진짜 로봇이 다음 경유점으로 떠날 때마다 화면 속 로봇도 같은 곳으로 간다. 실제 위치를 읽은 것이 아니라 계획한 경로와 예상 시간이다. */
let nowJoints = null, grabbed = null;
function followTo(stop, seconds) {
  if (!model || !data || !data.home_joints || !data.path_joints.length) return;
  const to = stop >= 1 && stop <= data.path_joints.length ? data.path_joints[stop - 1] : data.home_joints;
  if (stop === 1 || !nowJoints) [nowJoints, grabbed] = [data.home_joints, null];
  if (stop === 1) resetHeld();
  const from = nowJoints, began = performance.now(), ms = Math.max(300, seconds * 1000), version = drawn, name = stop >= 1 && data.path[stop - 1] ? `${stop} ${data.path[stop - 1].name}` : "촬영 대기 자세";
  const open = gripper ? gripper.shape.open_mm / 2 : 0, target = data.objects.find((o) => o.target);
  followTo.turn = (followTo.turn || 0) + 1;
  const turn = followTo.turn;
  const step = () => {
    if (version !== drawn || turn !== followTo.turn) return;
    const k = Math.min(1, (performance.now() - began) / ms);
    nowJoints = from.map((v, i) => v + (to[i] - v) * k);
    setJoints(nowJoints, name);
    if (grabbed && held) {
      scratch.multiplyMatrices(tipFrame, grabbed).decompose(held.box.position, held.box.quaternion, held.box.scale);
      held.text.position.copy(held.box.position).z += held.up;
      if (cut) placePatch(scratch);
    }
    if (k === 1 && gripper && stop === data.grip_at) {
      setJaws(Math.min(open, Math.max(gripper.shape.closed_mm / 2, target ? target.short_mm / 2 : 0)));
      if (held) {
        held.box.updateMatrix();
        grabbed = tipFrame.clone().invert().multiply(held.box.matrix);
      }
    }
    if (k === 1 && gripper && stop === data.release_at) [grabbed] = [null, setJaws(open)];
    render();
    if (k < 1) requestAnimationFrame(step);
  };
  requestAnimationFrame(step);
}
window.addEventListener("twin-follow", (e) => { loading = loading.then(() => followTo(e.detail.stop, e.detail.seconds)); });
window.addEventListener("twin-start", () => {  // 연습 모드: 경로를 한 번 재생한다. 못 그리면 바로 끝났다고 알린다
  loading = loading.then(() => {
    play();
    if (!playing) window.dispatchEvent(new Event("twin-done"));
  });
});

let loading = Promise.resolve();
/** 겹쳐 부르면 앞 그리기가 끝난 뒤 다시 그린다. 함께 돌면 같은 물체가 두 번 그려진다. */
function reload() {
  loading = loading.then(load);
}

new ResizeObserver(resize).observe(view);
window.addEventListener("twin-changed", reload);
document.getElementById("twin-reload").addEventListener("click", reload);
document.getElementById("twin-all").addEventListener("click", () => {
  if (!data) return;
  aim(data, floorZ);
  render();
});
document.getElementById("twin-pick").addEventListener("click", () => aimAt(data.grasp.pick));
document.getElementById("twin-place").addEventListener("click", () => aimAt(data.grasp.place));
document.getElementById("twin-robot").addEventListener("click", () => data && readRobot());
document.getElementById("twin-play").addEventListener("click", () => data && play());
reload();
