// 조색 로봇 디지털 트윈 (12-29). 서버 /api/state 를 0.2초마다 읽어 그린다. 로봇에 명령은 안 보낸다.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import URDFLoader from 'urdf-loader';

const $ = s => document.querySelector(s);
const CAM = `${location.protocol}//${location.hostname}:8765`;
const JOINTS = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6'];
const STEP_NAMES = {water: '물 튜브 → MIX', blank: '기준(물) 재기', funnel: '깔때기 올리기', pour: '색소 붓기',
  funnel_off: '깔때기 빼기', stir: '젓기', measure: '색 재기', fix: '보정 판단', cap: '뚜껑 얹기'};
const DYE_COLOR = {R: '#d3212d', B: '#1f5fd6', Y: '#f2c31a', W: '#bfe3ff'};
const DYE_NAME = {R: '빨강', B: '파랑', Y: '노랑', W: '물'};
const GRIP = {tube: 148, top: 155};
const ML_TO_MM = 1.75;            // 50mL 튜브 안지름 약 27mm
const TUBE_STEPS = {W: ['water', 'pour', 'fix'], R: ['pour', 'fix'], B: ['pour', 'fix'], Y: ['pour', 'fix']};
const OBJ_STEPS = {funnel: ['funnel', 'funnel_off', 'fix'], rod: ['stir', 'fix'], cap: ['cap']};

let S = null, SCENE = null, robot = null;

// ------------------------------------------------------------ 수학 (FAIRINO rx,ry,rz = Rz·Ry·Rx, mm)
function rotM(rx, ry, rz) {
  const [a, b, c] = [rx, ry, rz].map(THREE.MathUtils.degToRad);
  const ca = Math.cos(a), sa = Math.sin(a), cb = Math.cos(b), sb = Math.sin(b), cc = Math.cos(c), sc = Math.sin(c);
  return [[cc*cb, cc*sb*sa - sc*ca, cc*sb*ca + sc*sa], [sc*cb, sc*sb*sa + cc*ca, sc*sb*ca - cc*sa], [-sb, cb*sa, cb*ca]];
}
function toolMatrix(tcp) {           // 플랜지 자세 → THREE.Matrix4 (m)
  const R = rotM(tcp[3], tcp[4], tcp[5]);
  return new THREE.Matrix4().set(R[0][0], R[0][1], R[0][2], tcp[0]/1000, R[1][0], R[1][1], R[1][2], tcp[1]/1000,
    R[2][0], R[2][1], R[2][2], tcp[2]/1000, 0, 0, 0, 1);
}
function gripMatrix(tcp, mm) {       // 손가락 자리 (공구 z 로 mm 앞)
  return toolMatrix(tcp).multiply(new THREE.Matrix4().makeTranslation(0, 0, mm/1000));
}
const upright = p => new THREE.Matrix4().makeTranslation(p[0]/1000, p[1]/1000, p[2]/1000);
const dist3 = (a, b) => Math.hypot(a[0]-b[0], a[1]-b[1], a[2]-b[2]);
const aToRgb = A => A.map(a => Math.round(Math.max(0, Math.min(255, 255 * Math.pow(10, -Math.max(0, a))))));   // 물 = 흰색
const FULL = {R: 30, B: 30, Y: 30, W: 25};   // 12-30: 색소는 30mL 로 채움
const rgbToA = rgb => rgb.map(v => -Math.log10(Math.max(4, v) / 255));
const css = rgb => `rgb(${rgb[0]},${rgb[1]},${rgb[2]})`;

// ------------------------------------------------------------ 3D
const viewport = $('#viewport');
const renderer = new THREE.WebGLRenderer({antialias: true});
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.setClearColor(0xe9eef4);
viewport.append(renderer.domElement);
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 50);
camera.up.set(0, 0, 1);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
scene.add(new THREE.HemisphereLight(0xffffff, 0x6b7a8f, 1.1));
const sun = new THREE.DirectionalLight(0xffffff, 0.9); sun.position.set(1.5, -2, 3); scene.add(sun);
const grid = new THREE.GridHelper(2.4, 24, 0x9baec3, 0xcdd8e3); grid.rotation.x = Math.PI/2; scene.add(grid);
scene.add(new THREE.AxesHelper(0.12));

function resetView() {
  camera.position.set(1.15, -1.25, 1.05);
  controls.target.set(-0.25, 0.25, 0.2);
  controls.update();
}
resetView();
$('#view-reset').onclick = resetView;
$('#twin-reset').onclick = async () => {
  if (!confirm('3D 물건 자리를 처음(랙·꽂이)으로 되돌릴까요? 실제 로봇은 안 움직여요')) return;
  await fetch('/api/twin_reset', {method: 'POST'});
};
new ResizeObserver(() => {
  const {width, height} = viewport.getBoundingClientRect();
  if (!width || !height) return;
  renderer.setSize(width, height); camera.aspect = width/height; camera.updateProjectionMatrix();
}).observe(viewport);

const loader = new URDFLoader();
loader.packages = {fairino_description: '/assets/fairino_description'};
loader.load('/assets/fairino_description/urdf/fairino5_v6.urdf', r => {
  robot = r; scene.add(robot);
  robot.traverse(o => {
    if (!o.isMesh) return;
    let l = o; while (l && !l.isURDFLink) l = l.parent;
    const name = l ? l.name : '';
    if (name === 'tool_tcp_point') { o.visible = false; return; }      // 손가락 끝은 아래 빨간 점으로
    if (name.startsWith('tool_')) {                                    // 그리퍼·카메라는 URDF 색 그대로
      const c = o.material && o.material.color ? o.material.color.clone() : new THREE.Color(0x4c525c);
      o.material = new THREE.MeshStandardMaterial({color: c, metalness: .1, roughness: .7});
    } else o.material = new THREE.MeshStandardMaterial({color: 0xdfe4ea, metalness: .2, roughness: .6});
  });
  $('#twin-note').textContent = '마우스: 돌리기 / 휠: 확대 / 오른쪽: 이동';
}, undefined, e => { $('#twin-note').textContent = 'FR5 모델을 못 불러왔어요 (인터넷·서버 확인)'; console.error(e); });

// 손가락 끝 표시
const tip = new THREE.Mesh(new THREE.SphereGeometry(0.008), new THREE.MeshStandardMaterial({color: 0xef5d5d}));
const tipAxes = new THREE.AxesHelper(0.06);
scene.add(tip, tipAxes); tip.visible = tipAxes.visible = false;

// ------------------------------------------------------------ 셀 물건
const glass = new THREE.MeshStandardMaterial({color: 0xffffff, transparent: true, opacity: 0.28, roughness: .1});
function makeTube(label) {
  const g = new THREE.Group();
  const body = new THREE.Mesh(new THREE.CylinderGeometry(0.0145, 0.0145, 0.115, 24, 1, true).rotateX(Math.PI/2), glass);
  body.position.z = -0.0425;                  // 튜브 115mm: 잡는 점 위 15mm, 아래 100mm (랙 위로 30mm 나옴)
  const liquid = new THREE.Mesh(new THREE.CylinderGeometry(0.0135, 0.0135, 1, 24).rotateX(Math.PI/2),
    new THREE.MeshStandardMaterial({color: 0x88ccff, transparent: true, opacity: 0.9}));
  const rim = new THREE.Mesh(new THREE.TorusGeometry(0.0145, 0.0012, 8, 32), new THREE.MeshStandardMaterial({color: 0xcfd6de}));
  rim.position.z = 0.015;                     // 뚜껑 없음: 입구 테두리만
  g.add(body, rim, liquid);
  g.userData = {liquid, label};
  return g;
}
function setLiquid(tube, ml, color) {
  const h = Math.max(0.0005, Math.min(0.11, ml * ML_TO_MM / 1000));
  tube.userData.liquid.scale.set(1, 1, h);
  tube.userData.liquid.position.z = -0.100 + h/2;
  tube.userData.liquid.material.color.set(color);
  tube.userData.liquid.visible = ml > 0.05;
}
function makeFunnel() {
  const g = new THREE.Group();
  const m = new THREE.MeshStandardMaterial({color: 0xf5f5f5, transparent: true, opacity: .85, side: THREE.DoubleSide});
  const cone = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.006, 0.055, 32, 1, true).rotateX(Math.PI/2), m);
  cone.position.z = -0.032;
  const stem = new THREE.Mesh(new THREE.CylinderGeometry(0.005, 0.004, 0.04, 16).rotateX(Math.PI/2), m);
  stem.position.z = -0.079;
  const bar = new THREE.Mesh(new THREE.BoxGeometry(0.09, 0.008, 0.008), new THREE.MeshStandardMaterial({color: 0x8a96a8}));
  g.add(cone, stem, bar);
  return g;
}
function makeRod() {
  const g = new THREE.Group();
  const block = new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.03, 0.03), new THREE.MeshStandardMaterial({color: 0x46536a}));
  const rod = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.004, 0.17, 12).rotateX(Math.PI/2),
    new THREE.MeshStandardMaterial({color: 0xc9d2dc}));
  rod.position.z = -0.1;
  g.add(block, rod);
  return g;
}
function makeCap() {
  return new THREE.Mesh(new THREE.CylinderGeometry(0.0155, 0.0155, 0.014, 28).rotateX(Math.PI/2),
    new THREE.MeshStandardMaterial({color: 0x1d7a73}));
}

// 물건: 자리·잡기는 서버(twin.py)가 그리퍼 실제 위치로 판단해서 보내 줌. 여기선 그리기만
const OBJ = {};
const MAKE = {tube: makeTube, funnel: makeFunnel, rod: makeRod, cap: makeCap};
function matFromMm(P) {
  return new THREE.Matrix4().set(P[0][0], P[0][1], P[0][2], P[0][3]/1000, P[1][0], P[1][1], P[1][2], P[1][3]/1000,
    P[2][0], P[2][1], P[2][2], P[2][3]/1000, 0, 0, 0, 1);
}
function setGlow(mesh, color) {
  mesh.traverse(m => { if (m.isMesh && m.material && m.material.emissive) { m.material.emissive.set(color || 0x000000); m.material.emissiveIntensity = color ? 0.45 : 0; } });
}
function syncObjects(tw) {
  if (!tw || !tw.objects) return;
  for (const [k, d] of Object.entries(tw.objects)) {
    let o = OBJ[k];
    if (!o) {
      const mk = MAKE[d.kind];
      if (!mk) continue;
      const mesh = mk(k.replace('tube_', ''));
      mesh.traverse(m => { if (m.isMesh) m.material = m.material.clone(); });
      mesh.matrixAutoUpdate = false; scene.add(mesh);
      o = OBJ[k] = {mesh, glow: null};
    }
    Object.assign(o, d);
    o.mesh.matrix.copy(matFromMm(d.pose)); o.mesh.matrixWorldNeedsUpdate = true;
    const glow = d.held ? (d.check === 'ok' ? 0x2fbf71 : 0xe0a020) : null;
    if (glow !== o.glow) { setGlow(o.mesh, glow); o.glow = glow; }
  }
}

// 튜브 랙 (12-29 잰 값): 256×110×70mm, 구멍 7×3 (지름 31, 사이 5 → 36mm 간격), 판 3층 같은 간격
// 꽂힌 자리들이 한 줄(row)에 있다고 보고, 줄 방향·칸 번호를 자리 xy 로 맞춘다
const RACK = {L: 0.256, W: 0.110, H: 0.070, cols: 7, rows: 3, hole_d: 0.031, pitch: 0.036, thick: 0.004, row: 1};
function makeRack(r) {
  const g = new THREE.Group();
  const H = r.holes.map(h => new THREE.Vector2(h[0]/1000, h[1]/1000));
  let dir = new THREE.Vector2(1, 0);
  if (H.length > 1) dir = H[H.length - 1].clone().sub(H[0]).normalize();
  let nrm = new THREE.Vector2(-dir.y, dir.x);
  const mid = H.reduce((a, b) => a.add(b.clone()), new THREE.Vector2()).multiplyScalar(1 / H.length);
  if (mid.dot(nrm) < 0) { dir.negate(); nrm.negate(); }     // 랙 y+ = 로봇에서 먼 쪽 → row 0 = 로봇 쪽 줄
  const s = H.map(h => h.dot(dir)), smin = Math.min(...s), span = Math.round((Math.max(...s) - smin) / RACK.pitch);
  const c0 = Math.max(0, Math.floor((RACK.cols - 1 - span) / 2));          // 꽂힌 자리들을 가운데 칸에
  const colX = c => (c - (RACK.cols - 1) / 2) * RACK.pitch, rowY = q => (q - (RACK.rows - 1) / 2) * RACK.pitch;
  const n0 = H.map(h => h.dot(nrm)).reduce((a, b) => a + b, 0) / H.length;
  const cAlong = smin - colX(c0), cAcross = n0 - rowY(r.row ?? 0);           // 랙 가운데
  const center = dir.clone().multiplyScalar(cAlong).add(nrm.clone().multiplyScalar(cAcross));
  const mat = new THREE.MeshStandardMaterial({color: 0xf7f8fa, roughness: .6, side: THREE.DoubleSide});
  const hx = RACK.L / 2, hy = RACK.W / 2;
  const plate = (z, holeR) => {
    const sh = new THREE.Shape();
    sh.moveTo(-hx, -hy); sh.lineTo(hx, -hy); sh.lineTo(hx, hy); sh.lineTo(-hx, hy); sh.lineTo(-hx, -hy);
    for (let c = 0; c < RACK.cols; c++) for (let q = 0; q < RACK.rows; q++) {
      const hp = new THREE.Path(); hp.absarc(colX(c), rowY(q), holeR, 0, Math.PI * 2, true); sh.holes.push(hp);
    }
    const m = new THREE.Mesh(new THREE.ExtrudeGeometry(sh, {depth: RACK.thick, bevelEnabled: false}), mat);
    m.position.z = z; g.add(m);
  };
  plate(0, 0.006);                                         // 바닥판 (작은 구멍)
  plate(RACK.H / 2 - RACK.thick / 2, RACK.hole_d / 2);     // 가운데판
  plate(RACK.H - RACK.thick, RACK.hole_d / 2);             // 윗판
  for (const sx of [-1, 1]) {                              // 양 끝 옆판
    const wall = new THREE.Mesh(new THREE.BoxGeometry(RACK.thick, RACK.W, RACK.H).translate(0, 0, RACK.H / 2), mat);
    wall.position.x = sx * (hx - RACK.thick / 2); g.add(wall);
  }
  g.rotation.z = Math.atan2(dir.y, dir.x);
  g.position.set(center.x, center.y, r.bottom / 1000);
  return g;
}

function doneSteps(st) {
  const steps = st.steps || [];
  if (st.state === 'done') return new Set(steps);
  const i = steps.indexOf(st.step);
  return new Set(i < 0 ? [] : steps.slice(0, i));
}

async function loadScene() {
  SCENE = await (await fetch('/api/scene')).json();
  for (const r of SCENE.racks || []) if (r.holes.length) scene.add(makeRack(r));
}

// ------------------------------------------------------------ 색
function mixA(st) {
  const m = S.model;
  if (!m || !m.K) return null;
  const now = st.now || {};
  const base = m.base_ml || 20;
  const V = base + Object.values(now).reduce((a, b) => a + b, 0);
  const A = [0, 0, 0];
  (m.dyes || ['R', 'B', 'Y']).forEach((d, i) => { const f = (now[d] || 0) / V; for (let c = 0; c < 3; c++) A[c] += f * m.K[i][c]; });
  return A;
}

// ------------------------------------------------------------ 화면 갱신
function chip(el, cls, text) { el.className = `chip ${cls}`; el.textContent = text; }
function fmtA(A) { return A ? A.map(v => v.toFixed(3)).join(' · ') : '—'; }

function render(st) {
  const r = S.robot;
  chip($('#chip-robot'), r.ok ? 'ok' : 'bad', r.ok ? '로봇 연결' : `로봇: ${r.err || '대기'}`);
  const cs = {idle: ['', '사이클 대기'], running: ['run', '사이클 진행 중'], done: ['ok', '사이클 끝'], failed: ['bad', '사이클 멈춤']}[st.state || 'idle'];
  chip($('#chip-cycle'), cs[0], cs[1]);
  $('#clock').textContent = new Date().toLocaleTimeString('ko-KR');

  // 관절
  const j = r.joints_deg, t = r.tcp;
  $('#joints').innerHTML = JOINTS.map((n, i) => `<div><b>${n}</b>${j ? j[i].toFixed(1) + '°' : '—'}</div>`).join('') +
    `<div><b>TCP</b>${t ? t.slice(0, 3).map(v => v.toFixed(0)).join(', ') + ' mm' : '—'}</div>`;
  if (robot && j) JOINTS.forEach((n, i) => robot.setJointValue(n, THREE.MathUtils.degToRad(j[i])));
  if (t) {
    tip.visible = tipAxes.visible = true;
    tip.position.setFromMatrixPosition(gripMatrix(t, GRIP.top));
    tipAxes.matrixAutoUpdate = false; tipAxes.matrix.copy(toolMatrix(t)); tipAxes.matrixWorldNeedsUpdate = true;
  }

  // 물건 (서버가 그리퍼로 판단) + 그리퍼 상태
  const tw = S.twin || {};
  syncObjects(tw);
  const gp = tw.grip || {};
  const gtxt = gp.pct == null ? `그리퍼: ${gp.err || '못 읽음'} (단계로만 표시)`
    : `그리퍼 ${gp.state} ${gp.width}mm (${gp.pct}%)` + (gp.held ? ` · ${gp.ok ? '잡음 ✓' : '잡음 ?'} ${gp.held}` : '');
  chip($('#chip-grip'), gp.pct == null ? 'bad' : gp.held ? (gp.ok ? 'ok' : 'run') : '', gtxt);
  $('#twin-msg').textContent = (tw.events || []).slice(-3).join('  ·  ') || gp.msg || '';

  // 튜브 액체
  const tubes = S.tubes || {};
  const A = (st.last && st.last.A && doneSteps(st).has('measure')) ? st.last.A : mixA(st);
  const mixColor = A ? css(aToRgb(A)) : DYE_COLOR.W;
  for (const src of ['R', 'B', 'Y', 'W']) {
    const o = OBJ[`tube_${src}`];
    if (!o) continue;
    if (src === 'W') {
      const atMix = o.at === 'mix' || (o.held && doneSteps(st).has('water'));
      const v = atMix ? 20 + Object.values(st.now || {}).reduce((a, b) => a + b, 0) : 20;
      setLiquid(o.mesh, v, atMix ? mixColor : DYE_COLOR.W);
    } else setLiquid(o.mesh, tubes[src] ?? 25, DYE_COLOR[src]);
  }

  // 목표 · 결과
  const label = st.label || '';
  const demo = (S.demo || {})[label] || (S.picks || {})[label];
  $('#label').textContent = label ? `${label}${demo ? ' · ' + demo.name : ''}` : '사이클을 돌리면 나와요';
  const fromCycle = !!demo && (st.state === 'running' || !PICK.sel);   // 색상환을 만지는 중이면 고른 색을 보여 줌
  const tA = fromCycle ? demo.target_a : (PICK.sel ? PICK.sel.r.A : null);
  $('#target-label').textContent = fromCycle ? `목표 (${label})` : '목표 (만들 수 있는 색)';
  if (demo && demo.pick_a && !PICK.sel) { $('#sw-pick').style.background = css(aToRgb(demo.pick_a)); $('#a-pick').textContent = `A ${fmtA(demo.pick_a)}`; }
  const mA = st.last && st.last.A ? st.last.A : null;
  $('#sw-target').style.background = tA ? css(aToRgb(tA)) : '#333';
  $('#sw-meas').style.background = mA ? css(aToRgb(mA)) : (A && st.state === 'running' ? css(aToRgb(A)) : '#333');
  $('#a-target').textContent = tA ? `A ${fmtA(tA)}` : '—';
  $('#a-meas').textContent = mA ? `A ${fmtA(mA)}` : (A && st.state === 'running' ? '(예상) A ' + fmtA(A) : '—');
  const vd = $('#verdict');
  if (fromCycle && tA && mA) {
    const e = Math.sqrt(tA.reduce((s, v, i) => s + (v - mA[i]) ** 2, 0) / 3);
    vd.className = `sw-vs ${e <= 0.02 ? 'ok' : 'bad'}`; vd.textContent = e <= 0.02 ? `목표와 맞음 ✓ (차이 ${e.toFixed(3)})` : `목표와 차이 ${e.toFixed(3)}`;
  } else { vd.className = 'sw-vs'; vd.textContent = ''; }
  $('#recipe').innerHTML = (st.pour || []).map(p => `<span><i class="dot" style="background:${DYE_COLOR[p.src]}"></i>${DYE_NAME[p.src]} ${p.ml}mL</span>`).join('') +
    Object.entries(st.now || {}).filter(([, v]) => v > 0).map(([d, v]) => `<span>넣음 ${DYE_NAME[d]} ${v}mL</span>`).join('');

  // 단계
  const done = doneSteps(st);
  $('#steps').innerHTML = (st.steps || []).map(s => {
    const cls = done.has(s) ? 'done' : (s === st.step ? (st.state === 'failed' ? 'fail' : 'run') : '');
    const mark = cls === 'done' ? '✓' : cls === 'run' ? '●' : cls === 'fail' ? '✕' : '○';
    return `<li class="${cls}"><span class="mark">${mark}</span>${STEP_NAMES[s] || s}</li>`;
  }).join('') || '<li>아직 사이클 기록이 없어요</li>';
  $('#cycle-state').textContent = st.updated ? `${new Date(st.updated * 1000).toLocaleTimeString('ko-KR')} 갱신` : '';
  $('#now-sub').textContent = st.state === 'failed' ? `멈춤: ${st.error || ''}` : (st.sub || '');

  // 튜브 막대
  $('#tubes').innerHTML = ['R', 'B', 'Y', 'W'].map(d => {
    const v0 = tubes[d]; const v = v0 == null || v0 < 0 ? null : v0; const pct = v == null ? 0 : Math.max(0, Math.min(100, v / (FULL[d] || 25) * 100));
    return `<div class="tube-row"><span><i class="dot" style="background:${DYE_COLOR[d]}"></i>${DYE_NAME[d]}</span>` +
      `<div class="bar"><i style="width:${pct}%;background:${DYE_COLOR[d]}"></i></div><span>${v == null ? '—' : v + 'mL'}</span></div>`;
  }).join('');

  // 최근 측정
  $('#meas').innerHTML = (S.measures || []).slice().reverse().map(m =>
    `<tr><td><i class="dot" style="background:${css(aToRgb(m.A))}"></i>${m.label}</td><td>${m.time.slice(11, 16)}</td><td>A ${fmtA(m.A)}</td></tr>`).join('');
  const rn = S.run || {};
  const lines = (rn.tail && rn.tail.length && (rn.running || (rn.started && rn.started > (st.updated || 0) - 5))) ? rn.tail.slice(-60) : (st.log || []).slice(-60);
  const logEl = $('#log');
  const html = lines.map(l => {
    const cls = /멈춤|실패|끊|Error|Traceback/.test(l) ? 'err' : /끝|색:/.test(l) ? 'ok' : /시작/.test(l) ? 'start' : '';
    return `<div class="${cls}">${l.replace(/[<>&]/g, c => ({'<': '&lt;', '>': '&gt;', '&': '&amp;'}[c]))}</div>`;
  }).join('') || '<div>사이클을 돌리면 여기에 나와요</div>';
  if (logEl.dataset.h !== html) {
    const atBottom = logEl.scrollTop + logEl.clientHeight >= logEl.scrollHeight - 20;
    logEl.innerHTML = html; logEl.dataset.h = html;
    if (atBottom) logEl.scrollTop = logEl.scrollHeight;
  }
  $('#log-info').textContent = st.label ? `${st.label} · ${lines.length}줄` : '';
}


// ------------------------------------------------------------ 색상환 (만들 수 있는 색만 진하게)
// 로봇 붓기 제약: 색마다 0 또는 2.5mL 이상, 0.5mL 단위, 합계 10mL 이하 (물 20mL 에)
const PICK = {recipes: null, key: '', sel: null, chosen: null, err: null};
const R_STEP = 0.5, R_MIN = {R: 2.0, B: 2.0, Y: 2.5}, R_TOTAL = 10;   // 12-30 30mL 시험: 파랑 2mL(79.4°)는 됨, 노랑은 0→1.5 로 뛰어서 2.5 부터, 빨강 2mL(79°)부터
const wheel = $('#wheel'), wctx = wheel.getContext('2d');

function buildRecipes(m) {
  const out = [], n = Math.round(R_TOTAL / R_STEP);
  const ok = (v, d) => v === 0 || v >= R_MIN[d] - 1e-9;
  for (let a = 0; a <= n; a++) for (let b = 0; a + b <= n; b++) for (let c = 0; a + b + c <= n; c++) {
    const ml = {R: a * R_STEP, B: b * R_STEP, Y: c * R_STEP};
    if (!ok(ml.R, 'R') || !ok(ml.B, 'B') || !ok(ml.Y, 'Y')) continue;
    const V = (m.base_ml || 20) + ml.R + ml.B + ml.Y;
    const A = [0, 0, 0];
    (m.dyes || ['R', 'B', 'Y']).forEach((d, i) => { for (let k = 0; k < 3; k++) A[k] += ml[d] / V * m.K[i][k]; });
    out.push({ml, A});
  }
  return out;
}
function best(At) {
  let bi = null, be = Infinity;
  for (const r of PICK.recipes) {
    const e = (r.A[0] - At[0]) ** 2 + (r.A[1] - At[1]) ** 2 + (r.A[2] - At[2]) ** 2;
    if (e < be) { be = e; bi = r; }
  }
  return {r: bi, err: Math.sqrt(be / 3)};
}
function hsv(h, s, v) {          // h 0..360
  const f = n => { const k = (n + h / 60) % 6; return v - v * s * Math.max(0, Math.min(k, 4 - k, 1)); };
  return [f(5), f(3), f(1)].map(x => Math.round(x * 255));
}
function wheelColor(x, y) {      // 캔버스 좌표 → rgb (위 빨강, 시계 방향 마젠타·파랑·시안·초록·노랑)
  const W = wheel.width, c = W / 2, dx = x - c, dy = y - c, r = Math.hypot(dx, dy) / c;
  if (r > 1) return null;
  const cw = (Math.atan2(dx, -dy) * 180 / Math.PI + 360) % 360;
  return hsv((360 - cw) % 360, r, $('#val').value / 100);
}
function drawWheel() {
  if (!PICK.recipes) return;
  const W = wheel.width, img = wctx.createImageData(W, W), d = img.data, G = 2;
  const bg = [23, 30, 39];
  for (let y = 0; y < W; y += G) for (let x = 0; x < W; x += G) {
    const rgb = wheelColor(x + G / 2, y + G / 2);
    if (!rgb) continue;
    const e = best(rgbToA(rgb)).err;
    const fade = Math.max(0, Math.min(1, (e - 0.035) / 0.1)) * 0.72;   // 0.035 안쪽은 그대로, 멀수록 흐리게
    const px = rgb.map((v, i) => Math.round(v * (1 - fade) + bg[i] * fade));
    for (let yy = y; yy < Math.min(W, y + G); yy++) for (let xx = x; xx < Math.min(W, x + G); xx++) {
      const o = (yy * W + xx) * 4; d[o] = px[0]; d[o + 1] = px[1]; d[o + 2] = px[2]; d[o + 3] = 255;
    }
  }
  wctx.putImageData(img, 0, 0);
  if (PICK.sel) {
    wctx.beginPath(); wctx.arc(PICK.sel.x, PICK.sel.y, 7, 0, 7);
    wctx.lineWidth = 2.5; wctx.strokeStyle = '#000'; wctx.stroke();
    wctx.lineWidth = 1.2; wctx.strokeStyle = '#fff'; wctx.stroke();
  }
}
function pourText(ml) { return ['R', 'B', 'Y'].filter(d => ml[d] > 0).map(d => `${d}=${ml[d]}`).join(','); }
function choose(x, y) {
  const rgb = wheelColor(x, y);
  if (!rgb || !PICK.recipes) return;
  const pickA = rgbToA(rgb), b = best(pickA);
  PICK.sel = {x, y, rgb, pickA, r: b.r, err: b.err};
  $('#sw-pick').style.background = css(rgb);
  $('#a-pick').textContent = `A ${fmtA(pickA)}`;
  const ml = b.r.ml, txt = ['R', 'B', 'Y'].filter(d => ml[d] > 0).map(d => `${DYE_NAME[d]} ${ml[d]}mL`).join(' + ') || '색소 없음 (물만)';
  const how = b.err <= 0.035 ? '거의 같게 만들 수 있어요' : b.err <= 0.08 ? '비슷하게 만들 수 있어요' : '<span class="bad">많이 달라요 (만들 수 있는 색에서 멀어요)</span>';
  $('#pick-recipe').innerHTML = `레시피: 물 20mL + ${txt} · 예상 차이 ${b.err.toFixed(3)} · ${how}`;
  if (!PICK.chosen) { $('#sw-target').style.background = css(aToRgb(b.r.A)); $('#a-target').textContent = `A ${fmtA(b.r.A)}`; }
  $('#pick-use').disabled = !pourText(ml);
  drawWheel();
}
function camTarget(A) {          // fix 가 비교할 카메라 RGB (모델 기준 blank × 10^-A)
  const bl = (S.model && S.model.blank) || [141.5, 144, 140];
  return bl.map((v, i) => (v * Math.pow(10, -A[i])).toFixed(1)).join(',');
}
async function usePick() {
  const p = PICK.sel;
  if (!p) return;
  const t = new Date(), label = 'P' + String(t.getHours()).padStart(2, '0') + String(t.getMinutes()).padStart(2, '0');
  const pour = pourText(p.r.ml);
  const q = new URLSearchParams({label, pour, a: p.r.A.map(v => v.toFixed(4)).join(','), pick: p.pickA.map(v => v.toFixed(4)).join(',')});
  try {
    const r = await fetch('/api/pick?' + q, {cache: 'no-store'});
    if (!r.ok) throw new Error(r.status);
  } catch (e) { $('#pick-cmd').textContent = '저장 실패: ' + e; return; }
  PICK.chosen = {label, A: p.r.A, pour, target: camTarget(p.r.A)};
  fillRunColors(); $('#run-color').value = 'pick';
  $('#sw-target').style.background = css(aToRgb(p.r.A)); $('#a-target').textContent = `A ${fmtA(p.r.A)}`;
  $('#pick-cmd').textContent = `ros2 run cm_teach_test cycle --ros-args -p steps:=all -p pour:="${pour}" -p target:=${camTarget(p.r.A)} -p label:=${label}`;
  $('#pick-copy').disabled = false;
}
wheel.addEventListener('click', e => {
  const b = wheel.getBoundingClientRect();
  choose((e.clientX - b.left) * wheel.width / b.width, (e.clientY - b.top) * wheel.height / b.height);
});
$('#val').addEventListener('input', () => { drawWheel(); if (PICK.sel) choose(PICK.sel.x, PICK.sel.y); });
$('#pick-use').addEventListener('click', usePick);
$('#pick-copy').addEventListener('click', async () => {
  const t = $('#pick-cmd').textContent;
  try { await navigator.clipboard.writeText(t); $('#pick-copy').textContent = '복사됨 ✓'; }
  catch (e) { getSelection().selectAllChildren($('#pick-cmd')); $('#pick-copy').textContent = 'Ctrl+C 로 복사'; }
  setTimeout(() => { $('#pick-copy').textContent = '명령 복사'; }, 1500);
});
function updatePicker() {
  const m = S && S.model;
  if (!m || !m.K) return;
  const key = JSON.stringify([m.K, m.base_ml]);
  if (key !== PICK.key) { PICK.key = key; PICK.recipes = buildRecipes(m); drawWheel(); }
}


// ------------------------------------------------------------ 대시보드에서 실행 (cycle 을 서버가 띄움)
let runColorsKey = '';
function fillRunColors() {
  const sel = $('#run-color'), keep = sel.value;
  const demo = (S && S.demo) || {};
  const key = JSON.stringify([Object.keys(demo), PICK.chosen && PICK.chosen.label]);
  if (key === runColorsKey) return;
  runColorsKey = key;
  sel.innerHTML = '<option value="">— 실행할 색 —</option>' +
    (PICK.chosen ? `<option value="pick">고른 색 ${PICK.chosen.label} (${PICK.chosen.pour})</option>` : '') +
    Object.entries(demo).map(([k, d]) => `<option value="demo:${k}">${k} · ${d.name} (${String(d.pour).replace(/:\d+(\.\d+)?/g, '')})</option>`).join('');
  sel.value = [...sel.options].some(o => o.value === keep) ? keep : '';
}
function runSpec() {
  const v = $('#run-color').value;
  if (v === 'pick' && PICK.chosen) return {label: PICK.chosen.label, pour: PICK.chosen.pour, target: PICK.chosen.target};
  if (v.startsWith('demo:')) {
    const k = v.slice(5), d = S.demo[k];
    return {label: k, pour: String(d.pour).replace(/:\d+(\.\d+)?/g, ''), target: d.target_a ? camTarget(d.target_a) : ''};
  }
  return null;
}
function runMsg(t, bad) { const m = $('#run-msg'); m.textContent = t; m.className = 'run-msg' + (bad ? ' bad' : ''); }
async function post(url, data) {
  const r = await fetch(url, {method: 'POST', headers: {'Content-Type': 'application/x-www-form-urlencoded'}, body: new URLSearchParams(data)});
  return r.json();
}
$('#run-go').addEventListener('click', async () => {
  const sp = runSpec();
  if (!sp) return runMsg('실행할 색을 먼저 고르세요', true);
  const dry = $('#run-dry').checked;
  if (!dry) {
    const ans = prompt(`로봇이 움직여요: ${sp.label} (${sp.pour})\nMIX·튜브·깔때기·봉·뚜껑 자리, 카메라 고정, E-STOP 확인했으면 MOVE 입력`);
    if ((ans || '').trim() !== 'MOVE') return runMsg('취소했어요 (MOVE 를 안 쳐서 안 움직였어요)');
  }
  try {
    const r = await post('/api/run', {steps: 'all', ...sp, dry_run: dry ? '1' : '0'});
    if (!r.ok) return runMsg(r.msg || '실행 실패', true);
    runMsg(dry ? '연습 실행 (로봇 안 움직임)' : '실행 시작 — 비상시 E-STOP');
    $('#pick-cmd').textContent = r.cmd;
  } catch (e) { runMsg('서버에 못 보냄: ' + e, true); }
});
$('#run-stop').addEventListener('click', async () => {
  try { const r = await post('/api/stop', {}); runMsg(r.msg + (r.ok ? ' · 지금 하던 동작은 끝까지 갈 수 있어요, 급하면 E-STOP' : ''), !r.ok); }
  catch (e) { runMsg('서버에 못 보냄: ' + e, true); }
});
function updateRun() {
  fillRunColors();
  const rn = S.run || {};
  $('#run-go').disabled = !!rn.running;
  $('#run-stop').disabled = !rn.running;
  if (!rn.running && rn.rc != null && $('#run-msg').dataset.rc !== String(rn.started)) {
    $('#run-msg').dataset.rc = String(rn.started);
    runMsg(rn.rc === 0 ? '사이클이 끝났어요' : `사이클이 멈췄어요 (코드 ${rn.rc}) — 로그를 보세요`, rn.rc !== 0);
  }
}

// ------------------------------------------------------------ 튜브 남은 양 고치기 (data/color/tubes.json)
function tubeMsg(t, bad) { const m = $('#tube-msg'); m.textContent = t; m.style.color = bad ? 'var(--bad)' : 'var(--ok)'; setTimeout(() => { m.textContent = ''; }, 3000); }
$('#tube-edit').addEventListener('click', () => {
  const f = $('#tube-form'), t = (S && S.tubes) || {};
  f.hidden = !f.hidden;
  if (!f.hidden) f.querySelectorAll('input').forEach(i => { const v = t[i.dataset.k]; i.value = v == null || v < 0 ? '' : v; });
});
$('#tube-cancel').addEventListener('click', () => { $('#tube-form').hidden = true; });
$('#tube-full').addEventListener('click', () => { $('#tube-form').querySelectorAll('input').forEach(i => { i.value = FULL[i.dataset.k]; }); });
$('#tube-save').addEventListener('click', async () => {
  if (S && S.run && S.run.running && !confirm('사이클이 돌고 있어요. 그래도 남은 양을 바꿀까요?')) return;
  const data = {};
  $('#tube-form').querySelectorAll('input').forEach(i => { if (i.value !== '') data[i.dataset.k] = i.value; });
  try {
    const r = await post('/api/tubes', data);
    if (!r.ok) return tubeMsg(r.msg || '저장 실패', true);
    tubeMsg('저장했어요 ✓'); $('#tube-form').hidden = true;
  } catch (e) { tubeMsg('서버에 못 보냄', true); }
});

// ------------------------------------------------------------ STOP (StopMotion + 사이클 멈춤). E-STOP 이 아님
async function estop() {
  let box = $('#estop-msg');
  if (!box) { box = document.createElement('div'); box.id = 'estop-msg'; document.body.append(box); }
  box.style.display = 'block'; box.textContent = 'STOP 보내는 중…';
  try {
    const r = await (await fetch('/api/estop', {method: 'POST'})).json();
    box.textContent = (r.ok ? 'STOP 보냄 ✓ ' : 'STOP 확인 안 됨 — E-STOP 누르세요! ') + (r.msg || '');
  } catch (e) { box.textContent = '대시보드 서버에 못 보냄 — E-STOP 누르세요!'; }
  setTimeout(() => { box.style.display = 'none'; }, 8000);
}
$('#estop').addEventListener('click', estop);
document.addEventListener('keydown', e => { if (e.key === 'Escape') estop(); });

async function poll() {
  try {
    S = await (await fetch('/api/state', {cache: 'no-store'})).json();
    updatePicker();
    updateRun();
    render(S.status || {});
  } catch (e) { chip($('#chip-robot'), 'bad', '대시보드 서버 끊김'); }
  setTimeout(poll, 200);
}

// ------------------------------------------------------------ 카메라
function startCam(name) {
  const img = $(`#cam-${name}`), off = $(`#${name}-off`);
  img.onload = () => { off.style.display = 'none'; };
  img.onerror = () => { off.style.display = 'flex'; setTimeout(() => { img.src = `${CAM}/${name}.mjpg?t=${Date.now()}`; }, 3000); };
  img.src = `${CAM}/${name}.mjpg`;
}
async function camInfo() {
  try {
    const info = await (await fetch(`${CAM}/info`, {cache: 'no-store'})).json();
    for (const n of ['d435', 'c922']) {
      const c = info[n];
      chip($(`#chip-${n}`), c && c.ok ? 'ok' : 'bad', `${n.toUpperCase()}${c && c.ok ? '' : ': ' + ((c && c.err) || '없음')}`);
      $(`#${n}-info`).textContent = c ? `${c.w}x${c.h}${c.exposure ? ' · 노출 ' + c.exposure : ''}` : '';
    }
  } catch (e) { for (const n of ['d435', 'c922']) chip($(`#chip-${n}`), 'bad', `${n.toUpperCase()}: cam_server 꺼짐`); }
  setTimeout(camInfo, 2000);
}

function animate() { requestAnimationFrame(animate); controls.update(); renderer.render(scene, camera); }
animate();
startCam('c922'); startCam('d435'); camInfo();
loadScene().catch(e => console.error('장면', e)).finally(poll);
