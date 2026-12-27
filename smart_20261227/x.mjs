import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
const $ = id => document.getElementById(id); const QS = new URLSearchParams(location.search); let REPLAY = null;
const host = $('cgp'), R = new THREE.WebGLRenderer({antialias: true, preserveDrawingBuffer: true}); R.shadowMap.enabled = true; host.prepend(R.domElement);
const S = new THREE.Scene(); const BG = new THREE.Color(0xe9e4da); S.background = BG;
// ---------- 録画したカメラ（横の画角 62°、高さ HC、下向き PITCH）
const HFOV = 62, ASP = 16 / 9, VFOV = 2 * Math.atan(Math.tan(HFOV / 2 * Math.PI / 180) / ASP) * 180 / Math.PI;
const HC = .17, PITCH = 6.6 * Math.PI / 180;   // 立方体（3 cm）の写る大きさ 2 か所と地平線から求めた値
const rec = new THREE.PerspectiveCamera(VFOV, ASP, .01, 20); rec.position.set(0, HC, 0); rec.rotation.set(-PITCH, 0, 0, 'YXZ'); rec.updateMatrixWorld(true);
const cam = new THREE.PerspectiveCamera(VFOV, ASP, .01, 20);
const ctl = new OrbitControls(cam, R.domElement);
// 画像の位置 (u,v) を、高さ y の水平面へ戻す
function unproject(u, v, y) { const ray = new THREE.Raycaster(); ray.setFromCamera(new THREE.Vector2(u * 2 - 1, 1 - v * 2), rec); const t = (y - ray.ray.origin.y) / ray.ray.direction.y; return ray.ray.origin.clone().addScaledVector(ray.ray.direction, t); }
// カメラ座標（x 右・y 下・z 前、メートル）→ 仮想空間
function camToWorld(x, y, z) { return new THREE.Vector3(x, -y, -z).applyMatrix4(rec.matrixWorld); }
// ---------- 光と机
S.add(new THREE.HemisphereLight(0xffffff, 0x9a8f80, 1.7));
const sun = new THREE.DirectionalLight(0xffffff, 1.5); sun.position.set(-.4, 1.2, -.2); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, {left: -.6, right: .6, top: .6, bottom: -.9, near: .1, far: 3}); sun.target.position.set(0, 0, -.5); S.add(sun, sun.target);
const desk = new THREE.Mesh(new THREE.PlaneGeometry(3, 3), new THREE.MeshStandardMaterial({color: 0xf1efe9, roughness: .9})); desk.rotation.x = -Math.PI / 2; desk.position.z = -1; desk.receiveShadow = true; S.add(desk);
const M = (c, m = .2, r = .5) => new THREE.MeshStandardMaterial({color: c, metalness: m, roughness: r});
// ---------- 映像から決めた置き場所
let CUBE_START = unproject(.405, .765, 0).setY(.015);             // アームの前の立方体（指先から決め直す）
const BOX_H = .024, BOX_C = unproject(.765, .755, BOX_H);           // 台（青い本）の上面
let CUBE_END = unproject(.80, .83, BOX_H).setY(BOX_H + .015);      // 箱の上の立方体（指先から決め直す）
const ARM_AT = unproject(.41, .72, 0);
// 箱
const box = new THREE.Mesh(new THREE.BoxGeometry(.19, BOX_H, .14), M(0xeadcb8, 0, .85)); box.position.set(BOX_C.x, BOX_H / 2, BOX_C.z); box.rotation.y = -.15; box.castShadow = box.receiveShadow = true; S.add(box);
{ const lab = new THREE.Mesh(new THREE.BoxGeometry(.185, .004, .142), M(0x2f5f86, 0, .6)); lab.position.set(-.004, BOX_H / 2 - .001, 0); box.add(lab); }   // 青い表紙
// 立方体（白地に赤い絵）
function cubeTex() { const c = document.createElement('canvas'); c.width = c.height = 128; const g = c.getContext('2d'); g.fillStyle = '#f7f5f1'; g.fillRect(0, 0, 128, 128); g.fillStyle = '#e0503e'; g.beginPath(); g.ellipse(52, 70, 22, 28, -.3, 0, 7); g.fill(); g.beginPath(); g.ellipse(84, 66, 18, 24, .3, 0, 7); g.fill(); g.strokeStyle = '#ccc'; g.lineWidth = 4; g.strokeRect(2, 2, 124, 124); const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; return t; }
const cube = new THREE.Mesh(new THREE.BoxGeometry(.03, .03, .03), new THREE.MeshStandardMaterial({map: cubeTex(), roughness: .7})); cube.castShadow = true; S.add(cube);

// 立方体の最初の場所と、箱の上の置き場所（人の手の録画と同じ）
const CUBE_UV0 = [.457, .893], CUBE_UV1 = [.745, .725];   // 手本の録画で、つまむ前と置いた後の立方体の中心
CUBE_START.copy(unproject(...CUBE_UV0, .015)); CUBE_END.copy(unproject(...CUBE_UV1, BOX_H + .015));
// ---------- ロボットアーム（DOFBOT と同じ寸法・同じ角度の決め方）
const H = .1075, L = .08285, L3 = .07385, LG = .083, D = Math.PI / 180;
const GREEN = M(0x1fbf8a, .3, .45), BLACK = M(0x16181c, .2, .5), SILVER = M(0xb8bec8, .8, .3);
const bx = (w, h, d, m, par, y = 0) => { const o = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), m); o.position.y = y; o.castShadow = true; par.add(o); return o; };
const arm = new THREE.Group(); arm.position.copy(ARM_AT); S.add(arm);
bx(.11, .015, .11, BLACK, arm, .0075); { const c = new THREE.Mesh(new THREE.CylinderGeometry(.04, .045, .055, 32), BLACK); c.position.y = .0425; c.castShadow = true; arm.add(c); }
const yaw = new THREE.Group(); yaw.position.y = .07; arm.add(yaw); bx(.06, .035, .05, GREEN, yaw, 0);
const sh = new THREE.Group(); sh.position.y = H - .07; yaw.add(sh); bx(.03, .03, .04, BLACK, sh); for (const s of [-1, 1]) { const b = bx(.006, L, .028, GREEN, sh, L / 2); b.position.x = s * .02; }
const el = new THREE.Group(); el.position.y = L; sh.add(el); bx(.03, .03, .04, BLACK, el); for (const s of [-1, 1]) { const b = bx(.006, L, .028, GREEN, el, L / 2); b.position.x = s * .02; }
const wr = new THREE.Group(); wr.position.y = L; el.add(wr); bx(.03, .03, .04, BLACK, wr); bx(.04, L3 - .02, .03, GREEN, wr, L3 / 2); { const c = bx(.03, .025, .02, BLACK, wr, L3 * .55); c.position.z = -.025; }
const rot = new THREE.Group(); rot.position.y = L3; wr.add(rot); bx(.05, .015, .03, BLACK, rot);
const fing = [-1, 1].map(s => { const g = new THREE.Group(); rot.add(g); bx(.006, .07, .016, SILVER, g, .045); return g; });
const grasp = new THREE.Object3D(); grasp.position.y = LG; rot.add(grasp);
const GAP = [[30, 6.2], [50, 6.2], [70, 5.8], [90, 5.2], [110, 4.2], [131, 3.0], [135, 2.8], [145, 2.4]];
const gapAt = a => { if (a <= GAP[0][0]) return GAP[0][1]; for (let i = 1; i < GAP.length; i++) if (a <= GAP[i][0]) { const [a0, g0] = GAP[i - 1], [a1, g1] = GAP[i]; return g0 + (g1 - g0) * (a - a0) / (a1 - a0); } return 2.4; };
function setPose(p, holding) {
  yaw.rotation.y = (p[0] - 90) * D; sh.rotation.x = (90 - p[1]) * D; el.rotation.x = (90 - p[2]) * D; wr.rotation.x = (90 - p[3]) * D; rot.rotation.y = (p[4] - 90) * D;
  const g = Math.max(holding ? 3.0 : 0, gapAt(p[5])) / 100; fing[0].position.x = -g / 2 - .003; fing[1].position.x = g / 2 + .003;
}
// 逆運動学：アームの前方 r、高さ z（机から）、手先の傾き tilt（真下＝0°）→ 肩・ひじ・手首（実機の arm.py と同じ式）
function ik(r, z, tilt) {
  const A3 = (180 - tilt) * D, px = r - LG * Math.sin(A3), pz = z - LG * Math.cos(A3), wx = px - L3 * Math.sin(A3), wz = pz - L3 * Math.cos(A3) - H, d = Math.hypot(wx, wz);
  if (d > 2 * L) return null; const half = Math.acos(d / (2 * L)), dir = Math.atan2(wx, wz), A1 = dir - half, A2 = dir + half;
  const s = [90 - A1 / D, 90 - (A2 - A1) / D, 90 - (A3 - A2) / D].map(v => Math.round(v)); return s.every(v => v >= 0 && v <= 180) ? s : null;
}
function ikBest(r, z, prefer) { for (let k = 0; k <= 90; k++) for (const t of [prefer + k, prefer - k]) { if (t < 0 || t > 100) continue; const s = ik(r, z, t); if (s) return {s, tilt: t}; } return null; }
// 目標（仮想空間の点）→ 関節の角度
function solveAt(P, prefer = 0) { const loc = P.clone().sub(ARM_AT), r = Math.hypot(loc.x, loc.z), psi = Math.atan2(loc.x, loc.z) / D, b = ikBest(r, P.y, prefer); return b ? {base: Math.round(90 + psi), ...b, r} : {base: Math.round(90 + psi), s: null, r}; }
const up = (P, h) => P.clone().setY(P.y + h);
const BOX_R0 = 0, BOX_MOVED = 0;
const pk = solveAt(CUBE_START, 0), pkU = solveAt(up(CUBE_START, .06), 0), pl = solveAt(CUBE_END, 0), plU = solveAt(up(CUBE_END, .06), 0);
const REACH = true;
const OPEN = 30, CLOSE = 145;
const P = (sol, g, s5 = 90) => [sol.base, ...sol.s, s5, g];
// 実機に送った角度（逆運動学で求め、実機で使ったもの）
const RP = {pkU: [pkU.base, ...pkU.s], pk: [pk.base, ...pk.s], rotU: [pl.base, ...pkU.s], plU: [plU.base, ...plU.s], pl: [pl.base, ...pl.s]};   // 逆運動学で求めた角度
const Q = (k, g) => [...RP[k], 90, g];
const REST = [90, 90, 90, 90, 90, OPEN];
// 動きの段取り [名前, 目標の姿勢, 動く秒数, 止まる秒数]
// 実機の録画（2026-12-26 02:12）と同じ順番・同じ時間配分 [名前, 姿勢, 動き始め(秒), 動く秒数]
const PLAN = [
  ['まっすぐ立つ', REST, 1.0, 2.5], ['立方体の真上へ', Q('pkU', OPEN), 4.0, 3.0], ['降りる', Q('pk', OPEN), 7.5, 2.0],
  ['つかむ', Q('pk', CLOSE), 10.0, 1.0], ['少しゆるめる', Q('pk', 138), 11.3, .4], ['持ち上げる', Q('pkU', 138), 12.2, 2.5],
  ['台の方へ回る', Q('rotU', 138), 15.0, 3.0], ['台の上へ', Q('plU', 138), 18.3, 2.0], ['台の上へ降ろす', Q('pl', 138), 20.6, 2.0],
  ['放す', Q('pl', OPEN), 23.0, .8], ['上がる', Q('plU', OPEN), 24.2, 1.8], ['まっすぐに戻る', REST, 26.5, 3.0],
];
const KEYS = []; { let prev = [90, 80, 50, 50, 90, 30]; for (const [name, to, t0, mv] of PLAN) { KEYS.push({name, t0, t1: t0 + mv, from: prev, to}); prev = to; } }
const TEND = 31;
const ease = u => u * u * (3 - 2 * u);
function poseAt(t) { let p = [90, 80, 50, 50, 90, 30], cur = null; for (const k of KEYS) { if (t < k.t0) break; cur = k; const u = ease(Math.min(1, (t - k.t0) / Math.max(.01, k.t1 - k.t0))); p = k.from.map((a, i) => a + (k.to[i] - a) * u); } return {p, cur}; }
const kG = KEYS.find(k => k.name === 'つかむ'), kR = KEYS.find(k => k.name === '放す');
const tGrip = kG ? kG.t0 + (kG.t1 - kG.t0) * .7 : 1e9, tRel = kR ? kR.t0 + .1 : 1e9;
let relPos = null, relQ = null;
function cubeAt(t, p) {
  if (t < tGrip) { cube.position.copy(CUBE_START); cube.rotation.set(0, (pk.base - 90) * D, 0); return 'アームの前に置いてある'; }
  if (t < tRel) { S.updateMatrixWorld(true); grasp.getWorldPosition(cube.position); const q = rot.getWorldQuaternion(new THREE.Quaternion()); const e = new THREE.Euler().setFromQuaternion(q, 'YXZ'); cube.rotation.set(0, e.y, 0); cube.position.y = Math.max(cube.position.y, .015); return 'つかんで運んでいる'; }
  cube.position.copy(CUBE_END); cube.rotation.set(0, (pl.base - 90) * D, 0); return '台の上';
}
// 表
const tbl = $('tbl'); KEYS.forEach((k, i) => { const tr = document.createElement('tr'); tr.id = 'r' + i; tr.innerHTML = `<td>${k.t0.toFixed(1)}〜${k.t1.toFixed(1)} 秒</td><td>${k.name}</td>` + k.to.map(v => `<td>${Math.round(v)}</td>`).join(''); tbl.appendChild(tr); });
// 視点
function setView(n) {
  if (n === 'cam') { cam.position.copy(rec.position); const d = new THREE.Vector3(0, 0, -1).applyQuaternion(rec.quaternion); ctl.target.copy(rec.position).addScaledVector(d, .4); }
  if (n === 'side') { cam.position.set(.8, .35, -.3); ctl.target.set(.02, .08, -.5); }
  if (n === 'top') { cam.position.set(.03, 1.1, -.45); ctl.target.set(.03, 0, -.5); }
  if (n === 'near') { cam.position.set(-.18, .25, -.15); ctl.target.set(.05, .05, -.5); }
  ctl.update();
}
$('vCam').onclick = () => setView('cam'); $('vSide').onclick = () => setView('side'); $('vTop').onclick = () => setView('top'); $('vNear').onclick = () => setView('near');
function fit() { const w = host.clientWidth, h = host.clientHeight; R.setSize(w, h, false); cam.aspect = w / h; cam.updateProjectionMatrix(); }
addEventListener('resize', fit);
const vid = $('vid'), vid0 = $('vid0'), OFS0 = 4; /* 手の CG 動画は、実写の 4 秒目から始まる */ let playing = false, tt = 0, last = performance.now(); $('seek').max = TEND.toFixed(1);
$('play').onclick = () => { playing = !playing; $('play').textContent = playing ? '❚❚ 止める' : '▶ 再生'; if (playing) { if (tt >= TEND - .05) tt = 0; if ($('sync').checked) { vid.currentTime = Math.min(29.9, tt); vid0.currentTime = Math.min(29.9, tt + OFS0); vid.play().catch(() => {}); vid0.play().catch(() => {}); } } else { vid.pause(); vid0.pause(); } };
$('seek').oninput = () => { tt = +$('seek').value; vid.currentTime = Math.min(29.9, tt); vid0.currentTime = Math.min(29.9, tt + OFS0); };
let rowOn = -1;
function frame(t) {
  const {p, cur} = poseAt(t); setPose(p, t >= tGrip && t < tRel); const st = cubeAt(t, p);
  const i = cur ? KEYS.indexOf(cur) : -1; if (i !== rowOn) { if (rowOn >= 0) $('r' + rowOn).classList.remove('on'); if (i >= 0) $('r' + i).classList.add('on'); rowOn = i; }
  const mv = BOX_MOVED > .001 ? `<br><small>※録画の箱はアームの土台から ${(BOX_R0 * 100).toFixed(0)} cm で、アームの届く範囲の外です。CG では同じ方向のまま ${(BOX_MOVED * 100).toFixed(0)} cm 寄せて、${((BOX_R0 - BOX_MOVED) * 100).toFixed(0)} cm の所に置いています。</small>` : '';
  $('info').innerHTML = (REACH ? `いまの動き：<b>${cur ? cur.name : '待機'}</b>　関節（土台・肩・ひじ・手首・手首回転・指）＝ ${p.map(v => Math.round(v)).join(' / ')}　指の開き ${gapAt(p[5]).toFixed(1)} cm　立方体：${st}` : '<b>台の位置がアームの届く範囲の外です</b>') + mv;
}
(function loop() {
  requestAnimationFrame(loop); const now = performance.now(), dt = (now - last) / 1000; last = now;
  if (playing) { tt += dt; if (tt >= TEND) { playing = false; $('play').textContent = '▶ 再生'; vid.pause(); vid0.pause(); } $('seek').value = tt; }
  if (QS.has('live') || REPLAY) return; frame(tt); $('tm').textContent = tt.toFixed(1) + ' 秒'; R.render(S, cam);
})();

// ---------- 実機の角度を反映（live.json を 0.1 秒ごとに読む）／記録の再生（poses.json）
const atP = (b, r, y) => ARM_AT.clone().add(new THREE.Vector3(Math.sin((b - 90) * D) * r, 0, Math.cos((b - 90) * D) * r)).setY(y);
let LV = null, LVt = 0, LP = [90, 80, 50, 50, 90, 30], CUBE_REL = null;
function poseFrom(rec, el) { const u = Math.min(1, el / Math.max(.05, rec.ms / 1000)), e = u * u * (3 - 2 * u); return rec.from.map((a, i) => a + (rec.to[i] - a) * e); }
function applyRec(rec, p) {
  setPose(p, rec.holding);
  if (rec.box) { box.position.copy(atP(rec.box[0], rec.box[1], BOX_H / 2)); box.rotation.y = -.15; }
  if (rec.holding) { S.updateMatrixWorld(true); grasp.getWorldPosition(cube.position); cube.position.y = Math.max(cube.position.y, .015); cube.visible = true; }
  else if (rec.cube) { cube.position.copy(atP(rec.cube[0], rec.cube[1], rec.cube[2] + .015)); cube.visible = true; }
  $('step').textContent = rec.step || ''; if (rec.advice) { $('adv').style.display = 'block'; $('adv').textContent = 'LLM の助言：' + rec.advice; }
}
if (QS.has('live')) {
  playing = false;
  setInterval(async () => { try { const r = await (await fetch('runs/current/live.json?' + Date.now())).json(); if (!LV || r.seq !== LV.seq) { LV = r; LVt = performance.now(); } } catch (e) {}
    try { const st = await (await fetch('runs/current/status.json?' + Date.now())).json(); $('log').textContent = st.log.join('\n'); } catch (e) {}
    $('mac').src = 'runs/live/latest.jpg?' + Date.now(); $('wri').src = 'runs/current/wrist.jpg?' + Date.now(); }, 150);
  (function lv() { requestAnimationFrame(lv); if (LV) { const p = poseFrom(LV, (performance.now() - LVt) / 1000); applyRec(LV, p); } R.render(S, cam); })();
}
window.__L = {load: async u => { REPLAY = await (await fetch(u)).json(); return REPLAY.length; },
  at: t => { if (!REPLAY) return; let k = 0; for (let i = 0; i < REPLAY.length; i++) if (REPLAY[i].t <= t) k = i; const rec = REPLAY[k]; applyRec(rec, poseFrom(rec, Math.max(0, t - rec.t))); },
  render: v => { setView(v || 'cam'); R.render(S, cam); return R.domElement.toDataURL('image/png'); }};
fit(); setView('cam');
window.__r = {BOX_R0, BOX_MOVED: () => BOX_MOVED, REACH, pk, pkU, pl, plU, KEYS, TEND, tGrip, tRel, at: t => { tt = t; frame(t); }, render: v => { setView(v); frame(tt); R.render(S, cam); return R.domElement.toDataURL('image/png'); }};
if (new URLSearchParams(location.search).has('auto')) setTimeout(() => $('play').click(), 800);
