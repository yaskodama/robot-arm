// gen_robotarm.mjs — bake the 6-axis robot arm (index.html) into an AIPL actor.
//
// Pure integer FK (no three.js): replicates the arm in index.html
//   segment lengths BASE_H=1.6 L1=7.2 L2=6.0 L3=2.6 HAND=1.4
//   default stance [base,sh,el,wristP,wristR,wristY] = [0,-15,45,-25,0,0]
// and animates a "pick & place" sweep over N frames.  Each frame is one method
// d0..d{N-1} emitting cls()/line(...,0)=Blender grid+gizmo / tri(...,RGB)=solid
// links, so the SAME source renders in the browser AIPL runtime AND compiles to
// a portable .avm:  aipl2c.exe --avm --no-typecheck RobotArm.abcl -o RobotArm.avm
//
// Run:  node gen_robotarm.mjs > ../ocaml-app/abclcp-project/abclc/RobotArm.abcl

import { writeFileSync } from "node:fs";

// ---- canvas / projection ----
// Match the Xinu VM Graphics window (BW=760, BH=620 in device/video/avm.c) so the
// arm fits the on-board frame exactly — the browser viewer uses the same size for
// true parity.  Scaled down to sit inside the frame, shifted left.
const W = 760, H = 620;
const CX = 280, FLOORY = 540;      // origin (base of the arm): small + left
const S  = 25;                     // pixels per world-unit (fits 760x620)
const AX = 0.87, AY = 0.36;        // dimetric projection coefficients
const D2R = Math.PI / 180;

// segment lengths (world units, from index.html)
const BASE_H = 1.6, L1 = 7.2, L2 = 6.0, L3 = 2.6;

// colours (0xRRGGBB -> decimal, matching index.html materials)
const C = {
  base:  0x32465f, arm1: 0x52708f, arm2: 0x52708f, arm3: 0x6a86a6,
  palm:  0x3b5167, finger: 0xd8e2f0, joint: 0xffb45a,
  baseLo: 0x24344a, armLo: 0x3c566f, gripPad: 0x2b3b4d,
};
const shade = (c, f) => {           // multiply rgb by f (0..1) for cheap shading
  const r = Math.min(255, Math.round(((c >> 16) & 255) * f));
  const g = Math.min(255, Math.round(((c >> 8) & 255) * f));
  const b = Math.min(255, Math.round((c & 255) * f));
  return (r << 16) | (g << 8) | b;
};

// project a world point (wx up=+y, forward=+x, depth=+z) to screen
function proj(wx, wy, wz) {
  return [
    Math.round(CX + (wx - wz) * S * AX),
    Math.round(FLOORY - wy * S + (wx + wz) * S * AY),
  ];
}

// ---- emit helpers (accumulate tri/line strings per frame) ----
// NB: the AIPL parser rejects NEGATIVE number literals (no unary minus in args),
// so every emitted coordinate MUST be >= 0.  Lines are clipped to the [0,W]x[0,H]
// viewport (Liang-Barsky); triangle verts are clamped into range.
let buf = [];
const cl = (v, hi) => (v < 0 ? 0 : (v > hi ? hi : v));   // clamp into [0,hi]
// Liang-Barsky line clip to [0,W]x[0,H]; returns [x1,y1,x2,y2] ints or null.
function clip(x1, y1, x2, y2) {
  let t0 = 0, t1 = 1; const dx = x2 - x1, dy = y2 - y1;
  const p = [-dx, dx, -dy, dy], q = [x1 - 0, W - x1, y1 - 0, H - y1];
  for (let i = 0; i < 4; i++) {
    if (p[i] === 0) { if (q[i] < 0) return null; }
    else { const r = q[i] / p[i];
      if (p[i] < 0) { if (r > t1) return null; if (r > t0) t0 = r; }
      else          { if (r < t0) return null; if (r < t1) t1 = r; } }
  }
  return [Math.round(x1 + t0 * dx), Math.round(y1 + t0 * dy),
          Math.round(x1 + t1 * dx), Math.round(y1 + t1 * dy)];
}
const tri = (a, b, c, d, e, f, col) =>
  buf.push(`    tri(${cl(a,W)},${cl(b,H)},${cl(c,W)},${cl(d,H)},${cl(e,W)},${cl(f,H)},${col});`);
const line = (a, b, c, d, col) => {
  const r = clip(a, b, c, d); if (!r) return;
  buf.push(`    line(${r[0]},${r[1]},${r[2]},${r[3]},${col});`);
};

// filled quad p0..p3 (screen ints) as two triangles
function quad(p0, p1, p2, p3, col) {
  tri(p0[0], p0[1], p1[0], p1[1], p2[0], p2[1], col);
  tri(p0[0], p0[1], p2[0], p2[1], p3[0], p3[1], col);
}

// a rounded 3-D cylinder link between world points A and B, radius r (world):
// the projected centreline quad is sliced into K longitudinal strips, each
// shaded by a cosine falloff so the link reads as a smooth tube (not a flat bar).
const KSTRIP = 9;
function link3d(A, B, r, col) {
  const a = proj(...A), b = proj(...B);
  let dx = b[0] - a[0], dy = b[1] - a[1];
  const len = Math.hypot(dx, dy) || 1;
  const wpx = Math.max(2, r * S * 0.9);
  const px = (-dy / len) * wpx, py = (dx / len) * wpx;   // half-width vector
  for (let k = 0; k < KSTRIP; k++) {
    const u0 = -1 + (2 * k) / KSTRIP, u1 = -1 + (2 * (k + 1)) / KSTRIP;
    const uc = (u0 + u1) / 2;
    const bright = 0.55 + 0.7 * Math.sqrt(Math.max(0, 1 - uc * uc));  // tube shading
    const o0x = px * u0, o0y = py * u0, o1x = px * u1, o1y = py * u1;
    quad([Math.round(a[0] + o0x), Math.round(a[1] + o0y)],
         [Math.round(b[0] + o0x), Math.round(b[1] + o0y)],
         [Math.round(b[0] + o1x), Math.round(b[1] + o1y)],
         [Math.round(a[0] + o1x), Math.round(a[1] + o1y)], shade(col, bright));
  }
}

// a smooth ellipse disc (joint / cap) at world point, radius r (world)
function disc3d(P, r, col) {
  const c = proj(...P);
  const rp = Math.max(2, r * S * 0.9);
  const NS = 16;
  const pts = [];
  for (let i = 0; i < NS; i++) {
    const t = (i / NS) * 2 * Math.PI;
    pts.push([Math.round(c[0] + Math.cos(t) * rp), Math.round(c[1] + Math.sin(t) * rp * 0.78)]);
  }
  for (let i = 0; i < NS; i++) {
    const n = (i + 1) % NS;
    // subtle top-lit shading across the disc
    const bright = 0.8 + 0.35 * Math.cos((i / NS) * 2 * Math.PI);
    tri(c[0], c[1], pts[i][0], pts[i][1], pts[n][0], pts[n][1], shade(col, bright));
  }
}

// ---- Blender-style floor grid + RGB gizmo (drawn first, behind the arm) ----
function gridAndGizmo() {
  const G = 8;
  for (let i = -G; i <= G; i += 1) {
    const a = proj(i, 0, -G), b = proj(i, 0, G);
    line(a[0], a[1], b[0], b[1], 0);
    const c = proj(-G, 0, i), d = proj(G, 0, i);
    line(c[0], c[1], d[0], d[1], 0);
  }
  // gizmo axes (thick RGB quads) at the origin
  const O = [0, 0.05, 0];
  link3d(O, [3, 0.05, 0], 0.10, 0xff4d4d);   // X red
  link3d(O, [0, 3, 0],    0.10, 0x4dff4d);   // Y green
  link3d(O, [0, 0.05, 3], 0.10, 0x4d9dff);   // Z blue
}

// ---- forward kinematics for one pose -> draw the whole arm ----
function drawArm(base, sh, el, wp, grip) {
  // cumulative tilt from vertical (+Y), in the arm's working plane
  const a1 = sh, a2 = sh + el, a3 = sh + el + wp;
  const reach = [0], height = [BASE_H];     // shoulder pivot
  const seg = [[L1, a1], [L2, a2], [L3, a3]];
  let r = 0, h = BASE_H;
  for (const [L, a] of seg) {
    r += Math.sin(a * D2R) * L;
    h += Math.cos(a * D2R) * L;
    reach.push(r); height.push(h);
  }
  // base yaw spins the working plane about Y
  const by = base * D2R;
  const W3 = (ri, hi) => [Math.cos(by) * reach[ri], height[hi], Math.sin(by) * reach[ri]];
  const P0 = W3(0, 0), P1 = W3(1, 1), P2 = W3(2, 2), P3 = W3(3, 3);

  // base pedestal (trapezoid + top disc)
  const bb0 = proj(-3.1, 0, 0), bb1 = proj(3.1, 0, 0);
  const bt0 = proj(-2.6, BASE_H, 0), bt1 = proj(2.6, BASE_H, 0);
  quad([bb0[0], bb0[1]], [bb1[0], bb1[1]], [bt1[0], bt1[1]], [bt0[0], bt0[1]], C.base);
  disc3d([0, BASE_H, 0], 2.6, shade(C.base, 1.15));

  // links + joints
  link3d(P0, P1, 0.9, C.arm1);  disc3d(P0, 1.5, C.joint);
  link3d(P1, P2, 0.74, C.arm2); disc3d(P1, 1.2, C.joint);
  link3d(P2, P3, 0.6, C.arm3);  disc3d(P2, 0.95, C.joint);

  // wrist palm + two fingers (grip 0=open..1=closed)
  disc3d(P3, 0.85, C.palm);
  const open = 0.6 - grip * 0.42;
  // forward point one unit beyond the wrist along the tool axis
  const fwd = (d) => [Math.cos(by) * (reach[3] + Math.sin(a3 * D2R) * d),
                      height[3] + Math.cos(a3 * D2R) * d,
                      Math.sin(by) * (reach[3] + Math.sin(a3 * D2R) * d)];
  const fa = fwd(1.4);
  link3d([P3[0], P3[1], P3[2] + open], [fa[0], fa[1], fa[2] + open], 0.2, C.finger);
  link3d([P3[0], P3[1], P3[2] - open], [fa[0], fa[1], fa[2] - open], 0.2, C.finger);

  // wrist-mounted camera (lens body + glowing blue lens), as in index.html
  const camB = fwd(0.5);
  disc3d([camB[0], camB[1], camB[2] - 0.9], 0.28, 0x14181f);   // camera body
  disc3d([camB[0], camB[1], camB[2] - 0.9], 0.17, 0x3aa0ff);   // blue lens
}

// ---- frame motion (a smooth pick-and-place sweep) ----
const N = 36;
function poseFor(f) {
  const t = (f / N) * 2 * Math.PI;
  const base = Math.round(45 * Math.sin(t));                 // yaw sweep
  const sh   = Math.round(-15 + 22 * Math.sin(t * 0.5));     // shoulder
  const el   = Math.round(45 + 22 * Math.sin(t + 1.0));      // elbow
  const wp   = Math.round(-25 - 10 * Math.sin(t));           // wrist pitch keeps tool level-ish
  const grip = (Math.sin(t * 2) > 0) ? 1 : 0;                // open/close
  return [base, sh, el, wp, grip];
}

// ---- generate the .abcl ----
const methods = [];
for (let f = 0; f < N; f++) {
  buf = [];
  buf.push(`  method d${f}() {`);
  buf.push(`    cls();`);
  gridAndGizmo();
  const [base, sh, el, wp, grip] = poseFor(f);
  drawArm(base, sh, el, wp, grip);
  buf.push(`    wait(70);`);
  buf.push(`    f = ${(f + 1) % N};`);
  buf.push(`    send self.frame();`);
  buf.push(`  }`);
  methods.push(buf.join("\n"));
}

const dispatch = Array.from({ length: N }, (_, f) =>
  `    if (f == ${f}) { send self.d${f}(); }`).join("\n");

const out = `// RobotArm.abcl — the 6-axis robot arm from robot-arm/index.html,
// described as a self-looping AIPL actor.  ${N} baked frames of a pick-&-place
// sweep, drawn with cls() / line(...,0)=Blender grid+gizmo / tri(...,RGB)=solid
// shaded links.  Integer-only, so the SAME source renders in the browser AIPL
// runtime (canvas) AND compiles to a portable .avm binary:
//   aipl2c.exe --avm --no-typecheck abclc/RobotArm.abcl -o abclc/RobotArm.avm
// Generated by robot-arm/gen_robotarm.mjs (pure integer FK, no three.js).
class RobotArm {
  var f = 0;

  method run() { f = 0; send self.frame(); }

  method frame() {
${dispatch}
  }

${methods.join("\n\n")}
}

var a = new RobotArm();
send a.run();
`;

const dest = process.argv[2] || "/dev/stdout";
writeFileSync(dest, out);
process.stderr.write(`wrote ${dest}: ${N} frames, ${out.length} bytes\n`);
