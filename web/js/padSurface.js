// The concrete pad apron and its markings, painted once into a canvas. A VISUAL ESTIMATE so that close
// cameras see a surface with a scale instead of blurred aerial imagery: it is not surveyed site geometry
// and nothing in the sim reads it. Painted from a fixed seed, so every client draws the same concrete.
import * as THREE from 'three';
import { VISUAL } from './visualParams.js';
import { enuToThree } from './frames.js';

// Small seeded generator (mulberry32): the picture must not differ between page loads.
function random(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

// The painted area: the concrete plus its gravel shoulder, sim ENU [m].
function extent() {
  const m = VISUAL.apronShoulder;
  return [VISUAL.apron.east[0] - m, VISUAL.apron.east[1] + m, VISUAL.apron.north[0] - m, VISUAL.apron.north[1] + m];
}

// A ragged band of gravel around the concrete: speckle that thins out toward the edge, cut out with
// alpha test, so the apron does not end as a ruled rectangle on the aerial imagery.
function paintShoulder(g, canvas, ppm, rand) {
  const band = VISUAL.apronShoulder * ppm;
  const cell = Math.max(2, Math.round(0.35 * ppm));
  for (let sx = 0; sx < canvas.width; sx += cell) {
    for (let sy = 0; sy < canvas.height; sy += cell) {
      const inward = Math.min(sx, sy, canvas.width - sx, canvas.height - sy) / band;
      if (inward >= 1 || rand() > 0.15 + 1.1 * inward) continue;
      const v = 106 + Math.floor(rand() * 40);
      g.fillStyle = `rgb(${v},${v - 6},${v - 18})`;
      g.fillRect(sx, sy, cell, cell);
    }
  }
}

function paint() {
  const [e0, e1, n0, n1] = extent();
  const ppm = VISUAL.apronPixelsPerMetre;
  const canvas = document.createElement('canvas');
  canvas.width = Math.round((e1 - e0) * ppm);
  canvas.height = Math.round((n1 - n0) * ppm);
  const g = canvas.getContext('2d');
  const rand = random(0x5ad2);
  const x = (east) => (east - e0) * ppm;
  const y = (north) => (n1 - north) * ppm; // image top is north
  const slab = VISUAL.apronSlab * ppm;
  const left = x(VISUAL.apron.east[0]), right = x(VISUAL.apron.east[1]);
  const top = y(VISUAL.apron.north[1]), bottom = y(VISUAL.apron.north[0]);

  paintShoulder(g, canvas, ppm, rand);
  for (let sx = left; sx < right - 1; sx += slab) {
    for (let sy = top; sy < bottom - 1; sy += slab) {
      const v = 124 + Math.floor(rand() * 16);
      g.fillStyle = `rgb(${v},${v - 3},${v - 11})`;
      g.fillRect(sx, sy, Math.min(slab + 1, right - sx), Math.min(slab + 1, bottom - sy));
    }
  }
  g.save();
  g.beginPath();
  g.rect(left, top, right - left, bottom - top);
  g.clip(); // weathering stays on the concrete
  // Weathering: soft blotches of several sizes, darker and lighter.
  for (let i = 0; i < 2600; i++) {
    const cx = rand() * canvas.width, cy = rand() * canvas.height;
    const r = ppm * (0.15 + Math.pow(rand(), 3) * 5);
    const tone = rand() < 0.62 ? '60,54,46' : '205,200,188';
    const grad = g.createRadialGradient(cx, cy, 0, cx, cy, r);
    grad.addColorStop(0, `rgba(${tone},${0.05 + rand() * 0.09})`);
    grad.addColorStop(1, `rgba(${tone},0)`);
    g.fillStyle = grad;
    g.fillRect(cx - r, cy - r, 2 * r, 2 * r);
  }
  // Expansion joints.
  g.strokeStyle = 'rgba(55,50,44,0.75)';
  g.lineWidth = Math.max(1, 0.06 * ppm);
  g.beginPath();
  for (let sx = left; sx <= right + 1; sx += slab) { g.moveTo(sx, top); g.lineTo(sx, bottom); }
  for (let sy = top; sy <= bottom + 1; sy += slab) { g.moveTo(left, sy); g.lineTo(right, sy); }
  g.stroke();
  g.restore();

  // Landing target at the sim's origin (placeholder for the catch point): ring and cross.
  g.strokeStyle = '#d6a92c';
  g.lineWidth = 0.5 * ppm;
  g.beginPath();
  g.arc(x(0), y(0), (VISUAL.padRadius - 0.25) * ppm, 0, 2 * Math.PI);
  g.stroke();
  g.lineWidth = 0.4 * ppm;
  g.beginPath();
  g.moveTo(x(-3), y(0)); g.lineTo(x(3), y(0));
  g.moveTo(x(0), y(-3)); g.lineTo(x(0), y(3));
  g.stroke();
  // Liftoff point (placeholder: the sim stands the vehicle on flat ground there).
  g.strokeStyle = '#d8d5cc';
  g.lineWidth = 0.35 * ppm;
  g.beginPath();
  g.arc(x(VISUAL.liftoffMarkEast), y(VISUAL.liftoffMarkNorth), 6.5 * ppm, 0, 2 * Math.PI);
  g.stroke();
  return canvas;
}

// A flat mesh covering the apron area, lit and shadowed like the rest of the ground.
export function createPadApron(anisotropy) {
  const [e0, e1, n0, n1] = extent();
  const texture = new THREE.CanvasTexture(paint());
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = anisotropy;
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(e1 - e0, n1 - n0),
    new THREE.MeshLambertMaterial({ map: texture, alphaTest: 0.5 }));
  mesh.rotation.x = -Math.PI / 2; // image top = north (three -Z), image right = east (+X)
  const p = enuToThree((e0 + e1) / 2, (n0 + n1) / 2, 0, [0, 0, 0]);
  mesh.position.set(p[0], p[1], p[2]);
  return mesh;
}
