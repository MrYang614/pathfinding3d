// Defaults to the repository's pkg. Pass package directories to compare builds.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

const dirs = process.argv.length > 2 ? process.argv.slice(2) : [fileURLToPath(new URL('../pkg', import.meta.url))];
const packages = await Promise.all(dirs.map(async dir => {
  const bindings = await import(pathToFileURL(resolve(dir, 'pathfinding3d_bg.js')));
  const bytes = readFileSync(resolve(dir, 'pathfinding3d_bg.wasm'));
  const { instance } = await WebAssembly.instantiate(bytes, { './pathfinding3d_bg.js': bindings });
  bindings.__wbg_set_wasm(instance.exports);
  instance.exports.__wbindgen_start();
  return bindings.PathfindingWasm;
}));
const rounds = 7;
const zone = 'bench';
const out = new Float32Array(3072);

function grid() {
  const positions = [], indices = [];
  for (let z = 0; z <= 80; ++z) {
    for (let x = 0; x <= 96; ++x) {
      positions.push(x, 0, z);
      if (x === 96 || z === 80 ||
          (x >= 38 && x < 54 && z >= 18 && z < 62) ||
          (x >= 10 && x < 26 && z >= 9 && z < 17) ||
          (x >= 70 && x < 85 && z >= 57 && z < 71)) continue;
      const a = x + z * 97, b = a + 1, c = a + 97, d = c + 1;
      if ((x + z) % 2) indices.push(a, b, d, a, d, c);
      else indices.push(a, b, c, b, d, c);
    }
  }
  return [new Float32Array(positions), new Uint32Array(indices)];
}

function queries(mesh, positions, indices, count) {
  let seed = 62;
  const random = () => ((seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0) / 2 ** 32);
  function point() {
    const t = 3 * Math.floor(random() * (indices.length / 3));
    const a = 3 * indices[t], b = 3 * indices[t + 1], c = 3 * indices[t + 2];
    let u = random(), v = random();
    if (u + v > 1) { u = 1 - u; v = 1 - v; }
    return [0, 1, 2].map(i => (1 - u - v) * positions[a + i] +
      u * positions[b + i] + v * positions[c + i]);
  }
  const pairs = [];
  while (pairs.length < count) {
    const a = point(), b = point(), group = mesh.get_group(zone, ...a, true);
    if (group !== undefined && group === mesh.get_group(zone, ...b, true)) {
      pairs.push([group, ...a, ...b]);
    }
  }
  assert.equal(new Set(pairs.map(p => p.join())).size, count);
  return pairs;
}

function find(mesh, p) {
  return mesh.find_path(zone, p[0], p[1], p[2], p[3], p[4], p[5], p[6], out);
}

function measure(mesh, pairs, cycles) {
  let hits = 0;
  const start = performance.now();
  for (let i = 0; i < cycles; i++) {
    for (const p of pairs) hits += find(mesh, p) > 0;
  }
  const us = 1000 * (performance.now() - start) / (pairs.length * cycles);
  assert.equal(hits, pairs.length * cycles);
  return us;
}

function lengths(mesh, pairs) {
  return pairs.map(p => {
    out.fill(-999);
    const n = find(mesh, p);
    assert(n > 0 && n * 3 < out.length, 'no route for ' + p);
    assert.equal(out[3 * n], -999);
    let [, x, y, z] = p, xz = 0, xyz = 0;
    for (let i = 0; i < n * 3; i += 3) {
      const dx = out[i] - x, dy = out[i + 1] - y, dz = out[i + 2] - z;
      xz += Math.hypot(dx, dz);
      xyz += Math.hypot(dx, dy, dz);
      x = out[i]; y = out[i + 1]; z = out[i + 2];
    }
    // Older builds can stop just shy of the goal. Measure both builds to
    // the same float32 target and report those omissions separately.
    const dx = Math.fround(p[4]) - x, dy = Math.fround(p[5]) - y, dz = Math.fround(p[6]) - z;
    const gap = Math.hypot(dx, dy, dz);
    assert(gap < 0.01);
    return { xz: xz + Math.hypot(dx, dz), xyz: xyz + gap, n, gap };
  });
}

function benchmark(name, [positions, indices], count) {
  const make = i => {
    const mesh = new packages[i]();
    mesh.create_zone(zone, positions, indices, 0.001);
    return mesh;
  };
  const first = make(0);
  const pairs = queries(first, positions, indices, count);
  first.free();
  const hot = pairs.slice(0, 256);
  const times = dirs.map(() => ({ cold: [], cached: [] }));
  const order = dirs.map((_, i) => i);
  console.log(name, { triangles: indices.length / 3, count, rounds });
  for (let r = 0; r <= rounds; ++r) {
    for (const i of order) {
      const mesh = make(i);
      const cold = measure(mesh, pairs, 1);
      measure(mesh, hot, 3);
      const cached = measure(mesh, hot, 100);
      if (r) { times[i].cold.push(cold); times[i].cached.push(cached); }
      mesh.free();
    }
    order.reverse();
  }
  const median = a => a.sort((x, y) => x - y)[Math.floor(rounds / 2)].toFixed(3);
  let reference;
  for (const i of dirs.keys()) {
    const mesh = make(i);
    const rows = lengths(mesh, pairs);
    mesh.free();
    reference ??= rows;
    assert(rows.slice(0, hot.length).every(p => p.n <= 64), 'repeat set exceeds waypoint cache limit');
    const mean = key => (rows.reduce((sum, row) => sum + row[key], 0) / count).toFixed(5);
    console.log(dirs[i], { coldUs: median(times[i].cold), cachedUs: median(times[i].cached),
      meanXZ: mean('xz'), mean3D: mean('xyz'), meanWaypoints: mean('n'),
      missingEndpoints: rows.filter(p => p.gap > 0).length,
      shorterXZ: rows.filter((p, j) => p.xz < reference[j].xz - 1e-5).length,
      longerXZ: rows.filter((p, j) => p.xz > reference[j].xz + 1e-5).length });
  }
}

console.log(process.version, process.platform, process.arch);
const bytes = Uint8Array.from(readFileSync(new URL('./public/level.nav.glb', import.meta.url)));
const { scene } = await new GLTFLoader().parseAsync(bytes.buffer, '');
const { geometry } = scene.getObjectByName('Navmesh_Mesh');
benchmark('level.nav.glb', [geometry.attributes.position.array, Uint32Array.from(geometry.index.array)], 6000);
benchmark('obstacle grid', grid(), 600);
