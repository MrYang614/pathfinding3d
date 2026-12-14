import { BufferAttribute, BufferGeometry, REVISION, RingGeometry, Vector3 } from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { MeshoptDecoder } from 'three/addons/libs/meshopt_decoder.module.js';
import { Pathfinding } from '../target/three-pathfinding/src/Pathfinding.js';
import level from '../target/three-pathfinding/demo/assets/level.nav.glb?url';
import tower from '../target/three-pathfinding/demo/assets/tower-big.glb?url';
import { PathfindingWasm } from '../pkg/pathfinding3d.js';

const zone = 'bench', tolerance = 0.001, seed = 62, rounds = 7;
const out = new Float32Array(3 * 1024);
const engines = ['wasm', 'three'];

function check(ok, message) {
  if (!ok) throw new Error(message);
}

async function loadMesh(url, name) {
  const bytes = await (await fetch(url)).arrayBuffer();
  const loader = new GLTFLoader().setMeshoptDecoder(MeshoptDecoder);
  const { scene } = await loader.parseAsync(bytes, '');
  scene.updateMatrixWorld(true);
  const mesh = scene.getObjectByName(name);
  // The tower has normalized, interleaved positions and a node transform.
  const position = mesh.geometry.getAttribute('position');
  const vertices = new Float32Array(3 * position.count);
  const point = new Vector3();
  for (let i = 0; i < position.count; ++i) {
    point.fromBufferAttribute(position, i).applyMatrix4(mesh.matrixWorld).toArray(vertices, 3 * i);
  }
  return new BufferGeometry().setAttribute('position', new BufferAttribute(vertices, 3))
    .setIndex(new BufferAttribute(Uint32Array.from(mesh.geometry.index.array), 1));
}

// Same holes and diagonals as benchmark-paths.mjs, with +Y winding for the funnel.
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
      if ((x + z) % 2) indices.push(a, d, b, a, c, d);
      else indices.push(a, c, b, b, c, d);
    }
  }
  return new BufferGeometry().setAttribute('position', new BufferAttribute(new Float32Array(positions), 3))
    .setIndex(new BufferAttribute(new Uint32Array(indices), 1));
}

function createEngine(engine, geometry) {
  if (engine === 'three') {
    const js = new Pathfinding();
    return {
      build: () => js.setZoneData(zone, Pathfinding.createZone(geometry, tolerance)),
      group: a => js.getGroup(zone, a, true),
      find: p => js.findPath(p.a, p.b, zone, p.three),
    };
  }
  const wasm = new PathfindingWasm();
  const positions = geometry.attributes.position.array;
  const indices = Uint32Array.from(geometry.index.array);
  return {
    build: () => wasm.create_zone(zone, positions, indices, tolerance),
    group: a => wasm.get_group(zone, a.x, a.y, a.z, true),
    find: ({ a, b, wasm: group }) => wasm.find_path(zone, group, a.x, a.y, a.z, b.x, b.y, b.z, out),
    free: () => wasm.free(),
  };
}

function sample(geometry, count, wasm, three) {
  const { index, attributes: { position } } = geometry;
  let state = seed;
  const random = () => ((state = (Math.imul(state, 1664525) + 1013904223) >>> 0) / 2 ** 32);
  function point() {
    const i = 3 * Math.floor(random() * (index.count / 3));
    const vertex = offset => new Vector3().fromBufferAttribute(position, index.getX(i + offset));
    let u = random(), v = random();
    if (u + v > 1) { u = 1 - u; v = 1 - v; }
    const p = vertex(0).multiplyScalar(1 - u - v).addScaledVector(vertex(1), u).addScaledVector(vertex(2), v);
    return p.set(Math.fround(p.x), Math.fround(p.y), Math.fround(p.z));
  }
  const pairs = [];
  for (let i = 0; pairs.length < count; ++i) {
    check(i < count * 100, 'Too few connected pairs');
    const a = point(), b = point();
    const wg = wasm.group(a), tg = three.group(a);
    if (wg != null && tg != null && wg === wasm.group(b) && tg === three.group(b)) {
      pairs.push({ a, b, wasm: wg, three: tg });
    }
  }
  const keys = pairs.map(p => [...p.a, ...p.b].join());
  check(new Set(keys).size === count, 'Duplicate queries would hit the cache');
  return pairs;
}

// Filter out fast failures using separate instances to keep timed caches empty.
function commonQueries(geometry, count) {
  const wasm = createEngine('wasm', geometry), three = createEngine('three', geometry);
  wasm.build();
  three.build();
  const pairs = sample(geometry, count, wasm, three);
  const common = [];
  for (const p of pairs) {
    out.fill(NaN);
    const n = wasm.find(p);
    check(n >= 0 && 3 * n < out.length && Number.isNaN(out[3 * n]), 'Invalid output length or tail');
    if (n > 0 && three.find(p)?.length) {
      check(Number.isFinite(out[3 * n - 1]), 'Missing WASM output');
      if (common.length < 256) check(n <= 64, 'Repeat set exceeds waypoint cache limit');
      common.push(p);
    }
  }
  wasm.free();
  check(common.length >= 256, 'Too few queries for the repeat set');
  return common;
}

function measure(pairs, cycles, query) {
  let hits = 0;
  const start = performance.now();
  for (let i = 0; i < cycles; ++i) {
    for (const p of pairs) hits += query(p);
  }
  const us = (performance.now() - start) * 1000 / (cycles * pairs.length);
  check(hits === cycles * pairs.length, 'Result changed during timing');
  return us;
}

function benchmark(name, geometry, count, builds) {
  console.info('Benchmarking', name);
  const common = commonQueries(geometry, count);
  const hot = common.slice(0, 256);
  // Batch the fast operations to stay well above browser timer resolution.
  const groupCycles = { wasm: Math.ceil(16000 / common.length), three: 1 };
  const repeatCycles = { wasm: 128, three: 2 };
  const samplesUs = { wasm: [], three: [] };
  for (let r = 0; r <= rounds; ++r) {
    for (const engine of r % 2 ? engines : [...engines].reverse()) {
      const lib = createEngine(engine, geometry);
      const find = engine === 'wasm' ? p => lib.find(p) > 0 : p => lib.find(p)?.length > 0;
      const start = performance.now();
      for (let i = 0; i < builds; ++i) lib.build();
      const build = (performance.now() - start) * 1000 / builds;
      const group = measure(common, groupCycles[engine], p => lib.group(p.a) === p[engine]);
      const unique = measure(common, 1, find);
      measure(hot, 2, find);
      const repeat = measure(hot, repeatCycles[engine], find);
      if (r) samplesUs[engine].push({ build, group, unique, repeat });
      lib.free?.();
    }
  }
  const medianUs = {};
  for (const op of ['build', 'group', 'unique', 'repeat']) {
    const median = engine => samplesUs[engine].map(row => row[op]).sort((a, b) => a - b)[rounds >> 1];
    const wasm = median('wasm'), three = median('three');
    medianUs[op] = { wasm, three, speedup: three / wasm };
  }
  return { name, triangles: geometry.index.count / 3, queries: common.length,
    builds, groupCycles, repeatCycles, medianUs, samplesUs };
}

export async function run() {
  const runtime = typeof window === 'undefined' ? process.version : navigator.userAgent;
  const meshes = [
    benchmark('level.nav.glb', await loadMesh(level, 'Navmesh_Mesh'), 6000, 30),
    benchmark('tower-big.glb', await loadMesh(tower, 'navmesh'), 2000, 15),
    benchmark('ring', new RingGeometry(5, 20, 50, 20).rotateX(-Math.PI / 2), 1200, 10),
    benchmark('obstacle grid', grid(), 600, 3),
  ];
  return { runtime, threeRevision: REVISION, seed, rounds, tolerance, meshes };
}
