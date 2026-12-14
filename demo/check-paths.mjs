// From the repository root: node demo/check-paths.mjs [bundler package directory]
// On Node 22, add --experimental-wasm-modules before the script name.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { pathToFileURL } from 'node:url';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

const entry = process.argv[2]
  ? pathToFileURL(resolve(process.argv[2], 'pathfinding3d.js'))
  : new URL('../pkg/pathfinding3d.js', import.meta.url);
const { PathfindingWasm } = await import(entry);
const mesh = new PathfindingWasm();
const zone = 'check';
const sentinel = -999;

function check(name, a, b, expected) {
  const group = mesh.get_group(zone, ...a, true);
  assert.ok(Number.isInteger(group));
  assert.equal(mesh.get_group(zone, ...b, true), group);
  const nodes = [a, b].map(p => mesh.get_closest_node_id(zone, ...p, true));
  assert.ok(nodes.every(Number.isInteger));

  const routes = [[a, b], [b, a]].map(([from, to]) => {
    const output = new Float32Array(48).fill(sentinel);
    const count = mesh.find_path(zone, group, ...from, ...to, output);
    assert.ok(count >= 0 && 3 * count < output.length);
    assert.ok(output.subarray(3 * count).every(x => x === sentinel));
    const path = Array.from({ length: count }, (_, i) => [...output.slice(i * 3, i * 3 + 3)]);
    if (count) assert.deepEqual(path.at(-1), to.map(Math.fround));
    return path;
  });
  console.log(JSON.stringify({ name, group, nodes, a, b, forward: routes[0], reverse: routes[1] }));
  if (routes.some(path => path.length !== expected)) {
    console.error(`${name}: expected ${expected} waypoints in each direction`);
    process.exitCode = 1;
  } else {
    assert.deepEqual(routes[0].slice(0, -1), routes[1].slice(0, -1).reverse());
  }
}

const bytes = Uint8Array.from(readFileSync(new URL('./public/level.nav.glb', import.meta.url)));
const { scene } = await new GLTFLoader().parseAsync(bytes.buffer, '');
const { geometry } = scene.getObjectByName('Navmesh_Mesh');
mesh.create_zone(zone, geometry.attributes.position.array, Uint32Array.from(geometry.index.array), 0.001);
// Two lines tangent to the same corner in the original demo mesh.
check('level.nav.glb', [3.6126232147216797, 2.7137784201424644, 5.540627956390381],
  [3.6120738983154297, 3.1664540767669678, 4.978127956390381], 6);
check('level.nav.glb shallow tangent', [3.612142562866211, 2.713724109155344, 5.540627956390381],
  [3.6121339797973633, 3.1664540767669678, 4.978127956390381], 6);

const bridge = new Float32Array([-8, 0, 0, 4, 0, 0, 4, 0, -2, 0, 0, 0, 0, 0, 4, 8, 0, -2]);
for (const face of [[3, 0, 1], [3, 1, 0]]) {
  mesh.create_zone(zone, bridge, new Uint32Array([1, 0, 2, ...face, 3, 1, 4, 3, 4, 0, 4, 1, 5]), 0.001);
  check(`collinear [${face}]`, [1, 0, -1], [6, 0, -0.5], 2);
}

const square = new Float32Array([0, 0, 0, 1, 0, 0, 0, 0, 1, 1, 0, 1, 0.0001, 0, 1]);
for (const tolerance of [0.00001, 0.001]) {
  mesh.create_zone(zone, square, new Uint32Array([0, 1, 2, 1, 4, 2, 1, 3, 4]), tolerance);
  check(`square tolerance ${tolerance}`, [0.125, 0, 0.125], [0.875, 0, 0.875], 1);
}
mesh.free();
