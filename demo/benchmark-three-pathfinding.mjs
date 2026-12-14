// From the repository root, see docs/three-pathfinding-benchmark.md.
import { writeFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { build, preview } from 'vite';
import wasm from 'vite-plugin-wasm';

// Use the same bundle, including Three.js, both meshes and the WASM binary,
// in Node and Chrome. Upstream uses extensionless imports that need bundling.
const root = fileURLToPath(new URL('.', import.meta.url));
const dir = new URL('../target/three-benchmark/', import.meta.url);
const config = {
  root, configFile: false, publicDir: false, logLevel: 'warn',
  resolve: { dedupe: ['three'] },
  plugins: [wasm()],
  build: {
    target: 'esnext', outDir: fileURLToPath(dir), emptyOutDir: false,
    lib: { entry: 'three-pathfinding-suite.mjs', formats: ['es'], fileName: () => 'suite.mjs' },
  },
};
await build(config);

if (process.argv.includes('--browser')) {
  writeFileSync(new URL('index.html', dir), `<!doctype html>
    <meta charset="utf-8"><title>three-pathfinding benchmark</title>
    <pre id="report">Running…</pre>
    <script type="module">
      const output = document.querySelector('#report');
      try {
        const { run } = await import('./suite.mjs');
        output.textContent = JSON.stringify(await run(), null, 2);
      } catch (error) { output.textContent = error.stack; }
    </script>`);
  const server = await preview({
    ...config,
    preview: { host: '127.0.0.1', headers: { 'Cache-Control': 'no-store' } },
  });
  console.log(server.resolvedUrls.local[0]);
} else {
  const { run } = await import(new URL('suite.mjs', dir));
  const result = await run();
  writeFileSync(new URL('node.json', dir), JSON.stringify(result, null, 2) + '\n');
  for (const mesh of result.meshes) {
    console.log(mesh.name, mesh.triangles, 'triangles,', mesh.queries, 'unique queries (µs/op)');
    console.table(mesh.medianUs);
  }
}
