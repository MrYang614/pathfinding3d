import { resolve } from 'node:path';
import { defineConfig } from 'vite';
import topLevelAwait from 'vite-plugin-top-level-await';
import wasm from 'vite-plugin-wasm';

const headers = { 'Cache-Control': 'no-store' };

export default defineConfig({
	server: {
		fs: { allow: [__dirname, resolve(__dirname, '../pkg')] },
		headers,
	},
	preview: { headers },
	build: {
		target: 'esnext',
		rollupOptions: {
			input: {
				main: resolve(__dirname, 'index.html'),
				benchmark: resolve(__dirname, 'benchmark.html'),
			},
		},
	},
	optimizeDeps: {
		noDiscovery: true,
	},
	plugins: [
		wasm(),
		topLevelAwait(),
		{
			name: 'watch-pathfinding-wasm',
			configureServer(server) {
				// The WASM plugin loads the binary by URL, outside the demo root.
				server.watcher.add(resolve(server.config.root, '../pkg/pathfinding3d_bg.wasm'));
			},
		},
	],
});
