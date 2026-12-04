import { defineConfig } from 'vitest/config';
import { viteSingleFile } from 'vite-plugin-singlefile';

/** Pages built one at a time, since a single-file build accepts only one entry. */
const ENTRY_BY_MODE: Record<string, string> = {
  production: 'index.html',
  algorithm: 'algorithm.html',
};

// A single self-contained HTML file can be opened from disk or hosted anywhere.
export default defineConfig(({ mode }) => ({
  base: './',
  plugins: [viteSingleFile()],
  build: {
    // The second page builds into the same folder, so only the first build clears it.
    emptyOutDir: mode === 'production',
    rollupOptions: { input: ENTRY_BY_MODE[mode] ?? 'index.html' },
  },
  test: {
    include: ['test/**/*.test.ts'],
  },
}));
