import { defineConfig } from 'vitest/config';
import { viteSingleFile } from 'vite-plugin-singlefile';

// A single self-contained HTML file can be opened from disk or hosted anywhere.
export default defineConfig({
  base: './',
  plugins: [viteSingleFile()],
  test: {
    include: ['test/**/*.test.ts'],
  },
});
