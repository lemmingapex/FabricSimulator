import { defineConfig } from 'vite';

export default defineConfig({
  // Relative asset paths so the built site works from any sub-path (e.g. GitHub Pages).
  base: './',
  build: {
    target: 'es2022',
    chunkSizeWarningLimit: 1200,
  },
});
