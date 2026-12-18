import { defineConfig } from 'vite';

// The base path matches the GitHub Pages project URL:
//   https://<user>.github.io/fanuc-motion-planner-web/
export default defineConfig({
  base: '/fanuc-motion-planner-web/',
  build: {
    target: 'es2022',
    chunkSizeWarningLimit: 1600,
  },
  worker: {
    format: 'es',
  },
});
