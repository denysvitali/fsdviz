/// <reference types="vitest/config" />
import { defineConfig } from "vite";
import { buildInfo } from "./scripts/build-info.mjs";

export default defineConfig({
  // Relative URLs work under any GitHub Pages path or custom domain.
  base: "./",
  define: { __FSDVIZ_UI_BUILD__: JSON.stringify(buildInfo()) },
  build: { target: "es2022", assetsInlineLimit: 0 },
  worker: { format: "es" },
  test: { include: ["src/**/*.test.ts", "scripts/**/*.test.mjs"] },
});
