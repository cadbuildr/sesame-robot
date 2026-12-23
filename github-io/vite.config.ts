import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

import react from "@vitejs/plugin-react";
import { defineConfig, type Plugin } from "vite";

import { LOCAL_SESAME_URL_SEGMENT, LOCAL_SESAME_WHEEL_FILE } from "./src/sesameLocal";

const __dirname = path.dirname(fileURLToPath(import.meta.url));

/** Dev-only: stream the wheel from `../dist/` (run `uv build` in the package dir). */
function serveLocalSesameWheelFromDist(): Plugin {
  return {
    name: "serve-local-sesame-wheel-from-dist",
    configureServer(server) {
      server.middlewares.use((req, res, next) => {
        const pathname = req.url?.split("?")[0] ?? "";
        const tail = `/${LOCAL_SESAME_URL_SEGMENT}/${LOCAL_SESAME_WHEEL_FILE}`;
        if (!pathname.endsWith(tail)) {
          next();
          return;
        }
        const wheelPath = path.resolve(__dirname, "..", "dist", LOCAL_SESAME_WHEEL_FILE);
        if (!fs.existsSync(wheelPath)) {
          res.statusCode = 404;
          res.setHeader("Content-Type", "text/plain; charset=utf-8");
          res.end(
            `Missing wheel at ${wheelPath}.\nRun: uv build in the Python package directory (parent of github-io/)`,
          );
          return;
        }
        res.setHeader("Content-Type", "application/octet-stream");
        fs.createReadStream(wheelPath).pipe(res);
      });
    },
  };
}

/** Dev-only: proxy `/local-kernel/*` → a local kernel-api so the browser talks
 *  same-origin (the local kernel-api isn't CORS-enabled). Point the app at it
 *  with `VITE_KERNEL_API_BASE_URL=/local-kernel`. Override the upstream with
 *  `LOCAL_KERNEL_API_TARGET` (default http://127.0.0.1:8087). */
const LOCAL_KERNEL_API_TARGET = process.env.LOCAL_KERNEL_API_TARGET ?? "http://127.0.0.1:8087";

export default defineConfig({
  base: (process.env.VITE_APP_BASE_PATH as string | undefined) ?? "/",
  plugins: [react(), serveLocalSesameWheelFromDist()],
  server: {
    host: "0.0.0.0",
    port: 3009,
    proxy: {
      "/local-kernel": {
        target: LOCAL_KERNEL_API_TARGET,
        changeOrigin: true,
        rewrite: (p) => p.replace(/^\/local-kernel/, ""),
      },
    },
  },
  build: {
    outDir: "dist",
  },
});
