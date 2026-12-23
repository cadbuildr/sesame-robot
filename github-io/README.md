# sesame-robot-github-io

GitHub Pages–style live-render page for the Foundation re-implementation of the
**Sesame ESP32 quadruped** (`cadbuildr_projects.sesame_robot`).

It runs Python in the browser (Pyodide + `cadbuildr.foundation`), builds the
selected part/assembly into a DAG, posts it to **kernel-api**, and renders the
mesh in React-Three-Fiber via **`@cadbuildr/cad-kernel-r3f`** /
**`@cadbuildr/sdk-react`** — the same path the LEGO and a-puzzle-a-day
demos use. A sidebar lets you inspect the full robot or any individual part.

## Run

```bash
# 1) build the Python wheel micropip will install (from the repo root)
uv build

# 2) JS deps + dev server
cd github-io
pnpm install
pnpm run dev
```

Open the URL Vite prints (default **http://localhost:3009**). In dev, Vite
streams the wheel from `../dist/`.

### Auth + kernel-api (the two things you must set for it to render)

The `CadbuildrProvider` requires **one** credential — a `sessionToken` (server
flow) or a `keyId` (managed browser mint flow). Configure both auth and the
kernel endpoint in `.env.local` (see `.env.example`):

- **Local kernel-api** (recommended for dev): the local kernel-api isn't
  CORS-enabled, so the page talks to it through a same-origin Vite proxy.
  ```bash
  VITE_KERNEL_API_BASE_URL=/local-kernel     # proxied to a local kernel-api
  VITE_CADBUILDR_SESSION_TOKEN=local-dev      # any non-empty value (ignored by the no-auth local kernel)
  ```
  `vite.config.ts` proxies `/local-kernel/*` → `http://127.0.0.1:8087` (override
  with `LOCAL_KERNEL_API_TARGET`). Start a local kernel-api first (see the
  package README).
- **Managed kernel-api**: set `VITE_CADBUILDR_SDK_KEY_ID` (+ optional
  `VITE_CADBUILDR_HUB_BASE_URL`) and leave the session token unset.

## Build / type-check

```bash
pnpm --filter sesame-robot-github-io run type-check
pnpm --filter sesame-robot-github-io run build
```

## GitHub Pages

`pnpm run sync-wheel` copies the built wheel into `public/local-sesame/` so the
static build can serve it same-origin. Set `VITE_APP_BASE_PATH=/<repo>/` for a
project Pages site.
