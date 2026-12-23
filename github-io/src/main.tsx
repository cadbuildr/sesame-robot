import React from "react";
import ReactDOM from "react-dom/client";
import { Box, Cpu, Github } from "lucide-react";

import { type KernelDag } from "@cadbuildr/cad-kernel-r3f";
import {
  initializeCadPyodideRuntime,
  runCadPythonCode,
  type PyodideLike,
} from "@cadbuildr/cad-pyodide-runtime";
import { CadbuildrProvider, CadbuildrViewer } from "@cadbuildr/sdk-react";

import { resolveKernelApiBaseUrl } from "./kernelApiEnv";
import { LOCAL_SESAME_URL_SEGMENT, LOCAL_SESAME_WHEEL_FILE } from "./sesameLocal";
import "./styles.css";

const FOUNDATION_IMPORT_PATH = "cadbuildr.foundation";
const FOUNDATION_PACKAGE_NAME = "cadbuildr-foundation";
const FOUNDATION_VERSION = "^0.4.1";
const FOUNDATION_DAG_UTILS_PATH = `${FOUNDATION_IMPORT_PATH}.dag_utils`;
const SESAME_IMPORT_PATH = "cadbuildr_projects.sesame_robot";

const SCENE_BG = "#141a1c";
const CAD_Z_UP_TO_Y_UP: [number, number, number] = [-Math.PI / 2, 0, 0];

/** Selectable models: the whole assembly plus every individual part, so you can
 *  visually validate each level of the hierarchy live. */
const MODELS: Array<{ key: string; label: string; module: string; cls: string; cam: [number, number, number] }> = [
  { key: "robot", label: "Full robot (assembly)", module: "cad.robot", cls: "SesameRobot", cam: [220, 180, 240] },
  { key: "leg", label: "One leg (servo chain)", module: "cad.assemblies", cls: "SesameLeg", cam: [120, 100, 130] },
  { key: "shell", label: "Body shell (printed)", module: "cad.frame", cls: "BodyShell", cam: [140, 110, 150] },
  { key: "femur", label: "Femur (printed)", module: "cad.leg", cls: "SesameFemur", cam: [90, 70, 90] },
  { key: "foot", label: "Foot (printed)", module: "cad.leg", cls: "SesameFoot", cam: [90, 70, 90] },
  { key: "frame", label: "Internal frame (printed)", module: "cad.frame", cls: "InternalFrame", cam: [140, 110, 150] },
  { key: "cover", label: "Bottom cover (printed)", module: "cad.frame", cls: "BottomCover", cam: [140, 110, 150] },
  { key: "battery", label: "14500 battery", module: "cad.electronics", cls: "Battery", cam: [90, 70, 90] },
  { key: "board", label: "ESP32-S2 board", module: "cad.electronics", cls: "ControllerBoard", cam: [70, 55, 75] },
];

function resolveWheelUrl(): string {
  const fromEnv = (import.meta.env.VITE_SESAME_PACKAGE_WHEEL_URL as string | undefined)?.trim();
  if (fromEnv) return fromEnv;
  if (typeof window === "undefined") return "";
  return new URL(
    `${LOCAL_SESAME_URL_SEGMENT}/${LOCAL_SESAME_WHEEL_FILE}`,
    window.location.origin + import.meta.env.BASE_URL,
  ).href;
}

function foundationCompatScript(): string {
  return `
from importlib import import_module
import sys, types
foundation = import_module(${JSON.stringify(FOUNDATION_IMPORT_PATH)})
_submodules = ("gen", "gen.models", "gen.runtime", "dag_utils", "utils", "helpers", "constants")
for _prefix in ("cad_package", "cadbuildr"):
    sys.modules[_prefix + ".foundation"] = foundation
    _root = sys.modules.get(_prefix)
    if _root is None:
        _root = types.ModuleType(_prefix); _root.__path__ = []; sys.modules[_prefix] = _root
    setattr(_root, "foundation", foundation)
    for _suffix in _submodules:
        try:
            sys.modules[_prefix + ".foundation." + _suffix] = import_module(${JSON.stringify(FOUNDATION_IMPORT_PATH)} + "." + _suffix)
        except ModuleNotFoundError:
            pass
`.trim();
}

function showRebindScript(): string {
  return `
import builtins
from importlib import import_module
_root = import_module(${JSON.stringify(FOUNDATION_IMPORT_PATH)})
_dag = import_module(${JSON.stringify(FOUNDATION_DAG_UTILS_PATH)})
_root.show = builtins.show
_dag.show = builtins.show
`.trim();
}

function installScript(wheelUrl: string): string {
  return `
import importlib, micropip
wheel_url = ${JSON.stringify(wheelUrl)}
try:
    importlib.import_module(${JSON.stringify(SESAME_IMPORT_PATH)})
except Exception:
    # The libraries the package depends on, at the versions pyproject.toml pins
    # (electronics and robotics are released on the Hub package index).
    hub = ["https://hub.cadbuildr.com/pypi/cadbuildr/simple/{package_name}/", "https://pypi.org/simple/{package_name}/"]
    await micropip.install("cadbuildr-stdlib>=0.6.1,<0.7.0")
    await micropip.install(["cadbuildr-electronics==0.7.0", "cadbuildr-robotics==0.1.4"], deps=False, index_urls=hub)
    await micropip.install(wheel_url, deps=False)
    importlib.import_module(${JSON.stringify(SESAME_IMPORT_PATH)})
`.trim();
}

function modelScript(module: string, cls: string): string {
  return `
from ${FOUNDATION_IMPORT_PATH} import show
from ${SESAME_IMPORT_PATH}.${module} import ${cls}
show(${cls}())
`.trim();
}

function App() {
  const [selected, setSelected] = React.useState(MODELS[0]);
  const [dag, setDag] = React.useState<KernelDag | null>(null);
  const [error, setError] = React.useState<string | null>(null);
  const [ready, setReady] = React.useState(false);
  const [busy, setBusy] = React.useState(false);

  const pyodideRef = React.useRef<PyodideLike | null>(null);
  const runCounter = React.useRef(0);

  const kernelApiBaseUrl = React.useMemo(() => resolveKernelApiBaseUrl(), []);
  // The CadbuildrProvider needs exactly one auth credential: a `sessionToken`
  // (server flow — used here for a local / no-auth kernel-api, where the value
  // is ignored downstream) or a `keyId` (managed browser flow). Provide a
  // sessionToken when set; otherwise fall back to the keyId mint flow.
  const sessionToken = React.useMemo(
    () => (import.meta.env.VITE_CADBUILDR_SESSION_TOKEN as string | undefined)?.trim() || undefined,
    [],
  );
  const sdkKeyId = React.useMemo(
    () => (import.meta.env.VITE_CADBUILDR_SDK_KEY_ID as string | undefined)?.trim() || undefined,
    [],
  );
  const hubBaseUrl = React.useMemo(
    () => (import.meta.env.VITE_CADBUILDR_HUB_BASE_URL as string | undefined)?.trim() || undefined,
    [],
  );

  React.useEffect(() => {
    let cancelled = false;
    (async () => {
      try {
        const pyodide = await initializeCadPyodideRuntime({
          packages: { foundation: FOUNDATION_VERSION, foundationPackageName: FOUNDATION_PACKAGE_NAME },
          foundationImportPath: FOUNDATION_IMPORT_PATH,
          foundationDagUtilsPath: FOUNDATION_DAG_UTILS_PATH,
        });
        if (cancelled) return;
        await pyodide.runPythonAsync(foundationCompatScript());
        await pyodide.runPythonAsync(showRebindScript());
        await pyodide.runPythonAsync(installScript(resolveWheelUrl()));
        if (cancelled) return;
        pyodideRef.current = pyodide;
        setReady(true);
      } catch (e) {
        if (!cancelled) setError(e instanceof Error ? e.message : String(e));
      }
    })();
    return () => {
      cancelled = true;
    };
  }, []);

  React.useEffect(() => {
    if (!ready || !pyodideRef.current) return;
    const runId = ++runCounter.current;
    let cancelled = false;
    (async () => {
      try {
        setBusy(true);
        setError(null);
        const result = await runCadPythonCode(
          pyodideRef.current as PyodideLike,
          modelScript(selected.module, selected.cls),
          { foundationImportPath: FOUNDATION_IMPORT_PATH, foundationDagUtilsPath: FOUNDATION_DAG_UTILS_PATH },
        );
        if (cancelled || runId !== runCounter.current) return;
        setDag((result.dag as KernelDag | null) ?? null);
      } catch (e) {
        if (!cancelled && runId === runCounter.current) setError(e instanceof Error ? e.message : String(e));
      } finally {
        if (!cancelled && runId === runCounter.current) setBusy(false);
      }
    })();
    return () => {
      cancelled = true;
    };
  }, [ready, selected]);

  return (
    <div className="page">
      <header className="topbar">
        <span className="brand">
          <Cpu size={16} /> Sesame robot · live CAD
        </span>
        <span className="links">
          <a href="https://github.com/dorianborian/sesame-robot" target="_blank" rel="noreferrer">
            Original project
          </a>
          <a href="https://github.com/cadbuildr" target="_blank" rel="noreferrer">
            <Github size={14} style={{ verticalAlign: "-2px", marginRight: 4 }} />
            CADbuildr
          </a>
        </span>
      </header>

      <section className="hero">
        <h1>
          The Sesame ESP32 quadruped, <span className="emph">rebuilt parametrically.</span>
        </h1>
        <p className="lead">
          Every part below is defined in Python with <code>cadbuildr.foundation</code>, compiled to
          geometry in your browser (Pyodide → DAG → CADbuildr kernel → R3F). Pick the full assembly
          or any individual part to inspect it live.
        </p>
        <div className="badges">
          <span className="badge">Pyodide → kernel-api → R3F</span>
          <span className="badge gray">{MODELS.length} models</span>
        </div>
      </section>

      <section className="workspace">
        <div className="panel sidebar">
          <h2>
            <Box size={16} /> Models
          </h2>
          <div className="model-list">
            {MODELS.map((m) => (
              <button
                key={m.key}
                type="button"
                className={`model-btn${m.key === selected.key ? " active" : ""}`}
                onClick={() => setSelected(m)}
              >
                {m.label}
              </button>
            ))}
          </div>
          <p className="status">
            {error ? <span className="err">⚠ {error}</span> : busy ? "Rendering…" : ready ? "Ready" : "Booting Pyodide…"}
          </p>
        </div>

        <div className="viewer">
          <CadbuildrProvider
            baseUrl={kernelApiBaseUrl}
            hubBaseUrl={hubBaseUrl}
            sessionToken={sessionToken}
            keyId={sessionToken ? undefined : sdkKeyId}
            projectKey="sesame-robot"
          >
            <CadbuildrViewer
              dag={dag}
              background={SCENE_BG}
              cameraPosition={selected.cam}
              fov={42}
              meshRotation={CAD_Z_UP_TO_Y_UP}
              onRender={() => setError(null)}
              onError={(e) => setError(e.message)}
            />
          </CadbuildrProvider>
        </div>
      </section>
    </div>
  );
}

ReactDOM.createRoot(document.getElementById("root") as HTMLElement).render(
  <React.StrictMode>
    <App />
  </React.StrictMode>,
);
