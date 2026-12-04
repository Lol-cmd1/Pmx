import { useCallback, useEffect, useRef, useState } from 'react';
import { PhysicsLabPanel } from './components/PhysicsLabPanel';
import {
  DEFAULT_PARAMS,
  PRESETS,
  PhysicsParams,
  PresetName,
  RegionRule,
  TierName,
  createDefaultRegions,
} from './physics/types';
import { LabToggles, PhysicsLabScene } from './rendering/sceneManager';

function createInitialToggles(): LabToggles {
  const isCompact =
    typeof window !== 'undefined' &&
    (window.innerWidth < 768 || navigator.maxTouchPoints > 0);
  return {
    softEnabled: true,
    softNormals: true,
    heat: false,
    folOn: true,
    colOn: true,
    showCol: false,
    skel: false,
    tips: false,
    skinMat: 'skin|body|face|brow|lash|eye|torso|boob|chest|belly|butt|hip|leg|thigh|arm|hand|foot',
    folEx: 'hair|eye|brow|lash|mouth|teeth|tongue|iris|pupil|hl|sclera|tear|face',
    mode: 'none',
    tool: 'poke',
    tier: isCompact ? 'low' : 'high',
    paused: false,
  };
}

export default function App() {
  const mountRef = useRef<HTMLDivElement>(null);
  const sceneRef = useRef<PhysicsLabScene | null>(null);

  // Mutable live refs read directly by the 60Hz loop without triggering React renders
  const liveParamsRef = useRef<PhysicsParams>({ ...DEFAULT_PARAMS });
  const liveRegionsRef = useRef<RegionRule[]>(createDefaultRegions());
  const liveTogglesRef = useRef<LabToggles>(createInitialToggles());

  // React UI state synchronized with live refs
  const [params, setParams] = useState<PhysicsParams>(() => ({ ...liveParamsRef.current }));
  const [regions, setRegions] = useState<RegionRule[]>(() =>
    liveRegionsRef.current.map((r) => ({ ...r }))
  );
  const [toggles, setToggles] = useState<LabToggles>(() => ({ ...liveTogglesRef.current }));

  const [models, setModels] = useState<string[]>([]);
  const [activeModel, setActiveModel] = useState('');
  const [softStatus, setSoftStatus] = useState('initializing...');
  const [logText, setLogText] = useState('');
  const [hudText, setHudText] = useState('Initializing physics lab...');
  const [panelOpen, setPanelOpen] = useState(true);

  const appendLog = useCallback((msg: string, clear = false) => {
    setLogText((prev) => {
      if (clear) return msg;
      return prev ? `${prev}\n${msg}` : msg;
    });
  }, []);

  useEffect(() => {
    const el = mountRef.current;
    if (!el) return;

    const lab = new PhysicsLabScene(
      el,
      liveParamsRef.current,
      liveRegionsRef.current,
      liveTogglesRef.current,
      {
        onLog: appendLog,
        onModelsFound: (list, active) => {
          setModels(list);
          setActiveModel(active);
        },
        onSoftStatus: setSoftStatus,
        onHudUpdate: setHudText,
        onHeatAutoEnable: () => {
          setToggles((prev) => ({ ...prev, heat: true }));
        },
      }
    );
    sceneRef.current = lab;
    void lab.loadBuiltinArchive();

    const onKeyDown = (ev: KeyboardEvent) => {
      if (
        ev.key.toLowerCase() === 'h' &&
        document.activeElement?.tagName !== 'INPUT' &&
        document.activeElement?.tagName !== 'TEXTAREA'
      ) {
        setPanelOpen((o) => !o);
      }
    };
    window.addEventListener('keydown', onKeyDown);

    return () => {
      window.removeEventListener('keydown', onKeyDown);
      lab.dispose();
      sceneRef.current = null;
    };
  }, [appendLog]);

  // Trigger resize after panel opens/closes so canvas adapts cleanly
  useEffect(() => {
    const id = window.setTimeout(() => {
      window.dispatchEvent(new Event('resize'));
    }, 30);
    return () => window.clearTimeout(id);
  }, [panelOpen]);

  const handleParamChange = useCallback(
    (key: keyof PhysicsParams, value: number, rebuild = false) => {
      liveParamsRef.current[key] = value;
      setParams((prev) => ({ ...prev, [key]: value }));
      if (rebuild) sceneRef.current?.rebuildChains();
    },
    []
  );

  const handleRegionChange = useCallback(
    (idx: number, patch: Partial<RegionRule>, rebuild = false) => {
      Object.assign(liveRegionsRef.current[idx], patch);
      if (patch.re !== undefined) {
        liveRegionsRef.current[idx].rx = undefined;
      }
      setRegions((prev) =>
        prev.map((r, i) => (i === idx ? { ...r, ...patch } : r))
      );
      if (rebuild) sceneRef.current?.rebuildChains();
    },
    []
  );

  const handleToggleChange = useCallback(
    (patch: Partial<LabToggles>, rebuild = false) => {
      Object.assign(liveTogglesRef.current, patch);
      setToggles((prev) => ({ ...prev, ...patch }));
      if (patch.tier !== undefined) {
        sceneRef.current?.applyTier(patch.tier as TierName, true);
        return;
      }
      sceneRef.current?.syncToggles(patch);
      if (rebuild) sceneRef.current?.rebuildChains();
    },
    []
  );

  const handleApplyPreset = useCallback((name: PresetName) => {
    const merged: PhysicsParams = { ...DEFAULT_PARAMS, ...PRESETS[name] };
    Object.assign(liveParamsRef.current, merged);
    setParams(merged);
  }, []);

  const handleSaveJson = useCallback(() => {
    const payload = {
      P: liveParamsRef.current,
      R: liveRegionsRef.current.map((r) => ({
        n: r.n,
        re: r.re,
        on: r.on,
        k: r.k,
        d: r.d,
        g: r.g,
        m: r.m,
        s: r.s,
        soft: !!r.soft,
        ks: r.ks,
        kd: r.kd,
        vol: r.vol,
        rad: r.rad,
      })),
      skinMat: liveTogglesRef.current.skinMat,
      folEx: liveTogglesRef.current.folEx,
      folOn: liveTogglesRef.current.folOn,
      colOn: liveTogglesRef.current.colOn,
    };
    const blob = new Blob([JSON.stringify(payload, null, 2)], {
      type: 'application/json',
    });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = 'naotora-physics.json';
    a.click();
    URL.revokeObjectURL(url);
  }, []);

  const handleLoadJson = useCallback(
    (file: File) => {
      const reader = new FileReader();
      reader.onload = () => {
        try {
          const parsed = JSON.parse(String(reader.result || '{}'));
          if (parsed.P) {
            const merged = { ...DEFAULT_PARAMS, ...parsed.P };
            Object.assign(liveParamsRef.current, merged);
            setParams(merged);
          }
          if (Array.isArray(parsed.R)) {
            for (let i = 0; i < Math.min(parsed.R.length, liveRegionsRef.current.length); i++) {
              Object.assign(liveRegionsRef.current[i], parsed.R[i]);
              liveRegionsRef.current[i].rx = undefined;
            }
            setRegions(liveRegionsRef.current.map((r) => ({ ...r })));
          }
          const patch: Partial<LabToggles> = {};
          if (typeof parsed.skinMat === 'string') patch.skinMat = parsed.skinMat;
          if (typeof parsed.folEx === 'string') patch.folEx = parsed.folEx;
          if (typeof parsed.folOn === 'boolean') patch.folOn = parsed.folOn;
          if (typeof parsed.colOn === 'boolean') patch.colOn = parsed.colOn;
          if (Object.keys(patch).length > 0) {
            Object.assign(liveTogglesRef.current, patch);
            setToggles((prev) => ({ ...prev, ...patch }));
          }
          sceneRef.current?.rebuildChains();
          appendLog('Loaded physics configuration JSON.');
        } catch (err) {
          appendLog(`Invalid JSON config: ${(err as Error).message}`);
        }
      };
      reader.readAsText(file);
    },
    [appendLog]
  );

  return (
    <div className="flex h-screen w-screen flex-col overflow-hidden bg-[#161922] text-[#e6e8ef] md:flex-row">
      {/* 3D Viewport */}
      <main className="relative min-h-[52vh] flex-1 overflow-hidden md:min-h-0">
        <div ref={mountRef} className="h-full w-full" />

        {/* Compact top-left status & control toggle (solid opaque pill, no backdrop-blur) */}
        <div className="pointer-events-none absolute left-3 top-3 right-3 flex items-center justify-between gap-2">
          <div
            data-testid="hud-readout"
            className="max-w-[calc(100%-115px)] truncate rounded border border-[#2c3244] bg-[#141720]/95 px-2.5 py-1 font-mono text-[10.5px] text-[#cfd6ea] tabular-nums sm:text-[11px]"
          >
            {hudText}
          </div>

          <button
            type="button"
            data-testid="toggle-panel-btn"
            onClick={() => setPanelOpen((o) => !o)}
            className="pointer-events-auto cursor-pointer rounded border border-[#343b4f] bg-[#1a1f2d] px-2.5 py-1 text-[11.5px] font-medium text-[#e6e8ef] hover:border-[#5b8cff]"
          >
            {panelOpen ? 'Hide Controls' : 'Show Controls'}
          </button>
        </div>

        {/* Bottom-left concise interaction hint */}
        <div className="pointer-events-none absolute bottom-3 left-3 hidden rounded border border-[#2c3244] bg-[#141720]/90 px-2.5 py-1 text-[11px] text-[#9aa4bd] sm:block">
          Drag: {toggles.tool} · Right-drag / 2-finger: orbit · Scroll: zoom · H: toggle panel
        </div>
      </main>

      {/* Collapsible Inspector Sidebar */}
      {panelOpen && (
        <aside
          data-testid="inspector-panel"
          className="flex h-[48vh] w-full shrink-0 flex-col border-t border-[#2c3244] bg-[#171b24] md:h-full md:w-[360px] md:border-l md:border-t-0"
        >
          <div className="flex items-center justify-between border-b border-[#2c3244] px-3 py-2">
            <div>
              <h1 className="text-[13.5px] font-semibold tracking-tight text-white">
                Naotora Physics Lab
              </h1>
              <p className="text-[10.5px] text-[#8d97b0]">
                120Hz XPBD Chains · Volumetric Soft-Body · Anatomical Colliders
              </p>
            </div>
          </div>

          <PhysicsLabPanel
            models={models}
            activeModel={activeModel}
            onSelectModel={(name) => {
              setActiveModel(name);
              sceneRef.current?.loadModel(name);
            }}
            onUploadZip={(file) => void sceneRef.current?.loadArchiveBuffer(file)}
            params={params}
            onParamChange={handleParamChange}
            regions={regions}
            onRegionChange={handleRegionChange}
            toggles={toggles}
            onToggleChange={handleToggleChange}
            onApplyPreset={handleApplyPreset}
            onRebuildChains={() => sceneRef.current?.rebuildChains()}
            onListBones={() => sceneRef.current?.listBones()}
            onCheckBones={() => sceneRef.current?.checkBones()}
            onResetPhysics={() => sceneRef.current?.resetPhysics()}
            onImpulse={(dir) => sceneRef.current?.triggerImpulse(dir)}
            onFeatherWeights={() => sceneRef.current?.featherWeights()}
            onSmoothWeights={() => sceneRef.current?.smoothWeights()}
            onResetWeights={() => sceneRef.current?.resetWeights()}
            onSaveJson={handleSaveJson}
            onLoadJson={handleLoadJson}
            softStatus={softStatus}
            logText={logText}
          />
        </aside>
      )}
    </div>
  );
}
