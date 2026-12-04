import React, { useRef } from 'react';
import {
  MotionMode,
  PARAM_DEFS,
  PRESETS,
  PhysicsParams,
  PresetName,
  REGION_PARAM_DEFS,
  RegionRule,
  TierName,
  ToolMode,
} from '../physics/types';
import { LabToggles } from '../rendering/sceneManager';

export interface PhysicsLabPanelProps {
  models: string[];
  activeModel: string;
  onSelectModel: (name: string) => void;
  onUploadZip: (file: File) => void;
  params: PhysicsParams;
  onParamChange: (key: keyof PhysicsParams, value: number, rebuild?: boolean) => void;
  regions: RegionRule[];
  onRegionChange: (
    idx: number,
    patch: Partial<RegionRule>,
    rebuild?: boolean
  ) => void;
  toggles: LabToggles;
  onToggleChange: (patch: Partial<LabToggles>, rebuild?: boolean) => void;
  onApplyPreset: (name: PresetName) => void;
  onRebuildChains: () => void;
  onListBones: () => void;
  onCheckBones: () => void;
  onResetPhysics: () => void;
  onImpulse: (dir: [number, number, number]) => void;
  onFeatherWeights: () => void;
  onSmoothWeights: () => void;
  onResetWeights: () => void;
  onSaveJson: () => void;
  onLoadJson: (file: File) => void;
  softStatus: string;
  logText: string;
}

const TOOL_OPTIONS: { value: ToolMode; label: string }[] = [
  { value: 'poke', label: 'Poke (push surface)' },
  { value: 'grab', label: 'Grab & drag' },
  { value: 'paint', label: 'Paint weight +' },
  { value: 'erase', label: 'Erase weight -' },
  { value: 'orbit', label: 'Orbit only' },
];

const MOTION_OPTIONS: { value: MotionMode; label: string }[] = [
  { value: 'none', label: 'None' },
  { value: 'sway', label: 'Body sway' },
  { value: 'spin', label: 'Spin' },
  { value: 'hop', label: 'Hop' },
  { value: 'idle', label: 'Idle breathing' },
  { value: 'walk', label: 'Walk cycle' },
  { value: 'jump', label: 'Jump' },
];

const TIER_OPTIONS: { value: TierName; label: string }[] = [
  { value: 'low', label: 'Low (900 verts · 60Hz)' },
  { value: 'med', label: 'Med (1.8k verts · 120Hz)' },
  { value: 'high', label: 'High (Full · Shadows)' },
];

const PRESET_LIST: { name: PresetName; label: string }[] = [
  { name: 'default', label: 'Default' },
  { name: 'soft', label: 'Soft' },
  { name: 'firm', label: 'Firm' },
  { name: 'bouncy', label: 'Bouncy' },
  { name: 'heavy', label: 'Heavy' },
  { name: 'jelly', label: 'Jelly' },
];

export const PhysicsLabPanel: React.FC<PhysicsLabPanelProps> = ({
  models,
  activeModel,
  onSelectModel,
  onUploadZip,
  params,
  onParamChange,
  regions,
  onRegionChange,
  toggles,
  onToggleChange,
  onApplyPreset,
  onRebuildChains,
  onListBones,
  onCheckBones,
  onResetPhysics,
  onImpulse,
  onFeatherWeights,
  onSmoothWeights,
  onResetWeights,
  onSaveJson,
  onLoadJson,
  softStatus,
  logText,
}) => {
  const jsonInputRef = useRef<HTMLInputElement>(null);

  return (
    <div className="lab-scroll flex-1 overflow-y-auto px-3 pb-6 pt-2 space-y-3 text-[12px]">
      {/* Section 1: Model */}
      <section className="rounded border border-[#2c3244] bg-[#1a1e29] p-2.5 space-y-2">
        <div className="flex items-center justify-between">
          <h2 className="text-[11px] font-semibold uppercase tracking-wider text-[#9aa4bd]">
            Model
          </h2>
          <span className="text-[11px] text-[#7c859e]">PMX / ZIP</span>
        </div>

        <label className="block">
          <span className="sr-only">Upload PMX ZIP Archive</span>
          <input
            type="file"
            accept=".zip"
            aria-label="Upload PMX ZIP Archive"
            onChange={(e) => {
              const file = e.target.files?.[0];
              if (file) onUploadZip(file);
            }}
            className="w-full cursor-pointer rounded border border-[#32384b] bg-[#131620] px-2 py-1 text-[11px] text-[#cfd5e6] file:mr-2 file:cursor-pointer file:rounded file:border-0 file:bg-[#2a3142] file:px-2 file:py-0.5 file:text-[11px] file:text-[#e6e8ef]"
          />
        </label>

        <label className="block space-y-1">
          <span className="block text-[11px] text-[#b4bdd4]">Active model</span>
          <select
            aria-label="Active model"
            data-testid="model-select"
            value={activeModel}
            disabled={models.length === 0}
            onChange={(e) => onSelectModel(e.target.value)}
            className="w-full rounded border border-[#32384b] bg-[#131620] px-2 py-1.5 text-[12px] text-[#e6e8ef] focus:border-[#5b8cff] focus:outline-none"
          >
            {models.length === 0 ? (
              <option value="">Loading archive...</option>
            ) : (
              models.map((m) => (
                <option key={m} value={m}>
                  {m}
                </option>
              ))
            )}
          </select>
        </label>

        <pre
          data-testid="lab-log"
          className="max-h-28 overflow-y-auto whitespace-pre-wrap break-words rounded border border-[#262b3a] bg-[#11141c] p-2 font-mono text-[10.5px] leading-relaxed text-[#9ea8c2]"
        >
          {logText || 'Ready.'}
        </pre>
      </section>

      {/* Section 2: Quick Motion, Presets & Performance */}
      <section className="rounded border border-[#2c3244] bg-[#1a1e29] p-2.5 space-y-2.5">
        <div className="grid grid-cols-2 gap-2">
          <label className="block space-y-1">
            <span className="block text-[11px] font-semibold uppercase tracking-wider text-[#9aa4bd]">
              Test motion
            </span>
            <select
              aria-label="Test motion"
              data-testid="motion-select"
              value={toggles.mode}
              onChange={(e) =>
                onToggleChange({ mode: e.target.value as MotionMode })
              }
              className="w-full rounded border border-[#32384b] bg-[#131620] px-2 py-1.5 text-[12px] text-[#e6e8ef] focus:border-[#5b8cff] focus:outline-none"
            >
              {MOTION_OPTIONS.map((o) => (
                <option key={o.value} value={o.value}>
                  {o.label}
                </option>
              ))}
            </select>
          </label>

          <label className="block space-y-1">
            <span className="block text-[11px] font-semibold uppercase tracking-wider text-[#9aa4bd]">
              Performance
            </span>
            <select
              aria-label="Performance tier"
              data-testid="tier-select"
              value={toggles.tier}
              onChange={(e) =>
                onToggleChange({ tier: e.target.value as TierName }, true)
              }
              className="w-full rounded border border-[#32384b] bg-[#131620] px-2 py-1.5 text-[12px] text-[#e6e8ef] focus:border-[#5b8cff] focus:outline-none"
            >
              {TIER_OPTIONS.map((o) => (
                <option key={o.value} value={o.value}>
                  {o.label}
                </option>
              ))}
            </select>
          </label>
        </div>

        <div className="space-y-1">
          <span className="block text-[11px] font-semibold uppercase tracking-wider text-[#9aa4bd]">
            Presets
          </span>
          <div className="grid grid-cols-3 gap-1.5">
            {PRESET_LIST.map((p) => (
              <button
                key={p.name}
                type="button"
                data-testid={`preset-${p.name}`}
                onClick={() => onApplyPreset(p.name)}
                className="cursor-pointer rounded border border-[#343b4f] bg-[#222836] px-2 py-1 text-[11.5px] font-medium text-[#dce2f2] transition-colors hover:border-[#5b8cff] hover:bg-[#2a3347]"
                title={`Apply ${p.label} preset (${Object.keys(PRESETS[p.name]).length} overrides)`}
              >
                {p.label}
              </button>
            ))}
          </div>
        </div>

        <div className="grid grid-cols-5 gap-1 pt-0.5">
          <button
            type="button"
            data-testid="pause-btn"
            onClick={() => onToggleChange({ paused: !toggles.paused })}
            className={`cursor-pointer rounded border px-2 py-1 text-[11px] font-medium transition-colors ${
              toggles.paused
                ? 'border-[#5b8cff] bg-[#2a3f6e] text-white'
                : 'border-[#343b4f] bg-[#222836] text-[#dce2f2] hover:bg-[#2a3347]'
            }`}
          >
            {toggles.paused ? 'Resume' : 'Pause'}
          </button>
          <button
            type="button"
            data-testid="reset-btn"
            onClick={onResetPhysics}
            className="cursor-pointer rounded border border-[#343b4f] bg-[#222836] px-2 py-1 text-[11px] font-medium text-[#dce2f2] transition-colors hover:bg-[#2a3347]"
          >
            Reset
          </button>
          <button
            type="button"
            data-testid="impulse-x"
            onClick={() => onImpulse([1, 0, 0])}
            className="cursor-pointer rounded border border-[#343b4f] bg-[#222836] px-1.5 py-1 text-[11px] font-medium text-[#dce2f2] transition-colors hover:border-[#5b8cff] hover:bg-[#2a3347]"
            title="Lateral impulse"
          >
            Imp ↔
          </button>
          <button
            type="button"
            data-testid="impulse-y"
            onClick={() => onImpulse([0, 1.3, 0])}
            className="cursor-pointer rounded border border-[#343b4f] bg-[#222836] px-1.5 py-1 text-[11px] font-medium text-[#dce2f2] transition-colors hover:border-[#5b8cff] hover:bg-[#2a3347]"
            title="Vertical impulse"
          >
            Imp ↕
          </button>
          <button
            type="button"
            data-testid="impulse-z"
            onClick={() => onImpulse([0, 0, 1.1])}
            className="cursor-pointer rounded border border-[#343b4f] bg-[#222836] px-1.5 py-1 text-[11px] font-medium text-[#dce2f2] transition-colors hover:border-[#5b8cff] hover:bg-[#2a3347]"
            title="Depth impulse"
          >
            Imp ⇅
          </button>
        </div>
      </section>

      {/* Section 3: Touch tool & Weight Brush */}
      <section className="rounded border border-[#2c3244] bg-[#1a1e29] p-2.5 space-y-2">
        <label className="block space-y-1">
          <span className="block text-[11px] font-semibold uppercase tracking-wider text-[#9aa4bd]">
            Touch tool / weight brush
          </span>
          <select
            aria-label="Touch tool"
            data-testid="tool-select"
            value={toggles.tool}
            onChange={(e) =>
              onToggleChange({ tool: e.target.value as ToolMode })
            }
            className="w-full rounded border border-[#32384b] bg-[#131620] px-2 py-1.5 text-[12px] text-[#e6e8ef] focus:border-[#5b8cff] focus:outline-none"
          >
            {TOOL_OPTIONS.map((o) => (
              <option key={o.value} value={o.value}>
                {o.label}
              </option>
            ))}
          </select>
        </label>

        <div className="grid grid-cols-3 gap-1.5">
          <button
            type="button"
            onClick={onFeatherWeights}
            className="cursor-pointer rounded border border-[#343b4f] bg-[#222836] px-2 py-1 text-[11px] text-[#dce2f2] hover:bg-[#2a3347]"
          >
            Feather edges
          </button>
          <button
            type="button"
            onClick={onSmoothWeights}
            className="cursor-pointer rounded border border-[#343b4f] bg-[#222836] px-2 py-1 text-[11px] text-[#dce2f2] hover:bg-[#2a3347]"
          >
            Smooth weights
          </button>
          <button
            type="button"
            onClick={onResetWeights}
            className="cursor-pointer rounded border border-[#343b4f] bg-[#222836] px-2 py-1 text-[11px] text-[#dce2f2] hover:bg-[#2a3347]"
          >
            Reset weights
          </button>
        </div>
      </section>

      {/* Section 4: Jelly surface layer */}
      <section className="rounded border border-[#2c3244] bg-[#1a1e29] p-2.5 space-y-2">
        <h2 className="text-[11px] font-semibold uppercase tracking-wider text-[#9aa4bd]">
          Jelly surface layer
        </h2>

        <div className="grid grid-cols-1 gap-1.5">
          <label className="flex cursor-pointer items-center gap-2 text-[#dce2f2]">
            <input
              type="checkbox"
              checked={toggles.softEnabled}
              onChange={(e) => onToggleChange({ softEnabled: e.target.checked })}
              className="accent-[#5b8cff]"
            />
            <span>Enable vertex soft-body response</span>
          </label>
          <label className="flex cursor-pointer items-center gap-2 text-[#dce2f2]">
            <input
              type="checkbox"
              checked={toggles.softNormals}
              onChange={(e) => onToggleChange({ softNormals: e.target.checked })}
              className="accent-[#5b8cff]"
            />
            <span>Deformed normals</span>
          </label>
          <label className="flex cursor-pointer items-center gap-2 text-[#dce2f2]">
            <input
              type="checkbox"
              data-testid="toggle-heatmap"
              checked={toggles.heat}
              onChange={(e) => onToggleChange({ heat: e.target.checked })}
              className="accent-[#5b8cff]"
            />
            <span>Weight heatmap</span>
          </label>
          <label className="flex cursor-pointer items-center gap-2 text-[#dce2f2]">
            <input
              type="checkbox"
              checked={toggles.folOn}
              onChange={(e) =>
                onToggleChange({ folOn: e.target.checked }, true)
              }
              className="accent-[#5b8cff]"
            />
            <span>Clothing follows the body</span>
          </label>
          <label className="flex cursor-pointer items-center gap-2 text-[#dce2f2]">
            <input
              type="checkbox"
              checked={toggles.colOn}
              onChange={(e) => onToggleChange({ colOn: e.target.checked })}
              className="accent-[#5b8cff]"
            />
            <span>Collision: arms, torso &amp; thighs</span>
          </label>
          <label className="flex cursor-pointer items-center gap-2 text-[#dce2f2]">
            <input
              type="checkbox"
              data-testid="toggle-colliders"
              checked={toggles.showCol}
              onChange={(e) => onToggleChange({ showCol: e.target.checked })}
              className="accent-[#5b8cff]"
            />
            <span>Show colliders</span>
          </label>
        </div>

        <div className="grid grid-cols-1 gap-1.5 pt-1">
          <label className="block space-y-0.5">
            <span className="text-[11px] text-[#9aa4bd]">Skin materials regex</span>
            <input
              type="text"
              aria-label="Skin materials regex"
              value={toggles.skinMat}
              onChange={(e) => onToggleChange({ skinMat: e.target.value })}
              onBlur={onRebuildChains}
              className="w-full rounded border border-[#32384b] bg-[#131620] px-2 py-1 font-mono text-[11px] text-[#e6e8ef] focus:border-[#5b8cff] focus:outline-none"
            />
          </label>
          <label className="block space-y-0.5">
            <span className="text-[11px] text-[#9aa4bd]">Never follow regex</span>
            <input
              type="text"
              aria-label="Never follow regex"
              value={toggles.folEx}
              onChange={(e) => onToggleChange({ folEx: e.target.value })}
              onBlur={onRebuildChains}
              className="w-full rounded border border-[#32384b] bg-[#131620] px-2 py-1 font-mono text-[11px] text-[#e6e8ef] focus:border-[#5b8cff] focus:outline-none"
            />
          </label>
        </div>

        <div
          data-testid="soft-status"
          className="rounded border border-[#262b3a] bg-[#131620] px-2 py-1.5 text-[11px] text-[#9ec0ff]"
        >
          {softStatus}
        </div>
      </section>

      {/* Section 5: Physics regions (per-region tuning) */}
      <section className="rounded border border-[#2c3244] bg-[#1a1e29] p-2.5 space-y-2.5">
        <div className="flex items-center justify-between">
          <h2 className="text-[11px] font-semibold uppercase tracking-wider text-[#9aa4bd]">
            Physics regions
          </h2>
          <div className="flex gap-1">
            <button
              type="button"
              onClick={onRebuildChains}
              className="cursor-pointer rounded border border-[#343b4f] bg-[#222836] px-2 py-0.5 text-[10.5px] text-[#dce2f2] hover:border-[#5b8cff]"
            >
              Rebuild
            </button>
            <button
              type="button"
              onClick={onListBones}
              className="cursor-pointer rounded border border-[#343b4f] bg-[#222836] px-2 py-0.5 text-[10.5px] text-[#dce2f2] hover:border-[#5b8cff]"
            >
              List bones
            </button>
            <button
              type="button"
              onClick={onCheckBones}
              className="cursor-pointer rounded border border-[#343b4f] bg-[#222836] px-2 py-0.5 text-[10.5px] text-[#dce2f2] hover:border-[#5b8cff]"
            >
              Check
            </button>
          </div>
        </div>

        <div className="space-y-2">
          {regions.map((reg, idx) => (
            <details
              key={reg.n}
              className="rounded border border-[#2c3244] bg-[#151822]"
            >
              <summary className="flex cursor-pointer items-center justify-between px-2 py-1.5 select-none">
                <span className="flex items-center gap-2 font-medium text-[#e6e8ef]">
                  <input
                    type="checkbox"
                    aria-label={`Enable ${reg.n}`}
                    checked={reg.on}
                    onClick={(e) => e.stopPropagation()}
                    onChange={(e) =>
                      onRegionChange(idx, { on: e.target.checked }, true)
                    }
                    className="accent-[#5b8cff]"
                  />
                  {reg.n}
                </span>
                <span className="text-[10.5px] text-[#7f8aa6]">
                  {reg.soft ? 'Jelly + Chain' : 'Chain'}
                </span>
              </summary>

              <div className="space-y-2 border-t border-[#262b3a] p-2">
                <label className="block space-y-0.5">
                  <span className="text-[10.5px] text-[#9aa4bd]">Bone pattern</span>
                  <input
                    type="text"
                    aria-label={`${reg.n} bone pattern`}
                    value={reg.re}
                    onChange={(e) =>
                      onRegionChange(idx, { re: e.target.value })
                    }
                    onBlur={onRebuildChains}
                    className="w-full rounded border border-[#32384b] bg-[#11141c] px-2 py-1 font-mono text-[10.5px] text-[#e6e8ef]"
                  />
                </label>

                <label className="flex cursor-pointer items-center gap-2 text-[11px] text-[#dce2f2]">
                  <input
                    type="checkbox"
                    checked={!!reg.soft}
                    onChange={(e) =>
                      onRegionChange(idx, { soft: e.target.checked }, true)
                    }
                    className="accent-[#5b8cff]"
                  />
                  <span>Jelly surface layer</span>
                </label>

                <div className="space-y-1.5">
                  {REGION_PARAM_DEFS.map((def) => {
                    const val = reg[def.key];
                    return (
                      <div
                        key={def.key}
                        className="grid grid-cols-[105px_1fr_54px] items-center gap-1.5"
                      >
                        <label
                          htmlFor={`reg-${idx}-${def.key}`}
                          className="truncate text-[10.5px] text-[#b4bdd4]"
                          title={def.label}
                        >
                          {def.label}
                        </label>
                        <input
                          id={`reg-${idx}-${def.key}`}
                          type="range"
                          min={def.min}
                          max={def.max}
                          step={def.step}
                          value={val}
                          onChange={(e) =>
                            onRegionChange(
                              idx,
                              { [def.key]: parseFloat(e.target.value) },
                              def.rebuildOnChange
                            )
                          }
                          className="lab-range w-full cursor-pointer"
                        />
                        <input
                          type="number"
                          aria-label={`${reg.n} ${def.label} value`}
                          min={def.min}
                          max={def.max}
                          step={def.step}
                          value={val}
                          onChange={(e) => {
                            const v = parseFloat(e.target.value);
                            if (!Number.isNaN(v)) {
                              onRegionChange(
                                idx,
                                { [def.key]: v },
                                def.rebuildOnChange
                              );
                            }
                          }}
                          className="w-full rounded border border-[#32384b] bg-[#11141c] px-1 py-0.5 text-right font-mono text-[10.5px] text-[#e6e8ef] tabular-nums"
                        />
                      </div>
                    );
                  })}
                </div>
              </div>
            </details>
          ))}
        </div>
      </section>

      {/* Section 6: Global physics parameters */}
      <section className="rounded border border-[#2c3244] bg-[#1a1e29] p-2.5 space-y-2">
        <h2 className="text-[11px] font-semibold uppercase tracking-wider text-[#9aa4bd]">
          Global physics
        </h2>
        <div className="space-y-1.5">
          {PARAM_DEFS.map((def) => {
            const val = params[def.key];
            return (
              <div
                key={def.key}
                className="grid grid-cols-[112px_1fr_56px] items-center gap-1.5"
              >
                <label
                  htmlFor={`param-${def.key}`}
                  className="truncate text-[11px] text-[#c7cfe3]"
                  title={def.label}
                >
                  {def.label}
                </label>
                <input
                  id={`param-${def.key}`}
                  type="range"
                  min={def.min}
                  max={def.max}
                  step={def.step}
                  value={val}
                  onChange={(e) =>
                    onParamChange(
                      def.key,
                      parseFloat(e.target.value),
                      def.rebuildOnChange
                    )
                  }
                  className="lab-range w-full cursor-pointer"
                />
                <input
                  type="number"
                  aria-label={`${def.label} value`}
                  min={def.min}
                  max={def.max}
                  step={def.step}
                  value={val}
                  onChange={(e) => {
                    const v = parseFloat(e.target.value);
                    if (!Number.isNaN(v)) {
                      onParamChange(def.key, v, def.rebuildOnChange);
                    }
                  }}
                  className="w-full rounded border border-[#32384b] bg-[#11141c] px-1 py-0.5 text-right font-mono text-[11px] text-[#e6e8ef] tabular-nums"
                />
              </div>
            );
          })}
        </div>
      </section>

      {/* Section 7: Debug & Config */}
      <section className="rounded border border-[#2c3244] bg-[#1a1e29] p-2.5 space-y-2">
        <h2 className="text-[11px] font-semibold uppercase tracking-wider text-[#9aa4bd]">
          Debug / config
        </h2>
        <div className="flex items-center gap-4">
          <label className="flex cursor-pointer items-center gap-1.5 text-[#dce2f2]">
            <input
              type="checkbox"
              data-testid="toggle-skeleton"
              checked={toggles.skel}
              onChange={(e) => onToggleChange({ skel: e.target.checked })}
              className="accent-[#5b8cff]"
            />
            <span>Skeleton</span>
          </label>
          <label className="flex cursor-pointer items-center gap-1.5 text-[#dce2f2]">
            <input
              type="checkbox"
              data-testid="toggle-tips"
              checked={toggles.tips}
              onChange={(e) => onToggleChange({ tips: e.target.checked })}
              className="accent-[#5b8cff]"
            />
            <span>Sim particles</span>
          </label>
        </div>
        <div className="grid grid-cols-2 gap-2">
          <button
            type="button"
            onClick={onSaveJson}
            className="cursor-pointer rounded border border-[#343b4f] bg-[#222836] px-2 py-1 text-[11.5px] font-medium text-[#dce2f2] hover:border-[#5b8cff] hover:bg-[#2a3347]"
          >
            Save JSON
          </button>
          <button
            type="button"
            onClick={() => jsonInputRef.current?.click()}
            className="cursor-pointer rounded border border-[#343b4f] bg-[#222836] px-2 py-1 text-[11.5px] font-medium text-[#dce2f2] hover:border-[#5b8cff] hover:bg-[#2a3347]"
          >
            Load JSON
          </button>
          <input
            ref={jsonInputRef}
            type="file"
            accept=".json,application/json"
            className="hidden"
            onChange={(e) => {
              const f = e.target.files?.[0];
              if (f) onLoadJson(f);
              e.target.value = '';
            }}
          />
        </div>
      </section>
    </div>
  );
};
