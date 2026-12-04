export type PresetName = 'default' | 'soft' | 'firm' | 'bouncy' | 'heavy' | 'jelly';
export type MotionMode = 'none' | 'sway' | 'spin' | 'hop' | 'idle' | 'walk' | 'jump';
export type ToolMode = 'poke' | 'grab' | 'paint' | 'erase' | 'orbit';
export type TierName = 'low' | 'med' | 'high';

export interface PhysicsParams {
  gravity: number;
  damping: number;
  stiffness: number;
  maxMove: number;
  windX: number;
  windZ: number;
  speed: number;
  amp: number;
  softStiffness: number;
  softDamping: number;
  softStrength: number;
  softMax: number;
  softSmooth: number;
  softGravity: number;
  softVolume: number;
  pokeForce: number;
  brush: number;
  brushStr: number;
  follow: number;
  dragMax: number;
  colScale: number;
}

export const DEFAULT_PARAMS: PhysicsParams = {
  gravity: 1,
  damping: 0.1,
  stiffness: 14,
  maxMove: 0.6,
  windX: 0,
  windZ: 0,
  speed: 1,
  amp: 1,
  softStiffness: 14,
  softDamping: 2.5,
  softStrength: 1.2,
  softMax: 4,
  softSmooth: 0.45,
  softGravity: 0.45,
  softVolume: 0.9,
  pokeForce: 1,
  brush: 6,
  brushStr: 0.25,
  follow: 2.5,
  dragMax: 8,
  colScale: 1,
};

export const PRESETS: Record<PresetName, Partial<PhysicsParams>> = {
  default: {},
  soft: {
    stiffness: 8,
    damping: 0.065,
    maxMove: 0.85,
    softStiffness: 10,
    softDamping: 2.0,
    softStrength: 1.4,
    softMax: 5,
  },
  firm: {
    stiffness: 28,
    damping: 0.16,
    maxMove: 0.35,
    softStiffness: 42,
    softDamping: 6.0,
    softStrength: 0.55,
    softMax: 1.6,
  },
  bouncy: {
    stiffness: 12,
    damping: 0.03,
    maxMove: 0.9,
    softStiffness: 11,
    softDamping: 1.1,
    softStrength: 1.5,
    softMax: 6,
  },
  heavy: {
    gravity: 2.2,
    stiffness: 10,
    damping: 0.17,
    softStiffness: 24,
    softDamping: 4.8,
    softStrength: 0.95,
    softMax: 3.2,
    softGravity: 2.0,
  },
  jelly: {
    stiffness: 11,
    damping: 0.05,
    softStiffness: 11,
    softDamping: 1.75,
    softStrength: 1.5,
    softMax: 5.5,
    softSmooth: 0.55,
    softGravity: 0.6,
    softVolume: 1.15,
  },
};

export interface ParamDef {
  key: keyof PhysicsParams;
  label: string;
  min: number;
  max: number;
  step: number;
  rebuildOnChange?: boolean;
}

export const PARAM_DEFS: ParamDef[] = [
  { key: 'gravity', label: 'Gravity ×', min: 0, max: 10, step: 0.05 },
  { key: 'damping', label: 'Bone damping', min: 0, max: 0.5, step: 0.005 },
  { key: 'stiffness', label: 'Bone stiffness', min: 0.5, max: 60, step: 0.5 },
  { key: 'maxMove', label: 'Bone max move', min: 0.05, max: 1.5, step: 0.01 },
  { key: 'windX', label: 'Wind X', min: -10, max: 10, step: 0.1 },
  { key: 'windZ', label: 'Wind Z', min: -10, max: 10, step: 0.1 },
  { key: 'speed', label: 'Sim speed', min: 0.1, max: 2, step: 0.05 },
  { key: 'amp', label: 'Motion amp', min: 0, max: 3, step: 0.05 },
  { key: 'softStiffness', label: 'Jelly stiffness', min: 1, max: 60, step: 0.5 },
  { key: 'softDamping', label: 'Jelly damping', min: 0, max: 15, step: 0.1 },
  { key: 'softStrength', label: 'Jelly amount', min: 0, max: 3, step: 0.05 },
  { key: 'softMax', label: 'Max offset (cm)', min: 0.5, max: 12, step: 0.1 },
  { key: 'softSmooth', label: 'Neighbour coherence', min: 0, max: 0.9, step: 0.01 },
  { key: 'softGravity', label: 'Jelly sag', min: 0, max: 4, step: 0.05 },
  { key: 'softVolume', label: 'Volume keep', min: 0, max: 3, step: 0.05 },
  { key: 'pokeForce', label: 'Poke strength', min: 0, max: 5, step: 0.05 },
  { key: 'brush', label: 'Brush radius (cm)', min: 1, max: 20, step: 0.5 },
  { key: 'brushStr', label: 'Brush strength', min: 0.02, max: 1, step: 0.02 },
  { key: 'follow', label: 'Clothing follow (cm)', min: 0, max: 8, step: 0.1, rebuildOnChange: true },
  { key: 'dragMax', label: 'Drag max pull (cm)', min: 1, max: 25, step: 0.5 },
  { key: 'colScale', label: 'Collider size ×', min: 0.3, max: 2, step: 0.05 },
];

export interface RegionRule {
  n: string;
  re: string;
  on: boolean;
  k: number;
  d: number;
  g: number;
  m: number;
  s: number;
  soft?: boolean;
  ks: number;
  kd: number;
  vol: number;
  rad: number;
  rx?: RegExp | null;
}

export function createDefaultRegions(): RegionRule[] {
  return [
    {
      n: 'Hair',
      re: 'hair|髪|前髪|後髪|ツインテール|ポニーテール',
      on: true,
      k: 1,
      d: 1,
      g: 0.85,
      m: 1,
      s: 0.35,
      soft: false,
      ks: 1,
      kd: 1,
      vol: 1,
      rad: 0,
    },
    {
      n: 'Bust',
      re: 'boob|bust|breast|胸|乳|おっぱい',
      on: true,
      k: 0.6,
      d: 1.35,
      g: 1.15,
      m: 0.9,
      s: 1,
      soft: true,
      ks: 0.75,
      kd: 0.85,
      vol: 1.25,
      rad: 0,
    },
    {
      n: 'Butt',
      re: 'butt|hip|siri|尻|ヒップ',
      on: true,
      k: 0.85,
      d: 1.5,
      g: 0.9,
      m: 0.75,
      s: 0.9,
      soft: true,
      ks: 1.35,
      kd: 1.25,
      vol: 0.9,
      rad: 13,
    },
    {
      n: 'Clothing / accessories',
      re: 'skirt|ribbon|sleeve|cape|scarf|cloth|dress|clothes|earring|アクセ|服|スカート|リボン|袖',
      on: true,
      k: 0.8,
      d: 1.1,
      g: 0.95,
      m: 1,
      s: 0.5,
      soft: false,
      ks: 1,
      kd: 1,
      vol: 1,
      rad: 0,
    },
    {
      n: 'Spine (experimental)',
      re: 'upperchest|upperbody|lowerbody|waist|torso|上半身|下半身',
      on: false,
      k: 0.4,
      d: 2,
      g: 0.5,
      m: 0.3,
      s: 0.3,
      soft: false,
      ks: 1,
      kd: 1,
      vol: 1,
      rad: 0,
    },
  ];
}

export interface RegionParamDef {
  key: 'k' | 'd' | 'g' | 'm' | 's' | 'ks' | 'kd' | 'vol' | 'rad';
  label: string;
  min: number;
  max: number;
  step: number;
  rebuildOnChange?: boolean;
}

export const REGION_PARAM_DEFS: RegionParamDef[] = [
  { key: 'k', label: 'Bone stiffness ×', min: 0.1, max: 3, step: 0.05 },
  { key: 'd', label: 'Bone damping ×', min: 0.2, max: 4, step: 0.05 },
  { key: 'g', label: 'Gravity ×', min: 0, max: 4, step: 0.05 },
  { key: 'm', label: 'Bone range ×', min: 0.1, max: 2, step: 0.05 },
  { key: 's', label: 'Jelly amount ×', min: 0, max: 2, step: 0.05 },
  { key: 'ks', label: 'Jelly stiffness ×', min: 0.2, max: 3, step: 0.05 },
  { key: 'kd', label: 'Jelly damping ×', min: 0.2, max: 3, step: 0.05 },
  { key: 'vol', label: 'Volume keep ×', min: 0, max: 3, step: 0.05 },
  { key: 'rad', label: 'Auto coverage (cm)', min: 0, max: 25, step: 0.5, rebuildOnChange: true },
];

export const EXCLUDE_BONE_RE = /(^|[ _])ik($|[ _])|phys|dummy|helper|control|pivot|操作|表示枠|dam/i;

export const TIER_CONFIG: Record<
  TierName,
  { cap: number; pr: number; nrm: number; substeps: number; shadows: boolean }
> = {
  low: { cap: 900, pr: 1, nrm: 8, substeps: 1, shadows: false },
  med: { cap: 1800, pr: 1.5, nrm: 3, substeps: 2, shadows: false },
  high: { cap: 12000, pr: 2, nrm: 1, substeps: 2, shadows: true },
};

export type ColliderGroup = 'head' | 'torso' | 'limb';

export interface ColliderDef {
  name: string;
  group: ColliderGroup;
  boneAIndex: number;
  boneBIndex: number;
  localOffsetA: [number, number, number];
  localOffsetB: [number, number, number];
  radius: number;
  length: number;
  softBodyOnly?: boolean;
}
