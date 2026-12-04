import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { MMDLoader } from 'three/addons/loaders/MMDLoader.js';
import { MMDParser } from 'three/addons/libs/mmdparser.module.js';
import JSZip from 'jszip';

import {
  buildBoneChains,
  BoneChainNode,
  stepBoneChains,
} from '../physics/chainSolver';
import {
  buildAnatomicalColliders,
  updateColliderEndpoints,
} from '../physics/colliders';
import { closestPointOnSegment, ClosestSegmentResult } from '../physics/math';
import {
  applyProceduralMotion,
  BiomechanicalRig,
  mapBiomechanicalRig,
} from '../physics/proceduralMotion';
import { fixSkeletonHierarchy } from '../physics/rigCleanup';
import {
  buildSoftBodyData,
  restoreSoftBody,
  SoftBodyData,
  updateSoftBody,
} from '../physics/softBody';
import {
  ColliderDef,
  MotionMode,
  PhysicsParams,
  RegionRule,
  TIER_CONFIG,
  TierName,
  ToolMode,
} from '../physics/types';

export interface SceneCallbacks {
  onLog: (msg: string, clear?: boolean) => void;
  onModelsFound: (models: string[], active: string) => void;
  onSoftStatus: (status: string) => void;
  onHudUpdate: (hudText: string) => void;
  onHeatAutoEnable: () => void;
}

export interface LabToggles {
  softEnabled: boolean;
  softNormals: boolean;
  heat: boolean;
  folOn: boolean;
  colOn: boolean;
  showCol: boolean;
  skel: boolean;
  tips: boolean;
  skinMat: string;
  folEx: string;
  mode: MotionMode;
  tool: ToolMode;
  tier: TierName;
  paused: boolean;
}

function detectSoftwareGl(): boolean {
  try {
    const canvas = document.createElement('canvas');
    const gl = canvas.getContext('webgl2') || canvas.getContext('webgl');
    if (!gl) return true;
    const ext = gl.getExtension('WEBGL_debug_renderer_info');
    const param = ext ? ext.UNMASKED_RENDERER_WEBGL : gl.RENDERER;
    const gpu = String(gl.getParameter(param) || '');
    gl.getExtension('WEBGL_lose_context')?.loseContext();
    return /SwiftShader|llvmpipe|softpipe|Software|Basic Render/i.test(gpu);
  } catch {
    return false;
  }
}

function createContactShadowTexture(): THREE.CanvasTexture {
  const size = 256;
  const c = document.createElement('canvas');
  c.width = size;
  c.height = size;
  const ctx = c.getContext('2d')!;
  const grad = ctx.createRadialGradient(size / 2, size / 2, 10, size / 2, size / 2, size / 2);
  grad.addColorStop(0, 'rgba(0,0,0,0.52)');
  grad.addColorStop(0.55, 'rgba(0,0,0,0.20)');
  grad.addColorStop(1, 'rgba(0,0,0,0)');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, size, size);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

export class PhysicsLabScene {
  private container: HTMLElement;
  private renderer: THREE.WebGLRenderer;
  private scene: THREE.Scene;
  private cam: THREE.PerspectiveCamera;
  private ctl: OrbitControls;
  private grid: THREE.GridHelper;
  private floorDisc: THREE.Mesh;
  private contactShadow: THREE.Mesh;
  private keyLight: THREE.DirectionalLight;
  private envTex: THREE.Texture | null = null;
  private isSoftwareGl: boolean;

  private zipMap = new Map<string, string>();
  private pmxMap = new Map<string, ArrayBuffer>();
  private manager: THREE.LoadingManager;

  private mesh: THREE.SkinnedMesh | null = null;
  private chains: BoneChainNode[] = [];
  private softData: SoftBodyData | null = null;
  private restBones: THREE.Quaternion[] = [];
  private rigMap: BiomechanicalRig = {};
  private boneReg: number[] = [];
  private upm = 12.5;
  private basePos = new THREE.Vector3();

  private skelHelper: THREE.SkeletonHelper | null = null;
  private tipPts: THREE.Points | null = null;
  private heatMesh: THREE.SkinnedMesh | null = null;
  private heatDirty = false;

  private cols: ColliderDef[] = [];
  private ca = new Float32Array(0);
  private colGrp: THREE.Group | null = null;
  private colMeshes: THREE.Mesh[] = [];
  private colDrawn = 0;

  private params: PhysicsParams;
  private regions: RegionRule[];
  private toggles: LabToggles;
  private cb: SceneCallbacks;

  private frameId = 0;
  private disposed = false;
  private acc = 0;
  private lastTime = performance.now();
  private simTime = 0;
  private fps = 60;
  private hudTick = 0;

  // Scratch objects (zero GC in loop)
  private readonly _vA = new THREE.Vector3();
  private readonly _vB = new THREE.Vector3();
  private readonly _ndc = new THREE.Vector3();
  private readonly _upV = new THREE.Vector3(0, 1, 0);
  private readonly _rc = new THREE.Raycaster();
  private readonly _gPlane = new THREE.Plane();
  private readonly _gp = new THREE.Vector3();
  private readonly _g0 = new THREE.Vector3();
  private readonly _fw = new THREE.Vector3();
  private readonly _rt = new THREE.Vector3();
  private readonly _up = new THREE.Vector3();
  private readonly _kick = new THREE.Vector3();
  private readonly _segRes: ClosestSegmentResult = { dist: 0, t: 0, cx: 0, cy: 0, cz: 0 };

  private dragState: {
    x: number;
    y: number;
    tool: ToolMode;
    grabType: 'soft' | 'chain' | null;
    chainIdx: number;
  } | null = null;

  constructor(
    container: HTMLElement,
    params: PhysicsParams,
    regions: RegionRule[],
    toggles: LabToggles,
    callbacks: SceneCallbacks
  ) {
    this.container = container;
    this.params = params;
    this.regions = regions;
    this.toggles = toggles;
    this.cb = callbacks;
    this.isSoftwareGl = detectSoftwareGl();

    this.renderer = new THREE.WebGLRenderer({
      antialias: !this.isSoftwareGl,
      powerPreference: 'high-performance',
    });
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.08;
    this.renderer.shadowMap.enabled = !this.isSoftwareGl;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.domElement.dataset.testid = 'physics-canvas';
    this.container.appendChild(this.renderer.domElement);

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x161922);
    this.scene.fog = new THREE.FogExp2(0x161922, 0.0082);

    // Studio reflection environment (enabled on med/high tiers)
    const pmrem = new THREE.PMREMGenerator(this.renderer);
    this.envTex = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environment = this.envTex;
    pmrem.dispose();

    this.cam = new THREE.PerspectiveCamera(40, 1, 0.1, 2000);
    this.ctl = new OrbitControls(this.cam, this.renderer.domElement);
    this.ctl.enableDamping = !this.isSoftwareGl;
    this.ctl.dampingFactor = 0.08;

    // 3-point warm/cool studio lighting
    const hemi = new THREE.HemisphereLight(0xdce8ff, 0x222834, 1.05);
    this.scene.add(hemi);

    this.keyLight = new THREE.DirectionalLight(0xfff5e8, 1.45);
    this.keyLight.position.set(14, 28, 18);
    this.keyLight.castShadow = !this.isSoftwareGl && TIER_CONFIG[toggles.tier].shadows;
    this.keyLight.shadow.mapSize.set(1024, 1024);
    this.keyLight.shadow.camera.near = 2;
    this.keyLight.shadow.camera.far = 75;
    const d = 18;
    this.keyLight.shadow.camera.left = -d;
    this.keyLight.shadow.camera.right = d;
    this.keyLight.shadow.camera.top = d;
    this.keyLight.shadow.camera.bottom = -d;
    this.keyLight.shadow.bias = -0.0005;
    this.keyLight.shadow.normalBias = 0.02;
    this.scene.add(this.keyLight);

    const rimLight = new THREE.DirectionalLight(0x88b4ff, 0.55);
    rimLight.position.set(-14, 18, -16);
    this.scene.add(rimLight);

    // Studio floor disc + contact shadow + grid (staggered Y offsets prevent Z-fighting)
    this.floorDisc = new THREE.Mesh(
      new THREE.CircleGeometry(160, 64),
      new THREE.MeshStandardMaterial({
        color: 0x161922,
        roughness: 0.92,
        metalness: 0.05,
      })
    );
    this.floorDisc.rotation.x = -Math.PI / 2;
    this.floorDisc.receiveShadow = true;
    this.scene.add(this.floorDisc);

    this.contactShadow = new THREE.Mesh(
      new THREE.CircleGeometry(7.5, 32),
      new THREE.MeshBasicMaterial({
        map: createContactShadowTexture(),
        transparent: true,
        depthWrite: false,
      })
    );
    this.contactShadow.rotation.x = -Math.PI / 2;
    this.scene.add(this.contactShadow);

    this.grid = new THREE.GridHelper(60, 60, 0x3b4459, 0x242936);
    this.grid.position.y = 0.02;
    this.scene.add(this.grid);

    this.manager = new THREE.LoadingManager();
    this.manager.setURLModifier((u) => {
      if (!u.startsWith('zip://')) return u;
      const k = decodeURIComponent(u.slice(6)).replace(/\\/g, '/').replace(/\/+/g, '/').toLowerCase();
      const hit = this.zipMap.get(k);
      if (!hit) this.cb.onLog(`MISSING asset: ${k}`);
      return hit || u;
    });

    this.applyTier(toggles.tier, false);
    this.resize();

    window.addEventListener('resize', this.resize);
    this.bindPointerEvents();
    this.startLoop();
  }

  private resize = () => {
    const w = Math.max(1, this.container.clientWidth);
    const h = Math.max(1, this.container.clientHeight);
    this.renderer.setSize(w, h, false);
    this.cam.aspect = w / h;
    this.cam.updateProjectionMatrix();
  };

  public applyTier(tier: TierName, rebuild = true): void {
    this.toggles.tier = tier;
    const cfg = TIER_CONFIG[tier];
    const pr = this.isSoftwareGl ? 1 : Math.min(window.devicePixelRatio || 1, cfg.pr);
    this.renderer.setPixelRatio(pr);
    const useShadows = !this.isSoftwareGl && cfg.shadows;
    this.renderer.shadowMap.enabled = useShadows;
    this.keyLight.castShadow = useShadows;
    this.scene.environment = tier === 'low' ? null : this.envTex;
    if (this.mesh) {
      this.mesh.castShadow = useShadows;
      this.mesh.receiveShadow = useShadows;
    }
    this.resize();
    if (rebuild && this.mesh) this.rebuildChains();
  }

  public syncToggles(next: Partial<LabToggles>): void {
    Object.assign(this.toggles, next);
    if (this.skelHelper) this.skelHelper.visible = this.toggles.skel;
    if (this.tipPts) this.tipPts.visible = this.toggles.tips;
    if (this.colGrp) this.colGrp.visible = this.toggles.showCol;
    if (this.heatMesh) {
      this.heatMesh.visible = this.toggles.heat;
      if (this.toggles.heat) this.heatDirty = true;
    }
  }

  public async loadBuiltinArchive(): Promise<void> {
    this.cb.onLog('Loading built-in Naotora archive...', true);
    try {
      const resp = await fetch('/assets/aistudio/Naotora_PhysicsLab_Jelly_v3_cbf57d21.html');
      if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
      const html = await resp.text();
      const m = html.match(/<script id="zipdata"[^>]*>([\s\S]*?)<\/script>/);
      if (!m) throw new Error('Embedded archive not found in source HTML');
      const b64 = m[1].trim();
      const bin = atob(b64);
      const u8 = new Uint8Array(bin.length);
      for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
      await this.loadArchiveBuffer(u8);
    } catch (err) {
      this.cb.onLog(`Archive load error: ${(err as Error).message}`);
    }
  }

  public async loadArchiveBuffer(data: ArrayBuffer | Uint8Array | File): Promise<void> {
    this.cb.onLog('', true);
    try {
      this.zipMap.clear();
      this.pmxMap.clear();
      const z = await JSZip.loadAsync(data);
      const MIME: Record<string, string> = {
        png: 'image/png',
        jpg: 'image/jpeg',
        jpeg: 'image/jpeg',
        bmp: 'image/bmp',
        gif: 'image/gif',
        webp: 'image/webp',
        tga: 'image/x-tga',
        spa: 'application/octet-stream',
        sph: 'application/octet-stream',
      };
      const models: string[] = [];
      for (const [n, entry] of Object.entries(z.files)) {
        if (entry.dir || n.startsWith('__MACOSX')) continue;
        if (/\.pmx$/i.test(n)) {
          this.pmxMap.set(n, await entry.async('arraybuffer'));
          models.push(n);
        } else {
          const ext = n.split('.').pop()?.toLowerCase() ?? '';
          const mime = MIME[ext] || 'application/octet-stream';
          const b64 = await entry.async('base64');
          this.zipMap.set(n.toLowerCase(), `data:${mime};base64,${b64}`);
        }
      }
      if (!models.length) {
        this.cb.onLog('No .pmx in archive');
        this.cb.onModelsFound([], '');
        return;
      }
      // Prefer Naotora_Leg_Covers.pmx only if default isn't requested; preserve index 0 default
      const active = models[0];
      this.cb.onModelsFound(models, active);
      this.loadModel(active);
    } catch (err) {
      this.cb.onLog(`ZIP error: ${(err as Error).message}`);
    }
  }

  public loadModel(name: string): void {
    this.disposeModel();
    this.cb.onLog(`Loading ${name}...`);
    const buf = this.pmxMap.get(name);
    if (!buf) {
      this.cb.onLog(`Model buffer missing: ${name}`);
      return;
    }
    try {
      const parser = new MMDParser.Parser();
      const data = parser.parsePmx(buf, true);
      const loader = new MMDLoader(this.manager);
      const resourcePath = 'zip://' + name.replace(/[^/]*$/, '');
      const builder = loader.meshBuilder as unknown as {
        build(
          data: unknown,
          resourcePath: string,
          onProgress: ((event: ProgressEvent) => void) | null,
          onError: ((error: unknown) => void) | null
        ): THREE.SkinnedMesh;
      };
      const mesh = builder.build(data, resourcePath, null, (e: unknown) =>
        this.cb.onLog(`Texture/build error: ${String((e as Error)?.message ?? e)}`)
      );
      this.onModelLoaded(mesh);
    } catch (e) {
      this.cb.onLog(`PMX parse/build error: ${(e as Error).message}`);
    }
  }

  private disposeModel(): void {
    if (!this.mesh) return;
    if (this.skelHelper) this.scene.remove(this.skelHelper);
    if (this.tipPts) this.scene.remove(this.tipPts);
    this.scene.remove(this.mesh);
    if (this.mesh.geometry) this.mesh.geometry.dispose();
    const mats = ([] as THREE.Material[]).concat(
      this.mesh.material as THREE.Material | THREE.Material[]
    );
    for (const m of mats) {
      if (!m) continue;
      for (const k of Object.keys(m)) {
        const val = (m as unknown as Record<string, unknown>)[k];
        if (val && typeof val === 'object' && (val as THREE.Texture).isTexture) {
          (val as THREE.Texture).dispose();
        }
      }
      m.dispose();
    }
    if (this.heatMesh) {
      const hm = ([] as THREE.Material[]).concat(this.heatMesh.material);
      hm.forEach((m) => m.dispose());
      this.heatMesh = null;
    }
    this.clearColliders();
    this.mesh = null;
    this.chains = [];
    this.softData = null;
    this.restBones = [];
    this.skelHelper = null;
    this.tipPts = null;
  }

  private onModelLoaded(m: THREE.SkinnedMesh): void {
    this.mesh = m;
    this.scene.add(m);
    const useShadows = !this.isSoftwareGl && TIER_CONFIG[this.toggles.tier].shadows;
    m.castShadow = useShadows;
    m.receiveShadow = useShadows;
    m.frustumCulled = false;

    const box = new THREE.Box3().setFromObject(m);
    const size = box.getSize(new THREE.Vector3());
    const center = box.getCenter(new THREE.Vector3());

    this.upm = size.y / 1.6;
    this.floorDisc.position.y = box.min.y - 0.02;
    this.contactShadow.position.set(center.x, box.min.y + 0.005, center.z);
    this.grid.position.y = box.min.y;
    this.basePos.copy(m.position);

    this.ctl.target.copy(center);
    this.cam.position.set(center.x, center.y + size.y * 0.04, center.z + size.y * 2.15);
    this.ctl.update();

    if (!m.skeleton || !m.skeleton.bones) {
      this.cb.onLog('This PMX did not expose a usable skeleton.');
      return;
    }

    fixSkeletonHierarchy(m, (msg) => this.cb.onLog(msg));
    this.restBones = m.skeleton.bones.map((b) => b.quaternion.clone());
    this.rigMap = mapBiomechanicalRig(m.skeleton.bones);

    this.skelHelper = new THREE.SkeletonHelper(m);
    this.skelHelper.visible = this.toggles.skel;
    this.scene.add(this.skelHelper);

    this.rebuildChains();
    this.cb.onLog(`Bones found: ${m.skeleton.bones.length}`);
  }

  private clearColliders(): void {
    if (this.colGrp) {
      this.scene.remove(this.colGrp);
      this.colGrp.traverse((o) => {
        const mesh = o as THREE.Mesh;
        if (mesh.geometry) mesh.geometry.dispose();
        if (mesh.material) (mesh.material as THREE.Material).dispose();
      });
      this.colGrp = null;
    }
    this.cols = [];
    this.colMeshes = [];
  }

  private buildColliders(): void {
    this.clearColliders();
    if (!this.mesh || !this.mesh.skeleton) return;
    this.mesh.updateMatrixWorld(true);
    this.cols = buildAnatomicalColliders(this.mesh.skeleton, this.upm);
    this.ca = new Float32Array(this.cols.length * 6);
    updateColliderEndpoints(this.cols, this.mesh.skeleton.bones, this.ca);

    this.colGrp = new THREE.Group();
    this.colDrawn = this.params.colScale;
    for (const c of this.cols) {
      const color = c.group === 'limb' ? 0x44ddff : c.group === 'head' ? 0xffbb55 : 0x88ff99;
      const cm = new THREE.Mesh(
        new THREE.CapsuleGeometry(c.radius * this.params.colScale, c.length, 4, 10),
        new THREE.MeshBasicMaterial({
          color,
          wireframe: true,
          transparent: true,
          opacity: 0.45,
          depthTest: false,
        })
      );
      this.colGrp.add(cm);
      this.colMeshes.push(cm);
    }
    this.colGrp.visible = this.toggles.showCol;
    this.scene.add(this.colGrp);
  }

  public rebuildChains(): void {
    if (this.softData) restoreSoftBody(this.softData);
    this.chains = [];
    this.softData = null;
    this.cb.onSoftStatus('no jelly region active');
    if (!this.mesh || !this.mesh.skeleton) return;

    const { chains, boneReg } = buildBoneChains(
      this.mesh,
      this.regions,
      this.restBones,
      this.upm,
      (msg) => this.cb.onLog(msg)
    );
    this.chains = chains;
    this.boneReg = boneReg;

    if (this.tipPts) {
      this.scene.remove(this.tipPts);
      this.tipPts.geometry.dispose();
      (this.tipPts.material as THREE.Material).dispose();
    }
    this.tipPts = new THREE.Points(
      new THREE.BufferGeometry().setFromPoints(chains.map((c) => c.p)),
      new THREE.PointsMaterial({
        color: 0xff6688,
        size: 6,
        sizeAttenuation: false,
        depthTest: false,
      })
    );
    this.tipPts.frustumCulled = false;
    this.tipPts.visible = this.toggles.tips;
    this.scene.add(this.tipPts);

    this.buildColliders();

    this.softData = buildSoftBodyData(
      this.mesh,
      this.regions,
      this.boneReg,
      this.chains,
      this.params,
      this.toggles.tier,
      this.upm,
      this.toggles.skinMat,
      this.toggles.folEx,
      this.toggles.folOn,
      (msg) => this.cb.onLog(msg)
    );

    if (this.softData) {
      const s = this.softData;
      this.cb.onSoftStatus(
        `${s.m.toLocaleString()} jelly particles · ${s.verts.length.toLocaleString()} skin verts · ${s.fv.length.toLocaleString()} clothing followers · ${this.cols.length} colliders`
      );
      this.makeHeatMesh();
    }

    this.cb.onLog(
      'Bone chains: ' +
        this.regions
          .map((r) => `${r.n.split(' / ')[0]} ${chains.filter((c) => c.r === r).length}`)
          .join(' | ')
    );
    this.settle();
    const hz = TIER_CONFIG[this.toggles.tier].substeps * 60;
    this.cb.onHudUpdate(
      `FPS ${this.fps.toFixed(0)} | ${hz}Hz XPBD | chains ${this.chains.length} | soft ${this.softData ? this.softData.active : 0} | ${this.toggles.tier} | ${this.toggles.paused ? 'PAUSED' : 'running'}`
    );
  }

  private makeHeatMesh(): void {
    const s = this.softData;
    if (!s || !this.mesh) return;
    if (!this.heatMesh) {
      s.geo.setAttribute('color', new THREE.BufferAttribute(new Float32Array(s.n * 3), 3));
      this.heatMesh = new THREE.SkinnedMesh(
        s.geo,
        new THREE.MeshBasicMaterial({
          vertexColors: true,
          transparent: true,
          opacity: 0.85,
          polygonOffset: true,
          polygonOffsetFactor: -2,
          polygonOffsetUnits: -2,
        })
      );
      this.heatMesh.frustumCulled = false;
      this.heatMesh.bind(this.mesh.skeleton, this.mesh.bindMatrix);
      this.mesh.add(this.heatMesh);
    }
    this.heatMesh.visible = this.toggles.heat;
    this.paintHeat();
  }

  private paintHeat(): void {
    const s = this.softData;
    if (!s || !this.heatMesh) return;
    const c = this.heatMesh.geometry.getAttribute('color') as THREE.BufferAttribute;
    const col = new THREE.Color();
    for (let v = 0; v < s.n; v++) {
      const i = s.partOf[v];
      if (i < 0) {
        c.setXYZ(v, 0.1, 0.1, 0.14);
        continue;
      }
      col.setHSL((1 - Math.min(1, s.jw[i] * s.pw[i])) * 0.66, 1, 0.5);
      c.setXYZ(v, col.r, col.g, col.b);
    }
    for (let t = 0; t < s.fv.length; t++) {
      const i = s.fp3[t * 3];
      col.setHSL((1 - Math.min(1, s.jw[i] * s.pw[i] * s.fEnv[t])) * 0.66, 0.6, 0.5);
      c.setXYZ(s.fv[t], col.r, col.g, col.b);
    }
    c.needsUpdate = true;
  }

  private stepPhysics(dt: number): void {
    if (!this.mesh) return;
    this.mesh.updateMatrixWorld(true);
    if (this.cols.length > 0) {
      updateColliderEndpoints(this.cols, this.mesh.skeleton.bones, this.ca);
    }
    if (this.chains.length > 0) {
      stepBoneChains(
        this.mesh,
        this.chains,
        this.params,
        this.upm,
        this.cols,
        this.ca,
        this.toggles.colOn,
        dt,
        TIER_CONFIG[this.toggles.tier].substeps
      );
      if (this.cols.length > 0) {
        updateColliderEndpoints(this.cols, this.mesh.skeleton.bones, this.ca);
      }
    }
    if (this.softData) {
      updateSoftBody(
        this.mesh,
        this.softData,
        this.regions,
        this.chains,
        this.params,
        this.toggles.tier,
        this.upm,
        this.cols,
        this.ca,
        this.toggles.colOn,
        this.toggles.softEnabled,
        this.toggles.softNormals,
        dt
      );
    }
  }

  private settle(): void {
    if (!this.mesh || !this.chains.length) return;
    for (let i = 0; i < 60; i++) {
      this.stepPhysics(1 / 60);
    }
  }

  public resetPhysics(): void {
    if (!this.mesh) return;
    this.mesh.position.copy(this.basePos);
    this.mesh.rotation.set(0, 0, 0);
    this.mesh.skeleton.bones.forEach((b, i) => {
      if (this.restBones[i]) b.quaternion.copy(this.restBones[i]);
      b.updateMatrix();
    });
    this.mesh.updateMatrixWorld(true);
    for (const c of this.chains) {
      const p = c.tipL.clone().applyMatrix4(c.b.matrixWorld);
      c.p.copy(p);
      c.v.set(0, 0, 0);
      c.target.copy(p);
      c.prevTarget.copy(p);
      c.hasPrevTarget = false;
      c.impulseAccum.set(0, 0, 0);
    }
    if (this.softData) {
      restoreSoftBody(this.softData);
      this.softData.snap = true;
      this.softData.nDirty = false;
      this.softData.v.fill(0);
    }
    this.simTime = 0;
    this.settle();
  }

  public triggerImpulse(dir: [number, number, number]): void {
    const vx = dir[0] * this.upm * 1.1;
    const vy = dir[1] * this.upm * 1.1;
    const vz = dir[2] * this.upm * 1.1;
    for (const c of this.chains) {
      c.v.x += vx;
      c.v.y += vy;
      c.v.z += vz;
    }
    if (this.softData) {
      const sv = this.softData.v;
      for (let i = 0; i < this.softData.m; i++) {
        sv[i * 3] += vx * 0.75;
        sv[i * 3 + 1] += vy * 0.75;
        sv[i * 3 + 2] += vz * 0.75;
      }
    }
  }

  public featherWeights(): void {
    const s = this.softData;
    if (!s) return;
    const hd = new Int16Array(s.m).fill(-1);
    const qu: number[] = [];
    for (let i = 0; i < s.m; i++) {
      if (s.edge[i]) {
        hd[i] = 0;
        qu.push(i);
      }
    }
    for (let h = 0; h < qu.length; h++) {
      const i = qu[h];
      for (let t = s.nbrStart[i]; t < s.nbrStart[i + 1]; t++) {
        const j = s.nbr[t];
        if (hd[j] < 0) {
          hd[j] = hd[i] + 1;
          qu.push(j);
        }
      }
    }
    for (let i = 0; i < s.m; i++) {
      if (hd[i] >= 0) s.pw[i] *= Math.min(1, (hd[i] + 1) / 5);
    }
    this.heatDirty = true;
  }

  public smoothWeights(): void {
    const s = this.softData;
    if (!s) return;
    for (let it = 0; it < 3; it++) {
      const prev = Float32Array.from(s.pw);
      for (let i = 0; i < s.m; i++) {
        const a = s.nbrStart[i];
        const b = s.nbrStart[i + 1];
        if (a === b) continue;
        let sum = 0;
        for (let k = a; k < b; k++) sum += prev[s.nbr[k]];
        s.pw[i] = prev[i] * 0.5 + (0.5 * sum) / (b - a);
      }
    }
    this.heatDirty = true;
  }

  public resetWeights(): void {
    if (this.softData) {
      this.softData.pw.fill(1);
      this.heatDirty = true;
    }
  }

  public listBones(): void {
    if (!this.mesh) return;
    this.cb.onLog(this.mesh.skeleton.bones.map((b, i) => `${i}: ${b.name}`).join('\n'));
  }

  public checkBones(): void {
    if (!this.mesh) return;
    const bs = this.mesh.skeleton.bones;
    const s = this.softData;
    const lines: string[] = [];
    this.mesh.updateMatrixWorld(true);
    lines.push(
      'Root bones: ' +
        bs
          .filter((b) => !(b.parent && (b.parent as THREE.Bone).isBone))
          .map((b) => b.name)
          .join(', ')
    );
    this.regions.forEach((r, ri) => {
      const ms = bs.filter((_, j) => this.boneReg[j] === ri);
      const leaf = ms.filter(
        (b) => !b.children.some((c) => (c as THREE.Bone).isBone && c.position.lengthSq() > 1e-8)
      ).length;
      lines.push(
        `${r.n}: ${ms.length} bones (${leaf} leaf), ${this.chains.filter((c) => c.r === r).length} chains, ${s ? s.rg.filter((x) => x === ri).length : 0} jelly particles`
      );
    });
    for (const c of this.chains) {
      const p = c.b.parent;
      if (p && (p as THREE.Bone).isBone) {
        const dd = this._vA
          .setFromMatrixPosition(c.b.matrixWorld)
          .distanceTo(this._vB.setFromMatrixPosition(p.matrixWorld));
        if (dd > this.upm * 0.25) {
          lines.push(`far parent: ${c.b.name} <- ${p.name} (${((dd / this.upm) * 100).toFixed(0)} cm)`);
        }
      }
    }
    if (s) lines.push(`clothing followers ${s.fv.length}, colliders ${this.cols.length}`);
    this.cb.onLog(lines.join('\n'));
  }

  /**
   * Front-surface particle picking:
   * - Filters out back-facing particles (`dot(surfaceNormal, rayDir) >= 0.12`)
   * - Rejects particles occluded behind closer anatomical capsules
   */
  private pickSurfaceParticle(e: PointerEvent): number {
    const s = this.softData;
    if (!s) return -1;
    const r = this.renderer.domElement.getBoundingClientRect();
    const px = e.clientX - r.left;
    const py = e.clientY - r.top;
    const ndcX = (px / r.width) * 2 - 1;
    const ndcY = -(py / r.height) * 2 + 1;
    this._rc.setFromCamera(new THREE.Vector2(ndcX, ndcY), this.cam);
    const rayDir = this._rc.ray.direction;
    const rayOrigin = this._rc.ray.origin;

    const PICK2 = 32 * 32;
    let best = -1;
    let bestZ = 1e9;

    for (let i = 0; i < s.m; i++) {
      const k = i * 3;
      // Front-facing normal test so we never grab back-of-body particles through chest/hips
      const nDot = s.sn[k] * rayDir.x + s.sn[k + 1] * rayDir.y + s.sn[k + 2] * rayDir.z;
      if (nDot > 0.12) continue;

      this._ndc.set(s.q[k], s.q[k + 1], s.q[k + 2]).project(this.cam);
      const dx = (this._ndc.x * 0.5 + 0.5) * r.width - px;
      const dy = (-this._ndc.y * 0.5 + 0.5) * r.height - py;
      if (dx * dx + dy * dy < PICK2 && this._ndc.z < bestZ && this._ndc.z < 1) {
        // Occlusion check against nearer limb/head/torso capsules
        const distToCam = this._vA.set(s.q[k], s.q[k + 1], s.q[k + 2]).distanceTo(rayOrigin);
        let occluded = false;
        for (let c = 0; c < this.cols.length; c++) {
          const col = this.cols[c];
          if (col.softBodyOnly) continue;
          const o = c * 6;
          // Approximate ray-capsule occlusion along ray direction at midpoint depth
          closestPointOnSegment(
            this.ca[o], this.ca[o + 1], this.ca[o + 2],
            this.ca[o + 3], this.ca[o + 4], this.ca[o + 5],
            rayOrigin.x + rayDir.x * Math.max(0, distToCam - col.radius * 2),
            rayOrigin.y + rayDir.y * Math.max(0, distToCam - col.radius * 2),
            rayOrigin.z + rayDir.z * Math.max(0, distToCam - col.radius * 2),
            this._segRes
          );
          if (this._segRes.dist < col.radius * this.params.colScale * 0.85) {
            const capDist = this._vB.set(this._segRes.cx, this._segRes.cy, this._segRes.cz).distanceTo(rayOrigin);
            if (capDist + col.radius < distToCam - 0.05 * this.upm) {
              occluded = true;
              break;
            }
          }
        }
        if (!occluded) {
          bestZ = this._ndc.z;
          best = i;
        }
      }
    }
    return best;
  }

  private pickChainNode(e: PointerEvent): number {
    if (!this.chains.length) return -1;
    const r = this.renderer.domElement.getBoundingClientRect();
    const px = e.clientX - r.left;
    const py = e.clientY - r.top;
    const PICK2 = 34 * 34;
    let best = -1;
    let bestZ = 1e9;
    for (let i = 0; i < this.chains.length; i++) {
      const c = this.chains[i];
      if (!c.r.on) continue;
      this._ndc.copy(c.p).project(this.cam);
      const dx = (this._ndc.x * 0.5 + 0.5) * r.width - px;
      const dy = (-this._ndc.y * 0.5 + 0.5) * r.height - py;
      if (dx * dx + dy * dy < PICK2 && this._ndc.z < bestZ && this._ndc.z < 1) {
        bestZ = this._ndc.z;
        best = i;
      }
    }
    return best;
  }

  private applySurfaceTool(i: number, dx: number, dy: number, tool: ToolMode): void {
    const s = this.softData;
    if (!s) return;
    const cx = s.S[i * 3], cy = s.S[i * 3 + 1], cz = s.S[i * 3 + 2];
    const R = (this.params.brush / 100) * this.upm;
    const R2 = R * R;

    this.cam.getWorldDirection(this._fw);
    this._rt.crossVectors(this._fw, this.cam.up).normalize();
    this._up.crossVectors(this._rt, this._fw);
    const clampDelta = (val: number) => Math.max(-40, Math.min(40, val));
    this._kick
      .copy(this._fw)
      .multiplyScalar(0.65)
      .addScaledVector(this._rt, clampDelta(dx) * 0.055)
      .addScaledVector(this._up, -clampDelta(dy) * 0.055)
      .multiplyScalar(this.upm * 0.72 * this.params.pokeForce);

    for (let k = 0; k < s.m; k++) {
      const x = s.S[k * 3] - cx;
      const y = s.S[k * 3 + 1] - cy;
      const z = s.S[k * 3 + 2] - cz;
      const l2 = x * x + y * y + z * z;
      if (l2 > R2) continue;
      const f = 1 - l2 / R2;
      if (tool === 'poke') {
        s.v[k * 3] += this._kick.x * f;
        s.v[k * 3 + 1] += this._kick.y * f;
        s.v[k * 3 + 2] += this._kick.z * f;
      } else {
        s.pw[k] = Math.max(0, Math.min(2, s.pw[k] + (tool === 'paint' ? 1 : -1) * this.params.brushStr * f));
      }
    }
    if (tool !== 'poke') {
      this.heatDirty = true;
      if (!this.toggles.heat) {
        this.toggles.heat = true;
        if (this.heatMesh) this.heatMesh.visible = true;
        this.cb.onHeatAutoEnable();
      }
    }
  }

  private applyChainPoke(chainIdx: number, dx: number, dy: number): void {
    const c = this.chains[chainIdx];
    if (!c) return;
    this.cam.getWorldDirection(this._fw);
    this._rt.crossVectors(this._fw, this.cam.up).normalize();
    this._up.crossVectors(this._rt, this._fw);
    const clampDelta = (val: number) => Math.max(-40, Math.min(40, val));
    this._kick
      .copy(this._fw)
      .multiplyScalar(0.35)
      .addScaledVector(this._rt, clampDelta(dx) * 0.08)
      .addScaledVector(this._up, -clampDelta(dy) * 0.08)
      .multiplyScalar(this.upm * 0.5 * this.params.pokeForce);
    c.v.add(this._kick);
  }

  private bindPointerEvents(): void {
    const el = this.renderer.domElement;
    const setRay = (e: PointerEvent) => {
      const r = el.getBoundingClientRect();
      this._rc.setFromCamera(
        new THREE.Vector2(
          ((e.clientX - r.left) / r.width) * 2 - 1,
          -((e.clientY - r.top) / r.height) * 2 + 1
        ),
        this.cam
      );
    };

    el.addEventListener(
      'pointerdown',
      (e: PointerEvent) => {
        const tool = this.toggles.tool;
        if (tool === 'orbit' || (!this.softData && !this.chains.length)) return;
        const pi = this.pickSurfaceParticle(e);
        if (pi >= 0 && this.softData) {
          this.ctl.enabled = false;
          this.dragState = { x: e.clientX, y: e.clientY, tool, grabType: 'soft', chainIdx: -1 };
          try { el.setPointerCapture(e.pointerId); } catch {}
          if (tool === 'grab') {
            const s = this.softData;
            const R2 = ((this.params.brush / 100) * this.upm) ** 2;
            for (let k = 0; k < s.m; k++) {
              const x = s.S[k * 3] - s.S[pi * 3];
              const y = s.S[k * 3 + 1] - s.S[pi * 3 + 1];
              const z = s.S[k * 3 + 2] - s.S[pi * 3 + 2];
              const l = (x * x + y * y + z * z) / R2;
              s.gw[k] = l < 1 ? 1 - l : 0;
            }
            this._g0.set(s.q[pi * 3], s.q[pi * 3 + 1], s.q[pi * 3 + 2]);
            this._gPlane.setFromNormalAndCoplanarPoint(this.cam.getWorldDirection(this._fw), this._g0);
          } else {
            this.applySurfaceTool(pi, 0, 0, tool);
          }
          return;
        }

        // Fallback for hair/accessory bone chains when poking/grabbing outside soft skin
        if (tool === 'poke' || tool === 'grab') {
          const ci = this.pickChainNode(e);
          if (ci >= 0) {
            this.ctl.enabled = false;
            this.dragState = { x: e.clientX, y: e.clientY, tool, grabType: 'chain', chainIdx: ci };
            try { el.setPointerCapture(e.pointerId); } catch {}
            if (tool === 'grab') {
              this._g0.copy(this.chains[ci].p);
              this._gPlane.setFromNormalAndCoplanarPoint(this.cam.getWorldDirection(this._fw), this._g0);
            } else {
              this.applyChainPoke(ci, 0, 0);
            }
          }
        }
      },
      true
    );

    el.addEventListener('pointermove', (e: PointerEvent) => {
      if (!this.dragState) return;
      if (this.dragState.grabType === 'soft' && this.dragState.tool === 'grab' && this.softData) {
        setRay(e);
        if (this._rc.ray.intersectPlane(this._gPlane, this._gp)) {
          this._gp.sub(this._g0);
          const lim = (this.params.dragMax / 100) * this.upm;
          const l = this._gp.length();
          if (l > lim) this._gp.multiplyScalar(lim / l);
          this.softData.gD[0] = this._gp.x;
          this.softData.gD[1] = this._gp.y;
          this.softData.gD[2] = this._gp.z;
        }
        return;
      }
      if (this.dragState.grabType === 'chain') {
        if (this.dragState.tool === 'grab') {
          setRay(e);
          const c = this.chains[this.dragState.chainIdx];
          if (c && this._rc.ray.intersectPlane(this._gPlane, this._gp)) {
            this._vA.copy(this._gp).sub(c.p);
            c.v.addScaledVector(this._vA, 18);
          }
        } else {
          this.applyChainPoke(this.dragState.chainIdx, e.clientX - this.dragState.x, e.clientY - this.dragState.y);
        }
        this.dragState.x = e.clientX;
        this.dragState.y = e.clientY;
        return;
      }

      const pi = this.pickSurfaceParticle(e);
      if (pi >= 0) {
        this.applySurfaceTool(
          pi,
          e.clientX - this.dragState.x,
          e.clientY - this.dragState.y,
          this.dragState.tool
        );
      }
      this.dragState.x = e.clientX;
      this.dragState.y = e.clientY;
    });

    const endDrag = () => {
      if (!this.dragState) return;
      if (this.dragState.tool === 'grab' && this.softData) {
        this.softData.gw.fill(0);
        this.softData.gD.fill(0);
      }
      this.dragState = null;
      this.ctl.enabled = true;
    };
    el.addEventListener('pointerup', endDrag);
    el.addEventListener('pointercancel', endDrag);
  }

  private startLoop(): void {
    const FIX = 1 / 60;
    const tick = () => {
      if (this.disposed) return;
      const now = performance.now();
      const dt = Math.min((now - this.lastTime) / 1000, 0.1);
      this.lastTime = now;
      this.fps = this.fps * 0.9 + (1 / Math.max(dt, 1e-3)) * 0.1;

      if (this.mesh && !this.toggles.paused && !document.hidden) {
        this.acc += dt * this.params.speed;
        let steps = 0;
        while (this.acc >= FIX && steps++ < 5) {
          this.simTime += FIX;
          applyProceduralMotion(
            this.mesh,
            this.basePos,
            this.rigMap,
            this.restBones,
            this.toggles.mode,
            this.simTime,
            this.params.amp,
            this.upm
          );
          this.stepPhysics(FIX);
          this.acc -= FIX;
        }
        if (steps >= 5) this.acc = 0;

        // Ground contact shadow follows character horizontal root
        this.contactShadow.position.x = this.mesh.position.x;
        this.contactShadow.position.z = this.mesh.position.z;

        if (this.tipPts) {
          const a = this.tipPts.geometry.attributes.position as THREE.BufferAttribute;
          this.chains.forEach((c, idx) => a.setXYZ(idx, c.p.x, c.p.y, c.p.z));
          a.needsUpdate = true;
        }
      }

      if (this.colGrp && this.colGrp.visible) {
        if (this.colDrawn !== this.params.colScale) {
          this.colDrawn = this.params.colScale;
          for (let k = 0; k < this.cols.length; k++) {
            const cm = this.colMeshes[k];
            cm.geometry.dispose();
            cm.geometry = new THREE.CapsuleGeometry(
              this.cols[k].radius * this.params.colScale,
              this.cols[k].length,
              4,
              10
            );
          }
        }
        for (let k = 0; k < this.cols.length; k++) {
          const o = k * 6;
          this._vA.set(this.ca[o], this.ca[o + 1], this.ca[o + 2]);
          this._vB.set(this.ca[o + 3], this.ca[o + 4], this.ca[o + 5]);
          const cm = this.colMeshes[k];
          cm.position.copy(this._vA).add(this._vB).multiplyScalar(0.5);
          this._vB.sub(this._vA);
          if (this._vB.lengthSq() > 1e-8) {
            cm.quaternion.setFromUnitVectors(this._upV, this._vB.normalize());
          }
        }
      }

      if (this.heatDirty) {
        this.paintHeat();
        this.heatDirty = false;
      }

      this.ctl.update();
      this.renderer.render(this.scene, this.cam);

      if (++this.hudTick % 6 === 0) {
        const hz = TIER_CONFIG[this.toggles.tier].substeps * 60;
        this.cb.onHudUpdate(
          `FPS ${this.fps.toFixed(0)} | ${hz}Hz XPBD | chains ${this.chains.length} | soft ${this.softData ? this.softData.active : 0} | ${this.toggles.tier} | ${this.toggles.paused ? 'PAUSED' : 'running'}`
        );
      }

      this.frameId = requestAnimationFrame(tick);
    };

    this.frameId = requestAnimationFrame(tick);
  }

  public dispose(): void {
    this.disposed = true;
    cancelAnimationFrame(this.frameId);
    window.removeEventListener('resize', this.resize);
    this.disposeModel();
    this.ctl.dispose();
    this.renderer.dispose();
    this.renderer.domElement.remove();
  }
}
