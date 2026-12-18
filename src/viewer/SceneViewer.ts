import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { TransformControls } from 'three/examples/jsm/controls/TransformControls.js';
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js';
import type { Obstacle } from '../geometry/primitives';
import { LRMATE200ID, ROBOT_SPHERES, robotKinematics, type Mat4 } from '../robot';
import type { Cfg } from '../planner/types';

export interface DisplaySettings {
  showSpheres: boolean;
  showStartGhost: boolean;
  showGoalGhost: boolean;
  showAllStates: boolean;
  showToolPath: boolean;
  robotOpacity: number;
  ghostOpacity: number;
  sphereOpacity: number;
}

export const DEFAULT_DISPLAY_SETTINGS: DisplaySettings = {
  showSpheres: false,
  showStartGhost: true,
  showGoalGhost: true,
  showAllStates: false,
  showToolPath: true,
  robotOpacity: 1.0,
  ghostOpacity: 0.28,
  sphereOpacity: 0.35,
};

const LINK_SPHERE_COLORS = [
  0x94a3b8, // base_link
  0xf59e0b, // link_1
  0xfbbf24, // link_2
  0xf97316, // link_3
  0x38bdf8, // link_4
  0xa78bfa, // link_5
  0x34d399, // link_6
];

function applyMat4ToObject(obj: THREE.Object3D, m: Mat4): void {
  // Mat4 is row-major; Three.js Matrix4.set takes row-major arguments.
  obj.matrixAutoUpdate = false;
  obj.matrix.set(
    m[0], m[1], m[2], m[3],
    m[4], m[5], m[6], m[7],
    m[8], m[9], m[10], m[11],
    m[12], m[13], m[14], m[15],
  );
  obj.matrixWorldNeedsUpdate = true;
}

function rpyToQuaternion(rpy: [number, number, number]): THREE.Quaternion {
  // URDF extrinsic XYZ == intrinsic ZYX: Rz(yaw) * Ry(pitch) * Rx(roll)
  const euler = new THREE.Euler(rpy[0], rpy[1], rpy[2], 'ZYX');
  return new THREE.Quaternion().setFromEuler(euler);
}

interface RobotInstance {
  group: THREE.Group;
  links: THREE.Mesh[];
  materials: THREE.MeshStandardMaterial[];
}

export interface ViewerCallbacks {
  onSelectObstacle?: (id: string | null) => void;
  onObstacleMoved?: (obstacle: Obstacle) => void;
}

export class SceneViewer {
  private readonly container: HTMLElement;
  private readonly renderer: THREE.WebGLRenderer;
  private readonly scene: THREE.Scene;
  private readonly camera: THREE.PerspectiveCamera;
  private readonly orbit: OrbitControls;
  private readonly transformControls: TransformControls;
  private readonly raycaster = new THREE.Raycaster();
  private readonly pointer = new THREE.Vector2();

  private readonly geometries: (THREE.BufferGeometry | null)[] = LRMATE200ID.links.map(() => null);
  private mainRobot!: RobotInstance;
  private startGhost!: RobotInstance;
  private goalGhost!: RobotInstance;
  private readonly trailGroup = new THREE.Group();
  private readonly sphereGroup = new THREE.Group();
  private readonly sphereMeshes: THREE.Mesh[] = [];
  private readonly sphereMaterials: THREE.MeshStandardMaterial[] = [];
  private readonly obstacleGroup = new THREE.Group();
  private readonly obstacleObjects = new Map<string, THREE.Object3D>();
  private toolPathLine: THREE.Line | null = null;

  private obstacles: Obstacle[] = [];
  private selectedObstacleId: string | null = null;
  private startCfg: Cfg = [0, 0, 0, 0, 0, 0];
  private goalCfg: Cfg = [0, 0, 0, 0, 0, 0];
  private currentTrajectory: Cfg[] = [];
  private display: DisplaySettings = { ...DEFAULT_DISPLAY_SETTINGS };
  private callbacks: ViewerCallbacks;
  private rafId = 0;
  private resizeObserver: ResizeObserver;
  private pointerDownPos = { x: 0, y: 0 };
  private disposed = false;

  constructor(container: HTMLElement, callbacks: ViewerCallbacks = {}) {
    this.container = container;
    this.callbacks = callbacks;

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x0f141c);

    const w = Math.max(container.clientWidth, 1);
    const h = Math.max(container.clientHeight, 1);
    this.camera = new THREE.PerspectiveCamera(42, w / h, 0.02, 40);
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(1.45, -1.35, 1.15);

    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(w, h);
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.08;
    container.appendChild(this.renderer.domElement);

    this.orbit = new OrbitControls(this.camera, this.renderer.domElement);
    this.orbit.enableDamping = true;
    this.orbit.dampingFactor = 0.08;
    this.orbit.target.set(0.25, 0, 0.42);
    this.orbit.minDistance = 0.35;
    this.orbit.maxDistance = 6.0;
    this.orbit.update();

    this.transformControls = new TransformControls(this.camera, this.renderer.domElement);
    this.transformControls.setSize(0.65);
    this.transformControls.addEventListener('dragging-changed', (ev) => {
      this.orbit.enabled = !ev.value;
    });
    this.transformControls.addEventListener('objectChange', () => {
      this.handleGizmoChange();
    });
    this.scene.add(this.transformControls.getHelper());

    this.setupLightingAndGrid();
    this.initRobots();
    this.initSpheres();
    this.scene.add(this.trailGroup);
    this.scene.add(this.obstacleGroup);

    this.renderer.domElement.addEventListener('pointerdown', this.onPointerDown);
    this.renderer.domElement.addEventListener('pointerup', this.onPointerUp);

    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(container);

    this.loadStlMeshes();
    this.animate();
  }

  private setupLightingAndGrid(): void {
    const hemi = new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 0.85);
    hemi.position.set(0, 0, 3);
    this.scene.add(hemi);

    const key = new THREE.DirectionalLight(0xffffff, 1.55);
    key.position.set(1.8, -1.6, 2.8);
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    key.shadow.camera.near = 0.2;
    key.shadow.camera.far = 8;
    const d = 1.6;
    key.shadow.camera.left = -d;
    key.shadow.camera.right = d;
    key.shadow.camera.top = d;
    key.shadow.camera.bottom = -d;
    key.shadow.bias = -0.0005;
    this.scene.add(key);

    const fill = new THREE.DirectionalLight(0x93c5fd, 0.55);
    fill.position.set(-2.0, 1.8, 1.4);
    this.scene.add(fill);

    // Ground plane at z = 0
    const groundGeo = new THREE.PlaneGeometry(8, 8);
    const groundMat = new THREE.MeshStandardMaterial({
      color: 0x141b26,
      roughness: 0.92,
      metalness: 0.05,
    });
    const ground = new THREE.Mesh(groundGeo, groundMat);
    ground.position.z = -0.0008;
    ground.receiveShadow = true;
    this.scene.add(ground);

    // Z-up XY grid
    const grid = new THREE.GridHelper(3.0, 30, 0x334155, 0x1e293b);
    grid.rotation.x = Math.PI / 2;
    this.scene.add(grid);

    // World origin axes triad
    const axes = new THREE.AxesHelper(0.18);
    axes.position.z = 0.001;
    this.scene.add(axes);
  }

  private createRobotInstance(tintColor: number | null, opacity: number, castShadow: boolean): RobotInstance {
    const group = new THREE.Group();
    const links: THREE.Mesh[] = [];
    const materials: THREE.MeshStandardMaterial[] = [];
    const placeholderGeo = new THREE.BoxGeometry(0.05, 0.05, 0.05);

    for (let i = 0; i < LRMATE200ID.links.length; i++) {
      const spec = LRMATE200ID.links[i];
      const mat = new THREE.MeshStandardMaterial({
        color: tintColor ?? new THREE.Color(spec.color),
        roughness: tintColor !== null ? 0.55 : 0.38,
        metalness: tintColor !== null ? 0.1 : 0.22,
        transparent: opacity < 0.999,
        opacity,
        depthWrite: opacity >= 0.999,
      });
      const mesh = new THREE.Mesh(this.geometries[i] ?? placeholderGeo, mat);
      mesh.castShadow = castShadow;
      mesh.receiveShadow = castShadow;
      group.add(mesh);
      links.push(mesh);
      materials.push(mat);
    }

    return { group, links, materials };
  }

  private initRobots(): void {
    this.mainRobot = this.createRobotInstance(null, this.display.robotOpacity, true);
    this.startGhost = this.createRobotInstance(0x22c55e, this.display.ghostOpacity, false);
    this.goalGhost = this.createRobotInstance(0x38bdf8, this.display.ghostOpacity, false);
    this.scene.add(this.mainRobot.group);
    this.scene.add(this.startGhost.group);
    this.scene.add(this.goalGhost.group);
  }

  private initSpheres(): void {
    const unitSphere = new THREE.SphereGeometry(1, 18, 14);
    for (let i = 0; i < ROBOT_SPHERES.length; i++) {
      const s = ROBOT_SPHERES[i];
      const mat = new THREE.MeshStandardMaterial({
        color: LINK_SPHERE_COLORS[s.link % LINK_SPHERE_COLORS.length],
        roughness: 0.45,
        metalness: 0.05,
        transparent: true,
        opacity: this.display.sphereOpacity,
        depthWrite: false,
      });
      const mesh = new THREE.Mesh(unitSphere, mat);
      mesh.scale.setScalar(s.r);
      this.sphereGroup.add(mesh);
      this.sphereMeshes.push(mesh);
      this.sphereMaterials.push(mat);
    }
    this.sphereGroup.visible = this.display.showSpheres;
    this.scene.add(this.sphereGroup);
  }

  private loadStlMeshes(): void {
    const loader = new STLLoader();
    const base = import.meta.env.BASE_URL ?? '/';
    LRMATE200ID.links.forEach((link, idx) => {
      const url = `${base}meshes/lrmate200id/${link.visualMesh}`;
      loader.load(
        url,
        (geo) => {
          if (this.disposed) {
            geo.dispose();
            return;
          }
          geo.computeVertexNormals();
          this.geometries[idx] = geo;
          this.mainRobot.links[idx].geometry = geo;
          this.startGhost.links[idx].geometry = geo;
          this.goalGhost.links[idx].geometry = geo;
          // Refresh trajectory trail if already populated
          if (this.currentTrajectory.length > 0 && this.display.showAllStates) {
            this.rebuildTrailGhosts();
          }
        },
        undefined,
        (err) => {
          console.error(`Failed to load STL ${url}:`, err);
        },
      );
    });
  }

  private poseRobotInstance(inst: RobotInstance, q: Cfg): Mat4[] {
    const tfs = robotKinematics.linkTransforms(q);
    for (let i = 0; i < inst.links.length; i++) {
      applyMat4ToObject(inst.links[i], tfs[i]);
    }
    return tfs;
  }

  setRobotConfig(q: Cfg, isColliding = false): void {
    const tfs = this.poseRobotInstance(this.mainRobot, q);

    // Update main robot collision tint
    for (let i = 0; i < this.mainRobot.materials.length; i++) {
      const mat = this.mainRobot.materials[i];
      if (isColliding) {
        mat.emissive.setHex(0x7f1d1d);
        mat.emissiveIntensity = 0.65;
      } else {
        mat.emissive.setHex(0x000000);
        mat.emissiveIntensity = 0;
      }
    }

    // Update collision spheres
    for (let i = 0; i < ROBOT_SPHERES.length; i++) {
      const s = ROBOT_SPHERES[i];
      const m = tfs[s.link];
      const wx = m[0] * s.x + m[1] * s.y + m[2] * s.z + m[3];
      const wy = m[4] * s.x + m[5] * s.y + m[6] * s.z + m[7];
      const wz = m[8] * s.x + m[9] * s.y + m[10] * s.z + m[11];
      this.sphereMeshes[i].position.set(wx, wy, wz);
      this.sphereMaterials[i].color.setHex(
        isColliding ? 0xef4444 : LINK_SPHERE_COLORS[s.link % LINK_SPHERE_COLORS.length],
      );
    }
  }

  setStartGoal(start: Cfg, goal: Cfg): void {
    this.startCfg = [...start];
    this.goalCfg = [...goal];
    this.poseRobotInstance(this.startGhost, this.startCfg);
    this.poseRobotInstance(this.goalGhost, this.goalCfg);
  }

  setTrajectory(trajectory: Cfg[]): void {
    this.currentTrajectory = trajectory.map((q) => [...q]);
    this.rebuildToolPath();
    this.rebuildTrailGhosts();
  }

  private rebuildToolPath(): void {
    if (this.toolPathLine) {
      this.scene.remove(this.toolPathLine);
      this.toolPathLine.geometry.dispose();
      (this.toolPathLine.material as THREE.Material).dispose();
      this.toolPathLine = null;
    }
    if (this.currentTrajectory.length < 2) return;

    const points: THREE.Vector3[] = [];
    for (const q of this.currentTrajectory) {
      const p = robotKinematics.toolPose(q).position;
      points.push(new THREE.Vector3(p[0], p[1], p[2]));
    }
    const geo = new THREE.BufferGeometry().setFromPoints(points);
    const mat = new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.9 });
    this.toolPathLine = new THREE.Line(geo, mat);
    this.toolPathLine.visible = this.display.showToolPath;
    this.scene.add(this.toolPathLine);
  }

  private rebuildTrailGhosts(): void {
    while (this.trailGroup.children.length > 0) {
      const child = this.trailGroup.children[0];
      this.trailGroup.remove(child);
    }
    if (!this.display.showAllStates || this.currentTrajectory.length < 2) return;

    // Show up to 14 evenly spaced intermediate states along the trajectory
    const maxGhosts = 14;
    const total = this.currentTrajectory.length;
    const count = Math.min(maxGhosts, total);
    const ghostOpacity = Math.max(0.06, Math.min(0.4, this.display.ghostOpacity * 0.55));

    for (let k = 0; k < count; k++) {
      const idx = Math.round((k / Math.max(1, count - 1)) * (total - 1));
      const t = k / Math.max(1, count - 1);
      const col = new THREE.Color().lerpColors(new THREE.Color(0x22c55e), new THREE.Color(0x38bdf8), t);
      const inst = this.createRobotInstance(col.getHex(), ghostOpacity, false);
      this.poseRobotInstance(inst, this.currentTrajectory[idx]);
      this.trailGroup.add(inst.group);
    }
  }

  setDisplaySettings(settings: DisplaySettings): void {
    const prevShowAll = this.display.showAllStates;
    const prevGhostOp = this.display.ghostOpacity;
    this.display = { ...settings };

    this.sphereGroup.visible = settings.showSpheres;
    this.startGhost.group.visible = settings.showStartGhost;
    this.goalGhost.group.visible = settings.showGoalGhost;
    if (this.toolPathLine) this.toolPathLine.visible = settings.showToolPath;

    const applyOpacity = (inst: RobotInstance, op: number) => {
      for (const mat of inst.materials) {
        mat.opacity = op;
        mat.transparent = op < 0.999;
        mat.depthWrite = op >= 0.999;
        mat.needsUpdate = true;
      }
    };
    applyOpacity(this.mainRobot, settings.robotOpacity);
    applyOpacity(this.startGhost, settings.ghostOpacity);
    applyOpacity(this.goalGhost, settings.ghostOpacity);

    for (const mat of this.sphereMaterials) {
      mat.opacity = settings.sphereOpacity;
    }

    if (prevShowAll !== settings.showAllStates || (settings.showAllStates && prevGhostOp !== settings.ghostOpacity)) {
      this.rebuildTrailGhosts();
    }
  }

  setObstacles(obstacles: Obstacle[], selectedId: string | null): void {
    this.obstacles = obstacles;
    this.selectedObstacleId = selectedId;

    this.transformControls.detach();
    for (const obj of this.obstacleObjects.values()) {
      this.obstacleGroup.remove(obj);
    }
    this.obstacleObjects.clear();

    for (const ob of obstacles) {
      const mesh = this.createObstacleMesh(ob, ob.id === selectedId);
      mesh.userData.obstacleId = ob.id;
      this.obstacleGroup.add(mesh);
      this.obstacleObjects.set(ob.id, mesh);
    }

    if (selectedId && this.obstacleObjects.has(selectedId)) {
      this.transformControls.attach(this.obstacleObjects.get(selectedId)!);
    }
  }

  setGizmoMode(mode: 'translate' | 'rotate'): void {
    this.transformControls.setMode(mode);
  }

  private createObstacleMesh(ob: Obstacle, selected: boolean): THREE.Mesh {
    const color = new THREE.Color(ob.color ?? '#d97757');
    const mat = new THREE.MeshStandardMaterial({
      color,
      roughness: 0.55,
      metalness: 0.1,
      emissive: selected ? new THREE.Color(0x38bdf8) : new THREE.Color(0x000000),
      emissiveIntensity: selected ? 0.35 : 0,
    });

    if (ob.type === 'sphere') {
      const geo = new THREE.SphereGeometry(ob.radius, 24, 18);
      const mesh = new THREE.Mesh(geo, mat);
      mesh.position.set(ob.center[0], ob.center[1], ob.center[2]);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      return mesh;
    }

    if (ob.type === 'cuboid') {
      const geo = new THREE.BoxGeometry(ob.halfExtents[0] * 2, ob.halfExtents[1] * 2, ob.halfExtents[2] * 2);
      const mesh = new THREE.Mesh(geo, mat);
      mesh.position.set(ob.center[0], ob.center[1], ob.center[2]);
      mesh.quaternion.copy(rpyToQuaternion(ob.rotation));
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      return mesh;
    }

    // Capsule: oriented along a -> b (CapsuleGeometry is aligned with local +Y)
    const a = new THREE.Vector3(...ob.a);
    const b = new THREE.Vector3(...ob.b);
    const dir = new THREE.Vector3().subVectors(b, a);
    const len = dir.length();
    const geo = new THREE.CapsuleGeometry(ob.radius, Math.max(len, 1e-4), 10, 18);
    const mesh = new THREE.Mesh(geo, mat);
    mesh.position.addVectors(a, b).multiplyScalar(0.5);
    if (len > 1e-6) {
      mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize());
    }
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    return mesh;
  }

  private handleGizmoChange(): void {
    if (!this.selectedObstacleId) return;
    const obj = this.obstacleObjects.get(this.selectedObstacleId);
    const ob = this.obstacles.find((o) => o.id === this.selectedObstacleId);
    if (!obj || !ob) return;

    const round = (v: number) => Math.round(v * 1000) / 1000;

    if (ob.type === 'sphere') {
      const updated: Obstacle = {
        ...ob,
        center: [round(obj.position.x), round(obj.position.y), round(obj.position.z)],
      };
      this.callbacks.onObstacleMoved?.(updated);
    } else if (ob.type === 'cuboid') {
      const euler = new THREE.Euler().setFromQuaternion(obj.quaternion, 'ZYX');
      const updated: Obstacle = {
        ...ob,
        center: [round(obj.position.x), round(obj.position.y), round(obj.position.z)],
        rotation: [round(euler.x), round(euler.y), round(euler.z)],
      };
      this.callbacks.onObstacleMoved?.(updated);
    } else {
      // Capsule: reconstruct endpoints a, b from center & orientation (+Y axis)
      const halfLen = Math.hypot(ob.b[0] - ob.a[0], ob.b[1] - ob.a[1], ob.b[2] - ob.a[2]) * 0.5;
      const axis = new THREE.Vector3(0, 1, 0).applyQuaternion(obj.quaternion).multiplyScalar(halfLen);
      const c = obj.position;
      const updated: Obstacle = {
        ...ob,
        a: [round(c.x - axis.x), round(c.y - axis.y), round(c.z - axis.z)],
        b: [round(c.x + axis.x), round(c.y + axis.y), round(c.z + axis.z)],
      };
      this.callbacks.onObstacleMoved?.(updated);
    }
  }

  private onPointerDown = (ev: PointerEvent): void => {
    this.pointerDownPos = { x: ev.clientX, y: ev.clientY };
  };

  private onPointerUp = (ev: PointerEvent): void => {
    if (ev.button !== 0) return;
    const dist = Math.hypot(ev.clientX - this.pointerDownPos.x, ev.clientY - this.pointerDownPos.y);
    if (dist > 5) return; // ignore drags
    if (this.transformControls.dragging) return;

    const rect = this.renderer.domElement.getBoundingClientRect();
    this.pointer.x = ((ev.clientX - rect.left) / rect.width) * 2 - 1;
    this.pointer.y = -((ev.clientY - rect.top) / rect.height) * 2 + 1;

    this.raycaster.setFromCamera(this.pointer, this.camera);
    const meshes = Array.from(this.obstacleObjects.values());
    const hits = this.raycaster.intersectObjects(meshes, false);
    if (hits.length > 0) {
      const id = hits[0].object.userData.obstacleId as string | undefined;
      this.callbacks.onSelectObstacle?.(id ?? null);
    }
  };

  resetCamera(): void {
    this.camera.position.set(1.45, -1.35, 1.15);
    this.orbit.target.set(0.25, 0, 0.42);
    this.orbit.update();
  }

  resize(): void {
    const w = Math.max(this.container.clientWidth, 1);
    const h = Math.max(this.container.clientHeight, 1);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }

  private animate = (): void => {
    if (this.disposed) return;
    this.rafId = requestAnimationFrame(this.animate);
    this.orbit.update();
    this.renderer.render(this.scene, this.camera);
  };

  dispose(): void {
    this.disposed = true;
    cancelAnimationFrame(this.rafId);
    this.resizeObserver.disconnect();
    this.renderer.domElement.removeEventListener('pointerdown', this.onPointerDown);
    this.renderer.domElement.removeEventListener('pointerup', this.onPointerUp);
    this.transformControls.dispose();
    this.orbit.dispose();
    this.renderer.dispose();
    this.renderer.domElement.remove();
  }
}
