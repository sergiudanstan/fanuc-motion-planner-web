import type { Obstacle } from '../geometry/primitives';
import {
  DEFAULT_PLANNER_SETTINGS,
  DEFAULT_SIMPLIFY_SETTINGS,
  type Cfg,
  type PlanRequest,
  type PlanResult,
  type PlannerSettings,
  type SimplifySettings,
  type WorkerResponse,
} from '../planner/types';
import { Rng } from '../planner/rng';
import { CollisionChecker, LRMATE200ID, degToRad, radToDeg, robotKinematics } from '../robot';
import { SCENE_PRESETS, cloneObstacles, getPresetById } from '../scenes/presets';
import { DEFAULT_DISPLAY_SETTINGS, SceneViewer, type DisplaySettings } from '../viewer/SceneViewer';

function el<T extends HTMLElement>(id: string): T {
  const node = document.getElementById(id);
  if (!node) throw new Error(`Missing DOM element #${id}`);
  return node as T;
}

export class AppController {
  private readonly viewer: SceneViewer;
  private readonly worker: Worker;
  private readonly uiRng = new Rng(1337);

  private currentPresetId = SCENE_PRESETS[0].id;
  private obstacles: Obstacle[] = [];
  private selectedObstacleId: string | null = null;
  private floorZ: number | null = 0;

  private startCfg: Cfg = [];
  private goalCfg: Cfg = [];
  private activeJointTab: 'start' | 'goal' = 'start';

  private plannerSettings: PlannerSettings = { ...DEFAULT_PLANNER_SETTINGS };
  private simplifySettings: SimplifySettings = { ...DEFAULT_SIMPLIFY_SETTINGS };
  private displaySettings: DisplaySettings = { ...DEFAULT_DISPLAY_SETTINGS };

  private trajectory: Cfg[] = [];
  private isPlaying = false;
  private playT = 0; // normalized [0, 1]
  private playSpeed = 1.0;
  private playLoop = true;
  private playInterpolate = true;
  private lastAnimMs = 0;

  private nextPlanId = 1;
  private activePlanId = 0;
  private rapidReplan = false;
  private rapidTimer: number | null = null;
  private customObstacleSeq = 1;

  private jointSliderInputs: HTMLInputElement[] = [];
  private jointValueSpans: HTMLSpanElement[] = [];

  constructor() {
    this.viewer = new SceneViewer(el('viewport'), {
      onSelectObstacle: (id) => {
        this.selectedObstacleId = id;
        this.refreshObstaclesUI();
        this.viewer.setObstacles(this.obstacles, this.selectedObstacleId);
      },
      onObstacleMoved: (updated) => {
        const idx = this.obstacles.findIndex((o) => o.id === updated.id);
        if (idx >= 0) {
          this.obstacles[idx] = updated;
          this.updateValidityBadges();
          this.renderObstacleEditor();
          this.scheduleRapidReplan();
        }
      },
    });

    this.worker = new Worker(new URL('../planner/worker.ts', import.meta.url), { type: 'module' });
    this.worker.onmessage = (ev: MessageEvent<WorkerResponse>) => this.onWorkerMessage(ev.data);

    this.buildStaticUI();
    this.loadPreset(this.currentPresetId, true);
    requestAnimationFrame(this.tickPlayback);
  }

  private buildStaticUI(): void {
    // Scene dropdown
    const sceneSelect = el<HTMLSelectElement>('scene-select');
    for (const preset of SCENE_PRESETS) {
      const opt = document.createElement('option');
      opt.value = preset.id;
      opt.textContent = preset.name;
      sceneSelect.appendChild(opt);
    }
    sceneSelect.addEventListener('change', () => this.loadPreset(sceneSelect.value, true));
    el('btn-reset-scene').addEventListener('click', () => this.loadPreset(this.currentPresetId, true));
    el('btn-reset-cam').addEventListener('click', () => this.viewer.resetCamera());

    const chkFloor = el<HTMLInputElement>('chk-floor');
    chkFloor.addEventListener('change', () => {
      this.floorZ = chkFloor.checked ? 0 : null;
      this.updateValidityBadges();
      this.scheduleRapidReplan();
    });

    // Planning buttons
    el('btn-plan').addEventListener('click', () => this.requestPlan());
    el('btn-reset-rng').addEventListener('click', () => this.requestPlan(1));
    el('btn-random-goal').addEventListener('click', () => this.sampleRandomValidGoal());

    const chkRapid = el<HTMLInputElement>('chk-rapid-replan');
    chkRapid.addEventListener('change', () => {
      this.rapidReplan = chkRapid.checked;
    });

    // Playback controls
    el('btn-play').addEventListener('click', () => this.togglePlay());
    el('btn-play-reset').addEventListener('click', () => {
      this.isPlaying = false;
      this.playT = 0;
      this.updatePlayButton();
      this.applyPlaybackPose();
    });

    const playFrame = el<HTMLInputElement>('play-frame');
    playFrame.addEventListener('input', () => {
      this.isPlaying = false;
      this.updatePlayButton();
      this.playT = parseFloat(playFrame.value);
      this.applyPlaybackPose();
    });

    const playSpeed = el<HTMLInputElement>('play-speed');
    playSpeed.addEventListener('input', () => {
      this.playSpeed = parseFloat(playSpeed.value);
      el('play-speed-val').textContent = `${this.playSpeed.toFixed(1)}x`;
    });

    el<HTMLInputElement>('chk-loop').addEventListener('change', (e) => {
      this.playLoop = (e.target as HTMLInputElement).checked;
    });
    el<HTMLInputElement>('chk-interp').addEventListener('change', (e) => {
      this.playInterpolate = (e.target as HTMLInputElement).checked;
      this.applyPlaybackPose();
    });

    // Joint tabs & sliders
    el('tab-start').addEventListener('click', () => this.setJointTab('start'));
    el('tab-goal').addEventListener('click', () => this.setJointTab('goal'));
    el('btn-swap-sg').addEventListener('click', () => {
      const tmp = [...this.startCfg];
      this.startCfg = [...this.goalCfg];
      this.goalCfg = tmp;
      this.syncJointSliders();
      this.viewer.setStartGoal(this.startCfg, this.goalCfg);
      this.setDisplayedConfig(this.activeJointTab === 'start' ? this.startCfg : this.goalCfg);
      this.updateValidityBadges();
      this.scheduleRapidReplan();
    });

    const slidersWrap = el('joint-sliders');
    LRMATE200ID.joints.forEach((joint, idx) => {
      const lo = Math.round(radToDeg(joint.lower));
      const hi = Math.round(radToDeg(joint.upper));
      const row = document.createElement('div');
      row.className = 'slider-row';

      const label = document.createElement('label');
      const title = document.createElement('span');
      title.textContent = `J${idx + 1} (${lo}° .. ${hi}°)`;
      const valSpan = document.createElement('span');
      valSpan.className = 'mono';
      valSpan.textContent = '0.0°';
      label.append(title, valSpan);

      const input = document.createElement('input');
      input.type = 'range';
      input.min = String(lo);
      input.max = String(hi);
      input.step = '0.5';
      input.value = '0';
      input.addEventListener('input', () => {
        const deg = parseFloat(input.value);
        const rad = degToRad(deg);
        if (this.activeJointTab === 'start') {
          this.startCfg[idx] = rad;
          this.setDisplayedConfig(this.startCfg);
        } else {
          this.goalCfg[idx] = rad;
          this.setDisplayedConfig(this.goalCfg);
        }
        valSpan.textContent = `${deg.toFixed(1)}°`;
        this.isPlaying = false;
        this.updatePlayButton();
        this.viewer.setStartGoal(this.startCfg, this.goalCfg);
        this.updateValidityBadges();
        this.scheduleRapidReplan();
      });

      row.append(label, input);
      slidersWrap.appendChild(row);
      this.jointSliderInputs.push(input);
      this.jointValueSpans.push(valSpan);
    });

    // Obstacles buttons
    el('btn-add-sphere').addEventListener('click', () => this.addObstacle('sphere'));
    el('btn-add-cuboid').addEventListener('click', () => this.addObstacle('cuboid'));
    el('btn-add-capsule').addEventListener('click', () => this.addObstacle('capsule'));

    el('btn-gizmo-translate').addEventListener('click', () => {
      this.viewer.setGizmoMode('translate');
      el('btn-gizmo-translate').classList.add('active');
      el('btn-gizmo-rotate').classList.remove('active');
    });
    el('btn-gizmo-rotate').addEventListener('click', () => {
      this.viewer.setGizmoMode('rotate');
      el('btn-gizmo-rotate').classList.add('active');
      el('btn-gizmo-translate').classList.remove('active');
    });
    el('btn-gizmo-none').addEventListener('click', () => {
      this.selectedObstacleId = null;
      this.refreshObstaclesUI();
      this.viewer.setObstacles(this.obstacles, null);
    });

    // Planner & simplify settings
    const bindNum = (id: string, cb: (v: number) => void) => {
      const inp = el<HTMLInputElement>(id);
      inp.addEventListener('change', () => {
        const v = parseFloat(inp.value);
        if (Number.isFinite(v)) cb(v);
      });
    };
    bindNum('set-max-iter', (v) => (this.plannerSettings.maxIterations = Math.max(50, Math.round(v))));
    bindNum('set-step', (v) => (this.plannerSettings.stepSize = Math.max(0.02, v)));
    bindNum('set-res', (v) => (this.plannerSettings.resolution = Math.max(0.005, v)));
    bindNum('set-bias', (v) => (this.plannerSettings.goalBias = Math.min(0.8, Math.max(0, v))));
    bindNum('set-shortcut', (v) => (this.simplifySettings.shortcutIterations = Math.max(0, Math.round(v))));
    bindNum('set-spline', (v) => (this.simplifySettings.splineIterations = Math.max(0, Math.round(v))));

    // Display settings
    const bindChk = (id: string, key: keyof DisplaySettings) => {
      const inp = el<HTMLInputElement>(id);
      inp.addEventListener('change', () => {
        (this.displaySettings[key] as boolean) = inp.checked;
        this.viewer.setDisplaySettings(this.displaySettings);
      });
    };
    bindChk('chk-spheres', 'showSpheres');
    bindChk('chk-start-ghost', 'showStartGhost');
    bindChk('chk-goal-ghost', 'showGoalGhost');
    bindChk('chk-all-states', 'showAllStates');
    bindChk('chk-tool-path', 'showToolPath');

    const bindOp = (id: string, valId: string, key: 'robotOpacity' | 'ghostOpacity' | 'sphereOpacity') => {
      const inp = el<HTMLInputElement>(id);
      inp.addEventListener('input', () => {
        const v = parseFloat(inp.value);
        this.displaySettings[key] = v;
        el(valId).textContent = v.toFixed(2);
        this.viewer.setDisplaySettings(this.displaySettings);
      });
    };
    bindOp('op-robot', 'op-robot-val', 'robotOpacity');
    bindOp('op-ghost', 'op-ghost-val', 'ghostOpacity');
    bindOp('op-sphere', 'op-sphere-val', 'sphereOpacity');
  }

  private loadPreset(id: string, autoPlan: boolean): void {
    const preset = getPresetById(id);
    this.currentPresetId = preset.id;
    el<HTMLSelectElement>('scene-select').value = preset.id;
    el('scene-desc').textContent = preset.description;

    this.obstacles = cloneObstacles(preset.obstacles);
    this.selectedObstacleId = null;
    this.floorZ = preset.floorZ;
    el<HTMLInputElement>('chk-floor').checked = preset.floorZ !== null;

    this.startCfg = [...preset.start];
    this.goalCfg = [...preset.goal];
    this.trajectory = [];
    this.isPlaying = false;
    this.playT = 0;
    this.updatePlayButton();

    this.syncJointSliders();
    this.refreshObstaclesUI();
    this.viewer.setObstacles(this.obstacles, null);
    this.viewer.setStartGoal(this.startCfg, this.goalCfg);
    this.viewer.setTrajectory([]);
    this.setDisplayedConfig(this.startCfg);
    this.updateValidityBadges();
    this.updateFrameReadout();

    if (autoPlan) {
      this.requestPlan(1);
    }
  }

  private makeChecker(): CollisionChecker {
    return new CollisionChecker(robotKinematics, this.obstacles, { floorZ: this.floorZ });
  }

  private setDisplayedConfig(q: Cfg): void {
    const valid = this.makeChecker().isValid(q);
    this.viewer.setRobotConfig(q, !valid);
    const p = robotKinematics.toolPose(q).position;
    el('hud-tool').textContent = `tool0: (${p[0].toFixed(3)}, ${p[1].toFixed(3)}, ${p[2].toFixed(3)})`;
  }

  private updateValidityBadges(): void {
    const checker = this.makeChecker();
    const sRes = checker.check(this.startCfg);
    const gRes = checker.check(this.goalCfg);

    const setBadge = (id: string, prefix: string, res: ReturnType<CollisionChecker['check']>) => {
      const node = el(id);
      if (res.valid) {
        node.textContent = `${prefix}: Valid`;
        node.className = 'pill pill-ok';
      } else {
        node.textContent = `${prefix}: ${res.reason ?? 'invalid'}`;
        node.className = 'pill pill-err';
      }
    };
    setBadge('badge-start', 'Start', sRes);
    setBadge('badge-goal', 'Goal', gRes);
  }

  private setJointTab(tab: 'start' | 'goal'): void {
    this.activeJointTab = tab;
    el('tab-start').classList.toggle('active', tab === 'start');
    el('tab-goal').classList.toggle('active', tab === 'goal');
    this.syncJointSliders();
    this.isPlaying = false;
    this.updatePlayButton();
    this.setDisplayedConfig(tab === 'start' ? this.startCfg : this.goalCfg);
  }

  private syncJointSliders(): void {
    const cfg = this.activeJointTab === 'start' ? this.startCfg : this.goalCfg;
    for (let i = 0; i < cfg.length; i++) {
      const deg = radToDeg(cfg[i]);
      this.jointSliderInputs[i].value = deg.toFixed(1);
      this.jointValueSpans[i].textContent = `${deg.toFixed(1)}°`;
    }
  }

  private sampleRandomValidGoal(): void {
    const checker = this.makeChecker();
    const lo = robotKinematics.lower;
    const hi = robotKinematics.upper;
    for (let attempt = 0; attempt < 400; attempt++) {
      const q: Cfg = [];
      for (let j = 0; j < robotKinematics.dof; j++) {
        // Keep J6 within [-180, 180] for nicer visual goals
        const minJ = j === 5 ? Math.max(lo[j], -Math.PI) : lo[j];
        const maxJ = j === 5 ? Math.min(hi[j], Math.PI) : hi[j];
        q.push(this.uiRng.range(minJ, maxJ));
      }
      if (checker.isValid(q)) {
        this.goalCfg = q;
        this.viewer.setStartGoal(this.startCfg, this.goalCfg);
        if (this.activeJointTab === 'goal') {
          this.syncJointSliders();
          this.setDisplayedConfig(this.goalCfg);
        }
        this.updateValidityBadges();
        this.requestPlan();
        return;
      }
    }
    this.setHudStatus('No valid random goal found', 'err');
  }

  private addObstacle(type: Obstacle['type']): void {
    const id = `custom-${type}-${this.customObstacleSeq++}`;
    let ob: Obstacle;
    if (type === 'sphere') {
      ob = { id, name: `Sphere ${this.customObstacleSeq - 1}`, type: 'sphere', center: [0.42, 0.0, 0.45], radius: 0.09, color: '#38bdf8' };
    } else if (type === 'cuboid') {
      ob = {
        id,
        name: `Cuboid ${this.customObstacleSeq - 1}`,
        type: 'cuboid',
        center: [0.42, 0.0, 0.35],
        halfExtents: [0.08, 0.08, 0.12],
        rotation: [0, 0, 0],
        color: '#d97757',
      };
    } else {
      ob = {
        id,
        name: `Capsule ${this.customObstacleSeq - 1}`,
        type: 'capsule',
        a: [0.42, -0.1, 0.25],
        b: [0.42, 0.1, 0.55],
        radius: 0.04,
        color: '#a78bfa',
      };
    }
    this.obstacles.push(ob);
    this.selectedObstacleId = id;
    this.refreshObstaclesUI();
    this.viewer.setObstacles(this.obstacles, this.selectedObstacleId);
    this.updateValidityBadges();
    this.scheduleRapidReplan();
  }

  private removeObstacle(id: string): void {
    this.obstacles = this.obstacles.filter((o) => o.id !== id);
    if (this.selectedObstacleId === id) this.selectedObstacleId = null;
    this.refreshObstaclesUI();
    this.viewer.setObstacles(this.obstacles, this.selectedObstacleId);
    this.updateValidityBadges();
    this.scheduleRapidReplan();
  }

  private refreshObstaclesUI(): void {
    el('obs-count').textContent = String(this.obstacles.length);
    const list = el('obstacle-list');
    list.innerHTML = '';

    for (const ob of this.obstacles) {
      const item = document.createElement('div');
      item.className = `obs-item${ob.id === this.selectedObstacleId ? ' selected' : ''}`;
      item.addEventListener('click', () => {
        this.selectedObstacleId = ob.id === this.selectedObstacleId ? null : ob.id;
        this.refreshObstaclesUI();
        this.viewer.setObstacles(this.obstacles, this.selectedObstacleId);
      });

      const name = document.createElement('span');
      name.className = 'obs-item-name';
      name.textContent = ob.name;

      const tag = document.createElement('span');
      tag.className = 'obs-type-tag';
      tag.textContent = ob.type;

      const del = document.createElement('button');
      del.className = 'btn-danger';
      del.textContent = '×';
      del.title = 'Remove obstacle';
      del.addEventListener('click', (e) => {
        e.stopPropagation();
        this.removeObstacle(ob.id);
      });

      item.append(name, tag, del);
      list.appendChild(item);
    }

    this.renderObstacleEditor();
  }

  private renderObstacleEditor(): void {
    const editor = el('obstacle-editor');
    const ob = this.obstacles.find((o) => o.id === this.selectedObstacleId);
    if (!ob) {
      editor.classList.add('hidden');
      editor.innerHTML = '';
      return;
    }

    editor.classList.remove('hidden');
    editor.innerHTML = '';

    const title = document.createElement('div');
    title.className = 'row';
    const label = document.createElement('strong');
    label.textContent = `Edit: ${ob.name}`;
    label.style.flex = '1';
    const colorInput = document.createElement('input');
    colorInput.type = 'color';
    colorInput.value = ob.color ?? '#d97757';
    colorInput.addEventListener('input', () => {
      ob.color = colorInput.value;
      this.viewer.setObstacles(this.obstacles, this.selectedObstacleId);
    });
    title.append(label, colorInput);
    editor.appendChild(title);

    const addVec3 = (lbl: string, vec: [number, number, number], step: number, scale = 1, onChange: () => void) => {
      const row = document.createElement('div');
      row.className = 'vec3-row';
      const s = document.createElement('span');
      s.textContent = lbl;
      row.appendChild(s);
      for (let i = 0; i < 3; i++) {
        const inp = document.createElement('input');
        inp.type = 'number';
        inp.step = String(step);
        inp.value = (vec[i] * scale).toFixed(step < 1 ? 3 : 1);
        inp.addEventListener('change', () => {
          const v = parseFloat(inp.value);
          if (!Number.isFinite(v)) return;
          vec[i] = v / scale;
          onChange();
        });
        row.appendChild(inp);
      }
      editor.appendChild(row);
    };

    const addScalar = (lbl: string, val: number, min: number, step: number, onSet: (v: number) => void) => {
      const row = document.createElement('div');
      row.className = 'row';
      const s = document.createElement('span');
      s.className = 'm-label';
      s.textContent = lbl;
      s.style.width = '70px';
      const inp = document.createElement('input');
      inp.type = 'number';
      inp.min = String(min);
      inp.step = String(step);
      inp.value = val.toFixed(3);
      inp.style.flex = '1';
      inp.addEventListener('change', () => {
        const v = parseFloat(inp.value);
        if (Number.isFinite(v) && v >= min) onSet(v);
      });
      row.append(s, inp);
      editor.appendChild(row);
    };

    const commit = () => {
      this.viewer.setObstacles(this.obstacles, this.selectedObstacleId);
      this.updateValidityBadges();
      this.scheduleRapidReplan();
    };

    if (ob.type === 'sphere') {
      addVec3('Center', ob.center, 0.01, 1, commit);
      addScalar('Radius (m)', ob.radius, 0.01, 0.01, (v) => {
        ob.radius = v;
        commit();
      });
    } else if (ob.type === 'cuboid') {
      addVec3('Center', ob.center, 0.01, 1, commit);
      addVec3('HalfExt', ob.halfExtents, 0.01, 1, () => {
        ob.halfExtents = [
          Math.max(0.01, ob.halfExtents[0]),
          Math.max(0.01, ob.halfExtents[1]),
          Math.max(0.01, ob.halfExtents[2]),
        ];
        commit();
      });
      addVec3('RPY (°)', ob.rotation, 5, 180 / Math.PI, commit);
    } else {
      addVec3('Point A', ob.a, 0.01, 1, commit);
      addVec3('Point B', ob.b, 0.01, 1, commit);
      addScalar('Radius (m)', ob.radius, 0.01, 0.01, (v) => {
        ob.radius = v;
        commit();
      });
    }
  }

  private scheduleRapidReplan(): void {
    if (!this.rapidReplan) return;
    if (this.rapidTimer !== null) window.clearTimeout(this.rapidTimer);
    this.rapidTimer = window.setTimeout(() => {
      this.rapidTimer = null;
      this.requestPlan();
    }, 60);
  }

  private requestPlan(seed?: number): void {
    const id = this.nextPlanId++;
    this.activePlanId = id;
    this.setHudStatus('Planning...', 'busy');
    el('m-status').textContent = 'Planning...';

    const req: PlanRequest = {
      type: 'plan',
      id,
      start: [...this.startCfg],
      goal: [...this.goalCfg],
      obstacles: cloneObstacles(this.obstacles),
      planner: { ...this.plannerSettings },
      simplify: { ...this.simplifySettings },
      floorZ: this.floorZ,
      seed,
    };
    this.worker.postMessage(req);
  }

  private onWorkerMessage(msg: WorkerResponse): void {
    if (msg.id !== this.activePlanId) return; // stale response

    if (msg.type === 'progress') {
      el('m-states').textContent = `${msg.progress.statesChecked.toLocaleString()}`;
      el('m-time').textContent = `${msg.progress.elapsedMs.toFixed(1)} ms`;
      return;
    }

    const r: PlanResult = msg.result;
    el('m-time').textContent = `${r.totalTimeMs.toFixed(1)} ms (P:${r.planningTimeMs.toFixed(1)} S:${r.simplifyTimeMs.toFixed(1)})`;
    el('m-states').textContent = `${r.statesChecked.toLocaleString()}`;

    if (r.solved && r.trajectory.length > 0) {
      this.trajectory = r.trajectory;
      this.playT = 0;
      this.isPlaying = true;
      this.lastAnimMs = performance.now();
      this.updatePlayButton();
      this.viewer.setTrajectory(this.trajectory);
      this.applyPlaybackPose();

      el('m-status').textContent = 'Solved';
      el('m-cost').textContent = `${r.waypointCount} wp / ${r.finalCost.toFixed(2)} rad`;
      this.setHudStatus(`Solved in ${r.totalTimeMs.toFixed(1)} ms`, 'ok');
    } else {
      this.trajectory = [];
      this.isPlaying = false;
      this.updatePlayButton();
      this.viewer.setTrajectory([]);
      this.updateFrameReadout();

      const reason = r.error ?? r.failure ?? 'failed';
      el('m-status').textContent = `Failed (${reason})`;
      el('m-cost').textContent = '—';
      this.setHudStatus(`Failed: ${reason}`, 'err');
    }
  }

  private setHudStatus(text: string, kind: 'ok' | 'err' | 'busy' | 'idle'): void {
    const node = el('hud-status');
    node.textContent = text;
    node.className = `pill pill-${kind}`;
  }

  private togglePlay(): void {
    if (this.trajectory.length < 2) return;
    this.isPlaying = !this.isPlaying;
    if (this.isPlaying && this.playT >= 1) this.playT = 0;
    this.lastAnimMs = performance.now();
    this.updatePlayButton();
  }

  private updatePlayButton(): void {
    el('btn-play').textContent = this.isPlaying ? 'Pause' : 'Play';
  }

  private updateFrameReadout(): void {
    const n = this.trajectory.length;
    const idx = n > 0 ? Math.min(n - 1, Math.round(this.playT * (n - 1))) : 0;
    el('play-frame-val').textContent = `${n > 0 ? idx + 1 : 0} / ${n}`;
    el<HTMLInputElement>('play-frame').value = String(this.playT);
  }

  private applyPlaybackPose(): void {
    this.updateFrameReadout();
    const n = this.trajectory.length;
    if (n === 0) return;

    const f = this.playT * (n - 1);
    const i0 = Math.min(n - 1, Math.floor(f));
    const i1 = Math.min(n - 1, i0 + 1);
    const alpha = this.playInterpolate ? f - i0 : 0;

    const q0 = this.trajectory[i0];
    const q1 = this.trajectory[i1];
    const q: Cfg = q0.map((v, j) => v + (q1[j] - v) * alpha);
    this.setDisplayedConfig(q);
  }

  private tickPlayback = (now: number): void => {
    requestAnimationFrame(this.tickPlayback);
    if (!this.isPlaying || this.trajectory.length < 2) return;

    const dt = Math.min(0.1, (now - this.lastAnimMs) / 1000);
    this.lastAnimMs = now;

    // Base duration ~2.4 seconds per full trajectory at 1.0x
    const durationSec = Math.max(1.2, this.trajectory.length * 0.03);
    this.playT += (dt * this.playSpeed) / durationSec;
    if (this.playT >= 1) {
      if (this.playLoop) {
        this.playT %= 1;
      } else {
        this.playT = 1;
        this.isPlaying = false;
        this.updatePlayButton();
      }
    }
    this.applyPlaybackPose();
  };
}
