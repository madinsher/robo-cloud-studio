import { describe, it, expect } from 'vitest';
import fs from 'node:fs';
import path from 'node:path';
import { importRdkBestEffort } from '../src/io/robodk/rdk_container';
import { importZipContainer } from '../src/io/containers/zip_import';
import { importWebotsWorld } from '../src/io/webots';
import { withRemoteWebotsFiles } from '../src/io/library/webots_remote';
import { AssetStore } from '../src/scene/assets';
import { Station, Frame, Target } from '../src/core/items/item';
import { Robot } from '../src/core/items/robot';
import { Program } from '../src/core/items/program';
import { ProgramSimulator } from '../src/core/motion/simulator';
import { MobileRobot } from '../src/mobile/items';
import { followPath, stepMobile } from '../src/mobile/controller';
import { multiply, transl, getPos, clone } from '../src/core/math/pose';
import { dirSource, webotsCacheFetcher, HAS_WEBOTS_CACHE } from './webots_helpers';

const RDK_LIB = 'C:/RoboDK/Library';
const VCMX_FILE = 'C:/Users/TRITON 300 SE/YandexDisk/Работа/Проекты/Robohall/Сварка труб/Сварка автобусов/Нативная_доводка_v10/native/DUOYUAN_v05_prepruned_base.vcmx';
const LABS_ROOT = 'C:/Users/TRITON 300 SE/YandexDisk/Работа/СТАНКИН/СТАНКИН ДПО/Чуньцинь/Course_2026/Labs';

function isFiniteMat4(m: ArrayLike<number>): boolean {
  for (let i = 0; i < 16; i++) if (!Number.isFinite(m[i])) return false;
  return true;
}

function isFiniteArr(a: ArrayLike<number>): boolean {
  for (let i = 0; i < a.length; i++) if (!Number.isFinite(a[i])) return false;
  return true;
}

function collectFiles(dir: string, extRe: RegExp): string[] {
  if (!fs.existsSync(dir)) return [];
  const out: string[] = [];
  const walk = (d: string) => {
    for (const e of fs.readdirSync(d, { withFileTypes: true })) {
      const full = path.join(d, e.name);
      if (e.isDirectory()) walk(full);
      else if (extRe.test(e.name)) out.push(full);
    }
  };
  walk(dir);
  return out.sort();
}

describe('End-to-end simulation execution across all formats', () => {
  // 1. RoboDK Library (.rdk) — compile and play every program in every station
  const rdkFiles = collectFiles(RDK_LIB, /\.rdk$/i);
  it.skipIf(rdkFiles.length === 0)(`executes simulations for all programs in ${rdkFiles.length} RoboDK .rdk projects`, async () => {
    const failures: Array<{ file: string; program: string; reason: string }> = [];
    let totalPrograms = 0;
    let playedPrograms = 0;
    let totalSimSeconds = 0;

    for (const full of rdkFiles) {
      const rel = path.relative(RDK_LIB, full).split(path.sep).join('/');
      const buf = fs.readFileSync(full);
      const ab = buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength);
      const assets = new AssetStore();
      const { station } = await importRdkBestEffort(ab, rel, assets);

      const robots = [...station.walk()].filter((i): i is Robot => i instanceof Robot);
      const programs = [...station.walk()].filter((i): i is Program => i instanceof Program);

      for (const prog of programs) {
        totalPrograms++;
        try {
          const sim = new ProgramSimulator(station);
          sim.assets = assets;
          sim.compile(prog);

          const end = sim.errorTime ?? sim.duration;
          if (end > 0) {
            sim.play();
            const nTicks = 10;
            const dt = end / nTicks;
            for (let k = 0; k < nTicks + 2 && sim.playing; k++) {
              sim.tick(dt);
              for (const r of robots) {
                if (!isFiniteArr(r.joints()) || !isFiniteMat4(r.solveFK())) {
                  failures.push({ file: rel, program: prog.name, reason: `non-finite state on robot "${r.name}" at t=${sim.time.toFixed(3)}` });
                  break;
                }
              }
            }
            sim.stop();
            playedPrograms++;
            totalSimSeconds += end;
          }
        } catch (e: any) {
          failures.push({ file: rel, program: prog.name, reason: `THREW: ${e?.message || String(e)}` });
        }
      }
    }

    console.log(`[RoboDK Sim] files=${rdkFiles.length}, programs=${totalPrograms}, played=${playedPrograms}, totalSimTime=${totalSimSeconds.toFixed(1)}s, failures=${failures.length}`);
    expect(failures, JSON.stringify(failures, null, 2)).toEqual([]);
    expect(playedPrograms).toBeGreaterThan(100);
  }, 300_000);

  // 2. Visual Components / KUKA.Sim (.vcmx) — FK, IK and MoveJ/MoveL simulation on all 12 robots
  it.skipIf(!fs.existsSync(VCMX_FILE))('executes FK, IK and MoveJ/MoveL simulation on all KUKA.Sim robots in DUOYUAN .vcmx', async () => {
    const buf = fs.readFileSync(VCMX_FILE);
    const assets = new AssetStore();
    const { folder } = await importZipContainer(new Uint8Array(buf), 'DUOYUAN_v05_prepruned_base.vcmx', assets);

    const station = new Station('VCMX_Sim');
    station.addChild(folder);
    const robots = [...station.walk()].filter((i): i is Robot => i instanceof Robot);
    expect(robots.length).toBe(12);

    const failures: Array<{ robot: string; reason: string }> = [];

    for (const r of robots) {
      const q0 = r.joints();
      // Move out of KUKA home wrist singularity (A5 = 0) into a working posture (A5 = 30 deg)
      const qWork = [...q0];
      if (qWork.length >= 5 && Math.abs(qWork[4]) < 15) qWork[4] = 30;
      const fkWork = clone(r.solveFK(qWork));
      const pWork = getPos(fkWork);

      // Test IK on a shifted reachable target (+40 mm X, +30 mm Z in robot base frame)
      const targetPose = multiply(transl(40, 0, 30), fkWork);
      const ik = r.solveIK(targetPose, { seed: qWork });
      if (!ik.ok || !isFiniteArr(ik.joints)) {
        failures.push({ robot: r.name, reason: `IK failed (residual=${ik.posError?.toFixed(2)} mm)` });
        continue;
      }

      // Build and execute a 3-step program: MoveJ (home -> work) -> MoveL (work -> shifted) -> MoveJ (home)
      // Targets belong to a reference Frame at the robot base (children of Robot ride on the flange)
      const refFrame = new Frame(`${r.name}_BaseFrame`);
      refFrame.setPose(r.pose());
      (r.parent ?? station).addChild(refFrame);

      const tWork = new Target(`${r.name}_Work`);
      tWork.setPose(fkWork);
      tWork.joints = qWork;
      tWork.isJointTarget = true;
      tWork.robotId = r.id;

      const tLin = new Target(`${r.name}_Lin`);
      tLin.setPose(targetPose);
      tLin.joints = ik.joints;
      tLin.isJointTarget = false;
      tLin.robotId = r.id;

      const tHome = new Target(`${r.name}_Home`);
      tHome.joints = q0;
      tHome.isJointTarget = true;
      tHome.robotId = r.id;

      refFrame.addChild(tWork);
      refFrame.addChild(tLin);
      refFrame.addChild(tHome);

      const prog = new Program(`${r.name}_SimProg`);
      prog.setRobot(r);
      prog.setFrame(refFrame);
      prog.addMoveJ(tWork);
      prog.addMoveL(tLin);
      prog.addMoveJ(tHome);
      station.addChild(prog);

      const sim = new ProgramSimulator(station);
      const res = sim.compile(prog);
      const errs = res.problems.filter((p) => p.severity === 'error');
      if (errs.length || sim.duration <= 0) {
        failures.push({ robot: r.name, reason: `compile error(s): ${errs.map((e) => e.message).join('; ')}, duration=${sim.duration}` });
        continue;
      }

      sim.play();
      let moved = false;
      const dt = sim.duration / 20;
      for (let k = 0; k < 25 && sim.playing; k++) {
        sim.tick(dt);
        const cur = getPos(r.solveFK());
        if (Math.hypot(cur[0] - pWork[0], cur[1] - pWork[1], cur[2] - pWork[2]) > 5) moved = true;
        if (!isFiniteArr(r.joints()) || !isFiniteMat4(r.solveFK())) {
          failures.push({ robot: r.name, reason: `non-finite state during playback at t=${sim.time}` });
          break;
        }
      }
      if (!moved) failures.push({ robot: r.name, reason: 'robot flange did not move during simulation' });
      sim.stop();
    }

    console.log(`[VCMX Sim] robots=${robots.length}, failures=${failures.length}`);
    expect(failures, JSON.stringify(failures, null, 2)).toEqual([]);
  }, 120_000);

  // 3. Webots Course_2026 Labs (.wbt) — simulate MobileRobots and articulated Robots in all 17 worlds
  const hasLabs = fs.existsSync(LABS_ROOT);
  it.skipIf(!hasLabs)('executes mobile & manipulator simulations across all 17 Webots lab worlds', async () => {
    const localCache = HAS_WEBOTS_CACHE ? webotsCacheFetcher() : null;
    const fetchFn = async (url: string): Promise<Uint8Array | null> => {
      const hit = localCache?.(url);
      if (hit) return hit;
      try {
        const ctl = new AbortController();
        const timer = setTimeout(() => ctl.abort(), 20000);
        const r = await fetch(url, { signal: ctl.signal });
        clearTimeout(timer);
        return r.ok ? new Uint8Array(await r.arrayBuffer()) : null;
      } catch {
        return null;
      }
    };

    const worlds: Array<{ labDir: string; label: string; worldRel: string }> = [];
    for (const ent of fs.readdirSync(LABS_ROOT, { withFileTypes: true })) {
      if (!ent.isDirectory()) continue;
      const labDir = path.join(LABS_ROOT, ent.name);
      for (const full of collectFiles(labDir, /\.wbt$/i)) {
        const worldRel = path.relative(labDir, full).split(path.sep).join('/');
        worlds.push({ labDir, label: `${ent.name}/${worldRel}`, worldRel });
      }
    }

    const failures: Array<{ world: string; item: string; reason: string }> = [];
    let simMobileCount = 0;
    let simArmCount = 0;

    for (const w of worlds) {
      const src = dirSource(w.labDir);
      const assets = new AssetStore();
      const { result: { station } } = await withRemoteWebotsFiles(
        async (remote) => importWebotsWorld(w.worldRel, src, { assets, remote }),
        { fetchFn },
      );

      const items = [...station.walk()];
      const mobiles = items.filter((i): i is MobileRobot => i instanceof MobileRobot);
      const arms = items.filter((i): i is Robot => i instanceof Robot && i.dof >= 4);

      for (const mr of mobiles) {
        try {
          mr.syncStateFromPose();
          const x0 = mr.state.x, y0 = mr.state.y;
          followPath(mr, [[x0, y0], [x0 + 300, y0], [x0 + 300, y0 + 200]]);
          for (let step = 0; step < 30; step++) {
            stepMobile(mr, 0.05);
            if (!isFiniteMat4(mr.pose()) || !Number.isFinite(mr.state.x) || !Number.isFinite(mr.state.y)) {
              failures.push({ world: w.label, item: mr.name, reason: `non-finite mobile state at step ${step}` });
              break;
            }
          }
          if (!(mr.state.odometer > 0)) {
            failures.push({ world: w.label, item: mr.name, reason: `mobile robot did not move (odometer=${mr.state.odometer})` });
          }
          simMobileCount++;
        } catch (e: any) {
          failures.push({ world: w.label, item: mr.name, reason: `mobile sim THREW: ${e?.message || String(e)}` });
        }
      }

      for (const arm of arms) {
        try {
          const q0 = arm.joints();
          const lim = arm.jointLimits();
          // Target joints: nudge each joint within its limits
          const q1 = q0.map((v, i) => {
            const span = lim.upper[i] - lim.lower[i];
            const delta = Math.min(15, span * 0.1);
            const cand = v + delta <= lim.upper[i] ? v + delta : v - delta;
            return Math.max(lim.lower[i], Math.min(lim.upper[i], cand));
          });
          const t1 = new Target(`${arm.name}_T1`);
          t1.joints = q1;
          t1.isJointTarget = true;
          t1.robotId = arm.id;
          const t2 = new Target(`${arm.name}_T2`);
          t2.joints = q0;
          t2.isJointTarget = true;
          t2.robotId = arm.id;
          arm.addChild(t1);
          arm.addChild(t2);

          const prog = new Program(`${arm.name}_TestProg`);
          prog.setRobot(arm);
          prog.addMoveJ(t1);
          prog.addMoveJ(t2);
          station.addChild(prog);

          const sim = new ProgramSimulator(station);
          const res = sim.compile(prog);
          const errs = res.problems.filter((p) => p.severity === 'error');
          if (errs.length || sim.duration <= 0) {
            failures.push({ world: w.label, item: arm.name, reason: `arm compile failed: ${errs.map((e) => e.message).join('; ')}, dur=${sim.duration}` });
            continue;
          }
          sim.play();
          let moved = false;
          const dt = sim.duration / 12;
          for (let k = 0; k < 15 && sim.playing; k++) {
            sim.tick(dt);
            const cur = arm.joints();
            if (cur.some((v, i) => Math.abs(v - q0[i]) > 0.5)) moved = true;
            if (!isFiniteArr(cur) || !isFiniteMat4(arm.solveFK())) {
              failures.push({ world: w.label, item: arm.name, reason: `non-finite arm state at t=${sim.time}` });
              break;
            }
          }
          if (!moved) failures.push({ world: w.label, item: arm.name, reason: 'arm joints did not move during MoveJ simulation' });
          sim.stop();
          simArmCount++;
        } catch (e: any) {
          failures.push({ world: w.label, item: arm.name, reason: `arm sim THREW: ${e?.message || String(e)}` });
        }
      }
    }

    console.log(`[Webots Sim] worlds=${worlds.length}, mobileRobots=${simMobileCount}, manipulators=${simArmCount}, failures=${failures.length}`);
    expect(failures, JSON.stringify(failures, null, 2)).toEqual([]);
    expect(simMobileCount).toBeGreaterThan(0);
    expect(simArmCount).toBeGreaterThan(0);
  }, 300_000);
});
