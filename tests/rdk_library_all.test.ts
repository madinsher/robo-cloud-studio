/** @vitest-environment jsdom */
import { describe, it, expect } from 'vitest';
import { existsSync, readdirSync, readFileSync, statSync } from 'node:fs';
import { join, extname, basename } from 'node:path';
import { Robot } from '../src/core/items/robot';
import { Program } from '../src/core/items/program';
import { ProgramSimulator } from '../src/core/motion/simulator';
import { makeApp } from './ui_harness';

const RDK_LIB = 'C:/RoboDK/Library';
const EXTS = new Set(['.rdk', '.robot', '.tool', '.sld']);

function collectRdkFiles(dir: string): string[] {
  if (!existsSync(dir)) return [];
  const out: string[] = [];
  for (const name of readdirSync(dir)) {
    const full = join(dir, name);
    const st = statSync(full);
    if (st.isDirectory()) out.push(...collectRdkFiles(full));
    else if (EXTS.has(extname(name).toLowerCase())) out.push(full);
  }
  return out.sort();
}

const files = collectRdkFiles(RDK_LIB);

function toBrowserFile(fullPath: string): File {
  const buf = readFileSync(fullPath);
  const ab = buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength);
  const f = new File([ab], basename(fullPath));
  if (typeof f.arrayBuffer !== 'function') {
    (f as any).arrayBuffer = async () => ab;
  }
  return f;
}

describe('RoboDK Library full import verification (all files)', () => {
  it.skipIf(files.length === 0)(`opens all ${files.length} RoboDK files through App.openFiles without errors`, async () => {
    const failures: Array<{ file: string; reason: string }> = [];
    let totalRobots = 0;
    let totalPrograms = 0;
    let totalItems = 0;
    let totalMeshes = 0;

    for (const full of files) {
      const rel = full.slice(RDK_LIB.length + 1).replace(/\\/g, '/');
      const app = makeApp();
      const errorLogs: string[] = [];
      const origLog = app.log.bind(app);
      app.log = (msg: string, level?: 'info' | 'warn' | 'error') => {
        if (level === 'error') errorLogs.push(msg);
        origLog(msg, level);
      };

      try {
        await app.openFiles([toBrowserFile(full)]);

        if (errorLogs.length) {
          failures.push({ file: rel, reason: `error log(s): ${errorLogs.join(' | ')}` });
          continue;
        }

        const items = [...app.station.walk()];
        totalItems += items.length;
        totalMeshes += app.assets.size;

        if (items.length <= 1) {
          failures.push({ file: rel, reason: 'empty station after App.openFiles' });
          continue;
        }

        for (const item of items) {
          const p = item.pose();
          const pa = item.poseAbs();
          for (let i = 0; i < 16; i++) {
            if (!Number.isFinite(p[i]) || !Number.isFinite(pa[i])) {
              failures.push({ file: rel, reason: `non-finite pose on item "${item.name}"` });
              break;
            }
          }
          if (item instanceof Robot) {
            totalRobots++;
            const fk = item.solveFK();
            for (let i = 0; i < 16; i++) {
              if (!Number.isFinite(fk[i])) {
                failures.push({ file: rel, reason: `non-finite FK on robot "${item.name}"` });
                break;
              }
            }
          }
          if (item instanceof Program) {
            totalPrograms++;
            new ProgramSimulator(app.station).compile(item);
          }
        }
      } catch (e: any) {
        failures.push({ file: rel, reason: `THREW: ${e?.stack || e?.message || String(e)}` });
      }
    }

    expect(failures, JSON.stringify(failures, null, 2)).toEqual([]);
    expect(totalItems).toBeGreaterThan(files.length);
    expect(totalRobots).toBeGreaterThan(0);
    expect(totalPrograms).toBeGreaterThan(0);
    expect(totalMeshes).toBeGreaterThan(0);
  }, 300_000);
});
