import { describe, it, expect } from 'vitest';
import fs from 'node:fs';
import path from 'node:path';
import { importWebotsWorld } from '../src/io/webots';
import { withRemoteWebotsFiles } from '../src/io/library/webots_remote';
import { AssetStore } from '../src/scene/assets';
import { ItemType } from '../src/core/items/item';
import { Robot } from '../src/core/items/robot';
import { dirSource, webotsCacheFetcher, HAS_WEBOTS_CACHE } from './webots_helpers';

const LABS_ROOT = 'C:/Users/TRITON 300 SE/YandexDisk/Работа/СТАНКИН/СТАНКИН ДПО/Чуньцинь/Course_2026/Labs';
const HAS_LABS = fs.existsSync(LABS_ROOT);

interface LabWorld {
  labDir: string;
  labName: string;
  worldRel: string; // relative to labDir, '/' separated
}

function collectLabWorlds(): LabWorld[] {
  if (!HAS_LABS) return [];
  const out: LabWorld[] = [];
  for (const ent of fs.readdirSync(LABS_ROOT, { withFileTypes: true })) {
    if (!ent.isDirectory()) continue;
    const labDir = path.join(LABS_ROOT, ent.name);
    const walk = (d: string) => {
      for (const e of fs.readdirSync(d, { withFileTypes: true })) {
        const full = path.join(d, e.name);
        if (e.isDirectory()) walk(full);
        else if (/\.wbt$/i.test(e.name)) {
          out.push({
            labDir,
            labName: ent.name,
            worldRel: path.relative(labDir, full).split(path.sep).join('/'),
          });
        }
      }
    };
    walk(labDir);
  }
  return out.sort((a, b) => a.labName.localeCompare(b.labName) || a.worldRel.localeCompare(b.worldRel));
}

const labWorlds = collectLabWorlds();

describe('Course_2026 Webots Labs import verification', () => {
  it.skipIf(!HAS_LABS)(`imports all ${labWorlds.length} Webots lab worlds without errors`, async () => {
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

    const failures: Array<{ world: string; reason: string }> = [];
    const warningsSummary: Array<{ world: string; items: number; robots: number; meshes: number; warnings: string[]; failedUrls: string[] }> = [];

    for (const lw of labWorlds) {
      const label = `${lw.labName}/${lw.worldRel}`;
      try {
        const src = dirSource(lw.labDir);
        const assets = new AssetStore();
        const { result: { station, report }, stats } = await withRemoteWebotsFiles(
          async (remote) => importWebotsWorld(lw.worldRel, src, { assets, remote }),
          { fetchFn },
        );

        const items = [...station.walk()];
        const robots = items.filter((i) => i.type === ItemType.ROBOT || i.type === ItemType.MOBILE_ROBOT);
        const warns = [...report];

        warningsSummary.push({
          world: label,
          items: items.length,
          robots: robots.length,
          meshes: assets.size,
          warnings: warns,
          failedUrls: stats.failed,
        });

        if (items.length <= 1) {
          failures.push({ world: label, reason: `empty station (only root). warnings=${warns.join(' | ')}` });
          continue;
        }

        for (const item of items) {
          const p = item.pose();
          const pa = item.poseAbs();
          for (let i = 0; i < 16; i++) {
            if (!Number.isFinite(p[i]) || !Number.isFinite(pa[i])) {
              failures.push({ world: label, reason: `non-finite pose on item "${item.name}"` });
              break;
            }
          }
          if (item instanceof Robot) {
            const fk = item.solveFK();
            for (let i = 0; i < 16; i++) {
              if (!Number.isFinite(fk[i])) {
                failures.push({ world: label, reason: `non-finite FK on robot "${item.name}"` });
                break;
              }
            }
          }
        }
      } catch (e: any) {
        failures.push({ world: label, reason: `THREW: ${e?.stack || e?.message || String(e)}` });
      }
    }

    expect(failures, JSON.stringify(failures, null, 2)).toEqual([]);
    expect(warningsSummary.length).toBe(labWorlds.length);
    expect(warningsSummary.every((w) => w.failedUrls.length === 0)).toBe(true);
    expect(warningsSummary.every((w) => w.robots >= 1)).toBe(true);
  }, 300_000);
});
