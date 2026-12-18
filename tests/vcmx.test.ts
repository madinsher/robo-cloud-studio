import { describe, it, expect } from 'vitest';
import { existsSync, readFileSync } from 'fs';
import { zipSync, strToU8 } from 'fflate';
import { AssetStore } from '../src/scene/assets';
import { parse3DS, is3DS } from '../src/io/mesh/3ds';
import { importZipContainer } from '../src/io/containers/zip_import';
import { Robot } from '../src/core/items/robot';
import { Item } from '../src/core/items/item';

/** Build a minimal valid binary .3ds file with 1 triangle and 1 coloured material. */
function makeMinimal3DS(r = 1, g = 0.4, b = 0): Uint8Array {
  const chunks: Uint8Array[] = [];
  const u16 = (v: number) => new Uint8Array([v & 0xff, (v >> 8) & 0xff]);
  const u32 = (v: number) => new Uint8Array([v & 0xff, (v >> 8) & 0xff, (v >> 16) & 0xff, (v >> 24) & 0xff]);
  const f32 = (v: number) => {
    const ab = new ArrayBuffer(4);
    new DataView(ab).setFloat32(0, v, true);
    return new Uint8Array(ab);
  };
  const concat = (...arrs: Uint8Array[]) => {
    const total = arrs.reduce((s, a) => s + a.length, 0);
    const out = new Uint8Array(total);
    let o = 0;
    for (const a of arrs) { out.set(a, o); o += a.length; }
    return out;
  };
  const chunk = (id: number, body: Uint8Array) => concat(u16(id), u32(6 + body.length), body);
  const cstr = (s: string) => concat(strToU8(s), new Uint8Array([0]));

  // Material chunk (0xAFFF)
  const matName = chunk(0xA000, cstr('kuka_orange'));
  const colF = chunk(0x0010, concat(f32(r), f32(g), f32(b)));
  const diffuse = chunk(0xA020, colF);
  const matChunk = chunk(0xAFFF, concat(matName, diffuse));

  // Vertex list (3 vertices)
  const verts = chunk(0x4110, concat(
    u16(3),
    f32(0), f32(0), f32(0),
    f32(100), f32(0), f32(0),
    f32(0), f32(100), f32(0),
  ));
  // Face material (0x4130)
  const faceMat = chunk(0x4130, concat(cstr('kuka_orange'), u16(1), u16(0)));
  // Face list (1 face)
  const faces = chunk(0x4120, concat(u16(1), u16(0), u16(1), u16(2), u16(6), faceMat));
  const triMesh = chunk(0x4100, concat(verts, faces));
  const editObj = chunk(0x4000, concat(cstr('TriObj'), triMesh));
  const edit3ds = chunk(0x3D3D, concat(matChunk, editObj));
  chunks.push(chunk(0x4D4D, edit3ds));
  return chunks[0];
}

function collectItems(root: Item, out: Item[] = []): Item[] {
  out.push(root);
  for (const c of root.children) collectItems(c, out);
  return out;
}

describe('3DS binary mesh parser', () => {
  it('parses vertices, faces, normals and material colours from a .3ds stream', () => {
    const bin = makeMinimal3DS(1, 0.5, 0.25);
    expect(is3DS(bin)).toBe(true);
    const mesh = parse3DS(bin);
    expect(mesh.triangles).toBe(1);
    expect(mesh.min).toEqual([0, 0, 0]);
    expect(mesh.max).toEqual([100, 100, 0]);
    expect(mesh.materials?.length).toBe(1);
    expect(mesh.materials?.[0].name).toBe('kuka_orange');
    expect(mesh.materials?.[0].color?.[0]).toBeCloseTo(1, 3);
    expect(mesh.materials?.[0].color?.[1]).toBeCloseTo(0.5, 3);
    expect(mesh.groups).toEqual([{ start: 0, count: 3, material: 0 }]);
  });
});

describe('Native Visual Components / KUKA.Sim (.vcmx) importer', () => {
  it('imports VCMD layout.rsc with embedded component.vcm, 3DS meshes and a 2-DOF robot', async () => {
    const tri3ds = makeMinimal3DS(1, 0.4, 0);
    const innerVcm = zipSync({
      'component.dat': strToU8('VcId "11111111-2222-3333-4444-555555555555"\n'),
      'link_mesh': tri3ds,
    });
    const layoutRsc = `VCMD0028040600000000COMPONENT
Node "rSimGroup"
{
Name "LAYOUT"
Node "rSimWorld"
{
Name "ROOT"
Node "rSimResource"
{
Name "TestRobot"
Location 1 0 0 0 0 1 0 0 0 0 1 0 500 200 0 1
NodeClass
{
Feature "rGeoFeature"
{
Name "BaseGeo"
Visible 1
Uri "geo-base-001"
}
}
Functionality "rSimRobotController"
{
Name "KRC4"
Joints
{
  JointInfo
  {
    Index 0
    DofObject "A1"
  }
  JointInfo
  {
    Index 1
    DofObject "A2"
  }
}
RootNode "TestRobot"
FlangeNode "mountplate"
}
Node "rSimLink"
{
Name "A1"
Location 1 0 0 0 0 1 0 0 0 0 1 0 0 0 300 1
NodeClass
{
Feature "rGeoFeature"
{
Name "Link1Geo"
Visible 1
Uri "vcid:11111111-2222-3333-4444-555555555555#link_mesh"
}
}
Dof "Custom"
{
  Name "A1"
  JointValue 15
  MinLimit
  {
    Expression "-185"
  }
  MaxLimit
  {
    Expression "185"
  }
  Joint
  {
    Expression "Rz(-A1)"
  }
}
Node "rSimLink"
{
Name "A2"
Location 1 0 0 0 0 1 0 0 0 0 1 0 100 0 400 1
NodeClass
{
Feature "rGeoFeature"
{
Name "Link2Geo"
Visible 1
Uri "vcid:11111111-2222-3333-4444-555555555555#link_mesh"
}
}
Dof "Custom"
{
  Name "A2"
  JointValue -30
  MinLimit
  {
    Expression "-140"
  }
  MaxLimit
  {
    Expression "60"
  }
  Joint
  {
    Expression "Ry(A2)"
  }
}
}
}
}
}
}
`;
    const vcmx = zipSync({
      'layout.rsc': strToU8(layoutRsc),
      'geo-base-001': tri3ds,
      'component_1/component.vcm': innerVcm,
    });
    const assets = new AssetStore();
    const { folder, report } = await importZipContainer(vcmx, 'cell.vcmx', assets);

    expect(report.format).toBe('kuka-sim');
    expect(report.meshes.length).toBe(2);
    expect(report.robots).toEqual(['TestRobot']);

    const items = collectItems(folder);
    const robot = items.find((it): it is Robot => it instanceof Robot);
    expect(robot).toBeDefined();
    expect(robot!.brand).toBe('KUKA');
    expect(robot!.dof).toBe(2);
    expect(robot!.joints()).toEqual([15, -30]);
    expect(robot!.chain.links.length).toBe(3); // base + A1 + A2
    expect(robot!.chain.links[0].visuals.length).toBe(1);
    expect(robot!.chain.links[1].visuals.length).toBe(1);
    expect(robot!.chain.links[2].visuals.length).toBe(1);
    // Base pose is at (500, 200, 0)
    expect(robot!.pose()[12]).toBeCloseTo(500, 3);
    expect(robot!.pose()[13]).toBeCloseTo(200, 3);
  });

  const realVcmxPath = 'C:\\Users\\TRITON 300 SE\\YandexDisk\\Работа\\Проекты\\Robohall\\Сварка труб\\Сварка автобусов\\Нативная_доводка_v10\\native\\DUOYUAN_v05_prepruned_base.vcmx';
  it.skipIf(!existsSync(realVcmxPath))('imports real KUKA.Sim project DUOYUAN_v05_prepruned_base.vcmx', async () => {
    const buf = readFileSync(realVcmxPath);
    const assets = new AssetStore();
    const { folder, report } = await importZipContainer(new Uint8Array(buf), 'DUOYUAN_v05_prepruned_base.vcmx', assets);

    const items = collectItems(folder);
    const robots = items.filter((it): it is Robot => it instanceof Robot);
    expect(report.format).toBe('kuka-sim');
    expect(report.meshes.length).toBeGreaterThan(900);
    expect(report.triangles).toBeGreaterThan(3_000_000);
    expect(robots.length).toBe(12);

    const r0 = robots[0];
    expect(r0.dof).toBe(6);
    expect(r0.brand).toBe('KUKA');
    expect(r0.joints()).toEqual([0, -90, 90, 0, 0, 0]);
    const fk = r0.solveFK();
    expect(fk[12]).toBeCloseTo(1963, 0);
    expect(fk[13]).toBeCloseTo(0, 0);
    expect(fk[14]).toBeCloseTo(1915, 0);
  }, 30000);
});
