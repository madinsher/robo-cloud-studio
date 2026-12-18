/**
 * Autodesk 3D Studio (.3ds) binary mesh parser -> MeshData.
 * Visual Components / KUKA.Sim Pro stores component and layout meshes inside `.vcmx` / `.vcm`
 * archives as `.3ds` binary streams (`geo-*` and component geometry entries, magic `0x4D4D`).
 */
import { MeshData, MeshGroup, MeshMaterial } from './stl';

interface Mat3DS {
  name: string;
  color?: [number, number, number];
  opacity?: number;
  roughness?: number;
}

interface SubMesh3DS {
  verts: Float32Array;
  uvs?: Float32Array;
  faces: Uint16Array; // 3 indices per face
  matGroups: Array<{ name: string; faceIndices: Uint16Array }>;
}

function readCString(bytes: Uint8Array, offset: number, end: number): { value: string; next: number } {
  let i = offset;
  while (i < end && bytes[i] !== 0) i++;
  let s = '';
  for (let k = offset; k < i; k++) s += String.fromCharCode(bytes[k]);
  return { value: s, next: Math.min(i + 1, end) };
}

function parseColorChunk(dv: DataView, start: number, end: number): [number, number, number] | undefined {
  let off = start;
  let fallback: [number, number, number] | undefined;
  while (off + 6 <= end) {
    const id = dv.getUint16(off, true);
    const len = dv.getUint32(off + 2, true);
    if (len < 6 || off + len > end) break;
    const body = off + 6;
    if ((id === 0x0010 || id === 0x0013) && body + 12 <= off + len) {
      const rgb: [number, number, number] = [
        dv.getFloat32(body, true),
        dv.getFloat32(body + 4, true),
        dv.getFloat32(body + 8, true),
      ];
      if (id === 0x0010) return rgb;
      fallback = rgb;
    } else if ((id === 0x0011 || id === 0x0012) && body + 3 <= off + len) {
      const rgb: [number, number, number] = [
        dv.getUint8(body) / 255,
        dv.getUint8(body + 1) / 255,
        dv.getUint8(body + 2) / 255,
      ];
      if (id === 0x0011) return rgb;
      fallback = rgb;
    }
    off += len;
  }
  return fallback;
}

function parsePercentChunk(dv: DataView, start: number, end: number): number | undefined {
  let off = start;
  while (off + 6 <= end) {
    const id = dv.getUint16(off, true);
    const len = dv.getUint32(off + 2, true);
    if (len < 6 || off + len > end) break;
    const body = off + 6;
    if (id === 0x0030 && body + 2 <= off + len) return dv.getUint16(body, true) / 100;
    if (id === 0x0031 && body + 4 <= off + len) return dv.getFloat32(body, true) / 100;
    off += len;
  }
  return undefined;
}

function parseMaterialChunk(dv: DataView, bytes: Uint8Array, start: number, end: number): Mat3DS {
  const mat: Mat3DS = { name: '' };
  let off = start;
  while (off + 6 <= end) {
    const id = dv.getUint16(off, true);
    const len = dv.getUint32(off + 2, true);
    if (len < 6 || off + len > end) break;
    const body = off + 6;
    const chunkEnd = off + len;
    if (id === 0xA000) {
      mat.name = readCString(bytes, body, chunkEnd).value;
    } else if (id === 0xA020) {
      mat.color = parseColorChunk(dv, body, chunkEnd);
    } else if (id === 0xA040) {
      const shininess = parsePercentChunk(dv, body, chunkEnd);
      if (shininess !== undefined) mat.roughness = Math.max(0.05, Math.min(1, 1 - shininess));
    } else if (id === 0xA050) {
      const tr = parsePercentChunk(dv, body, chunkEnd);
      if (tr !== undefined && tr > 0.001) mat.opacity = Math.max(0, Math.min(1, 1 - tr));
    }
    off = chunkEnd;
  }
  return mat;
}

function parseFaceListChunk(dv: DataView, bytes: Uint8Array, start: number, end: number): { faces: Uint16Array; matGroups: Array<{ name: string; faceIndices: Uint16Array }> } {
  if (start + 2 > end) return { faces: new Uint16Array(0), matGroups: [] };
  const nFaces = dv.getUint16(start, true);
  let off = start + 2;
  const maxFaces = Math.min(nFaces, Math.floor((end - off) / 8));
  const faces = new Uint16Array(maxFaces * 3);
  for (let i = 0; i < maxFaces; i++) {
    faces[i * 3] = dv.getUint16(off, true);
    faces[i * 3 + 1] = dv.getUint16(off + 2, true);
    faces[i * 3 + 2] = dv.getUint16(off + 4, true);
    off += 8; // 3 vertex indices + 1 flags uint16
  }
  const matGroups: Array<{ name: string; faceIndices: Uint16Array }> = [];
  while (off + 6 <= end) {
    const id = dv.getUint16(off, true);
    const len = dv.getUint32(off + 2, true);
    if (len < 6 || off + len > end) break;
    const body = off + 6;
    const chunkEnd = off + len;
    if (id === 0x4130) {
      const { value: matName, next } = readCString(bytes, body, chunkEnd);
      if (next + 2 <= chunkEnd) {
        const count = dv.getUint16(next, true);
        const maxCount = Math.min(count, Math.floor((chunkEnd - (next + 2)) / 2));
        const faceIndices = new Uint16Array(maxCount);
        for (let i = 0; i < maxCount; i++) faceIndices[i] = dv.getUint16(next + 2 + i * 2, true);
        matGroups.push({ name: matName, faceIndices });
      }
    }
    off = chunkEnd;
  }
  return { faces, matGroups };
}

function parseTriMeshChunk(dv: DataView, bytes: Uint8Array, start: number, end: number, scale: number): SubMesh3DS | null {
  let verts: Float32Array | null = null;
  let uvs: Float32Array | undefined;
  let faces: Uint16Array | null = null;
  let matGroups: Array<{ name: string; faceIndices: Uint16Array }> = [];
  let off = start;
  while (off + 6 <= end) {
    const id = dv.getUint16(off, true);
    const len = dv.getUint32(off + 2, true);
    if (len < 6 || off + len > end) break;
    const body = off + 6;
    const chunkEnd = off + len;
    if (id === 0x4110 && body + 2 <= chunkEnd) {
      const nVerts = dv.getUint16(body, true);
      const maxVerts = Math.min(nVerts, Math.floor((chunkEnd - (body + 2)) / 12));
      verts = new Float32Array(maxVerts * 3);
      let p = body + 2;
      for (let i = 0; i < maxVerts; i++) {
        verts[i * 3] = dv.getFloat32(p, true) * scale;
        verts[i * 3 + 1] = dv.getFloat32(p + 4, true) * scale;
        verts[i * 3 + 2] = dv.getFloat32(p + 8, true) * scale;
        p += 12;
      }
    } else if (id === 0x4140 && body + 2 <= chunkEnd) {
      const nUvs = dv.getUint16(body, true);
      const maxUvs = Math.min(nUvs, Math.floor((chunkEnd - (body + 2)) / 8));
      uvs = new Float32Array(maxUvs * 2);
      let p = body + 2;
      for (let i = 0; i < maxUvs; i++) {
        uvs[i * 2] = dv.getFloat32(p, true);
        uvs[i * 2 + 1] = dv.getFloat32(p + 4, true);
        p += 8;
      }
    } else if (id === 0x4120) {
      const fl = parseFaceListChunk(dv, bytes, body, chunkEnd);
      faces = fl.faces;
      matGroups = fl.matGroups;
    }
    off = chunkEnd;
  }
  if (!verts || !faces || faces.length === 0) return null;
  return { verts, uvs, faces, matGroups };
}

/** Quick magic check (`0x4D4D` MAIN3DS chunk header). */
export function is3DS(bytes: Uint8Array): boolean {
  return bytes.length >= 6 && bytes[0] === 0x4d && bytes[1] === 0x4d;
}

/** Parse a binary `.3ds` buffer into `MeshData` (with per-material groups when materials are present). */
export function parse3DS(data: ArrayBuffer | Uint8Array, scale = 1): MeshData {
  const bytes = data instanceof Uint8Array ? data : new Uint8Array(data);
  if (!is3DS(bytes)) {
    return { positions: new Float32Array(0), normals: new Float32Array(0), min: [0, 0, 0], max: [0, 0, 0], triangles: 0 };
  }
  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const rootLen = Math.min(dv.getUint32(2, true), bytes.length);

  const materials = new Map<string, Mat3DS>();
  const meshes: SubMesh3DS[] = [];

  let off = 6;
  while (off + 6 <= rootLen) {
    const id = dv.getUint16(off, true);
    const len = dv.getUint32(off + 2, true);
    if (len < 6 || off + len > rootLen) break;
    if (id === 0x3D3D) {
      let eo = off + 6;
      const eEnd = off + len;
      while (eo + 6 <= eEnd) {
        const cid = dv.getUint16(eo, true);
        const clen = dv.getUint32(eo + 2, true);
        if (clen < 6 || eo + clen > eEnd) break;
        const cBody = eo + 6;
        const cEnd = eo + clen;
        if (cid === 0xAFFF) {
          const m = parseMaterialChunk(dv, bytes, cBody, cEnd);
          if (m.name) materials.set(m.name, m);
        } else if (cid === 0x4000) {
          const { next } = readCString(bytes, cBody, cEnd);
          let oo = next;
          while (oo + 6 <= cEnd) {
            const oid = dv.getUint16(oo, true);
            const olen = dv.getUint32(oo + 2, true);
            if (olen < 6 || oo + olen > cEnd) break;
            if (oid === 0x4100) {
              const sm = parseTriMeshChunk(dv, bytes, oo + 6, oo + olen, scale);
              if (sm) meshes.push(sm);
            }
            oo += olen;
          }
        }
        eo = cEnd;
      }
    }
    off += len;
  }

  // Group triangles by material name so MeshData.groups/materials preserve VC colours.
  const buckets = new Map<string, { pos: number[]; nor: number[]; uv: number[] }>();
  const order: string[] = [];
  let anyUV = false;
  const getBucket = (name: string) => {
    let b = buckets.get(name);
    if (!b) { b = { pos: [], nor: [], uv: [] }; buckets.set(name, b); order.push(name); }
    return b;
  };

  const min: [number, number, number] = [Infinity, Infinity, Infinity];
  const max: [number, number, number] = [-Infinity, -Infinity, -Infinity];

  for (const sm of meshes) {
    const nFaces = sm.faces.length / 3;
    const nVerts = sm.verts.length / 3;
    const nUvs = sm.uvs ? sm.uvs.length / 2 : 0;
    const faceMat: Array<string> = new Array(nFaces).fill('');
    for (const mg of sm.matGroups) {
      for (let i = 0; i < mg.faceIndices.length; i++) {
        const fi = mg.faceIndices[i];
        if (fi < nFaces) faceMat[fi] = mg.name;
      }
    }
    for (let fi = 0; fi < nFaces; fi++) {
      const i0 = sm.faces[fi * 3];
      const i1 = sm.faces[fi * 3 + 1];
      const i2 = sm.faces[fi * 3 + 2];
      if (i0 >= nVerts || i1 >= nVerts || i2 >= nVerts) continue;
      const x0 = sm.verts[i0 * 3], y0 = sm.verts[i0 * 3 + 1], z0 = sm.verts[i0 * 3 + 2];
      const x1 = sm.verts[i1 * 3], y1 = sm.verts[i1 * 3 + 1], z1 = sm.verts[i1 * 3 + 2];
      const x2 = sm.verts[i2 * 3], y2 = sm.verts[i2 * 3 + 1], z2 = sm.verts[i2 * 3 + 2];
      const ux = x1 - x0, uy = y1 - y0, uz = z1 - z0;
      const wx = x2 - x0, wy = y2 - y0, wz = z2 - z0;
      let nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx;
      const l = Math.hypot(nx, ny, nz) || 1;
      nx /= l; ny /= l; nz /= l;
      const bk = getBucket(faceMat[fi]);
      bk.pos.push(x0, y0, z0, x1, y1, z1, x2, y2, z2);
      bk.nor.push(nx, ny, nz, nx, ny, nz, nx, ny, nz);
      if (sm.uvs && i0 < nUvs && i1 < nUvs && i2 < nUvs) {
        bk.uv.push(sm.uvs[i0 * 2], sm.uvs[i0 * 2 + 1], sm.uvs[i1 * 2], sm.uvs[i1 * 2 + 1], sm.uvs[i2 * 2], sm.uvs[i2 * 2 + 1]);
        anyUV = true;
      } else {
        bk.uv.push(0, 0, 0, 0, 0, 0);
      }
      if (x0 < min[0]) min[0] = x0; if (y0 < min[1]) min[1] = y0; if (z0 < min[2]) min[2] = z0;
      if (x1 < min[0]) min[0] = x1; if (y1 < min[1]) min[1] = y1; if (z1 < min[2]) min[2] = z1;
      if (x2 < min[0]) min[0] = x2; if (y2 < min[1]) min[1] = y2; if (z2 < min[2]) min[2] = z2;
      if (x0 > max[0]) max[0] = x0; if (y0 > max[1]) max[1] = y0; if (z0 > max[2]) max[2] = z0;
      if (x1 > max[0]) max[0] = x1; if (y1 > max[1]) max[1] = y1; if (z1 > max[2]) max[2] = z1;
      if (x2 > max[0]) max[0] = x2; if (y2 > max[1]) max[1] = y2; if (z2 > max[2]) max[2] = z2;
    }
  }

  let totalFloats = 0;
  for (const k of order) totalFloats += buckets.get(k)!.pos.length;
  if (totalFloats === 0) {
    return { positions: new Float32Array(0), normals: new Float32Array(0), min: [0, 0, 0], max: [0, 0, 0], triangles: 0 };
  }

  const positions = new Float32Array(totalFloats);
  const normals = new Float32Array(totalFloats);
  const uvs = anyUV ? new Float32Array((totalFloats / 3) * 2) : undefined;
  const groups: MeshGroup[] = [];
  const meshMats: MeshMaterial[] = [];

  let vOff = 0;
  for (const name of order) {
    const bk = buckets.get(name)!;
    const count = bk.pos.length / 3;
    positions.set(bk.pos, vOff * 3);
    normals.set(bk.nor, vOff * 3);
    if (uvs) uvs.set(bk.uv, vOff * 2);
    const matIdx = meshMats.length;
    const m = materials.get(name);
    meshMats.push({
      name: name || undefined,
      color: m?.color,
      opacity: m?.opacity,
      roughness: m?.roughness,
    });
    groups.push({ start: vOff, count, material: matIdx });
    vOff += count;
  }

  const hasColor = meshMats.some((m) => m.color !== undefined || m.opacity !== undefined);
  return {
    positions,
    normals,
    min,
    max,
    triangles: totalFloats / 9,
    uvs,
    groups: hasColor ? groups : undefined,
    materials: hasColor ? meshMats : undefined,
  };
}
