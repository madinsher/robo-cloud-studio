/**
 * Native Visual Components / KUKA.Sim Pro (`.vcmx` / `.vcm`) importer.
 *
 * Parses the VCMD text scene graph (`layout.rsc` / `component.rsc`), unpacks embedded
 * `component.vcm` sub-archives indexed by `VcId`, decodes `.3ds` binary geometries
 * (`geo-*` and `vcid:<uuid>#<entry>`), evaluates feature transforms/switches/primitives,
 * and reconstructs articulated robots (`Robot` with `ChainDef` + `LinkVisual`s) as well
 * as the full hierarchical scene (`Frame` / `SceneObject`).
 */
import { unzipSync, strFromU8 } from 'fflate';
import { AssetStore } from '../../scene/assets';
import { Folder, Frame, SceneObject, Tool, Item, GeometryRef } from '../../core/items/item';
import { Robot, RobotBrand } from '../../core/items/robot';
import { ChainDef, JointDef, LinkDef, LinkVisual } from '../../core/kinematics/chain';
import { Mat4, Vec3, identity, fromArray, multiply, transl, rotx, roty, rotz, DEG } from '../../core/math/pose';
import { is3DS, parse3DS } from '../mesh/3ds';
import { MeshData } from '../mesh/stl';

export interface VcmxJointInfo {
  name: string;
  type?: string;
  axis?: string;
  min?: number;
  max?: number;
  value?: number;
}

export interface VcmxImportReport {
  format: 'visual-components' | 'kuka-sim';
  entries: string[];
  meshes: string[];
  metadata: string[];
  names: string[];
  joints: VcmxJointInfo[];
  robots: string[];
  triangles: number;
  notes: string[];
}

// ---------------------------------------------------------------------------
// VCMD text parser (layout.rsc / component.rsc)
// ---------------------------------------------------------------------------

interface VcmdBlock {
  type: string;
  arg: string;
  props: Record<string, string>;
  vars: Record<string, string>;
  children: VcmdBlock[];
}

const SKIP_BLOCKS = new Set([
  'Settings', 'StepList', 'Views', 'Lights', 'History', 'KeywordMap',
  'DummyDofs', 'Bases', 'Tools', 'Signals', 'Section', 'Parameters',
]);

/** Fast, non-recursive VCMD parser for large Visual Components `.rsc` files (10+ MB). */
export function parseVcmd(rawText: string): VcmdBlock {
  // Join line continuations (`\` followed by newline)
  const text = rawText.replace(/\\\r?\n/g, '');
  const len = text.length;
  let pos = 0;

  // Skip VCMD header line if present
  if (text.startsWith('VCMD')) {
    const nl = text.indexOf('\n');
    pos = nl >= 0 ? nl + 1 : len;
  }

  const root: VcmdBlock = { type: 'ROOT', arg: '', props: {}, vars: {}, children: [] };
  const stack: VcmdBlock[] = [root];

  const skipBlockBody = () => {
    let depth = 1;
    let inStr = false;
    while (pos < len && depth > 0) {
      const ch = text.charCodeAt(pos++);
      if (ch === 34) { // "
        inStr = !inStr;
      } else if (inStr && ch === 92) { // \ escape
        pos++;
      } else if (!inStr) {
        if (ch === 123) depth++; // {
        else if (ch === 125) depth--; // }
      }
    }
  };

  while (pos < len) {
    // Find end of current line
    let lineEnd = text.indexOf('\n', pos);
    if (lineEnd < 0) lineEnd = len;
    let line = text.slice(pos, lineEnd).trim();
    pos = lineEnd + 1;

    if (!line) continue;

    if (line === '}') {
      if (stack.length > 1) {
        const closed = stack.pop()!;
        const parent = stack[stack.length - 1];
        // Collapse Variable blocks directly into parent.vars for speed & low memory
        if (closed.type === 'Variable') {
          const vn = closed.props.Name;
          if (vn) {
            const val = closed.props.Value ?? closed.children.find((c) => c.type === 'Value')?.props.Expression;
            if (val !== undefined) parent.vars[vn] = val;
          }
        } else if (closed.type === 'VariableSpace') {
          Object.assign(parent.vars, closed.vars);
        } else {
          parent.children.push(closed);
        }
      }
      continue;
    }

    if (line === '{') {
      continue;
    }

    // Check if the next non-empty line is '{' (block header)
    let look = pos;
    while (look < len) {
      const c = text.charCodeAt(look);
      if (c === 32 || c === 9 || c === 13 || c === 10) look++;
      else break;
    }
    const isBlock = look < len && text.charCodeAt(look) === 123; // '{'

    if (isBlock) {
      pos = look + 1; // consume '{'
      // Parse `Type "Arg"` or `Type`
      const q1 = line.indexOf('"');
      let type: string;
      let arg = '';
      if (q1 >= 0) {
        type = line.slice(0, q1).trim();
        const q2 = line.lastIndexOf('"');
        arg = q2 > q1 ? line.slice(q1 + 1, q2) : line.slice(q1 + 1);
      } else {
        type = line;
      }

      if (SKIP_BLOCKS.has(type) || (type === 'Functionality' && (arg === 'rPythonScript' || arg === 'rRobotExecutor' || arg === 'rCustomExecutor' || arg === 'rSimInterface' || arg === 'rSimDynamicInterface' || arg === 'rSimBoolSignalMap'))) {
        skipBlockBody();
        continue;
      }

      const blk: VcmdBlock = { type, arg, props: {}, vars: {}, children: [] };
      stack.push(blk);
    } else {
      // Property line: `Key value...`
      const sp = line.search(/\s/);
      if (sp > 0) {
        const key = line.slice(0, sp);
        let val = line.slice(sp + 1).trim();
        if (val.length >= 2 && val.charCodeAt(0) === 34 && val.charCodeAt(val.length - 1) === 34) {
          val = val.slice(1, -1);
        }
        const cur = stack[stack.length - 1];
        // Keep first or overwrite (for JointInfo/JointMap handle numbered keys)
        if (key === 'Joint' && cur.type === 'JointMap') {
          cur.props[`Joint_${Object.keys(cur.props).length}`] = val;
        } else {
          cur.props[key] = val;
        }
      }
    }
  }

  return root;
}

// ---------------------------------------------------------------------------
// VC matrix & expression helpers
// ---------------------------------------------------------------------------

function parseMat4(str: string | undefined): Mat4 | null {
  if (!str) return null;
  const parts = str.trim().split(/\s+/);
  if (parts.length < 16) return null;
  const nums = new Array<number>(16);
  for (let i = 0; i < 16; i++) {
    const v = Number(parts[i]);
    if (!Number.isFinite(v)) return null;
    nums[i] = v;
  }
  return fromArray(nums);
}

function scaleMat(sx: number, sy: number, sz: number): Mat4 {
  const m = identity();
  m[0] = sx; m[5] = sy; m[10] = sz;
  return m;
}

/** Evaluate a simple arithmetic expression with optional variable lookup. */
function evalScalar(expr: string, vars: Record<string, string>): number {
  const trimmed = expr.trim();
  const direct = Number(trimmed);
  if (Number.isFinite(direct)) return direct;
  // Replace variable names (including `Kinematics::L01Z` qualified names) with numeric values from vars
  const substituted = trimmed.replace(/\b[A-Za-z_][A-Za-z0-9_.:]*\b/g, (id) => {
    if (id === 'pi' || id === 'PI') return String(Math.PI);
    const v = vars[id];
    if (v !== undefined) {
      const n = Number(v);
      if (Number.isFinite(n)) return String(n);
    }
    return '0';
  });
  // Safe recursive-descent arithmetic parser (+ - * / unary -)
  let i = 0;
  const s = substituted;
  const skipWs = () => { while (i < s.length && s.charCodeAt(i) <= 32) i++; };
  const parseExpr = (): number => {
    let left = parseTerm();
    while (true) {
      skipWs();
      if (s[i] === '+') { i++; left += parseTerm(); }
      else if (s[i] === '-') { i++; left -= parseTerm(); }
      else break;
    }
    return left;
  };
  const parseTerm = (): number => {
    let left = parseUnary();
    while (true) {
      skipWs();
      if (s[i] === '*') { i++; left *= parseUnary(); }
      else if (s[i] === '/') { i++; const r = parseUnary(); left = r !== 0 ? left / r : 0; }
      else break;
    }
    return left;
  };
  const parseUnary = (): number => {
    skipWs();
    if (s[i] === '-') { i++; return -parseUnary(); }
    if (s[i] === '+') { i++; return parseUnary(); }
    if (s[i] === '(') {
      i++;
      const v = parseExpr();
      skipWs();
      if (s[i] === ')') i++;
      return v;
    }
    const start = i;
    while (i < s.length && /[0-9.eE+-]/.test(s[i])) {
      if ((s[i] === '+' || s[i] === '-') && i > start && s[i - 1] !== 'e' && s[i - 1] !== 'E') break;
      i++;
    }
    const n = Number(s.slice(start, i));
    return Number.isFinite(n) ? n : 0;
  };
  const res = parseExpr();
  return Number.isFinite(res) ? res : 0;
}

/** Evaluate a VC transform expression like `Tx(100).Ry(-90).Tz(50)`. */
function evalTransformExpr(expr: string | undefined, vars: Record<string, string>): Mat4 {
  let acc = identity();
  if (!expr) return acc;
  // Split by '.' outside parentheses
  const ops: string[] = [];
  let depth = 0, start = 0;
  for (let i = 0; i < expr.length; i++) {
    const c = expr[i];
    if (c === '(') depth++;
    else if (c === ')') depth--;
    else if (c === '.' && depth === 0) {
      ops.push(expr.slice(start, i).trim());
      start = i + 1;
    }
  }
  const tail = expr.slice(start).trim();
  if (tail) ops.push(tail);

  for (const op of ops) {
    const m = op.match(/^([A-Za-z]+)\((.*)\)$/);
    if (!m) continue;
    const fn = m[1];
    const arg = m[2];
    if (fn === 'Identity') continue;
    const v = evalScalar(arg, vars);
    if (fn === 'Tx') acc = multiply(acc, transl(v, 0, 0));
    else if (fn === 'Ty') acc = multiply(acc, transl(0, v, 0));
    else if (fn === 'Tz') acc = multiply(acc, transl(0, 0, v));
    else if (fn === 'Rx') acc = multiply(acc, rotx(v * DEG));
    else if (fn === 'Ry') acc = multiply(acc, roty(v * DEG));
    else if (fn === 'Rz') acc = multiply(acc, rotz(v * DEG));
    else if (fn === 'Sx') acc = multiply(acc, scaleMat(v, 1, 1));
    else if (fn === 'Sy') acc = multiply(acc, scaleMat(1, v, 1));
    else if (fn === 'Sz') acc = multiply(acc, scaleMat(1, 1, v));
  }
  return acc;
}

interface ParsedDof {
  name: string;
  kind: 'fixed' | 'revolute' | 'prismatic';
  axis: Vec3;
  varName: string;
  value: number;
  min: number;
  max: number;
  pivot: Mat4;
}

function parseDofBlock(dof: VcmdBlock, vars: Record<string, string>): ParsedDof | null {
  if (dof.arg === 'Fixed' || dof.arg === 'None') return null;
  const name = dof.props.Name || 'J1';
  const jointExpr = dof.children.find((c) => c.type === 'Joint')?.props.Expression ?? '';
  const pivotExpr = dof.children.find((c) => c.type === 'Pivot')?.props.Expression ?? '';
  const minExpr = dof.children.find((c) => c.type === 'MinLimit')?.props.Expression;
  const maxExpr = dof.children.find((c) => c.type === 'MaxLimit')?.props.Expression;
  const value = Number(dof.props.JointValue ?? 0) || 0;
  const min = minExpr !== undefined ? evalScalar(minExpr, vars) : -180;
  const max = maxExpr !== undefined ? evalScalar(maxExpr, vars) : 180;

  let kind: 'fixed' | 'revolute' | 'prismatic' = 'fixed';
  let axis: Vec3 = [0, 0, 1];
  let varName = name;

  const axisFromType = (at: number): Vec3 => {
    switch (at) {
      case 0: return [1, 0, 0];
      case 1: return [0, 1, 0];
      case 2: return [0, 0, 1];
      case 4: return [-1, 0, 0];
      case 5: return [0, -1, 0];
      case 6: return [0, 0, -1];
      default: return [0, 0, 1];
    }
  };

  const m = jointExpr.match(/^(Rx|Ry|Rz|Tx|Ty|Tz)\(\s*([+-]?)\s*([A-Za-z_][A-Za-z0-9_]*)\s*(?:([+-])\s*([0-9.]+))?\s*\)$/);
  if (m) {
    const fn = m[1];
    const sign = m[2] === '-' ? -1 : 1;
    varName = m[3];
    if (fn[0] === 'R') {
      kind = 'revolute';
      axis = fn === 'Rx' ? [sign, 0, 0] : fn === 'Ry' ? [0, sign, 0] : [0, 0, sign];
    } else {
      kind = 'prismatic';
      axis = fn === 'Tx' ? [sign, 0, 0] : fn === 'Ty' ? [0, sign, 0] : [0, 0, sign];
    }
  } else if (dof.arg === 'Rotational' || dof.arg === 'RotationalZ' || dof.arg === 'RotationalX' || dof.arg === 'RotationalY') {
    kind = 'revolute';
    if (dof.props.AxisType !== undefined) axis = axisFromType(Number(dof.props.AxisType));
    else if (dof.arg === 'RotationalX') axis = [1, 0, 0];
    else if (dof.arg === 'RotationalY') axis = [0, 1, 0];
    else axis = [0, 0, 1];
  } else if (dof.arg === 'Translational' || dof.arg === 'TranslationalX' || dof.arg === 'TranslationalY' || dof.arg === 'TranslationalZ') {
    kind = 'prismatic';
    if (dof.props.AxisType !== undefined) axis = axisFromType(Number(dof.props.AxisType));
    else if (dof.arg === 'TranslationalX') axis = [1, 0, 0];
    else if (dof.arg === 'TranslationalY') axis = [0, 1, 0];
    else axis = [0, 0, 1];
  }

  return {
    name,
    kind,
    axis,
    varName,
    value,
    min: Number.isFinite(min) ? min : (kind === 'prismatic' ? -5000 : -180),
    max: Number.isFinite(max) ? max : (kind === 'prismatic' ? 5000 : 180),
    pivot: evalTransformExpr(pivotExpr, vars),
  };
}

function dofMotionMatrix(dof: ParsedDof, value: number): Mat4 {
  if (dof.kind === 'revolute') {
    const a = value * DEG;
    if (dof.axis[0] !== 0) return rotx(a * dof.axis[0]);
    if (dof.axis[1] !== 0) return roty(a * dof.axis[1]);
    return rotz(a * dof.axis[2]);
  }
  if (dof.kind === 'prismatic') {
    return transl(dof.axis[0] * value, dof.axis[1] * value, dof.axis[2] * value);
  }
  return identity();
}

// ---------------------------------------------------------------------------
// Geometry resolution & primitive builders
// ---------------------------------------------------------------------------

interface GeoEntry {
  meshId?: string;
  primitive?: LinkVisual['primitive'];
  origin: Mat4;
  color?: string;
}

function createBoxMesh(lx: number, ly: number, lz: number): MeshData {
  // VC rPrimitiveBoxFeature spans [0..lx, 0..ly, 0..lz] (its Matrix shifts to -lx/2, -ly/2, 0)
  const p0 = [0, 0, 0], p1 = [lx, 0, 0], p2 = [lx, ly, 0], p3 = [0, ly, 0];
  const p4 = [0, 0, lz], p5 = [lx, 0, lz], p6 = [lx, ly, lz], p7 = [0, ly, lz];
  const faces: Array<[number[], number[], number[], number[], number[]]> = [
    [p0, p3, p2, p1, [0, 0, -1]],
    [p4, p5, p6, p7, [0, 0, 1]],
    [p0, p1, p5, p4, [0, -1, 0]],
    [p2, p3, p7, p6, [0, 1, 0]],
    [p0, p4, p7, p3, [-1, 0, 0]],
    [p1, p2, p6, p5, [1, 0, 0]],
  ];
  const positions = new Float32Array(12 * 9);
  const normals = new Float32Array(12 * 9);
  let k = 0;
  for (const [a, b, c, d, n] of faces) {
    for (const tri of [[a, b, c], [a, c, d]]) {
      for (const pt of tri) {
        positions[k] = pt[0]; positions[k + 1] = pt[1]; positions[k + 2] = pt[2];
        normals[k] = n[0]; normals[k + 1] = n[1]; normals[k + 2] = n[2];
        k += 3;
      }
    }
  }
  return {
    positions,
    normals,
    min: [Math.min(0, lx), Math.min(0, ly), Math.min(0, lz)],
    max: [Math.max(0, lx), Math.max(0, ly), Math.max(0, lz)],
    triangles: 12,
  };
}

class VcmxArchiveResolver {
  private byVcid = new Map<string, Record<string, Uint8Array>>();
  private assetCache = new Map<string, string | null>(); // uri -> assetId or null
  readonly loadedMeshes: string[] = [];
  totalTriangles = 0;
  readonly notes: string[] = [];

  constructor(
    private rootFiles: Record<string, Uint8Array>,
    private prefix: string,
    private assets: AssetStore,
  ) {
    // Index root component.dat if present (for standalone .vcm files)
    const rootDat = rootFiles['component.dat'];
    if (rootDat) {
      const vcid = this.extractVcid(rootDat);
      if (vcid) this.byVcid.set(vcid.toLowerCase(), rootFiles);
    }
    // Unpack embedded component.vcm archives
    for (const [path, bytes] of Object.entries(rootFiles)) {
      if (!/\.vcm$/i.test(path)) continue;
      if (bytes.length < 4 || bytes[0] !== 0x50 || bytes[1] !== 0x4b) continue;
      try {
        const inner = unzipSync(bytes);
        const dat = inner['component.dat'];
        const vcid = dat ? this.extractVcid(dat) : null;
        if (vcid) this.byVcid.set(vcid.toLowerCase(), inner);
      } catch {
        this.notes.push(`${path}: could not unpack embedded .vcm archive`);
      }
    }
  }

  private extractVcid(dat: Uint8Array): string | null {
    try {
      const s = strFromU8(dat);
      return s.match(/VcId\s+"([^"]+)"/i)?.[1] ?? null;
    } catch {
      return null;
    }
  }

  private lookupBytes(uri: string): { key: string; bytes: Uint8Array } | null {
    if (uri.startsWith('vcid:')) {
      const hash = uri.indexOf('#');
      if (hash < 0) return null;
      const vcid = uri.slice(5, hash).toLowerCase();
      const entry = uri.slice(hash + 1);
      const inner = this.byVcid.get(vcid);
      if (!inner) return null;
      let bytes = inner[entry];
      if (!bytes) {
        const low = entry.toLowerCase();
        const found = Object.entries(inner).find(([k]) => k.toLowerCase() === low);
        if (found) bytes = found[1];
      }
      if (!bytes) return null;
      return { key: `${vcid}#${entry}`, bytes };
    }
    // Direct entry in root archive (e.g. `geo-...` or `block.3ds`)
    let bytes = this.rootFiles[uri];
    if (!bytes) {
      const low = uri.toLowerCase();
      const found = Object.entries(this.rootFiles).find(([k]) => k.toLowerCase() === low);
      if (found) bytes = found[1];
    }
    if (!bytes) return null;
    return { key: uri, bytes };
  }

  resolveMesh(uri: string, label?: string): string | null {
    if (!uri) return null;
    const cached = this.assetCache.get(uri);
    if (cached !== undefined) return cached;

    const hit = this.lookupBytes(uri);
    if (!hit) {
      this.assetCache.set(uri, null);
      return null;
    }

    const assetId = `${this.prefix}/${hit.key}`;
    if (this.assets.has(assetId)) {
      this.assetCache.set(uri, assetId);
      return assetId;
    }

    if (is3DS(hit.bytes)) {
      const mesh = parse3DS(hit.bytes, 1);
      if (mesh.triangles > 0) {
        this.assets.registerMesh(assetId, mesh, label || hit.key);
        this.loadedMeshes.push(hit.key);
        this.totalTriangles += mesh.triangles;
        this.assetCache.set(uri, assetId);
        return assetId;
      }
    }

    this.assetCache.set(uri, null);
    return null;
  }

  registerBox(lx: number, ly: number, lz: number): string {
    const key = `box_${lx.toFixed(1)}_${ly.toFixed(1)}_${lz.toFixed(1)}`;
    const assetId = `${this.prefix}/${key}`;
    if (!this.assets.has(assetId)) {
      const mesh = createBoxMesh(lx, ly, lz);
      this.assets.registerMesh(assetId, mesh, key);
      this.loadedMeshes.push(key);
      this.totalTriangles += mesh.triangles;
    }
    return assetId;
  }
}

function collectFeatures(
  features: VcmdBlock[],
  parentMat: Mat4,
  vars: Record<string, string>,
  resolver: VcmxArchiveResolver,
  out: GeoEntry[],
): void {
  for (const f of features) {
    if (f.props.Visible === '0' || f.vars.Visible === '0') continue;
    const localVars = Object.keys(f.vars).length ? { ...vars, ...f.vars } : vars;

    if (f.type !== 'Feature') continue;

    if (f.arg === 'rGeoFeature') {
      const uri = f.props.Uri || f.vars.Uri;
      const mat = parseMat4(f.props.Matrix);
      const m = mat ? multiply(parentMat, mat) : parentMat;
      if (uri) {
        const meshId = resolver.resolveMesh(uri, f.props.Name);
        if (meshId) out.push({ meshId, origin: m });
      }
      // Also traverse any nested child features
      const sub = f.children.filter((c) => c.type === 'Feature');
      if (sub.length) collectFeatures(sub, m, localVars, resolver, out);
    } else if (f.arg === 'rTransformFeature') {
      const mat = parseMat4(f.props.Matrix) ?? evalTransformExpr(f.vars.Expression, localVars);
      const m = multiply(parentMat, mat);
      const sub = f.children.filter((c) => c.type === 'Feature');
      if (sub.length) collectFeatures(sub, m, localVars, resolver, out);
    } else if (f.arg === 'rSwitchFeature') {
      const sub = f.children.filter((c) => c.type === 'Feature');
      if (!sub.length) continue;
      const choiceRaw = f.props.Choice ?? f.vars.Choice;
      const choiceIdx = choiceRaw !== undefined ? Math.max(0, Math.min(sub.length - 1, Math.round(evalScalar(choiceRaw, localVars)))) : 0;
      collectFeatures([sub[choiceIdx]], parentMat, localVars, resolver, out);
    } else if (f.arg === 'rPrimitiveBoxFeature') {
      const mat = parseMat4(f.props.Matrix);
      const m = mat ? multiply(parentMat, mat) : parentMat;
      const lx = evalScalar(f.props.Length ?? f.vars.Length ?? f.vars.Length_X ?? '1000', localVars) || 1000;
      const ly = evalScalar(f.props.Width ?? f.vars.Width ?? f.vars.Length_Y ?? '1000', localVars) || 1000;
      const lz = evalScalar(f.props.Height ?? f.vars.Height ?? f.vars.Length_Z ?? '1000', localVars) || 1000;
      const meshId = resolver.registerBox(lx, ly, lz);
      out.push({ meshId, origin: m });
    } else if (f.arg === 'rPrimitiveCylinderFeature') {
      const mat = parseMat4(f.props.Matrix);
      const m = mat ? multiply(parentMat, mat) : parentMat;
      const radius = evalScalar(f.props.Radius ?? f.vars.Radius ?? '50', localVars) || 50;
      const length = evalScalar(f.props.Height ?? f.vars.Height ?? '100', localVars) || 100;
      out.push({ primitive: { kind: 'cylinder', radius, length }, origin: m });
    } else if (f.arg === 'rPrimitiveSphereFeature') {
      const mat = parseMat4(f.props.Matrix);
      const m = mat ? multiply(parentMat, mat) : parentMat;
      const radius = evalScalar(f.props.Radius ?? f.vars.Radius ?? '50', localVars) || 50;
      out.push({ primitive: { kind: 'sphere', radius }, origin: m });
    } else {
      // rLinearCloneFeature, rMirrorFeature, rFrameFeature, etc.: recurse into child features
      const mat = parseMat4(f.props.Matrix);
      const m = mat ? multiply(parentMat, mat) : parentMat;
      const sub = f.children.filter((c) => c.type === 'Feature');
      if (sub.length) collectFeatures(sub, m, localVars, resolver, out);
    }
  }
}

function collectNodeGeometry(node: VcmdBlock, vars: Record<string, string>, resolver: VcmxArchiveResolver): GeoEntry[] {
  const out: GeoEntry[] = [];
  const nc = node.children.find((c) => c.type === 'NodeClass');
  if (nc) {
    const feats = nc.children.filter((c) => c.type === 'Feature');
    if (feats.length) collectFeatures(feats, identity(), vars, resolver, out);
  }
  const directFeats = node.children.filter((c) => c.type === 'Feature');
  if (directFeats.length) collectFeatures(directFeats, identity(), vars, resolver, out);
  return out;
}

function geoEntriesToRefs(entries: GeoEntry[]): GeometryRef[] {
  const refs: GeometryRef[] = [];
  for (const e of entries) {
    if (e.meshId) {
      refs.push({ mesh: e.meshId, origin: Array.from(e.origin) });
    } else if (e.primitive) {
      refs.push({ primitive: e.primitive, origin: Array.from(e.origin), color: e.color ?? '#9aa7b8' });
    }
  }
  return refs;
}

function geoEntriesToVisuals(entries: GeoEntry[]): LinkVisual[] {
  const visuals: LinkVisual[] = [];
  for (const e of entries) {
    if (e.meshId) {
      visuals.push({ mesh: e.meshId, origin: e.origin });
    } else if (e.primitive) {
      visuals.push({ primitive: e.primitive, origin: e.origin, color: e.color ?? '#9aa7b8' });
    }
  }
  return visuals;
}

function computeBBox(refs: GeometryRef[], assets: AssetStore): { min: [number, number, number]; max: [number, number, number] } | undefined {
  const min: [number, number, number] = [Infinity, Infinity, Infinity];
  const max: [number, number, number] = [-Infinity, -Infinity, -Infinity];
  let any = false;
  for (const r of refs) {
    if (!r.mesh) continue;
    const m = assets.get(r.mesh)?.mesh;
    if (!m || !m.triangles) continue;
    const o = r.origin ?? Array.from(identity());
    // Transform the 8 corners of mesh bbox
    for (const x of [m.min[0], m.max[0]]) {
      for (const y of [m.min[1], m.max[1]]) {
        for (const z of [m.min[2], m.max[2]]) {
          const tx = o[0] * x + o[4] * y + o[8] * z + o[12];
          const ty = o[1] * x + o[5] * y + o[9] * z + o[13];
          const tz = o[2] * x + o[6] * y + o[10] * z + o[14];
          if (tx < min[0]) min[0] = tx; if (ty < min[1]) min[1] = ty; if (tz < min[2]) min[2] = tz;
          if (tx > max[0]) max[0] = tx; if (ty > max[1]) max[1] = ty; if (tz > max[2]) max[2] = tz;
          any = true;
        }
      }
    }
  }
  return any ? { min, max } : undefined;
}

// ---------------------------------------------------------------------------
// Robot reconstruction from rSimRobotController + rSimLink chain
// ---------------------------------------------------------------------------

function detectBrand(name: string, ctrlName: string, isKukaArchive: boolean): RobotBrand {
  const s = `${name} ${ctrlName}`.toLowerCase();
  if (s.includes('kuka') || s.includes('krc') || isKukaArchive) return 'KUKA';
  if (s.includes('abb') || s.includes('irc5') || s.includes('irb')) return 'ABB';
  if (s.includes('fanuc') || s.includes('r-30')) return 'Fanuc';
  if (s.includes('ur3') || s.includes('ur5') || s.includes('ur10') || s.includes('universal')) return 'UR';
  if (s.includes('yaskawa') || s.includes('motoman')) return 'Yaskawa';
  if (s.includes('staubli')) return 'Staubli';
  return 'Generic';
}

function findRobotController(node: VcmdBlock): VcmdBlock | null {
  return node.children.find((c) => c.type === 'Functionality' && c.arg === 'rSimRobotController') ?? null;
}

function getOrderedJointNames(ctrl: VcmdBlock): string[] {
  const jointsBlk = ctrl.children.find((c) => c.type === 'Joints');
  if (jointsBlk) {
    const items = jointsBlk.children
      .filter((c) => c.type === 'JointInfo')
      .map((c) => ({ idx: Number(c.props.Index ?? 0), name: c.props.DofObject || '' }))
      .filter((x) => x.name)
      .sort((a, b) => a.idx - b.idx);
    if (items.length) return items.map((x) => x.name);
  }
  const jmap = ctrl.children.find((c) => c.type === 'JointMap');
  if (jmap) {
    const out: string[] = [];
    for (const v of Object.values(jmap.props)) {
      const m = v.match(/^\d+\s+"([^"]+)"/);
      if (m) out.push(m[1]);
    }
    if (out.length) return out;
  }
  return [];
}

function buildRobotFromNode(
  node: VcmdBlock,
  ctrl: VcmdBlock,
  vars: Record<string, string>,
  resolver: VcmxArchiveResolver,
  report: VcmxImportReport,
  isKukaArchive: boolean,
  assets: AssetStore,
): { robot: Robot; extraChildren: VcmdBlock[]; flangeNode: VcmdBlock | null } | null {
  const jointNames = getOrderedJointNames(ctrl);
  if (!jointNames.length) return null;

  const robotName = node.props.Name || ctrl.props.RootNode || 'Robot';
  const flangeName = ctrl.props.FlangeNode || 'mountplate';
  const jointSet = new Set(jointNames);

  // Collect base visuals
  const baseVisuals = geoEntriesToVisuals(collectNodeGeometry(node, vars, resolver));
  const links: LinkDef[] = [{ name: `${robotName}_base`, visuals: baseVisuals }];
  const joints: JointDef[] = [];
  const initJoints: number[] = [];
  const extraChildren: VcmdBlock[] = [];
  let flangeNode: VcmdBlock | null = null;

  // Walk the chain of child rSimLink nodes matching jointNames
  const walkLink = (parent: VcmdBlock, accTransform: Mat4, currentLinkIdx: number): void => {
    const childNodes = parent.children.filter((c) => c.type === 'Node');
    for (const ch of childNodes) {
      const chVars = Object.keys(ch.vars).length ? { ...vars, ...ch.vars } : vars;
      const dofBlk = ch.children.find((c) => c.type === 'Dof');
      const offsetBlk = ch.children.find((c) => c.type === 'Offset');
      const loc = parseMat4(ch.props.Location);
      const offMat = offsetBlk?.props.Expression ? evalTransformExpr(offsetBlk.props.Expression, chVars) : null;
      const localMat = loc ?? offMat ?? identity();
      const chName = ch.props.Name || '';

      const parsedDof = dofBlk ? parseDofBlock(dofBlk, chVars) : null;
      const isActuatedAxis = parsedDof && parsedDof.kind !== 'fixed' && (jointSet.has(parsedDof.name) || jointSet.has(chName));

      if (isActuatedAxis && parsedDof) {
        const origin = multiply(accTransform, localMat);
        joints.push({
          name: parsedDof.name,
          type: parsedDof.kind === 'prismatic' ? 'prismatic' : 'revolute',
          origin,
          axis: parsedDof.axis,
          lower: parsedDof.min,
          upper: parsedDof.max,
          home: parsedDof.value,
        });
        initJoints.push(parsedDof.value);
        report.joints.push({
          name: `${robotName}.${parsedDof.name}`,
          type: parsedDof.kind,
          axis: parsedDof.axis.join(','),
          min: parsedDof.min,
          max: parsedDof.max,
          value: parsedDof.value,
        });

        const linkVisuals = geoEntriesToVisuals(collectNodeGeometry(ch, chVars, resolver));
        const newIdx = links.length;
        links.push({ name: chName || parsedDof.name, visuals: linkVisuals });
        walkLink(ch, identity(), newIdx);
      } else if (ch.arg === 'rSimLink' || chName === flangeName || chName === 'ConstantOffset') {
        const combined = multiply(accTransform, localMat);
        // Attach static link visuals onto the current link
        const geos = collectNodeGeometry(ch, chVars, resolver);
        for (const g of geos) {
          const v: LinkVisual = g.meshId
            ? { mesh: g.meshId, origin: multiply(combined, g.origin) }
            : { primitive: g.primitive, origin: multiply(combined, g.origin), color: g.color };
          links[currentLinkIdx].visuals.push(v);
        }
        if (chName === flangeName) {
          flangeNode = ch;
        }
        walkLink(ch, combined, currentLinkIdx);
      } else {
        // Non-link child attached to the robot (e.g. welding torch, dress pack)
        extraChildren.push(ch);
      }
    }
  };

  walkLink(node, identity(), 0);

  if (joints.length === 0) return null;

  const chain: ChainDef = {
    name: robotName,
    base: identity(),
    flange: identity(),
    joints,
    links,
  };

  const robot = new Robot(robotName, chain);
  robot.brand = detectBrand(robotName, ctrl.props.Name || '', isKukaArchive);
  robot.postProcessor = robot.brand === 'KUKA' ? 'KUKA_KRC4' : robot.brand === 'ABB' ? 'ABB_IRC5' : 'Generic';
  robot.setJoints(initJoints);

  const pose = parseMat4(node.props.Location);
  if (pose) robot.setPose(pose);

  // Mount non-link children attached to flange (like torches) as Tool / SceneObject
  for (const ch of extraChildren) {
    const item = buildSceneItem(ch, vars, resolver, report, isKukaArchive, assets);
    if (item) {
      if (/torch|gripper|tool|gun|spindle/i.test(item.name) && item instanceof SceneObject) {
        const tool = new Tool(item.name);
        tool.geometry = item.geometry;
        tool.color = item.color;
        robot.addChild(tool);
        if (!robot.activeToolId) robot.setTool(tool);
      } else {
        robot.addChild(item);
      }
    }
  }

  report.robots.push(robotName);
  return { robot, extraChildren, flangeNode };
}

// ---------------------------------------------------------------------------
// Generic scene tree builder
// ---------------------------------------------------------------------------

function extractNodeVars(node: VcmdBlock, parentVars: Record<string, string>): Record<string, string> {
  let merged: Record<string, string> | null = null;
  const ensure = () => (merged ??= { ...parentVars });
  if (Object.keys(node.vars).length) Object.assign(ensure(), node.vars);
  for (const ch of node.children) {
    if (ch.type === 'Functionality') {
      const fnName = ch.props.Name;
      if (fnName) {
        const m = ensure();
        for (const [k, v] of Object.entries(ch.props)) {
          if (k !== 'Name' && k !== 'Id') m[`${fnName}::${k}`] = v;
        }
        for (const [k, v] of Object.entries(ch.vars)) {
          m[`${fnName}::${k}`] = v;
        }
      }
    }
  }
  return merged ?? parentVars;
}

function buildSceneItem(
  node: VcmdBlock,
  parentVars: Record<string, string>,
  resolver: VcmxArchiveResolver,
  report: VcmxImportReport,
  isKukaArchive: boolean,
  assets: AssetStore,
): Item | null {
  const vars = extractNodeVars(node, parentVars);
  const name = node.props.Name || node.arg || 'Component';

  // Skip wrapper containers (LAYOUT / WorldContainer / ROOT) — handled by caller
  // Check for articulated robot first
  const ctrl = findRobotController(node);
  if (ctrl) {
    const built = buildRobotFromNode(node, ctrl, vars, resolver, report, isKukaArchive, assets);
    if (built) return built.robot;
  }

  // Compute node transform (Location or Offset + current Dof motion)
  const loc = parseMat4(node.props.Location);
  const offsetBlk = node.children.find((c) => c.type === 'Offset');
  const dofBlk = node.children.find((c) => c.type === 'Dof');
  let pose = loc ?? (offsetBlk?.props.Expression ? evalTransformExpr(offsetBlk.props.Expression, vars) : identity());

  if (dofBlk) {
    const parsedDof = parseDofBlock(dofBlk, vars);
    if (parsedDof && parsedDof.kind !== 'fixed') {
      report.joints.push({
        name: `${name}.${parsedDof.name}`,
        type: parsedDof.kind,
        axis: parsedDof.axis.join(','),
        min: parsedDof.min,
        max: parsedDof.max,
        value: parsedDof.value,
      });
      if (parsedDof.value !== 0) {
        pose = multiply(pose, dofMotionMatrix(parsedDof, parsedDof.value));
      }
    }
  }

  const geos = collectNodeGeometry(node, vars, resolver);
  const childNodes = node.children.filter((c) => c.type === 'Node');
  const builtChildren: Item[] = [];
  for (const ch of childNodes) {
    const item = buildSceneItem(ch, vars, resolver, report, isKukaArchive, assets);
    if (item) builtChildren.push(item);
  }

  if (geos.length === 0 && builtChildren.length === 0) return null;

  if (geos.length > 0) {
    const obj = new SceneObject(name);
    obj.geometry = geoEntriesToRefs(geos);
    obj.bbox = computeBBox(obj.geometry, assets);
    obj.setPose(pose);
    for (const c of builtChildren) obj.addChild(c);
    return obj;
  }

  const frame = new Frame(name);
  frame.setPose(pose);
  for (const c of builtChildren) frame.addChild(c);
  return frame;
}

// ---------------------------------------------------------------------------
// Public entry point
// ---------------------------------------------------------------------------

/** Returns true if the unzipped archive looks like a native Visual Components `.vcmx` / `.vcm` file. */
export function isNativeVcmx(files: Record<string, Uint8Array>): boolean {
  const rsc = files['layout.rsc'] ?? files['component.rsc'];
  if (!rsc || rsc.length < 4) return false;
  return rsc[0] === 0x56 && rsc[1] === 0x43 && rsc[2] === 0x4d && rsc[3] === 0x44; // "VCMD"
}

/** Import a native Visual Components / KUKA.Sim `.vcmx` or `.vcm` archive into a Folder. */
export function importVcmx(
  files: Record<string, Uint8Array>,
  name: string,
  assets: AssetStore,
): { folder: Folder; report: VcmxImportReport } {
  const entries = Object.keys(files);
  const rscKey = files['layout.rsc'] ? 'layout.rsc' : 'component.rsc';
  const rscText = strFromU8(files[rscKey]);
  const isKuka = /kuka|krc[245]?|rsimrrsrobotcontroller/i.test(name)
    || entries.some((e) => /rsimrrsrobotcontroller|krc/i.test(e))
    || /KUKA\.Sim|KR\s*C[245]/i.test(rscText.slice(0, 50000));

  const folderName = name.replace(/\.[^.]+$/, '');
  const folder = new Folder(folderName);
  const report: VcmxImportReport = {
    format: isKuka ? 'kuka-sim' : 'visual-components',
    entries,
    meshes: [],
    metadata: [rscKey],
    names: [],
    joints: [],
    robots: [],
    triangles: 0,
    notes: [],
  };

  const resolver = new VcmxArchiveResolver(files, folderName, assets);
  const ast = parseVcmd(rscText);

  // Unwrap LAYOUT -> WorldContainer -> ROOT wrapper nodes (if layout.rsc)
  const isWrapper = (n: VcmdBlock) =>
    (n.arg === 'rSimGroup' || n.arg === 'rSimWorld')
    && (n.props.Name === 'LAYOUT' || n.props.Name === 'WorldContainer' || n.props.Name === 'ROOT');
  let topNodes = ast.children.filter((c) => c.type === 'Node');
  while (topNodes.some(isWrapper)) {
    topNodes = topNodes.flatMap((n) => (isWrapper(n) ? n.children.filter((c) => c.type === 'Node') : [n]));
  }

  for (const n of topNodes) {
    const compName = n.props.Name || n.arg;
    if (compName && !report.names.includes(compName)) report.names.push(compName);
    const item = buildSceneItem(n, {}, resolver, report, isKuka, assets);
    if (item) folder.addChild(item);
  }

  report.meshes = resolver.loadedMeshes;
  report.triangles = resolver.totalTriangles;
  report.notes.push(...resolver.notes);

  return { folder, report };
}
