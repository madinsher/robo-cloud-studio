#!/usr/bin/env node
/**
 * Builds a self-contained student distribution package:
 *   release/robo-cloud-studio-student/
 *   release/robo-cloud-studio-student.zip
 *
 * Includes:
 *   - web/          static production build (dist/ without .map files)
 *   - server/       bundled Node API server (dist-server/ + minimal node_modules/ws)
 *   - python/       RoboDK drop-in Python API (robodk/, robolink/, examples/)
 *   - launch.mjs    zero-dependency local HTTP + optional API server launcher
 *   - Start-Studio.bat / Start-With-Python-API.bat (Windows)
 *   - start-studio.sh / start-with-api.sh (macOS / Linux)
 *   - README_STUDENT.md (Russian quick-start guide for students)
 */
import fs from 'node:fs';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const DIST = path.join(ROOT, 'dist');
const DIST_SERVER = path.join(ROOT, 'dist-server');
const PYTHON_DIR = path.join(ROOT, 'python');
const WS_DIR = path.join(ROOT, 'node_modules', 'ws');

const RELEASE_DIR = path.join(ROOT, 'release');
const PKG_NAME = 'robo-cloud-studio-student';
const OUT_DIR = path.join(RELEASE_DIR, PKG_NAME);
const ZIP_PATH = path.join(RELEASE_DIR, `${PKG_NAME}.zip`);

if (!fs.existsSync(DIST) || !fs.existsSync(path.join(DIST, 'index.html'))) {
  console.error('Missing dist/. Run `npm run build` first.');
  process.exit(1);
}
if (!fs.existsSync(DIST_SERVER) || !fs.existsSync(path.join(DIST_SERVER, 'index.js'))) {
  console.error('Missing dist-server/. Run `npm run build:server` first.');
  process.exit(1);
}

function copyDir(src, dst, filter = () => true) {
  fs.mkdirSync(dst, { recursive: true });
  for (const ent of fs.readdirSync(src, { withFileTypes: true })) {
    const s = path.join(src, ent.name);
    const d = path.join(dst, ent.name);
    if (!filter(s, ent)) continue;
    if (ent.isDirectory()) copyDir(s, d, filter);
    else fs.copyFileSync(s, d);
  }
}

console.log(`Packing student bundle into ${OUT_DIR} ...`);
fs.rmSync(OUT_DIR, { recursive: true, force: true });
fs.mkdirSync(OUT_DIR, { recursive: true });

// 1. Static web app (skip source maps to keep the zip compact)
copyDir(DIST, path.join(OUT_DIR, 'web'), (_s, ent) => !ent.name.endsWith('.map'));

// 2. Bundled Node API server + minimal ws dependency
const srvDir = path.join(OUT_DIR, 'server');
copyDir(DIST_SERVER, srvDir, (_s, ent) => !ent.name.endsWith('.map'));
fs.writeFileSync(
  path.join(srvDir, 'package.json'),
  JSON.stringify({ name: 'robo-cloud-studio-server', type: 'module', private: true }, null, 2) + '\n',
);
if (fs.existsSync(WS_DIR)) {
  copyDir(WS_DIR, path.join(srvDir, 'node_modules', 'ws'), (_s, ent) => ent.name !== '.github');
}

// 3. Python RoboDK drop-in API & examples
if (fs.existsSync(PYTHON_DIR)) {
  copyDir(
    PYTHON_DIR,
    path.join(OUT_DIR, 'python'),
    (_s, ent) => ent.name !== '__pycache__' && !ent.name.endsWith('.pyc'),
  );
}

// 4. Zero-dependency Node launcher (serves web/ and optionally starts server/index.js)
const launchMjs = `#!/usr/bin/env node
import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { spawn } from 'node:child_process';
import { fileURLToPath } from 'node:url';

const ROOT = path.dirname(fileURLToPath(import.meta.url));
const WEB_DIR = path.join(ROOT, 'web');
const WITH_API = process.argv.includes('--api');
const NO_OPEN = process.argv.includes('--no-open');
const HOST = '127.0.0.1';
const BASE_PORT = Number(process.env.STUDIO_WEB_PORT || 5173);
const API_PORT = Number(process.env.STUDIO_PORT || 20500);

const MIME = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.mjs': 'text/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.wasm': 'application/wasm',
  '.svg': 'image/svg+xml',
  '.png': 'image/png',
  '.jpg': 'image/jpeg',
  '.jpeg': 'image/jpeg',
  '.gif': 'image/gif',
  '.webp': 'image/webp',
  '.ico': 'image/x-icon',
  '.md': 'text/markdown; charset=utf-8',
  '.txt': 'text/plain; charset=utf-8',
  '.stl': 'application/octet-stream',
  '.glb': 'model/gltf-binary',
  '.gltf': 'model/gltf+json',
  '.obj': 'text/plain; charset=utf-8',
};

function openBrowser(url) {
  if (NO_OPEN) return;
  try {
    if (process.platform === 'win32') {
      spawn('cmd', ['/c', 'start', '', url], { detached: true, stdio: 'ignore' }).unref();
    } else if (process.platform === 'darwin') {
      spawn('open', [url], { detached: true, stdio: 'ignore' }).unref();
    } else {
      spawn('xdg-open', [url], { detached: true, stdio: 'ignore' }).unref();
    }
  } catch { /* ignore */ }
}

let apiChild = null;
if (WITH_API) {
  const srvEntry = path.join(ROOT, 'server', 'index.js');
  if (fs.existsSync(srvEntry)) {
    apiChild = spawn(process.execPath, [srvEntry], {
      cwd: ROOT,
      stdio: 'inherit',
      env: { ...process.env, STUDIO_PORT: String(API_PORT), STUDIO_HOST: HOST },
    });
    apiChild.on('exit', (code) => {
      if (code) console.error(\`[studio-api] exited with code \${code}\`);
    });
  } else {
    console.warn('[studio] server/index.js not found — running without Python API server');
  }
}

const server = http.createServer((req, res) => {
  const reqUrl = new URL(req.url || '/', \`http://\${HOST}\`);
  let rel = decodeURIComponent(reqUrl.pathname);
  if (rel === '/' || rel === '') rel = '/index.html';
  const filePath = path.resolve(WEB_DIR, '.' + rel);
  if (!filePath.startsWith(WEB_DIR)) {
    res.writeHead(403);
    res.end('Forbidden');
    return;
  }
  let target = filePath;
  if (!fs.existsSync(target) || fs.statSync(target).isDirectory()) {
    target = path.join(WEB_DIR, 'index.html');
  }
  const ext = path.extname(target).toLowerCase();
  res.writeHead(200, {
    'Content-Type': MIME[ext] || 'application/octet-stream',
    'Cache-Control': ext === '.html' ? 'no-cache' : 'public, max-age=3600',
  });
  fs.createReadStream(target).pipe(res);
});

function listenOn(port) {
  server.once('error', (err) => {
    if (err && err.code === 'EADDRINUSE' && port < BASE_PORT + 20) {
      listenOn(port + 1);
    } else {
      console.error(err);
      process.exit(1);
    }
  });
  server.listen(port, HOST, () => {
    const query = WITH_API ? \`/?server=ws://\${HOST}:\${API_PORT}\` : '/';
    const url = \`http://\${HOST}:\${port}\${query}\`;
    console.log('');
    console.log('======================================================');
    console.log('  Robo Cloud Studio (VerticalBot Studio) is running!');
    console.log(\`  Open in browser: \${url}\`);
    if (WITH_API) {
      console.log(\`  Python API server: ws://\${HOST}:\${API_PORT} (TCP \${API_PORT + 1})\`);
    }
    console.log('  Press Ctrl+C to stop.');
    console.log('======================================================');
    console.log('');
    openBrowser(url);
  });
}

process.on('SIGINT', () => {
  if (apiChild) apiChild.kill();
  server.close(() => process.exit(0));
});
process.on('SIGTERM', () => {
  if (apiChild) apiChild.kill();
  server.close(() => process.exit(0));
});

listenOn(BASE_PORT);
`;
fs.writeFileSync(path.join(OUT_DIR, 'launch.mjs'), launchMjs);

// 5. Windows .bat launchers
const startBat = `@echo off
chcp 65001 >nul
cd /d "%~dp0"
where node >nul 2>&1
if %errorlevel%==0 (
  node launch.mjs
  goto :end
)
where py >nul 2>&1
if %errorlevel%==0 (
  echo Node.js not found - starting static server via Python...
  start "" http://127.0.0.1:5173/
  py -3 -m http.server 5173 --bind 127.0.0.1 --directory web
  goto :end
)
where python >nul 2>&1
if %errorlevel%==0 (
  echo Node.js not found - starting static server via Python...
  start "" http://127.0.0.1:5173/
  python -m http.server 5173 --bind 127.0.0.1 --directory web
  goto :end
)
echo [ERROR] Neither Node.js nor Python was found in PATH.
echo Please install Node.js 20+ (https://nodejs.org) or Python 3 and run Start-Studio.bat again.
pause
:end
`;
fs.writeFileSync(path.join(OUT_DIR, 'Start-Studio.bat'), startBat.replace(/\n/g, '\r\n'));

const startApiBat = `@echo off
chcp 65001 >nul
cd /d "%~dp0"
where node >nul 2>&1
if %errorlevel% neq 0 (
  echo [ERROR] Node.js 20+ is required for the Python API server.
  echo Install Node.js from https://nodejs.org or use Start-Studio.bat for browser-only mode.
  pause
  exit /b 1
)
node launch.mjs --api
`;
fs.writeFileSync(path.join(OUT_DIR, 'Start-With-Python-API.bat'), startApiBat.replace(/\n/g, '\r\n'));

// 6. macOS / Linux .sh launchers
const startSh = `#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
if command -v node >/dev/null 2>&1; then
  exec node launch.mjs
elif command -v python3 >/dev/null 2>&1; then
  echo "Opening http://127.0.0.1:5173/ (Ctrl+C to stop)"
  (sleep 1 && (open "http://127.0.0.1:5173/" 2>/dev/null || xdg-open "http://127.0.0.1:5173/" 2>/dev/null || true)) &
  exec python3 -m http.server 5173 --bind 127.0.0.1 --directory web
else
  echo "Please install Node.js 20+ or Python 3."
  exit 1
fi
`;
fs.writeFileSync(path.join(OUT_DIR, 'start-studio.sh'), startSh, { mode: 0o755 });

const startApiSh = `#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
if ! command -v node >/dev/null 2>&1; then
  echo "Node.js 20+ is required for the Python API server."
  exit 1
fi
exec node launch.mjs --api
`;
fs.writeFileSync(path.join(OUT_DIR, 'start-with-api.sh'), startApiSh, { mode: 0o755 });

// 7. Student README (Russian)
const readmeStudent = `# Robo Cloud Studio — пакет для студентов

Среда моделирования и офлайн-программирования промышленных, мобильных и сельскохозяйственных роботов, работающая прямо в браузере (установка зависимостей не требуется).

## Требования
- Современный браузер (Chrome / Edge / Firefox).
- **Node.js 20+** (рекомендуется, нужен также для Python API сервера) **или Python 3** (достаточно для запуска браузерной версии).

## Быстрый запуск

### Windows
1. Распакуйте архив в любую папку (желательно без слишком длинного пути).
2. Запустите двойным кликом:
   - **\`Start-Studio.bat\`** — обычный запуск среды в браузере (\`http://127.0.0.1:5173/\`).
   - **\`Start-With-Python-API.bat\`** — запуск среды вместе с локальным сервером RoboDK-совместимого Python API (\`ws://127.0.0.1:20500\`).
3. Не закрывайте окно консоли, пока работаете в среде. Для остановки закройте окно или нажмите \`Ctrl+C\`.

### macOS / Linux
\`\`\`bash
chmod +x start-studio.sh start-with-api.sh
./start-studio.sh           # браузерная версия
./start-with-api.sh         # с Python API сервером
\`\`\`

## Поддерживаемые форматы проектов
Перетащите файлы (или папку проекта) прямо в 3D-окно или откройте через **File › Open…**:
- **RoboDK**: \`.rdk\`, \`.robot\`, \`.tool\`, \`.sld\`
- **Visual Components / KUKA.Sim Pro**: \`.vcmx\`, \`.vcm\`, \`.3ds\`
- **Webots**: \`.wbt\`, \`.proto\` (можно перетащить папку лабораторной работы целиком)
- **ROS / CAD**: \`.urdf\`, \`.xacro\`, \`.stl\`, \`.obj\`, \`.dae\`, \`.glb\`, \`.gltf\`, \`.step\`, \`.stp\`
- **Программы роботов и ЧПУ**: KRL (\`.src\`), RAPID (\`.mod\`), Fanuc (\`.ls\`), URScript (\`.script\`), G-code (\`.nc\`, \`.gcode\`)

Переключение языка интерфейса: **View › Language** (English / Русский).

## Запуск внешних Python-скриптов (RoboDK API)
1. Запустите среду через **\`Start-With-Python-API.bat\`** (или \`./start-with-api.sh\`).
2. В новом терминале в папке пакета выполните:

**Windows (PowerShell):**
\`\`\`powershell
$env:PYTHONPATH = "$PWD\\python"
python python\\examples\\hello_studio.py
\`\`\`

**macOS / Linux:**
\`\`\`bash
PYTHONPATH="$PWD/python" python3 python/examples/hello_studio.py
\`\`\`

Встроенные Python-скрипты станций RoboDK также запускаются напрямую в браузере через Pyodide (при первом запуске потребуется доступ в интернет для загрузки Pyodide).
`;
fs.writeFileSync(path.join(OUT_DIR, 'README_STUDENT.md'), readmeStudent);

// 8. Create ZIP archive
fs.rmSync(ZIP_PATH, { force: true });
console.log(`Creating archive ${ZIP_PATH} ...`);
if (process.platform === 'win32') {
  execFileSync(
    'powershell',
    [
      '-NoProfile',
      '-Command',
      `Compress-Archive -Path '${OUT_DIR.replace(/'/g, "''")}' -DestinationPath '${ZIP_PATH.replace(/'/g, "''")}' -CompressionLevel Optimal`,
    ],
    { stdio: 'inherit' },
  );
} else {
  execFileSync('zip', ['-r', '-q', ZIP_PATH, PKG_NAME], { cwd: RELEASE_DIR, stdio: 'inherit' });
}

const stat = fs.statSync(ZIP_PATH);
const mb = (stat.size / (1024 * 1024)).toFixed(2);
console.log(`Done! Student package ready:`);
console.log(`  Folder:  ${OUT_DIR}`);
console.log(`  Archive: ${ZIP_PATH} (${mb} MB)`);
