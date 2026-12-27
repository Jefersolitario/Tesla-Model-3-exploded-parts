// Serves web/ on a free port and opens it in a headless Chrome, at phone size.
// three.js comes from node_modules, so the checks also run offline. Web fonts are left out.
import fs from 'node:fs';
import http from 'node:http';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright';

const HERE = path.dirname(fileURLToPath(import.meta.url));
export const WEB = path.join(HERE, '..', 'web');
const TYPES = { '.html': 'text/html', '.js': 'text/javascript', '.json': 'application/json', '.txt': 'text/plain' };

function serve() {
  const server = http.createServer((req, res) => {
    const name = decodeURIComponent(req.url.split('?')[0]);
    const file = path.join(WEB, name === '/' ? 'index.html' : name);
    fs.readFile(file.startsWith(WEB + path.sep) ? file : WEB, (err, data) => {
      res.writeHead(err ? 404 : 200, { 'content-type': TYPES[path.extname(file)] || 'application/octet-stream' });
      res.end(err ? '' : data);
    });
  });
  return new Promise((ok) => server.listen(0, '127.0.0.1', () => ok(server)));
}

// setup: script to run before the page's own, for example to stop its draw loop
export async function open({ width = 390, height = 760, dpr = 1, setup = '' } = {}) {
  const server = await serve();
  const args = ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'];
  if (process.getuid?.() === 0) args.push('--no-sandbox'); // Chrome refuses to start as root without it
  const browser = await chromium.launch({ executablePath: process.env.CHROME || undefined, args });
  const context = await browser.newContext({ viewport: { width, height }, deviceScaleFactor: dpr, hasTouch: true, isMobile: true, colorScheme: 'light' });
  const page = await context.newPage();
  const errors = [];
  page.on('pageerror', (e) => errors.push(String(e.stack || e)));
  page.on('console', (m) => m.type() === 'error' && !/ERR_|Failed to load/.test(m.text()) && errors.push(m.text()));
  await context.route('https://cdn.jsdelivr.net/npm/**', (route) => {
    const file = path.join(HERE, 'node_modules', new URL(route.request().url()).pathname.replace('/npm/', '').replace(/@[\d.]+/, ''));
    return fs.existsSync(file)
      ? route.fulfill({ body: fs.readFileSync(file), contentType: 'text/javascript', headers: { 'access-control-allow-origin': '*' } })
      : route.continue();
  });
  await context.route(/^https:\/\/fonts\.(googleapis|gstatic)\.com\//, (route) => route.abort());
  if (setup) await page.addInitScript(setup);
  await page.goto(`http://127.0.0.1:${server.address().port}/`);
  await page.waitForFunction('window.viewer', null, { timeout: 240000 });
  return { page, context, errors, close: async () => (await browser.close(), server.close()) };
}
