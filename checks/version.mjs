// Every file the page loads must carry the same version number, or a visitor can end up with old and new files mixed.
import fs from 'node:fs';
import { WEB } from './browser.mjs';

const page = fs.readFileSync(`${WEB}/index.html`, 'utf8');
const versions = new Set([...page.matchAll(/\?v=(\d+)/g)].map((m) => m[1]));
const listed = new Set([...page.matchAll(/"\.\/(\w+\.js)":/g)].map((m) => m[1]));
const missing = fs.readdirSync(WEB).filter((f) => f.endsWith('.js') && f !== 'app.js' && !listed.has(f));
console.log(`version ${[...versions].join(' and ')}; modules without one: ${missing.join(' ') || 'none'}`);
process.exit(versions.size !== 1 || missing.length ? 1 : 0);
