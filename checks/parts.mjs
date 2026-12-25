// Counts the parts and finds parts without a text, texts without a part, and texts too long for a phone. Needs no browser.
import fs from 'node:fs';
import { INFO, JUMP } from '../web/parts.js';

const { nodes } = JSON.parse(fs.readFileSync(new URL('../web/car.json', import.meta.url)));
const kids = nodes.map(() => []);
nodes.forEach((n, i) => n.p >= 0 && kids[n.p].push(i));
const depth = (i) => (nodes[i].p < 0 ? 0 : 1 + depth(nodes[i].p));
const single = nodes.filter((n, i) => !kids[i].length);
const used = new Set(nodes.map((n) => n.d));

console.log(`${single.length} parts, ${nodes.length - single.length - 1} groups, ${Math.max(...nodes.map((n, i) => depth(i)))} levels below the car`);
const problems = {
  'no text': nodes.filter((n) => !INFO[n.d]).map((n) => n.id),
  'text never used': Object.keys(INFO).filter((k) => !used.has(k)),
  'shortcut to a missing part': JUMP.map((j) => j[0]).filter((id) => !nodes.some((n) => n.id === id)),
  'text over 175 characters': Object.keys(INFO).filter((k) => String(INFO[k]).length > 175),
};
for (const [what, list] of Object.entries(problems)) console.log(`${what}: ${list.length ? list.join(' ') : 'none'}`);
process.exit(Object.values(problems).some((l) => l.length) ? 1 : 0);
