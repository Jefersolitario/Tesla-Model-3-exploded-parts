// Opens every group at phone size and counts how many screen pixels each of its parts really shows.
import { open } from './browser.mjs';

const width = 390, height = 780;
const { page, errors, close } = await open({ width, height, setup: 'window.HOLD = true; window.KEEP = true; window.SM = 256;' });
const groups = await page.evaluate(
  ({ width, height }) => {
    const v = window.viewer, a = v.a, out = [];
    a.n.forEach((node, i) => {
      if (!a.isGroup(i) || (i && /_r$|_fr|_rr|_r_|^duf/.test(node.id))) return; // the right side mirrors the left, the front motor the rear one
      v.go(i);
      if (!i) v.goalOpen[0] = 1;
      v.snap();
      v.run(0.016, 0.016);
      v.run(0.016, 0.016);
      const pixels = new Map();
      for (const leaf of v.e.seen(width, height)) if (leaf >= 0) pixels.set(leaf, (pixels.get(leaf) || 0) + 1);
      out.push([node.id, a.kids[i].map((k) => [a.n[k].id, a.under[k].reduce((s, l) => s + (pixels.get(l) || 0), 0)])]);
    });
    return out;
  },
  { width, height },
);
let total = 0, hidden = 0;
for (const [group, parts] of groups) {
  const few = parts.filter((p) => p[1] < 25);
  total += parts.length;
  hidden += few.length;
  if (few.length) console.log(group.padEnd(14), few.map((p) => `${p[0]} (${p[1]} px)`).join(', '));
}
console.log(`${groups.length} groups, ${total} parts, ${hidden} show fewer than 25 pixels`);
errors.forEach((e) => console.log('page error:', e));
await close();
process.exit(errors.length ? 1 : 0);
