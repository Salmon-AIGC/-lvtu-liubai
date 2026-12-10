// Builds the GitHub Pages site into _site/.
// - copies the app, sets data.js buildId from the content of the shell files,
// - writes sw.js with a SHA-256 for every shell file and scenery photo,
// - keeps any day timetables that tools/fetch-timetable.mjs already wrote to _site/api/timetable/.
import { createHash } from 'node:crypto';
import { cpSync, existsSync, mkdirSync, readFileSync, writeFileSync, readdirSync, statSync } from 'node:fs';
import { join, dirname } from 'node:path';
import vm from 'node:vm';

const root = new URL('..', import.meta.url).pathname;
const out = join(root, '_site');
const sha = b => createHash('sha256').update(b).digest('hex');

const SITE = ['index.html', 'app.js', 'data.js', 'style.css', 'manifest.webmanifest', 'health.txt', 'assets'];
mkdirSync(out, { recursive: true });
for (const f of SITE) cpSync(join(root, f), join(out, f), { recursive: true });
writeFileSync(join(out, '.nojekyll'), '');

const loadData = src => { const ctx = { window: {} }; vm.runInNewContext(src, ctx); return ctx.window.APP_DATA; };
let dataSrc = readFileSync(join(out, 'data.js'), 'utf8');
const data = loadData(dataSrc);
const idPattern = /"buildId":"[0-9a-f]+"/;
if (!idPattern.test(dataSrc)) throw new Error('data.js has no buildId');

// buildId = hash of every shell file, with data.js's own buildId blanked out.
const placeholder = dataSrc.replace(idPattern, '"buildId":""');
const h = createHash('sha256');
for (const f of data.shellFiles) h.update(f).update(f === './data.js' ? placeholder : readFileSync(join(out, f)));
const buildId = h.digest('hex').slice(0, 16);
dataSrc = dataSrc.replace(idPattern, `"buildId":"${buildId}"`);
writeFileSync(join(out, 'data.js'), dataSrc);

const shell = {};
for (const f of data.shellFiles) shell[f] = sha(readFileSync(join(out, f)));
const photos = {};
for (const p of data.photos) {
  const rel = '.' + p.src;
  photos[rel] = sha(readFileSync(join(out, rel)));
}
const tpl = readFileSync(join(root, 'tools', 'sw.template.js'), 'utf8');
const sw = tpl.replace('__BUILD__', JSON.stringify(buildId))
  .replace('__SHELL__', JSON.stringify(shell))
  .replace('__PHOTOS__', JSON.stringify(photos));
writeFileSync(join(out, 'sw.js'), sw);

const days = existsSync(join(out, 'api/timetable')) ? readdirSync(join(out, 'api/timetable')).filter(f => f.endsWith('.json')) : [];
console.log(`build ${buildId}: ${Object.keys(shell).length} shell files, ${Object.keys(photos).length} photos, ${days.length} day timetables`);
