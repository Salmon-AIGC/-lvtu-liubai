// Writes _site/api/timetable/<date>.json, the files the app reads for 當日班表更新.
// 1. Every complete service day already verified inside data.js is written out as-is.
// 2. Today and tomorrow (Asia/Taipei) are asked first of 台灣高鐵官網 itself, station pair by
//    station pair (tools/thsrc-boards.mjs), the way v1.x built its day. A day that can't be
//    rebuilt from the official site is fetched from 交通部運輸資料流通服務平臺 (TDX)
//    THSR DailyTimetable. With repository secrets TDX_CLIENT_ID and TDX_CLIENT_SECRET the
//    request carries a token; without them it is tried once as an anonymous request.
//    Any failure leaves that day out, and the app falls back to its built-in timetable.
// The converter and validators are the app's own functions, read from app.js.
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import vm from 'node:vm';
import { fetchThsrcDay } from './thsrc-boards.mjs';

const root = new URL('..', import.meta.url).pathname;
const dir = join(root, '_site', 'api', 'timetable');
mkdirSync(dir, { recursive: true });

const appSrc = readFileSync(join(root, 'app.js'), 'utf8');
const start = appSrc.indexOf('"use strict";'), end = appSrc.indexOf('// app\nconst $=');
if (start < 0 || end < 0) throw new Error('cannot locate the app core in app.js');
const core = vm.runInNewContext(`(()=>{${appSrc.slice(start, end)}\nreturn {importTDX,validateServiceDay,normalizeTrainNo};})()`, { URL, URLSearchParams, AbortController, setTimeout, clearTimeout, performance, TextEncoder, crypto: globalThis.crypto });

const ctx = { window: {} };
vm.runInNewContext(readFileSync(join(root, 'data.js'), 'utf8'), ctx);
const T = ctx.window.APP_DATA.timetable;

let written = 0;
function save(date, snapshot) {
  core.validateServiceDay(snapshot, date);
  writeFileSync(join(dir, date + '.json'), JSON.stringify(snapshot));
  written++;
}

// 1. Built-in complete days.
for (const date of T.completeDailyDates || []) {
  const trains = T.trains.filter(t => t.serviceDate === date);
  if (!trains.length) continue;
  try {
    save(date, { schemaVersion: 1, scheduleVersion: T.scheduleVersion + '/' + date, sourceName: T.sourceName,
      sourceURL: T.sourceURL, sourceUpdatedAt: T.sourceUpdatedAt, verifiedAt: T.verifiedAt,
      validFrom: date, validUntil: date, verifiedThrough: date, completeDailyDates: [date],
      coverage: 'complete_service_day', trains });
  } catch (e) { console.log(`built-in ${date}: skipped (${e.message})`); }
}

// 2. TDX for today and tomorrow.
const taipei = d => new Intl.DateTimeFormat('en-CA', { timeZone: 'Asia/Taipei' }).format(d);
const now = new Date();
const dates = [taipei(now), taipei(new Date(now.getTime() + 86400000))];
const id = process.env.TDX_CLIENT_ID, secret = process.env.TDX_CLIENT_SECRET;
let auth = {};
if (id && secret) {
  try {
    const r = await fetch('https://tdx.transportdata.tw/auth/realms/TDXConnect/protocol/openid-connect/token', {
      method: 'POST', headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
      body: new URLSearchParams({ grant_type: 'client_credentials', client_id: id, client_secret: secret }),
      signal: AbortSignal.timeout(20000) });
    if (!r.ok) throw new Error('HTTP ' + r.status);
    auth = { Authorization: 'Bearer ' + (await r.json()).access_token };
    console.log('TDX: signed in with repository secrets');
  } catch (e) { console.log('TDX: sign-in failed (' + e.message + '); trying without a token'); }
} else {
  console.log(`TDX: secrets seen by this build: TDX_CLIENT_ID ${id ? 'yes' : 'no'}, TDX_CLIENT_SECRET ${secret ? 'yes' : 'no'}; trying without a token`);
  if (process.env.TDX_KEYS_IN_VARIABLES === 'yes') console.log('TDX: keys were found under Actions Variables; they must be Secrets to be used');
}

const done = new Set();
// The official site's CDN refused this search from GitHub's servers (HTTP 405, Dec 2026),
// so it runs only when the repository variable THSRC_OFFICIAL is set to 1.
for (const date of process.env.THSRC_OFFICIAL === '1' ? dates : []) {
  try {
    const snap = await fetchThsrcDay(date, { normalizeTrainNo: core.normalizeTrainNo });
    save(date, JSON.parse(JSON.stringify(snap)));
    done.add(date);
    console.log(`THSRC ${date}: ${snap.trains.length} trains written`);
  } catch (e) { console.log(`THSRC ${date}: not used (${e.message}); trying TDX`); }
}

for (const date of dates.filter(d => !done.has(d))) {
  try {
    const url = `https://tdx.transportdata.tw/api/basic/v2/Rail/THSR/DailyTimetable/TrainDate/${date}?%24format=JSON`;
    const r = await fetch(url, { headers: { Accept: 'application/json', ...auth }, signal: AbortSignal.timeout(30000) });
    if (!r.ok) throw new Error('HTTP ' + r.status);
    const raw = await r.json();
    const list = Array.isArray(raw) ? raw : raw.TrainTimetables || raw.DailyTrainTimetables || [];
    if (!list.length) throw new Error('no trains for this date');
    const updated = list.map(x => x.UpdateTime).filter(Boolean).sort().at(-1) || now.toISOString();
    const snapshot = core.importTDX(list, {
      scheduleVersion: 'TDX-' + date + '-' + updated, sourceName: '交通部運輸資料流通服務平臺（TDX）',
      sourceURL: 'https://tdx.transportdata.tw/', sourceUpdatedAt: updated.slice(0, 10), verifiedAt: now.toISOString(),
      validFrom: date, validUntil: date, verifiedThrough: date, completeDailyDates: [date], coverage: 'complete_service_day' });
    save(date, JSON.parse(JSON.stringify(snapshot)));
    console.log(`TDX ${date}: ${snapshot.trains.length} trains`);
  } catch (e) { console.log(`TDX ${date}: not updated (${e.message})`); }
}
console.log(`wrote ${written} day timetable files`);
