// 台灣高鐵官網「時刻表查詢」逐站到發（v1.x 的當日班表原理）。
// For one service day, every pair of the twelve stations is queried once as a round trip
// (66 requests): the outward list gives southbound trains from the northern station to the
// southern one, the return list the northbound trains back. A train's departure time at
// every stop comes from the pairs that start there, its arrival time from the pairs that end
// there, so the union rebuilds each train's full stop list for that exact day. A day built
// this way never goes stale: the next scheduled run simply asks again.
// Requests go one at a time with a pause between them, twice a day from GitHub Actions.
const BASE = 'https://www.thsrc.com.tw';
const IDS = ['Nangang','Taipei','Banqiao','Taoyuan','Hsinchu','Miaoli','Taichung','Changhua','Yunlin','Chiayi','Tainan','Zuoying'];
const ZH = ['南港','台北','板橋','桃園','新竹','苗栗','台中','彰化','雲林','嘉義','台南','左營'];
const sleep = ms => new Promise(r => setTimeout(r, ms));
const UA = 'Mozilla/5.0 (compatible; lvtu-liubai-timetable/2.1; twice-daily schedule check)';

function cookieJar() {
  const jar = new Map();
  return {
    take(res) { for (const c of res.headers.getSetCookie?.() || []) { const [kv] = c.split(';'); const i = kv.indexOf('='); if (i > 0) jar.set(kv.slice(0, i).trim(), kv.slice(i + 1).trim()); } },
    header() { return [...jar].map(([k, v]) => k + '=' + v).join('; '); },
  };
}

// The site's own station codes, read from its timetable page (option values, labels in Chinese).
async function stationCodes(jar, log) {
  for (const path of ['/ToTimeTable', '/']) {
    try { return await stationCodesAt(path, jar, log); } catch (e) { log(`THSRC: ${path} ${e.message}`); }
  }
  throw new Error('station codes not found');
}
async function stationCodesAt(path, jar, log) {
  const res = await fetch(BASE + path, { headers: { 'User-Agent': UA, 'Accept-Language': 'zh-TW' }, signal: AbortSignal.timeout(30000) });
  jar.take(res);
  const html = await res.text();
  const codes = {};
  for (const m of html.matchAll(/<option[^>]*value="([^"]+)"[^>]*>\s*([^<]{2,6}?)\s*<\/option>/g)) {
    const at = ZH.indexOf(m[2].replace('臺', '台').trim());
    if (at >= 0 && !codes[IDS[at]]) codes[IDS[at]] = m[1];
  }
  log(`THSRC: ${path} HTTP ${res.status}, ${Object.keys(codes).length} station codes`);
  if (Object.keys(codes).length !== 12) throw new Error('station codes not found on the timetable page');
  return codes;
}

function items(table) {
  const t = table?.TrainItem || table?.TrainItems || table?.Items || [];
  return Array.isArray(t) ? t : [];
}
const hm = v => { const m = /^(\d{1,2}):(\d{2})/.exec(String(v || '').trim()); return m ? m[1].padStart(2, '0') + ':' + m[2] : null; };

async function pairQuery(codes, jar, date, a, b, type = 'R') {
  const slash = date.replaceAll('-', '/');
  const body = { SearchType: type, Lang: 'TW', StartStation: codes[a], EndStation: codes[b],
    OutWardSearchDate: slash, OutWardSearchTime: '06:00', ReturnSearchDate: slash, ReturnSearchTime: '06:00', DiscountType: '' };
  for (let attempt = 0; attempt < 3; attempt++) {
    const res = await fetch(BASE + '/TimeTable/Search', { method: 'POST', signal: AbortSignal.timeout(30000),
      headers: { 'User-Agent': UA, 'Content-Type': 'application/x-www-form-urlencoded; charset=UTF-8', 'X-Requested-With': 'XMLHttpRequest', Accept: 'application/json, text/javascript, */*; q=0.01',
        Origin: BASE, Referer: BASE + '/ArticleContent/a3b630bb-1066-4352-a1ef-58c7b4e8ef7c', Cookie: jar.header(), 'Accept-Language': 'zh-TW' },
      body: new URLSearchParams(body).toString() });
    jar.take(res);
    const text = await res.text();
    if (res.ok) {
      let j; try { j = JSON.parse(text); } catch { throw new Error(`${a}-${b}: not JSON (${text.slice(0, 120).replace(/\s+/g, ' ')})`); }
      const data = j.data || j.Data || j;
      return { south: items(data.DepartureTable), north: items(data.DestinationTable || data.ReturnTable), keys: Object.keys(data || {}),
        hasReturn: !!(data.DestinationTable || data.ReturnTable) };
    }
    if (res.status < 500 && res.status !== 429) {
      const title = /<title>([^<]*)/i.exec(text)?.[1]?.trim(), h = /<h[12][^>]*>([^<]*)/i.exec(text)?.[1]?.trim();
      throw new Error(`${a}-${b}: HTTP ${res.status} server=${res.headers.get('server')} title=${title} heading=${h} allow=${res.headers.get('allow')} sent=${new URLSearchParams(body)} cookies=${jar.header().split(';').map(c => c.split('=')[0].trim()).join(',')}`);
    }
    await sleep(5000 * (attempt + 1));
  }
  throw new Error(`${a}-${b}: server busy`);
}

export async function fetchThsrcDay(date, { log = console.log, pause = 1200, normalizeTrainNo } = {}) {
  const jar = cookieJar();
  const codes = await stationCodes(jar, log);
  const pageRes = await fetch(BASE + '/ArticleContent/a3b630bb-1066-4352-a1ef-58c7b4e8ef7c', { headers: { 'User-Agent': UA, Cookie: jar.header() }, signal: AbortSignal.timeout(30000) });
  jar.take(pageRes); const pageHtml = await pageRes.text();
  const sel = id => (new RegExp(`id="${id}"[\\s\\S]{0,1500}?</select>`).exec(pageHtml)?.[0] || '').match(/value="[^"]*"/g)?.slice(0, 6).join(' ');
  log(`THSRC page: outWardTime ${sel('outWardTime')} | Departdate03 ${/id="Departdate03"[^>]*>/.exec(pageHtml)?.[0]}`);
  const trains = new Map();  // key dir|no -> {dir, no, dep:{}, arr:{}}
  const note = (dir, item, from, to) => {
    const no = normalizeTrainNo(item.TrainNumber ?? item.TrainNo);
    const dep = hm(item.DepartureTime), arr = hm(item.DestinationTime ?? item.ArrivalTime);
    if (!dep || !arr) return;
    const key = dir + '|' + no;
    const t = trains.get(key) || { dir, no, dep: {}, arr: {} };
    t.dep[from] = dep; t.arr[to] = arr; trains.set(key, t);
  };
  let n = 0, firstKeys = null;
  for (let i = 0; i < 12; i++) for (let j = i + 1; j < 12; j++) {
    const r = await pairQuery(codes, jar, date, IDS[i], IDS[j]);
    if (!firstKeys) { firstKeys = r.keys; log(`THSRC: first pair ${r.south.length}+${r.north.length} trains, item fields ${Object.keys(r.south[0] || {}).join(',')}`); }
    for (const it of r.south) note('S', it, IDS[i], IDS[j]);
    for (const it of r.north) note('N', it, IDS[j], IDS[i]);
    n++;
    await sleep(pause);
    if (!r.hasReturn) {  // the site answered one way only: ask the northbound pair separately
      const back = await pairQuery(codes, jar, date, IDS[j], IDS[i], 'S');
      for (const it of back.south) note('N', it, IDS[j], IDS[i]);
      n++;
      await sleep(pause);
    }
  }
  log(`THSRC ${date}: ${n} station-pair queries, response fields ${firstKeys?.join(',')}, ${trains.size} trains seen`);
  const weekday = ((new Date(date + 'T12:00:00+08:00').getUTCDay() + 6) % 7) + 1;
  const out = [];
  let incomplete = 0;
  for (const t of trains.values()) {
    const order = t.dir === 'S' ? IDS : [...IDS].reverse();
    const at = order.filter(s => t.dep[s] || t.arr[s]);
    if (at.length < 2) { incomplete++; continue; }
    const stops = []; let prev = -1, day = 0, ok = true;
    const sec = v => { const [h, m] = v.split(':').map(Number); return h * 3600 + m * 60; };
    at.forEach((s, k) => {
      const row = { stationId: s };
      const first = k === 0, last = k === at.length - 1;
      for (const kind of ['arrival', 'departure']) {
        if ((kind === 'arrival' && first) || (kind === 'departure' && last)) continue;
        const v = kind === 'arrival' ? t.arr[s] : t.dep[s];
        if (!v) { ok = false; continue; }
        let x = sec(v) + day * 86400; if (x < prev) { day++; x += 86400; }
        prev = x; row[kind] = v; if (day) row[kind + 'DayOffset'] = day;
      }
      stops.push(row);
    });
    if (!ok) { incomplete++; continue; }
    out.push({ trainNo: t.no, direction: t.dir === 'S' ? 'southbound' : 'northbound', serviceDate: date, daysOfWeek: [weekday], sourceKind: 'thsrc_daily', stops });
  }
  if (incomplete) log(`THSRC ${date}: ${incomplete} trains left out with gaps in their stop times`);
  if (out.length < 100) throw new Error(`only ${out.length} trains rebuilt, the answers look cut short`);
  if (incomplete > out.length * 0.05) throw new Error(`${incomplete} of ${trains.size} trains incomplete`);
  out.sort((a, b) => Number(a.trainNo) - Number(b.trainNo));
  const at = new Date().toISOString();
  return { schemaVersion: 1, scheduleVersion: 'THSRC-' + date + '-' + at, sourceName: '台灣高鐵官網（十二站逐站到發查詢）',
    sourceURL: BASE + '/ToTimeTable', sourceUpdatedAt: at.slice(0, 10), verifiedAt: at,
    validFrom: date, validUntil: date, verifiedThrough: date, completeDailyDates: [date], coverage: 'complete_service_day', trains: out };
}

// Diagnostic for when the search call is refused: list where the official timetable page sends
// its search (script files and lines that mention the timetable search), for the build log.
export async function describeSearchPage(log = console.log) {
  try {
    const page = BASE + '/ArticleContent/a3b630bb-1066-4352-a1ef-58c7b4e8ef7c';
    const html = await (await fetch(page, { headers: { 'User-Agent': UA }, signal: AbortSignal.timeout(30000) })).text();
    for (const m of html.matchAll(/<form[^>]*>/g)) log('THSRC page form: ' + m[0].slice(0, 200));
    const at = html.indexOf("url: '/TimeTable/Search'"); if (at >= 0) log('THSRC search call: ' + html.slice(at, at + 1400).replace(/\s+/g, ' '));
    const srcs = [...html.matchAll(/<script[^>]+src="([^"]+)"/g)].map(m => new URL(m[1], page).href).filter(u => u.startsWith(BASE));
    log('THSRC page scripts: ' + srcs.join(' '));
    for (const u of srcs) {
      const js = await (await fetch(u, { headers: { 'User-Agent': UA }, signal: AbortSignal.timeout(30000) })).text();
      for (const m of js.matchAll(/.{0,160}(TimeTable|Timetable)\/.{0,200}/g)) log(`THSRC script ${u.split('/').pop().slice(0, 40)}: ${m[0].replace(/\s+/g, ' ')}`);
    }
  } catch (e) { log('THSRC page description failed: ' + e.message); }
}
