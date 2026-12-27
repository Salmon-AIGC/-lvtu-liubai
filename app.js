(()=>{
"use strict";
// platform/env
// v2.0: the same build runs on the self-hosted server and inside a Claude artifact (sandboxed iframe).
// The environment is detected once at start-up; every capability is also feature-tested where it is used.
function detectEnvironment(g=globalThis){
 let framed=false;try{framed=g.self!==g.top;}catch{framed=true;}
 let forced=null;try{forced=new URLSearchParams(g.location?.search||'').get('env');}catch{}
 const artifact=forced==='artifact'||(forced!=='self'&&(framed||/(^|\.)claude(usercontent)?\.(ai|com)$/i.test(g.location?.hostname||'')));
 const secure=!!g.isSecureContext;
 return {
  kind:artifact?'artifact':'self',
  label:artifact?'Claude 成品':'自架網站',
  // Inside the artifact sandbox these are unavailable by design (no other hosts, no SW, no sensors).
  // v2.1: a static host (GitHub Pages) has no WebSocket server. The round trip is then measured
  // over HTTP against this site's own health.txt, which is the native probe here, not a fallback.
  // A page served next to a WebSocket echo endpoint can name it in <meta name="network-probe-ws">.
  wsUrl:(()=>{try{const u=g.document?.querySelector('meta[name="network-probe-ws"]')?.content||'';return /^wss:\/\//.test(u)?u:'';}catch{return '';}})(),
  get websocket(){return !artifact&&!!this.wsUrl;},
  weather:!artifact,
  serviceWorker:!artifact&&secure&&!!g.navigator?.serviceWorker,
  motion:!artifact&&typeof g.DeviceMotionEvent==='function',
  serviceDay:!artifact,
  wakeLock:!!g.navigator?.wakeLock?.request,
 };
}
const ENV_LIMITS=[
 ['weather','沿線天氣','需連到 Open-Meteo（外部網站）'],
 ['motion','乘坐品質感測','沙盒不提供 devicemotion'],
 ['serviceWorker','離線快取','沙盒不允許 service worker'],
 ['serviceDay','當日班表更新','需連到本站伺服器 API'],
];
function environmentLimits(env){return ENV_LIMITS.filter(([k])=>!env[k]).map(([key,name,reason])=>({key,name,reason}));}

// core/kinematics
// Piecewise-quadratic longitudinal speed prediction in SI units. The reference jerks are
// low-frequency estimates from train 805 on 2021-09-01, not instantaneous limits.
// https://www.openstreetmap.org/user/Cheng-Chi%20Feng/traces/3803409
const MODEL_DEFAULTS = Object.freeze({
  maxKmh: 300,
  accelerationDifference: 0.1,
  tractionJerkMps3: 0.061,
  brakingJerkMps3: 0.067,
});

const {accelerationDifference: DELTA, tractionJerkMps3: JA, brakingJerkMps3: JB} = MODEL_DEFAULTS;

function speedLimit(opts) {
  const kmh = opts?.maxKmh ?? MODEL_DEFAULTS.maxKmh;
  if (!Number.isFinite(kmh) || kmh <= 0) throw new RangeError('invalid speed limit');
  return Math.min(MODEL_DEFAULTS.maxKmh, kmh)/3.6;
}

// Two tangent parabolas give a triangular acceleration of height p, so that
// h = 2v/p and |jerk| = p²/v. Both actual peaks must obey their reference jerks.
function fastestPhases(v) {
  const b = Math.min(Math.sqrt(JA*v)-DELTA, Math.sqrt(JB*v));
  return b > 0 ? 2*v*(1/(b+DELTA)+1/b) : Infinity;
}

function minimumTravelTime(distanceMeters, opts = MODEL_DEFAULTS) {
  if (!Number.isFinite(distanceMeters) || distanceMeters < 0) throw new RangeError('invalid distance');
  const cap = speedLimit(opts);
  if (distanceMeters === 0) return 0;
  const leastPeak = DELTA*DELTA/JA;
  if (cap <= leastPeak) return Infinity;
  const distanceAt = v => v*fastestPhases(v)/2;
  if (distanceAt(cap) <= distanceMeters) return distanceMeters/cap + fastestPhases(cap)/2;

  // With JA <= JB and a = b + DELTA, the traction limit binds. Write
  // s = sqrt(JA*v). The shortest zero-cruise distance is
  // s³(2s−DELTA)/(JA²(s−DELTA)); its minimum is at the physical root below.
  const turningAcceleration = DELTA*(5+Math.sqrt(7))/6;
  const valley = Math.min(cap, turningAcceleration*turningAcceleration/JA);
  if (distanceAt(valley) > distanceMeters*(1+1e-13)) return Infinity;
  let low = valley, high = cap;
  for (let i = 0; i < 56; i++) {
    const v = (low+high)/2;
    if (distanceAt(v) > distanceMeters) high = v;
    else low = v;
  }
  return 2*distanceMeters/low;
}

function peaksForSpeed(D, T, v) {
  const margin = T-D/v;
  if (!(margin > 0)) return null;
  // D = v[T − v(1/a+1/b)]. The positive root below avoids subtracting
  // nearly equal numbers when the journey has a long running time.
  const s = v/margin;
  const b = s*(1+2*s/(Math.hypot(DELTA, 2*s)+DELTA));
  const a = b+DELTA;
  const tractionJerkMps3 = a*a/v, brakingJerkMps3 = b*b/v;
  const jerkScale = Math.max(1, tractionJerkMps3/JA, brakingJerkMps3/JB);
  return {a, b, tractionJerkMps3, brakingJerkMps3, jerkScale, jerkRelaxed: jerkScale > 1+1e-10};
}

function solveMotion(distanceMeters, travelSeconds, opts = MODEL_DEFAULTS) {
  const D = distanceMeters, T = travelSeconds, cap = speedLimit(opts);
  if (![D, T].every(Number.isFinite) || D <= 0 || T <= 0) throw new RangeError('invalid physical inputs');
  const minSeconds = minimumTravelTime(D, opts);
  // Nonnegative cruise requires v <= 2D/T. On (D/T, 2D/T], (vT−D)/v²
  // increases with v, so both peak accelerations and both jerks are smallest
  // at the largest permitted speed within this family of quadratic curves.
  const freePeak = 2*D/T;
  let v = Math.min(freePeak, cap);
  let peaks = peaksForSpeed(D, T, v);
  if ((!peaks || peaks.jerkRelaxed) && opts?.allowOverspeed && freePeak > cap) {
    v = freePeak;
    peaks = peaksForSpeed(D, T, v);
  }
  if (!peaks || (peaks.jerkRelaxed && !opts?.relaxJerk && !opts?.allowOverspeed)) {
    return {valid: false, reason: D/T >= cap ? 'SPEED_LIMIT_INFEASIBLE' : 'JERK_TARGET_INFEASIBLE', minSeconds};
  }
  const tAccel = 2*v/peaks.a, tBrake = 2*v/peaks.b;
  return {
    valid: true, kind: 'SCHEDULE_ESTIMATE', D, T, vPeakMps: v, ...peaks,
    tAccel, tBrake, tCruise: v === freePeak ? 0 : Math.max(0, 2*D/v-T),
    rampAccel: tAccel/2, rampBrake: tBrake/2,
    minSeconds, speedLimitExceeded: v > cap+1e-8,
  };
}

// Short-side evaluation is well conditioned at both ends. For u = t/h, the
// speed fractions are 2u² and 1−2(1−u)². Distances are their cubic integrals.
function risingPhase(t, h, peak, firstHalf) {
  const q = Math.max(0, firstHalf ? t : h-t);
  const u = q/h, speed = 2*peak*u*u, distance = q*speed/3;
  const a = 4*peak*u/h, j = 4*peak/(h*h);
  return firstHalf
    ? {x: distance, v: speed, a, j}
    : {x: peak*(t-h/2)+distance, v: peak-speed, a, j: -j};
}

function sampleMotion(profile, timeSeconds) {
  if (!profile.valid) return {valid: false, reason: profile.reason};
  if (profile.table) return Number.isFinite(timeSeconds) ? sampleZoned(profile, timeSeconds) : (()=>{throw new RangeError('invalid sample time');})();
  if (!Number.isFinite(timeSeconds)) throw new RangeError('invalid sample time');
  const {D, T, vPeakMps: v, tAccel, tBrake} = profile, t = timeSeconds;
  let state;
  if (t <= 0 || t >= T) {
    state = {x: t <= 0 ? 0 : D, v: 0, a: 0, j: 0};
  } else if (t < tAccel) {
    state = risingPhase(t, tAccel, v, t < tAccel/2);
  } else if (t < T-tBrake && profile.tCruise > 0) {
    state = {x: v*(t-tAccel/2), v, a: 0, j: 0};
  } else {
    // Reverse the rise in time. Choose the outgoing, right-hand jerk at
    // interior joins; at the exact station timestamp report the stopped state.
    const reverse = risingPhase(T-t, tBrake, v, t >= T-tBrake/2);
    state = {x: D-reverse.x, v: reverse.v, a: -reverse.a, j: reverse.j};
  }
  const positionMeters = Math.max(0, Math.min(D, state.x));
  return {valid: true, positionMeters, estimatedKmh: Math.max(0, state.v*3.6),
    progress: positionMeters/D, accelerationMps2: state.a, jerkMps3: state.j};
}

// core/zoned-kinematics (v2.1)
// Line-speed zones by reference chainage. Nangang–Banqiao runs underground with a
// design operating maximum of 130 km/h; the line surfaces a few km west of Banqiao
// (portal position approximate). Elsewhere the operating maximum is 300 km/h.
// Traction follows a constant-power curve of a loaded 700T set; braking uses a
// comfortable service rate. Slack in the timetable is absorbed by cruising lower,
// so slow timetables never show 300 km/h.
const LINE_ZONES=Object.freeze([{fromKm:-1,toKm:19.6,kmh:130,label:'台北地下段（南港–板橋）'}]);
const TRAIN={startAccel:.55,powerPerMass:21,resistA:.006,resistC:.0000145,serviceBrake:.45,maxCoastSeconds:240};
function zoneCapMps(km){let cap=Infinity;for(const z of LINE_ZONES)if(km>=z.fromKm&&km<=z.toKm)cap=Math.min(cap,z.kmh/3.6);return cap;}
function tractionMps2(v){return Math.max(.02,Math.min(TRAIN.startAccel,TRAIN.powerPerMass/Math.max(v,1))-TRAIN.resistA-TRAIN.resistC*v*v);}
function coastMps2(v){return TRAIN.resistA+TRAIN.resistC*v*v;}
// Accelerate to the cruise speed (never above a zone's cap), hold it, and from
// coastIndex on let the train roll (up to four minutes, then hold) after it has
// reached that speed, then brake.
function zonedPass(fromKm,toKm,cruise,coastIndex=Infinity){
 const D=Math.abs(toKm-fromKm)*1000,n=Math.max(24,Math.ceil(D/100)),dx=D/n,dir=Math.sign(toKm-fromKm)||1;
 const lim=new Float64Array(n+1),v=new Float64Array(n+1);
 for(let i=0;i<=n;i++)lim[i]=Math.min(cruise,zoneCapMps(fromKm+dir*i*dx/1000));
 lim[0]=0;lim[n]=0;v[0]=0;let coasting=false,coastT=0,hold=Infinity;
 for(let i=0;i<n;i++){
  if(!coasting&&hold===Infinity&&i>=coastIndex&&v[i]>=.995*lim[i]&&v[i]>0)coasting=true;
  let next;
  if(coasting){next=Math.sqrt(Math.max(1,v[i]*v[i]-2*coastMps2(v[i])*dx));coastT+=2*dx/(v[i]+next);if(coastT>=TRAIN.maxCoastSeconds){coasting=false;hold=next;}}
  else next=Math.min(hold,Math.sqrt(v[i]*v[i]+2*tractionMps2(v[i])*dx));
  v[i+1]=Math.min(lim[i+1],next);
 }
 for(let i=n;i>0;i--)v[i-1]=Math.min(v[i-1],Math.sqrt(v[i]*v[i]+2*TRAIN.serviceBrake*dx));
 const t=new Float64Array(n+1);for(let i=0;i<n;i++)t[i+1]=t[i]+dx/Math.max(.05,(v[i]+v[i+1])/2);
 return {D,n,dx,v,t,T:t[n]};
}
const zonedCache=new Map();
function solveZonedMotion(fromKm,toKm,travelSeconds,opts=MODEL_DEFAULTS){
 const cap=speedLimit(opts),T=travelSeconds,key=fromKm.toFixed(3)+'|'+toKm.toFixed(3)+'|'+T+'|'+cap.toFixed(3);
 if(zonedCache.has(key))return zonedCache.get(key);
 let result,best=null;
 const fastest=zonedPass(fromKm,toKm,cap);
 if(!(fastest.D>0)||!(T>0))result={valid:false,reason:'INVALID'};
 else if(fastest.T>T*1.0005)result={valid:false,reason:'SPEED_LIMIT_INFEASIBLE',minSeconds:fastest.T};
 else{
  // Drivers use timetable slack by coasting from line speed first, and only
  // cruise lower when even early coasting would arrive ahead of time.
  const maxCoast=zonedPass(fromKm,toKm,cap,0);
  if(maxCoast.T>=T){let lo=0,hi=fastest.n;best=fastest;for(let i=0;i<30&&hi-lo>1;i++){const mid=(lo+hi)>>1,p=zonedPass(fromKm,toKm,cap,mid);if(p.T>T)lo=mid;else{hi=mid;best=p;}}}
  else if(zonedPass(fromKm,toKm,4,0).T>=T){let lo=4,hi=cap;best=maxCoast;for(let i=0;i<34;i++){const mid=(lo+hi)/2,p=zonedPass(fromKm,toKm,mid,0);if(p.T>T)lo=mid;else{hi=mid;best=p;}}}
  if(!best)result={valid:false,reason:'TOO_SLOW',minSeconds:fastest.T};
  else{
   const scale=T/best.T,t=best.t.map(x=>x*scale),v=best.v.map(x=>x/scale),x=Array.from({length:best.n+1},(_,i)=>i*best.dx);
   const a=new Float64Array(best.n+1);for(let i=0;i<best.n;i++)a[i]=(v[i+1]-v[i])/Math.max(1e-6,t[i+1]-t[i]);a[best.n]=a[best.n-1];
   let peak=0,amax=0,bmax=0;for(let i=0;i<=best.n;i++){peak=Math.max(peak,v[i]);amax=Math.max(amax,a[i]);bmax=Math.max(bmax,-a[i]);}
   let tAccel=T,tBrake=0;for(let i=1;i<=best.n;i++)if(a[i]<.02&&v[i]>.6*peak){tAccel=t[i];break;}
   for(let i=best.n-1;i>0;i--)if(a[i]>-.02&&v[i]>.6*peak){tBrake=T-t[i+1];break;}
   const profile={valid:true,kind:'ZONED_ESTIMATE',D:best.D,T,vPeakMps:peak,a:amax,b:bmax,table:{t,x,v,a},tAccel,tBrake,tCruise:Math.max(0,T-tAccel-tBrake),
    tractionJerkMps3:0,brakingJerkMps3:0,jerkRelaxed:false,speedLimitExceeded:false,minSeconds:fastest.T,
    zoneLimited:LINE_ZONES.some(z=>Math.max(z.fromKm,Math.min(fromKm,toKm))<Math.min(z.toKm,Math.max(fromKm,toKm)))};
   let jt=0,jb=0;for(let s=1;s<T-1;s+=1){const j=sampleZoned(profile,s).jerkMps3;if(j>0)jt=Math.max(jt,j);else jb=Math.max(jb,-j);}
   profile.tractionJerkMps3=jt;profile.brakingJerkMps3=jb;result=profile;}
 }
 if(zonedCache.size>4000)zonedCache.clear();zonedCache.set(key,result);return result;
}
function zonedIndex(tab,t){let lo=0,hi=tab.t.length-1;while(hi-lo>1){const m=(lo+hi)>>1;if(tab.t[m]<=t)lo=m;else hi=m;}return lo;}
function zonedAccel(tab,t){const i=zonedIndex(tab,Math.max(0,Math.min(tab.t.at(-1),t)));return tab.a[i];}
function sampleZoned(profile,time){
 const tab=profile.table,T=profile.T;
 if(time<=0||time>=T)return {valid:true,positionMeters:time<=0?0:profile.D,estimatedKmh:0,progress:time<=0?0:1,accelerationMps2:0,jerkMps3:0};
 const i=zonedIndex(tab,time),q=(time-tab.t[i])/Math.max(1e-9,tab.t[i+1]-tab.t[i]);
 const v=tab.v[i]+q*(tab.v[i+1]-tab.v[i]),x=tab.x[i]+(time-tab.t[i])*(tab.v[i]+v)/2;
 const a=tab.a[i],j=(zonedAccel(tab,time+1)-zonedAccel(tab,time-1))/2;
 const pos=Math.max(0,Math.min(profile.D,x));
 return {valid:true,positionMeters:pos,estimatedKmh:Math.max(0,v*3.6),progress:pos/profile.D,accelerationMps2:a,jerkMps3:j};
}
function solveSegment(fromKm,toKm,travelSeconds,opts=MODEL_DEFAULTS){
 const z=solveZonedMotion(fromKm,toKm,travelSeconds,opts);
 if(z.valid)return z;
 return solveMotion(Math.abs(toKm-fromKm)*1000,travelSeconds,opts);
}

function tripDistanceProgress(startChainageKm, endChainageKm, currentChainageKm) {
  if (startChainageKm === endChainageKm) throw new RangeError('zero distance trip');
  return Math.max(0, Math.min(1, (currentChainageKm-startChainageKm)/(endChainageKm-startChainageKm)));
}

// core/time
function taipeiDate(now=Date.now()){ return new Date(now+28800000).toISOString().slice(0,10); }
function epoch(date,time,day=0){
 if(!/^\d{4}-\d{2}-\d{2}$/.test(date)||!/^([01]\d|2[0-3]):[0-5]\d(:[0-5]\d)?$/.test(time)||!Number.isInteger(day)||day<0||day>2) throw Error('日期、時刻或 +日 格式錯誤');
 const base=Date.parse(date+'T00:00:00+08:00');
 if(!Number.isFinite(base)||taipeiDate(base)!==date)throw Error('乘車日期不存在');
 const [h,m,s=0]=time.split(':').map(Number);return base+day*86400000+(h*3600+m*60+s)*1000;
}
const taipeiClock=new Intl.DateTimeFormat('zh-TW',{timeZone:'Asia/Taipei',hour:'2-digit',minute:'2-digit',hourCycle:'h23'});
function hhmm(ms){return taipeiClock.format(ms);}
function hhmmss(ms){return new Date(ms+28800000).toISOString().slice(11,19);}
function duration(ms){const s=Math.max(0,Math.ceil(ms/1000));return [Math.floor(s/3600),Math.floor(s/60)%60,s%60].map(x=>String(x).padStart(2,'0')).join(':');}
// v2.1.3: every departure and arrival taken from a timetable (built-in, official site, TDX, this site's day files or an
// imported file) runs 30 seconds after the published minute. This comes from the author's own long-term observation and
// takes precedence over any published source. The shift is applied where timetable times are used, so stored data stays as published.
const TIMETABLE_SHIFT_SECONDS=30;
function shiftTimetableStop(s){
 const out={...s};
 for(const k of ['arrival','departure'])if(s[k]){const c=clockParts(timeSeconds(s[k])+(s[k+'DayOffset']??0)*86400+TIMETABLE_SHIFT_SECONDS);out[k]=c.time;out[k+'DayOffset']=c.day;}
 return out;
}

// core/itinerary
function compileTrip(raw,stations,corrections=[]){
 if(!raw||typeof raw!=='object'||!raw.serviceDate)throw Error('請填乘車日期');
 if(typeof raw.trainNo!=='string'||!raw.trainNo.trim()||raw.trainNo.length>24)throw Error('請填車次（最長24字）');
 const byId=new Map(stations.map(s=>[s.id,s]));
 const o=byId.get(raw.boardingStationId),d=byId.get(raw.alightingStationId);
 if(!o||!d||o.id===d.id)throw Error('上下車站必須不同');
 const dir=Math.sign(d.orderSouthbound-o.orderSouthbound);
 if(!Array.isArray(raw.stops)||raw.stops.length<2||raw.stops.length>12)throw Error('請填始發與終點時刻');
 if(raw.stops[0].stationId!==o.id||raw.stops.at(-1).stationId!==d.id)throw Error('首末停站與上下車站不一致');
 const dwell=raw.dwellDefault??120;
 if(!Number.isFinite(dwell)||dwell<0||dwell>3600)throw Error('預設候車秒數須為0–3600');
 const opts={...MODEL_DEFAULTS,maxKmh:raw.model?.maxKmh??300};
 if(!Number.isFinite(opts.maxKmh)||opts.maxKmh<30||opts.maxKmh>300)throw Error('速度上限須為 30–300 km/h');
 if(!Array.isArray(corrections)||corrections.length>22)throw Error('校正資料格式錯誤');
 const overrides=new Map();
 for(const c of corrections){
  const key=c?.stationId+'/'+c?.kind;
  if(!raw.stops.some(s=>s.stationId===c?.stationId)||!['arrival','departure'].includes(c?.kind)||!Number.isSafeInteger(c.at)||overrides.has(key))throw Error('校正節點無效或重複');
  overrides.set(key,c.at);
 }
 let last=-1;const seen=new Set();
 const stops=raw.stops.map((s,i)=>{
  const st=byId.get(s.stationId);if(!st||seen.has(s.stationId))throw Error('停站重複或未知');seen.add(s.stationId);
  const pos=(st.orderSouthbound-o.orderSouthbound)*dir;
  if(pos<=last||pos<0||pos>(d.orderSouthbound-o.orderSouthbound)*dir)throw Error(st.labelZhTW+'：停站順序錯誤');last=pos;
  let arr=null,dep=null,estimatedDeparture=s.fieldSource?.departure==='estimated_departure';
  if(i>0){if(!s.arrival)throw Error(st.labelZhTW+'：缺到站時刻');arr=epoch(raw.serviceDate,s.arrival,s.arrivalDay??0);}
  if(i<raw.stops.length-1){
   if(s.departure) dep=epoch(raw.serviceDate,s.departure,s.departureDay??0);
   else if(i===0)throw Error('始發站發車時刻必填，不能以開頁時間代替');
   else {const dw=s.dwellSeconds??dwell;if(!Number.isFinite(dw)||dw<0||dw>3600)throw Error(st.labelZhTW+'：候車秒數錯誤');dep=arr+dw*1000;estimatedDeparture=true;}
  }
  const plannedArr=arr,plannedDep=dep;let estimatedArrival=false;
  for(const [kind,planned] of [['arrival',arr],['departure',dep]]){
   const replacement=overrides.get(st.id+'/'+kind);
   if(replacement===undefined)continue;
   if(planned===null||Math.abs(replacement-planned)>86400000)throw Error(st.labelZhTW+'的校正時間超出範圍');
   if(kind==='arrival')arr=replacement;else dep=replacement;
  }
  // v2.0 (D1): each event can be calibrated or restored on its own. When only one event is corrected and it
  // crosses the other, still-planned event, that event follows it and keeps the planned dwell (estimated).
  if(arr!==null&&dep!==null&&dep<arr){
   const dwellMs=Math.max(0,plannedDep-plannedArr),arrFixed=overrides.has(st.id+'/arrival'),depFixed=overrides.has(st.id+'/departure');
   if(arrFixed&&!depFixed){dep=arr+dwellMs;estimatedDeparture=true;}
   else if(depFixed&&!arrFixed){arr=dep-dwellMs;estimatedArrival=true;}
   else throw Error(st.labelZhTW+'發車 '+hhmmss(dep)+' 早於到站 '+hhmmss(arr)+'。請核對日期與時刻。');
  }
  return {...st,arr,dep,plannedArr,plannedDep,estimatedDeparture,estimatedArrival};
 });
 const segments=[];
 for(let i=0;i<stops.length-1;i++){
  const from=stops[i],to=stops[i+1],T=(to.arr-from.dep)/1000;
  if(T<=0)throw Error(to.labelZhTW+'到站 '+hhmmss(to.arr)+' 必須晚於'+from.labelZhTW+'發車 '+hhmmss(from.dep)+'。請核對日期與時刻。');
  const allowOverspeed=from.dep!==from.plannedDep||to.arr!==to.plannedArr||
   raw.stops[i].fieldSource?.departure==='ticket_manual'||raw.stops[i+1].fieldSource?.arrival==='ticket_manual';
  const profile=solveSegment(from.referenceChainageKm,to.referenceChainageKm,T,{...opts,allowOverspeed,relaxJerk:true});
  if(!profile.valid)throw Error(`${from.labelZhTW}→${to.labelZhTW}：這段時刻無法在設定的速度上限內行駛，請核對到發時刻。`);
  segments.push({from,to,profile});
 }
 return {raw,stops,segments,dir,origin:o,destination:d,start:stops[0].dep,end:stops.at(-1).arr,distanceKm:Math.abs(d.referenceChainageKm-o.referenceChainageKm)};
}

// core/editing
const stopEvents=[
 {kind:'arrival',current:'arr',planned:'plannedArr'},
 {kind:'departure',current:'dep',planned:'plannedDep'}
];

function setRowTime(row,kind,ms,serviceDate){
 row[kind]=hhmmss(ms);
 row[kind+'Day']=Math.round((Date.parse(taipeiDate(ms))-Date.parse(serviceDate))/86400000);
}

function editableStops(trip){
 return trip.raw.stops.map((source,i)=>{
  const row={...source,fieldSource:{...source.fieldSource}},stop=trip.stops[i];
  if(stop.estimatedDeparture)row.fieldSource.departure='estimated_departure';
  for(const {kind,current,planned} of stopEvents){
   if(stop[current]===null)continue;
   setRowTime(row,kind,stop[current],trip.raw.serviceDate);
   if(stop[current]!==stop[planned])row.fieldSource[kind]='calibrated';
  }
  if(stop.arr!==null&&stop.dep!==null)row.dwellSeconds=Math.round((stop.dep-stop.arr)/1000);
  return row;
 });
}

// The stable key is the station and the event, including when the two events have equal times.
function correctEvent(corrections,stationId,kind,at,planned){
 const others=corrections.filter(c=>c.stationId!==stationId||c.kind!==kind);
 if(at!==planned)others.push({stationId,kind,at});
 return others;
}

function prepareTripEdit(draft,active,control){
 const previous=active?.raw;
 const same=previous&&previous.serviceDate===draft.serviceDate&&
  previous.trainNo.replace(/^0+(?=\d)/,'')===draft.trainNo.replace(/^0+(?=\d)/,'')&&
  previous.stops.length===draft.stops.length&&previous.stops.every((s,i)=>s.stationId===draft.stops[i].stationId)&&
  previous.boardingStationId===draft.boardingStationId&&previous.alightingStationId===draft.alightingStationId;
 if(!same)return {raw:draft,control:{corrections:[],pausedAt:null}};
 let corrections=control.corrections.slice();
 const read=(row,kind)=>epoch(draft.serviceDate,row[kind])+86400000*(row[kind+'Day']||0);
 const stops=draft.stops.map((input,i)=>{
  const stop=active.stops[i],source=previous.stops[i],row={...input,fieldSource:{...source.fieldSource}};
  for(const {kind,current,planned} of stopEvents){
   if(stop[current]===null)continue;
   let value;
   if(input[kind])value=read(input,kind);
   else if(kind==='departure'&&input.arrival)value=read(input,'arrival')+1000*(input.dwellSeconds??draft.dwellDefault);
   else throw Error(stop.labelZhTW+'缺少'+(kind==='arrival'?'到站':'發車')+'時刻');
   if(Math.floor(stop[current]/1000)!==Math.floor(value/1000)){
    corrections=correctEvent(corrections,stop.id,kind,value,stop[planned]);
   }
   // Persist the original timetable separately so each correction can be undone by itself.
   setRowTime(row,kind,stop[planned],draft.serviceDate);
   if(kind==='departure'&&stop.estimatedDeparture)row.fieldSource.departure='estimated_departure';
  }
  if(stop.plannedArr!==null&&stop.plannedDep!==null)row.dwellSeconds=(stop.plannedDep-stop.plannedArr)/1000;
  return row;
 });
 return {raw:{...previous,...draft,geometryVersion:previous.geometryVersion,stops,tripUniqueId:previous.tripUniqueId},control:{...control,corrections}};
}

// core/journey
function evaluateTrip(trip,wallNow,control={}){
 const now=control.pausedAt??wallNow;
 let km=trip.origin.referenceChainageKm,speed=0,accelerationMps2=0,jerkMps3=0,segment=null,state='before',recent=trip.stops[0],next=trip.stops[1],phase='尚未預定發車';
 if(now>=trip.end){km=trip.destination.referenceChainageKm;state='after';recent=trip.stops.at(-1);next=null;phase='已過預定抵達時間・實際到站待確認';}
 else if(now>=trip.start){
  for(const seg of trip.segments){
   if(now>=seg.from.dep&&now<seg.to.arr){
    const sample=sampleMotion(seg.profile,(now-seg.from.dep)/1000);
    accelerationMps2=sample.accelerationMps2;jerkMps3=sample.jerkMps3;segment=seg;
    km=seg.from.referenceChainageKm+trip.dir*sample.positionMeters/1000;speed=sample.estimatedKmh;state='running';recent=seg.from;next=seg.to;
    const t=(now-seg.from.dep)/1000;phase=seg.profile.table?(sample.accelerationMps2>.02?'推估加速':sample.accelerationMps2<-.25?'推估減速':sample.accelerationMps2<-.02?'推估惰行':'推估巡航'):t<seg.profile.tAccel?'推估加速':t<seg.profile.tAccel+seg.profile.tCruise?'推估巡航':'推估減速';break;
   }
   if(seg.to.dep!==null&&now>=seg.to.arr&&now<seg.to.dep){km=seg.to.referenceChainageKm;state='dwell';recent=seg.to;next=trip.stops[trip.stops.indexOf(seg.to)+1];phase='預定站內候車・非實際到站判定';break;}
  }
 }
 const progress=tripDistanceProgress(trip.origin.referenceChainageKm,trip.destination.referenceChainageKm,km);
 const paused=control.pausedAt!=null;
 return {km,speed:paused?null:speed,accelerationMps2:paused?null:accelerationMps2,jerkMps3:paused?null:jerkMps3,segment,state,recent,next,phase:paused?'推估暫停・實況未知':phase,progress,remainingKm:trip.distanceKm*(1-progress),eta:next?.arr??null,remainingMs:next?next.arr-now:null,destinationEta:trip.end,timeProgress:Math.max(0,Math.min(1,(now-trip.start)/(trip.end-trip.start)))};
}
function controlForTrip(trip,stored={}){
 const pausedAt=stored?.pausedAt??null;
 if(pausedAt!==null&&!Number.isFinite(pausedAt))throw Error('暫停時間格式錯誤');
 if(stored?.corrections!==undefined)return {pausedAt,corrections:stored.corrections};
 const old=stored?.anchor;
 if(old&&Number.isFinite(stored.shiftMs)&&stored.shiftMs!==0){
  const station=trip.stops.find(s=>s.id===old.stationId);
  const planned=station?.[old.kind==='arrival'?'plannedArr':'plannedDep'];
  if(Number.isFinite(planned))return {pausedAt,corrections:[{stationId:station.id,kind:old.kind,at:Math.round(planned+stored.shiftMs)}]};
 }
 return {pausedAt,corrections:[]};
}

// core/fleet
// v2.0: whole-line fleet estimate for the mimic board and the train graph.
// Every train of the service day is placed from its published times with the same two-tangent-parabola
// model as our own train. This is a timetable estimate, never live tracking (labelled 依時刻表推估).
function trainsForDate(snapshots,date){
 const day=scheduleDate(date).getUTCDay()||7;
 const daily=snapshots.find(db=>db?.completeDailyDates?.includes(date)&&date>=db.validFrom&&(!db.validUntil||date<=db.validUntil));
 const best=new Map();
 for(const db of daily?[daily]:snapshots.filter(Boolean)){
  if(date<db.validFrom||db.validUntil&&date>db.validUntil)continue;
  for(const t of db.trains){
   if(daily&&t.serviceDate!==date)continue;
   if(t.validFrom&&date<t.validFrom||t.validUntil&&date>t.validUntil)continue;
   if(t.serviceDate?t.serviceDate!==date:!t.daysOfWeek?.includes(day))continue;
   if(t.excludedDates?.includes(date)||t.cancelled)continue;
   let no;try{no=normalizeTrainNo(t.trainNo);}catch{continue;}
   const priority=t.serviceDate?4:String(t.sourceKind).endsWith('_general')?3:1,prev=best.get(no);
   if(!prev||priority>prev.priority)best.set(no,{train:t,priority});
  }
 }
 return [...best.entries()].map(([no,{train}])=>({no,train}));
}
function compileFleetTrain(no,train,date,byId){
 const base=epoch(date,'00:00');let last=-Infinity,dayShift=0;
 const at=text=>{if(!text)return null;let s=timeSeconds(text)*1000+dayShift;if(s<last-6*3600000){dayShift+=86400000;s+=86400000;}last=s;return base+s+TIMETABLE_SHIFT_SECONDS*1000;};
 const stops=[];
 for(const s of train.stops||[]){
  const st=byId.get(s.stationId);if(!st)return null;
  let arr=at(s.arrival),dep=at(s.departure);
  stops.push({id:st.id,km:st.referenceChainageKm,arr,dep});
 }
 if(stops.length<2)return null;
 stops.forEach((s,i)=>{if(i>0&&s.arr===null)s.arr=s.dep!==null?s.dep-60000:null;if(i<stops.length-1&&s.dep===null)s.dep=s.arr!==null?s.arr+60000:null;});
 if(stops.some((s,i)=>(i>0&&s.arr===null)||(i<stops.length-1&&s.dep===null)))return null;
 const segs=[];
 for(let i=0;i<stops.length-1;i++){
  const a=stops[i],b=stops[i+1],D=Math.abs(b.km-a.km)*1000,T=(b.arr-a.dep)/1000;
  if(!(D>0&&T>0))return null;
  let profile;try{profile=solveSegment(a.km,b.km,T,{...MODEL_DEFAULTS,relaxJerk:true,allowOverspeed:true});}catch{profile={valid:false};}
  segs.push({a,b,profile,sign:Math.sign(b.km-a.km)});
 }
 const dir=train.direction==='northbound'||stops.at(-1).km<stops[0].km?'N':'S';
 return {no,dir,stops,segs,start:stops[0].dep,end:stops.at(-1).arr,origin:stops[0].id,terminus:stops.at(-1).id};
}
function compileFleet(trains,date,osmStations){
 const byId=new Map(osmStations.map(s=>[s.id,s]));
 return trains.map(({no,train})=>compileFleetTrain(no,train,date,byId)).filter(Boolean).sort((x,y)=>x.start-y.start);
}
// Position of one compiled train at epoch ms t, or null when it is not on the line.
function fleetTrainAt(tr,t){
 if(t<tr.start||t>tr.end)return null;
 for(const s of tr.segs){
  if(t<s.a.dep){return {km:s.a.km,speed:0,dwell:s.a.id};}
  if(t<=s.b.arr){
   const sec=(t-s.a.dep)/1000;let x,v;
   if(s.profile.valid){const m=sampleMotion(s.profile,Math.min(sec,s.profile.T));x=m.positionMeters;v=m.estimatedKmh;}
   else{x=Math.abs(s.b.km-s.a.km)*1000*sec/((s.b.arr-s.a.dep)/1000);v=0;}
   if(t===s.b.arr)return {km:s.b.km,speed:0,dwell:s.b.id};
   return {km:s.a.km+s.sign*x/1000,speed:v,dwell:null};
  }
 }
 const z=tr.stops.at(-1);return {km:z.km,speed:0,dwell:z.id};
}
function fleetAt(fleet,t,exclude=null){
 const out=[];
 for(const tr of fleet){
  if(tr.no===exclude||t<tr.start||t>tr.end)continue;
  const p=fleetTrainAt(tr,t);if(p)out.push({no:tr.no,dir:tr.dir,...p});
 }
 return out;
}
// Polyline (time, km) for the train graph: stops plus the modelled shape of each run.
function fleetPath(tr,step=60000){
 const pts=[];
 for(const s of tr.segs){
  if(s.a.arr!==null)pts.push([s.a.arr,s.a.km]);
  pts.push([s.a.dep,s.a.km]);
  for(let t=s.a.dep+step;t<s.b.arr;t+=step){const p=fleetTrainAt(tr,t);if(p)pts.push([t,p.km]);}
 }
 pts.push([tr.end,tr.stops.at(-1).km]);
 return pts;
}

// core/events
// v2.0: operations log for our train, derived from the compiled trip (never from live data).
// Kinds: dep, arr, pass, cal, overtake. Sources: 表定, 推估, 校正.
function passTime(seg,km){
 const target=Math.abs(km-seg.from.referenceChainageKm)*1000,p=seg.profile;
 if(!p?.valid)return seg.from.dep+(seg.to.arr-seg.from.dep)*target/Math.max(1,p?.D||1);
 let lo=0,hi=p.T;for(let i=0;i<50;i++){const m=(lo+hi)/2;if(sampleMotion(p,m).positionMeters<target)lo=m;else hi=m;}
 return seg.from.dep+lo*1000;
}
function tripEvents(trip,allStations,corrections=[],fleet=null){
 const ev=[],cal=new Set(corrections.map(c=>c.stationId+'/'+c.kind));
 trip.stops.forEach((s,i)=>{
  if(i>0&&s.arr!==null){const c=cal.has(s.id+'/arrival');ev.push({t:s.arr,kind:c?'cal':'arr',who:s.labelZhTW,text:'到站'+(c?offsetText(s.arr-s.plannedArr):''),src:c?'校正':s.estimatedArrival?'推估':'表定',stationId:s.id});}
  if(i<trip.stops.length-1&&s.dep!==null){const c=cal.has(s.id+'/departure');ev.push({t:s.dep,kind:c?'cal':'dep',who:s.labelZhTW,text:'發車'+(c?offsetText(s.dep-s.plannedDep):''),src:c?'校正':s.estimatedDeparture?'推估':'表定',stationId:s.id});}
 });
 for(const seg of trip.segments){
  const lo=Math.min(seg.from.referenceChainageKm,seg.to.referenceChainageKm),hi=Math.max(seg.from.referenceChainageKm,seg.to.referenceChainageKm);
  for(const st of allStations){
   if(st.referenceChainageKm<=lo+1e-6||st.referenceChainageKm>=hi-1e-6)continue;
   ev.push({t:passTime(seg,st.referenceChainageKm),kind:'pass',who:st.labelZhTW,text:'通過',src:'推估',stationId:st.id});
  }
 }
 if(fleet)ev.push(...overtakes(trip,allStations,fleet));
 return ev.sort((a,b)=>a.t-b.t);
}
function offsetText(ms){const s=Math.round(ms/1000);return s?'　'+(s>0?'+':'−')+Math.abs(s)+' 秒':'';}
function nearestStation(allStations,km){let best=allStations[0];for(const s of allStations)if(Math.abs(s.referenceChainageKm-km)<Math.abs(best.referenceChainageKm-km))best=s;return best;}
// Same-direction trains whose order along the line swaps with ours during the trip.
function overtakes(trip,allStations,fleet){
 const out=[],dir=trip.dir>0?'S':'N',step=15000,own=t=>evaluateTrip(trip,t).km;
 for(const tr of fleet){
  if(tr.dir!==dir||tr.end<trip.start||tr.start>trip.end)continue;
  const t0=Math.max(trip.start,tr.start),t1=Math.min(trip.end,tr.end);if(t1-t0<step*2)continue;
  let prev=null,prevT=null;
  for(let t=t0;t<=t1;t+=step){
   const p=fleetTrainAt(tr,t);if(!p)continue;
   const d=(own(t)-p.km)*trip.dir;
   if(Math.abs(d)<0.05){continue;}
   const sign=Math.sign(d);
   if(prev!==null&&sign!==prev){
    let lo=prevT,hi=t;for(let i=0;i<16;i++){const m=(lo+hi)/2,q=fleetTrainAt(tr,m);if(!q)break;if(Math.sign((own(m)-q.km)*trip.dir)===prev)lo=m;else hi=m;}
    const st=nearestStation(allStations,own(hi));
    out.push({t:hi,kind:'overtake',who:st.labelZhTW,text:sign>0?'超越 '+tr.no:'被 '+tr.no+' 超越',src:'推估',trainNo:tr.no});
   }
   prev=sign;prevT=t;
  }
 }
 return out;
}

// core/route
function haversine(a,b){const rad=Math.PI/180,lat1=a[1]*rad,lat2=b[1]*rad;const h=Math.sin((lat2-lat1)/2)**2+Math.cos(lat1)*Math.cos(lat2)*Math.sin((b[0]-a[0])*rad/2)**2;return 6371008.8*2*Math.asin(Math.min(1,Math.sqrt(h)));}
function arcTable(coords){let sum=0;return coords.map((p,i)=>{if(i)sum+=haversine(coords[i-1],p);return sum;});}
function pointOnArc(coords,arcs,meters){let i=1;while(i<arcs.length-1&&arcs[i]<meters)i++;const q=Math.max(0,Math.min(1,(meters-arcs[i-1])/(arcs[i]-arcs[i-1]||1)));return coords[i-1].map((v,k)=>v+(coords[i][k]-v)*q);}
function pointAtChainage(route,km){
 const a=route.anchors;let i=1;while(i<a.length-1&&a[i].km<km)i++;
 const q=Math.max(0,Math.min(1,(km-a[i-1].km)/(a[i].km-a[i-1].km)));
 return pointOnArc(route.coordinates,route.arcs,a[i-1].arc+q*(a[i].arc-a[i-1].arc));
}
function mapXY(p){return [35+(p[0]-119.9)*137,28+(25.4-p[1])*141];}

// storage/database
const MAX_BACKUP_BYTES=18*1024*1024;
const DB_NAME='thsr-companion-v1';
const DB_STORES=['trips','anchors','weatherCache','mediaManifest','recentSeen','settings','sensorSessions'];
function openDB(){return new Promise((resolve,reject)=>{const r=indexedDB.open(DB_NAME,1);r.onupgradeneeded=()=>DB_STORES.forEach(s=>{if(!r.result.objectStoreNames.contains(s))r.result.createObjectStore(s);});r.onsuccess=()=>resolve(r.result);r.onerror=()=>reject(r.error);});}
async function dbGet(db,store,key){return new Promise((resolve,reject)=>{const r=db.transaction(store).objectStore(store).get(key);r.onsuccess=()=>resolve(r.result);r.onerror=()=>reject(r.error);});}
async function dbPut(db,store,key,value){return new Promise((resolve,reject)=>{const tx=db.transaction(store,'readwrite');tx.objectStore(store).put(value,key);tx.oncomplete=()=>resolve();tx.onerror=()=>reject(tx.error);tx.onabort=()=>reject(tx.error);});}
function saveJourney(db,trip,control){
 return new Promise((resolve,reject)=>{
  const tx=db.transaction(['trips','anchors'],'readwrite');
  tx.objectStore('trips').put(trip,'active');tx.objectStore('anchors').put(control,trip.tripUniqueId);
  tx.oncomplete=()=>resolve();tx.onerror=tx.onabort=()=>reject(tx.error);
 });
}
function exportEnvelope(payload){const canonical=JSON.stringify(payload);return {schemaVersion:1,checksumAlgorithm:'FNV-1a-32-avalanche-integrity-not-authentication',checksum:hashText(canonical),payload};}
function readEnvelope(text){if(typeof text!=='string'||new TextEncoder().encode(text).length>MAX_BACKUP_BYTES)throw Error('匯入檔超過 18 MiB');let d;try{d=JSON.parse(text);}catch{throw Error('JSON 格式錯誤');}if(!d||typeof d!=='object'||d.schemaVersion!==1||!d.payload||d.checksum!==hashText(JSON.stringify(d.payload)))throw Error('版本或 checksum 不符');return d.payload;}

// surprises/selector
function hashText(s){let h=2166136261;for(let i=0;i<s.length;i++){h^=s.charCodeAt(i);h=Math.imul(h,16777619);}h^=h>>>16;h=Math.imul(h,0x7feb352d);h^=h>>>15;h=Math.imul(h,0x846ca68b);h^=h>>>16;return (h>>>0).toString(16).padStart(8,'0');}

// online/network
function latencyLevel(ms){return !Number.isFinite(ms)||ms<0||ms>=10000?'OFFLINE':ms<200?'GOOD':ms<500?'FAIR':ms<1000?'SLOW':'POOR';}
const LATENCY_COLORS={CHECKING:'#92a0b0',GOOD:'#84d4a5',FAIR:'#f0d56b',SLOW:'#ffab5b',POOR:'#f07575',OFFLINE:'#92a0b0'};
class NetworkMonitor {
 constructor(fetcher=globalThis.fetch,clock=()=>performance.now(),options={}){this.fetcher=(...args)=>fetcher(...args);this.clock=clock;this.options=options;this.startedAt=clock();this.lastSuccess=null;this.lastSuccessWall=null;this.failures=0;this.rtt=null;this.busy=false;this.bytes=0;this.lastError=null;this.level='CHECKING';this.lastStarted=null;this.timer=null;this.enabled=false;this.callback=null;}
 state(now=this.clock()){const age=now-(this.lastSuccess??this.startedAt);return {level:this.level==='CHECKING'?'CHECKING':age>=20000?'OFFLINE':this.level,age};}
 async probe(){if(this.busy)return false;this.busy=true;const start=this.clock();this.lastStarted=start;const ac=new AbortController(),schedule=this.options.setTimeout||setTimeout,cancel=this.options.clearTimeout||clearTimeout;
 let timer;const timeout=new Promise((_,reject)=>{timer=schedule(()=>{ac.abort();reject(Error('10 秒逾時'));},10000);});
 try{const nonce=globalThis.crypto?.randomUUID?.()||String(start)+'-'+Math.random();const request=(async()=>{const r=await this.fetcher('./health.txt?probe='+encodeURIComponent(nonce),{cache:'no-store',signal:ac.signal,credentials:'omit'});const body=await r.text();if(!r.ok||body.trim()!=='thsr-ok')throw Error('非有效健康回應');if(r.headers?.get('x-thsr-probe')&&r.headers.get('x-thsr-probe')!==nonce)throw Error('測點 nonce 不符');const cache=r.headers?.get('cache-control')||'',age=Number(r.headers?.get('age')||0),edge=r.headers?.get('cf-cache-status')||'';const xcache=r.headers?.get('x-cache')||'';if(!(/no-store/i.test(cache)||/MISS/i.test(xcache))||age>0||/HIT|STALE|UPDATING|REVALIDATED/i.test(edge+' '+xcache))throw Error('測點快取政策未核實，無法當作網路樣本');return body;})();
 const body=await Promise.race([request,timeout]);const elapsed=this.clock()-start;this.rtt=elapsed;this.level=latencyLevel(elapsed);this.lastSuccess=this.clock();this.lastSuccessWall=Date.now();this.failures=0;this.lastError=null;this.bytes+=new TextEncoder().encode(body).length;
 }catch(e){this.failures++;this.level='OFFLINE';this.rtt=null;this.lastError=String(e.message||e);}finally{cancel(timer);this.busy=false;}return true;}
 start(callback){this.callback=callback;this.enabled=true;this.tick();}
 async tick(){if(!this.enabled||this.busy)return;clearTimeout(this.timer);const start=this.clock();await this.probe();this.callback?.();if(this.enabled)this.timer=setTimeout(()=>this.tick(),Math.max(0,10000-(this.clock()-start)));}
 suspend(){this.enabled=false;clearTimeout(this.timer);}
 resume(){this.enabled=true;if(!this.busy)this.tick();}
}
function weatherCell(km,stations){return stations.reduce((a,s)=>Math.abs(s.referenceChainageKm-km)<Math.abs(a.referenceChainageKm-km)?s:a,stations[0]);}
function weatherUrl(stations){const u=new URL('https://api.open-meteo.com/v1/forecast');u.searchParams.set('latitude',stations.map(s=>s.lat.toFixed(1)).join(','));u.searchParams.set('longitude',stations.map(s=>s.lon.toFixed(1)).join(','));u.searchParams.set('current','temperature_2m,relative_humidity_2m,precipitation,weather_code,wind_speed_10m');u.searchParams.set('timezone','Asia/Taipei');return u.href;}
function normalizeWeather(response,stations,fetchedAt){const arr=Array.isArray(response)?response:[response];if(arr.length!==stations.length)throw Error('天氣網格數量不符');return arr.map((r,i)=>{const c=r.current;if(!c||typeof c.time!=='string')throw Error('天氣缺時間');const keys=['temperature_2m','relative_humidity_2m','precipitation','weather_code','wind_speed_10m'];return {stationId:stations[i].id,label:stations[i].labelZhTW,fetchedAt,dataTime:c.time,values:Object.fromEntries(keys.map(k=>[k,typeof c[k]==='number'&&Number.isFinite(c[k])?c[k]:null])),source:'Open-Meteo',license:'CC BY 4.0',lat:Number(stations[i].lat.toFixed(1)),lon:Number(stations[i].lon.toFixed(1))};});}
class WeatherProvider {
 constructor(){this.lastAttempt=0;this.nextAttempt=0;this.failures=0;this.busy=false;this.state='尚未取得';this.bytes=0;}
 async update(stations,online,fetcher=globalThis.fetch,now=Date.now()){
  if(!online||this.busy||now<this.nextAttempt)return null;this.busy=true;this.lastAttempt=now;const ac=new AbortController(),timer=setTimeout(()=>ac.abort(),5000);
  try{const r=await fetcher(weatherUrl(stations),{signal:ac.signal,credentials:'omit',cache:'no-store'});if(!r.ok)throw Error('HTTP '+r.status);const txt=await r.text();this.bytes+=new TextEncoder().encode(txt).length;const rows=normalizeWeather(JSON.parse(txt),stations,now);this.state='成功 '+new Date(now+28800000).toISOString().slice(11,16);this.failures=0;this.nextAttempt=now+600000;return rows;}
  catch(e){this.state='不可達／'+(e.name==='AbortError'?'逾時':String(e.message).slice(0,32));this.failures++;this.nextAttempt=now+Math.min(900000,15000*3**Math.min(4,this.failures-1));return null;}
  finally{clearTimeout(timer);this.busy=false;}
 }
}

// online/media
function restorePhotoTrigger(saved,km,random=Math.random){
 const anchor=Number.isFinite(saved?.km)?saved.km:km;
 return Number.isFinite(saved?.km)&&Number.isFinite(saved.distanceKm)&&saved.distanceKm>=2&&saved.distanceKm<=5?saved:nextPhotoTrigger(anchor,random);
}

// Photo positions use the same southbound kilometre scale as the displayed OSM route.
function choosePhoto(photos, km, {manual=false, currentId, recent=[], start=-Infinity, end=Infinity}={}) {
 const local=photos.filter(p=>p.km>=start && p.km<=end);
 const nearest=(local.length?local:photos).slice().sort((a,b)=>Math.abs(a.km-km)-Math.abs(b.km-km));
 if(!manual)return nearest.find(p=>p.id!==currentId)||nearest[0];
 const choices=nearest.slice(0,6).filter(p=>p.id!==currentId);
 return choices.find(p=>!recent.includes(p.id))||choices.sort((a,b)=>recent.lastIndexOf(a.id)-recent.lastIndexOf(b.id))[0]||nearest[0];
}
function photoDue(trigger,km) {
 return !Number.isFinite(trigger?.distanceKm)||Math.abs(km-trigger.km)>=trigger.distanceKm;
}
function nextPhotoTrigger(km,random=Math.random) {
 return {km,distanceKm:2+3*random()};
}

// sensors/earthquake
// v2.1.4: the shaking measured on the train, put on the two earthquake scales that 中央氣象署 teaches.
// Magnitude (地震百問 26, 如何計算規模): ML = log A − log A0, where A is the largest trace of a standard torsion
// (Wood–Anderson) seismometer: free period 0.8 s, damping 0.8, gain 2800. The app runs that instrument on the measured
// acceleration. v2.1.6: the epicentre is taken to be right below (distance 0 km, it was 100 km), so the number reads
// "a quake of this magnitude straight below would write the same trace". An equivalent, not a report of an earthquake.
const WOOD_ANDERSON={omega:2*Math.PI/.8,damping:.8,gain:2800};
const waStep=(()=>{ // exact response over 10 ms with a constant input, four sub-steps per 40 ms sample
 const {omega:w,damping:z}=WOOD_ANDERSON,h=.01,wd=w*Math.sqrt(1-z*z),e=Math.exp(-z*w*h),c=Math.cos(wd*h),s=Math.sin(wd*h);
 return (m,from,to)=>{for(let k=0;k<4;k++){const rest=-(from+(to-from)*(k+.5)/4)/(w*w),y=m.x-rest,v=m.v;
  m.x=rest+e*(y*c+(v+z*w*y)/wd*s);m.v=e*(v*c-(w*w*y+z*w*v)/wd*s);}return m.x*WOOD_ANDERSON.gain*1e6;};
})();
// −log A0 for Taiwan (Shin, 1993; the correction in 中央氣象署's reports), focal depth up to 35 km, epicentral distance
// 0–80 km: 0.00716 R + log R + 0.39 with A in millimetres and R the hypocentral distance. At 0 km R is the focal depth.
const QUAKE_SOURCE={epicentralKm:0,depthKm:10};
const distanceCorrection=(()=>{const r=Math.hypot(QUAKE_SOURCE.epicentralKm,QUAKE_SOURCE.depthKm);return .00716*r+Math.log10(r)+.39;})();
function localMagnitude(traceMicrons){return traceMicrons>0?Math.max(0,Math.log10(traceMicrons/1000)+distanceCorrection):0;}
// Grades and names: 交通部中央氣象署地震震度分級表（109 年 1 月 1 日公告修正）. v2.1.5: the third column is this app's own
// wording, at most 20 characters, which says what each published grade means aboard a moving vehicle.
const CWA_INTENSITY=[
 ['0級','無感','行駛平穩，幾乎感覺不到振動'],
 ['1級','微震','靜坐時可察覺細微振動'],
 ['2級','輕震','車身輕晃，杯中飲料泛起波紋'],
 ['3級','弱震','明顯搖晃，走動時宜扶穩'],
 ['4級','中震','晃動強烈，未固定的小物可能滑落'],
 ['5弱','強震','難以走動，請坐好並抓穩'],
 ['5強','強震','幾乎無法走動，行李可能掉落'],
 ['6弱','烈震','站立困難，請緊握扶手'],
 ['6強','烈震','無法站穩，請壓低身體並抓緊'],
 ['7級','劇震','無法自主行動，請護住頭頸']
];
// The published procedure (中象 108 字第 32 號, 註 2–4): up to 4級 the peak acceleration decides, in cm/s²; from there
// on the peak velocity does, in cm/s, and a result below 4級 counts as 4級.
function cwaIntensity(pga,pgv){
 const level=[.8,2.5,8,25,80].filter(x=>pga>=x).length;
 return level<5?level:4+[15,30,50,80,140].filter(x=>pgv>=x).length;
}
// v2.1.5: where the reading sits inside its grade, 0–1. 0 is the grade's lower limit, 1 the limit of the next grade, and
// .5 (the middle, on a log scale because the limits are a geometric series) is "exactly this grade". 0級 has no lower
// limit, so it starts at 0.25 cm/s², I = 0 in the published log a = I/2 − 0.6; 7級 has no upper one and spans as much as 6強.
// 4級 stays full while the acceleration is past 80 but the velocity still says 4級.
function intensityPosition(level,pga,pgv){
 const a=[.25,.8,2.5,8,25,80],v=[15,30,50,80,140,245],[x,lo,hi]=level<5?[pga,a[level],a[level+1]]:[pgv,v[level-5],v[level-4]];
 return x>0?Math.max(0,Math.min(1,Math.log(x/lo)/Math.log(hi/lo))):0;
}

// sensors/motion
class MotionPipeline {
 constructor(){this.state='idle';this.enabled=false;this.rawTimes=[];this.data=[];this.lastEvent=null;this.previous=null;this.previousVector=null;this.warmUntil=0;this.rejected=0;this.received=0;this.fallback=false;this.resetFilters();}
 resetFilters(){this.hp=[0,0,0];this.lp=[0,0,0];this.input=[0,0,0];this.nextGrid=null;this.previous=null;this.previousVector=null;this.pendulum=[0,1,2].map(()=>({x:0,v:0}));this.velocity=[0,0,0];}
 warm(now){this.data=[];this.resetFilters();this.warmUntil=now+5000;this.settleUntil=0;}
 touch(now,ms=600){this.touchUntil=Math.max(this.touchUntil||0,now+ms);}
 feed(event,t){
  if(!this.enabled||this.state==='background')return;
  if(this.lastEvent!==null&&t<=this.lastEvent){this.rejected++;return;}
  const oldT=this.lastEvent;this.lastEvent=t;this.rawTimes.push(t);this.rawTimes=this.rawTimes.filter(x=>x>t-10000);this.received++;
  const vec=o=>o&&[o.x,o.y,o.z].every(x=>typeof x==='number'&&Number.isFinite(x))?[o.x,o.y,o.z]:null;
  const gravity=vec(event.accelerationIncludingGravity),linear=vec(event.acceleration);let value=linear||gravity;
  if(!value){this.rejected++;return;}this.fallback=!linear;
  const rr=event.rotationRate;const rot=rr&&[rr.alpha,rr.beta,rr.gamma].every(x=>typeof x==='number'&&Number.isFinite(x))?Math.hypot(rr.alpha,rr.beta,rr.gamma):null;
  // v2.1: iPadOS can hold back devicemotion while a finger scrolls or taps. A short gap
  // restarts the filters only; the ten-second window keeps its data, so touching the
  // screen no longer drops the reading back to a five-second warm-up.
  if(oldT===null||t-oldT>15000){this.warm(t);this.previous={t,value,rot};this.nextGrid=t+40;return;}
  if(t-oldT>500||(this.previous&&t-this.previous.t>500)){this.resetFilters();this.settleUntil=t+1200;this.previous={t,value,rot};this.nextGrid=t+40;return;}
  if(!this.previous){this.previous={t,value,rot};this.nextGrid=t+40;return;}
  const prev=this.previous;
  while(this.nextGrid<=t){const at=this.nextGrid,q=(at-prev.t)/(t-prev.t),v=value.map((x,i)=>prev.value[i]+q*(x-prev.value[i]));const dt=.04,alpha=(1/(2*Math.PI*1.5))/(1/(2*Math.PI*1.5)+dt),beta=dt/(1/(2*Math.PI*8)+dt);
   const filtered=v.map((x,i)=>{this.hp[i]=alpha*(this.hp[i]+x-this.input[i]);this.input[i]=x;this.lp[i]+=beta*(this.hp[i]-this.lp[i]);return this.lp[i];});
   let jerk=null;if(this.previousVector)jerk=Math.hypot(...filtered.map((x,i)=>(x-this.previousVector[i])/dt));
   // v2.1.4: seismometer trace (µm) and ground velocity (m/s, integrated with the published 0.075 Hz low cut).
   const last=this.previousVector||filtered,keep=Math.exp(-2*Math.PI*.075*dt);
   const trace=Math.hypot(...filtered.map((x,i)=>waStep(this.pendulum[i],last[i],x)));
   this.velocity=this.velocity.map((v,i)=>keep*(v+(last[i]+filtered[i])/2*dt));
   this.previousVector=filtered;
   if(at>=this.warmUntil&&at>=(this.settleUntil||0)&&!(at<this.touchUntil))this.data.push({t:at,acc:Math.hypot(...filtered),vel:Math.hypot(...this.velocity),trace,rot,jerk,fallback:!linear});
   this.nextGrid+=40;
  }
  this.previous={t,value,rot};this.data=this.data.filter(x=>x.t>t-60000);
 }
 metrics(now){
  let state=this.state;
  if(this.enabled&&state!=='background')state=this.lastEvent===null?'waiting':now-this.lastEvent>4000&&!(now<this.touchUntil+4000)?'missing':now<this.warmUntil?'warming':this.data.some(x=>now-x.t<(now<this.touchUntil+1500?12000:3000))?'measuring':'waiting';
  const ref=now<this.touchUntil+1500&&this.data.length?Math.min(now,this.data.at(-1).t):now;
  const window=this.data.filter(x=>x.t>ref-10000),fresh=['measuring'].includes(state);
  const rms=key=>{const a=window.filter(x=>Number.isFinite(x[key]));return a.length?Math.sqrt(a.reduce((s,x)=>s+x[key]**2,0)/a.length):null;};
  const accel=fresh?rms('acc'):null,rot=fresh?rms('rot'):null,jerk=fresh?rms('jerk'):null;
  // v2.1.4: earthquake equivalents of the same ten seconds, from the peaks as the published definitions ask.
  const peak=key=>window.reduce((m,x)=>Math.max(m,x[key]),0);let quake=null;
  if(accel!==null){const pga=peak('acc')*100,pgv=peak('vel')*100,trace=peak('trace');const intensity=cwaIntensity(pga,pgv);quake={magnitude:localMagnitude(trace),intensity,position:intensityPosition(intensity,pga,pgv),pga,pgv,trace};}
  const times=this.rawTimes.filter(t=>t>now-10000),hz=times.length>1?(times.length-1)*1000/(times.at(-1)-times[0]):0;
  return {state,accel,quake,rot,jerk,hz,coverage:Math.min(1,window.length/250),received:this.received,rejected:this.rejected,lastSampleAt:this.lastEvent,fallback:this.fallback,wave:fresh?this.data:[]};
 }
}
class MotionController {
 constructor(pipeline,env=globalThis){this.p=pipeline;this.env=env;this.listening=false;this.listener=e=>this.p.feed(e,this.env.performance.now());}
 async activate(automatic=false){
  if(this.listening&&this.p.enabled)return;
  const E=this.env.DeviceMotionEvent;
  if(!this.env.isSecureContext){this.p.state='insecure';return;}
  if(!E){this.p.state='unsupported';return;}
  try{if(typeof E.requestPermission==='function'){const result=await E.requestPermission();if(result!=='granted'){this.p.state='denied';return;}}
   if(!this.listening){this.env.addEventListener('devicemotion',this.listener,{passive:true});this.listening=true;}
   this.p.enabled=true;this.p.state='listening';this.p.warm(this.env.performance.now());
  }catch(e){this.p.state=automatic&&e?.name==='NotAllowedError'?'needs-gesture':'denied';}
 }
 stop(){if(this.listening)this.env.removeEventListener('devicemotion',this.listener);this.listening=false;this.p.enabled=false;this.p.state='paused';this.p.data=[];}
 visibility(hidden){if(!this.p.enabled)return;if(hidden){this.p.state='background';this.p.data=[];this.p.resetFilters();}else{this.p.state='listening';this.p.lastEvent=null;this.p.warm(this.env.performance.now());}}
}

// format/precision
function boundedPercent(value,digits){return (Math.max(0,Math.min(1,Number.isFinite(value)?value:0))*100).toFixed(digits);}
function kmLabel(value){return Number.isFinite(value)?value.toFixed(2):'—';}

// ui/exit-tips
const EXIT_DEFAULTS={Zuoying:8,Banqiao:9};
function normalizePreferences(value={},stationIds,strict=false){
 const total=value.carriageCount??12;
 if(!Number.isInteger(total)||total<2||total>30)throw Error('總車廂數需為 2–30 整數');
 const tips={};
 for(const id of stationIds){
  const n=Object.hasOwn(value.exitTipsByStation||{},id)?value.exitTipsByStation[id]:(EXIT_DEFAULTS[id]??null);
  if(n!==null&&(!Number.isInteger(n)||n<1||n>=total)){if(strict)throw Error(id+'：請輸入空白或 1–'+(total-1)+' 整數');tips[id]=null;}else tips[id]=n;
 }
 // v2.1: the two default exit tips are filled in once for settings saved before they existed.
 if(value.exitDefaultsVersion!==21)for(const [id,car] of Object.entries(EXIT_DEFAULTS))if(Object.hasOwn(tips,id)&&tips[id]===null&&car<total)tips[id]=car;
 return {saveData:value.saveData===true,lowPower:value.lowPower===true,carriageCount:total,exitTipsByStation:tips,exitDefaultsVersion:21};
}
function exitTipFor(settings,stationId){const n=settings.exitTipsByStation?.[stationId];return Number.isInteger(n)&&n>=1&&n<settings.carriageCount?[n,n+1]:null;}

// ui/layout
function spreadLabels(points,min,max,gap){
 const out=points.map((x,i)=>Math.max(x,min+i*gap));
 for(let i=out.length-1;i>=0;i--)out[i]=Math.min(out[i],i===out.length-1?max:out[i+1]-gap);
 return out;
}
function mercatorPoint(p){return [p[0]*Math.PI/180,Math.log(Math.tan(Math.PI/4+p[1]*Math.PI/360))];}
function mapProjection(width,height){
 const a=mercatorPoint([119.9,21.85]),b=mercatorPoint([122.02,25.36]),scale=Math.min((width-92)/(b[0]-a[0]),(height-28)/(b[1]-a[1]));
 const left=(width-(b[0]-a[0])*scale)/2,bottom=(height+(b[1]-a[1])*scale)/2;
 return p=>{const q=mercatorPoint(p);return [left+(q[0]-a[0])*scale,bottom-(q[1]-a[1])*scale];};
}

// ui/curves
function drawSpeedCurve(canvas,segment,time) {
 const ctx=canvas.getContext('2d'), w=canvas.width, h=canvas.height;
 ctx.clearRect(0,0,w,h);
 if(!segment)return;
 const p=segment.profile;
 const pad=5, max=Math.max(1,p.vPeakMps*3.6);
 const x=f=>pad+(w-2*pad)*f, y=v=>h-pad-(h-2*pad)*v/max;
 ctx.strokeStyle='#2A3541';ctx.lineWidth=1;
 ctx.beginPath();ctx.moveTo(x(0),y(0));ctx.lineTo(x(1),y(0));ctx.stroke();
  const peak=p.vPeakMps*3.6, rise=p.tAccel/p.T, fall=p.tBrake/p.T;
  // These controls draw the four analytic velocity parabolas. Within each
  // arc its control time is the midpoint, making canvas time exactly linear.
  ctx.beginPath();ctx.moveTo(x(0),y(0));
  ctx.quadraticCurveTo(x(rise/4),y(0),x(rise/2),y(peak/2));
  ctx.quadraticCurveTo(x(3*rise/4),y(peak),x(rise),y(peak));
  if(p.tCruise>0)ctx.lineTo(x(1-fall),y(peak));
  ctx.quadraticCurveTo(x(1-3*fall/4),y(peak),x(1-fall/2),y(peak/2));
  ctx.quadraticCurveTo(x(1-fall/4),y(0),x(1),y(0));
 ctx.strokeStyle='#6FC6EC';ctx.lineWidth=2.5;ctx.stroke();
 if(time>=0&&time<=p.T){
  const sample=sampleMotion(p,time);ctx.fillStyle='#EDF0F3';ctx.beginPath();
  ctx.arc(x(time/p.T),y(sample.estimatedKmh),3.5,0,Math.PI*2);ctx.fill();
 }
}

function waveScale(peak) {
 if(!(peak>0))return 0.001;
 const order=10**Math.floor(Math.log10(peak));
 return ([1,2,2.5,5,10].find(n=>n*order>=peak)||10)*order;
}
function drawWave(canvas,samples,seconds,now) {
 const ctx=canvas.getContext('2d'),w=canvas.width,h=canvas.height;
 const since=now-seconds*1000;
 let first=samples.length,peak=0;
 while(first>0&&samples[first-1].t>=since){first--;peak=Math.max(peak,samples[first].acc);}
 const max=waveScale(peak);
 ctx.clearRect(0,0,w,h);
 const left=2,right=w-3,top=5,bottom=h-4;
 ctx.strokeStyle='#1D2630';ctx.lineWidth=1;
 for(const fraction of [0,.5,1]){
  const y=bottom-(bottom-top)*fraction;
  ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(right,y);ctx.stroke();
 }
 if(first===samples.length)return null;
 ctx.beginPath();ctx.strokeStyle='#B9C2CB';ctx.lineWidth=2;
 let previous=null;
 for(let i=first;i<samples.length;i++){
  const s=samples[i];
  const x=left+(1+(s.t-now)/(seconds*1000))*(right-left),y=bottom-s.acc/max*(bottom-top);
  if(previous===null||s.t-previous>100)ctx.moveTo(x,y);else ctx.lineTo(x,y);
  previous=s.t;
 }
 ctx.stroke();return max;
}

// ui/mimic
// v2.0 路線模擬盤 (mimic board). Static layer (stations, tracks, labels, weather) is drawn on resize or new data;
// the dynamic layer (lit sections, trains, leaders, tags) once per second; our own train body glides per frame.
const MC={bg:'#080B0F',panel:'#0E1318',panel2:'#131A21',panel3:'#19222B',rule:'#1D2630',rule2:'#2A3541',track:'#3A4653',faint:'#56626E',dim:'#76828E',muted:'#8B97A3',ink2:'#B9C2CB',ink:'#EDF0F3',own:'#6FC6EC',ownInk:'#04121A',red:'#E5534B',yellow:'#E3B341',green:'#3FB97A',plat:'#4D5A67'};
const MIMIC_GEO={
 wall:{g:28,L:15,zh:24,lh:13,tagW:42,tagH:22,rowGap:5,name:16,sub:13,pf:4,aKm:0.6,lead:22},
 // A short wall strip (one-screen tablet layouts): tighter spacing so the line keeps its width.
 wallTight:{g:21,L:13,zh:21,lh:11,tagW:40,tagH:19,rowGap:3,name:15,sub:12,pf:3,aKm:0.6,lead:8,wxH:42},
 pane:{g:24,L:13,zh:21,lh:11,tagW:40,tagH:20,rowGap:5,name:15,sub:13,pf:4,aKm:0.6,lead:16},
 phone:{g:34,L:12,zh:15,lh:9,tagW:44,tagH:20,rowGap:6,name:15,sub:13,pf:3,aKm:0.6,lead:10},
};
const MNS='http://www.w3.org/2000/svg';
function mEl(name,attrs={},text){const e=document.createElementNS(MNS,name);for(const k in attrs)if(attrs[k]!=null)e.setAttribute(k,attrs[k]);if(text!=null)e.textContent=text;return e;}
function wxGlyph(g,x,y,code,size=6){
 const ink=MC.ink2;
 if(code==null){g.append(mEl('circle',{cx:x,cy:y,r:size*0.5,fill:'none',stroke:MC.faint,'stroke-width':1.2,'stroke-dasharray':'2 2'}));return;}
 if(code===0){g.append(mEl('circle',{cx:x,cy:y,r:size*0.55,fill:'none',stroke:ink,'stroke-width':1.3}));
  for(let k=0;k<8;k++){const a=k*Math.PI/4;g.append(mEl('line',{x1:x+Math.cos(a)*size*0.85,y1:y+Math.sin(a)*size*0.85,x2:x+Math.cos(a)*size*1.15,y2:y+Math.sin(a)*size*1.15,stroke:ink,'stroke-width':1.1}));}return;}
 const k=size/6,p=(dx,dy)=>`${(x+dx*k).toFixed(2)} ${(y+dy*k).toFixed(2)}`;
 const cloud=`M${p(-6.4,3.6)}A${2.7*k} ${2.7*k} 0 0 1 ${p(-4.6,-1.0)}A${4.1*k} ${4.1*k} 0 0 1 ${p(3.0,-1.9)}A${3.3*k} ${3.3*k} 0 0 1 ${p(6.4,3.6)}Z`;
 if(code<=2){const sx=x+2.6*k,sy=y-3.6*k;g.append(mEl('circle',{cx:sx,cy:sy,r:2.6*k,fill:'none',stroke:ink,'stroke-width':1.2}));
  for(const a of [-0.3,0.45,1.2])g.append(mEl('line',{x1:sx+Math.cos(a)*3.9*k,y1:sy-Math.sin(a)*3.9*k,x2:sx+Math.cos(a)*5.2*k,y2:sy-Math.sin(a)*5.2*k,stroke:ink,'stroke-width':1.1}));}
 g.append(mEl('path',{d:cloud,fill:MC.panel,stroke:ink,'stroke-width':1.2,'stroke-linejoin':'round'}));
 if(code>=45&&code<=48){for(const dy of [5,7.5])g.append(mEl('line',{x1:x-5*k,x2:x+5*k,y1:y+dy*k,y2:y+dy*k,stroke:ink,'stroke-width':1}));return;}
 if(code>=71&&code<=77||code===85||code===86){for(let j=-1;j<=1;j++)g.append(mEl('circle',{cx:x+j*size*0.6,cy:y+size,r:1.1,fill:ink}));return;}
 if(code>=95){g.append(mEl('path',{d:`M${p(0.5,4)}L${p(-1.5,7.5)}L${p(1,7.5)}L${p(-1,11)}`,fill:'none',stroke:MC.yellow,'stroke-width':1.2}));return;}
 if(code>=51)for(let j=-1;j<=1;j++)g.append(mEl('line',{x1:x+j*size*0.6,y1:y+size*0.75,x2:x+j*size*0.6-1.5,y2:y+size*1.25,stroke:ink,'stroke-width':1.2}));
}
class MimicBoard{
 constructor(svg,stations){
  this.svg=svg;this.st=stations.map((s,i)=>({id:s.id,name:s.labelZhTW,km:s.referenceChainageKm,i}));this.si=Object.fromEntries(this.st.map(s=>[s.id,s]));
  this.width=0;this.height=0;this.runs=[];this.static={};this.ownGlide=null;this.wx=null;this.wxSlot='';this.wxNote=null;this.note=null;
 }
 makeRun(from,to,axis,ox,oy,len,G){
  const ids=this.st.slice(from,to+1),n=ids.length-1,span=ids.at(-1).km-ids[0].km,s=[0];
  for(let i=0;i<n;i++)s.push(s[i]+(0.5/n+0.5*(ids[i+1].km-ids[i].km)/span)*len);
  return {ids,s,axis,ox,oy,len,G,from,to};
 }
 sOf(run,km){
  const {ids,s,G}=run;
  for(let i=0;i<ids.length;i++)if(Math.abs(km-ids[i].km)<=G.aKm)return s[i]+(km-ids[i].km)/G.aKm*G.zh;
  for(let i=0;i<ids.length-1;i++){const a=ids[i].km+G.aKm,b=ids[i+1].km-G.aKm;if(km>=a&&km<=b)return s[i]+G.zh+(km-a)/(b-a)*(s[i+1]-s[i]-2*G.zh);}
  return km<ids[0].km?s[0]:s.at(-1);
 }
 P(run,s,off){return run.axis==='h'?[run.ox+s,run.oy-off]:[run.ox-off,run.oy+s];}
 runFor(km,dwell){if(this.runs.length===1)return this.runs[0];return (km<=this.si.Taichung.km+1e-9||dwell==='Taichung')?this.runs[0]:this.runs[1];}
 setWeather(wx,slot,note){const key=JSON.stringify([wx,slot,note]);if(key===this.wxKey)return;this.wxKey=key;this.wx=wx;this.wxSlot=slot||'';this.wxNote=note||null;this.width=0;}
 setNote(note){if(note!==this.note){this.note=note;this.width=0;}}
 // (Re)build the static layer when the width changes or new weather arrives. Returns true if rebuilt.
 layout(){
  const box=this.svg.parentElement,W=Math.max(300,Math.round(box.clientWidth)),avail=box.clientHeight;
  if(W===this.width&&(this.mode!=='wall'||avail===this.availH))return false;
  this.width=W;this.availH=avail;
  const mode=this.mode=W>=960?'wall':W>=560?'pane':'phone',G=this.G=MIMIC_GEO[mode==='wall'&&avail>0&&avail<250?'wallTight':mode];
  const svg=this.svg;svg.replaceChildren();
  const L=this.static={};for(const k of ['zone','track','occ','plat','label','lead','train','tag','wx','note'])L[k]=mEl('g');
  const runs=this.runs=[];
  if(mode==='wall')runs.push(this.makeRun(0,11,'h',96,0,W-96-40,G));
  else if(mode==='pane'){runs.push(this.makeRun(0,6,'h',88,0,W-88-52,G));runs.push(this.makeRun(6,11,'h',88,0,W-88-52,G));}
  else runs.push(this.makeRun(0,11,'v',Math.round(W/2)-6,60,1000,G));
  runs.forEach((r,i)=>{r.first=i===0;r.last=i===runs.length-1;});
  const out=this.out=G.g+G.L+4+G.pf+8+G.lead,tagStep=G.tagH+G.rowGap;let y=8;
  for(const run of runs){if(run.axis!=='h')continue;run.oy=y+out+tagStep+2;run.wxY=run.oy+out+tagStep+8;run.wxH=(this.wx||run.last)?(G.wxH||46):0;y=run.wxY+run.wxH+(run.last?0:18);}
  let H=mode==='phone'?runs[0].oy+runs[0].len+44:y+4;
  if(mode==='wall'){const dy=Math.max(0,Math.floor((avail-H)/2));for(const run of runs){run.oy+=dy;run.wxY+=dy;}H=Math.max(H,avail);}
  this.height=H;svg.setAttribute('viewBox',`0 0 ${W} ${H}`);svg.style.height=mode==='wall'?'100%':H+'px';
  for(const run of runs)this.drawStatic(run,runs.length>1);
  if(runs.length>1){const yS=runs[0].wxY+runs[0].wxH+9;L.zone.append(mEl('line',{x1:0,x2:W,y1:yS,y2:yS,stroke:MC.rule,'stroke-width':1}));}
  if(this.note){
   const run=runs[0],cy=run.axis==='h'?run.oy:run.oy+300,cx=W/2,w=Math.min(W-24,14.5*this.note.length+44);
   L.note.append(mEl('rect',{x:cx-w/2,y:cy-17,width:w,height:34,rx:3,fill:MC.panel,stroke:MC.rule2}));
   L.note.append(mEl('circle',{cx:cx-w/2+16,cy,r:3.5,fill:MC.yellow}));
   L.note.append(mEl('text',{x:cx-w/2+28,y:cy+5,'font-size':14,fill:MC.ink2,'font-family':'var(--f-cjk)'},this.note));
  }
  for(const k in L)svg.append(L[k]);
  return true;
 }
 line(run,g,s1,o1,s2,o2,color,w){const [x1,y1]=this.P(run,s1,o1),[x2,y2]=this.P(run,s2,o2);g.append(mEl('line',{x1,y1,x2,y2,stroke:color,'stroke-width':w}));}
 drawStatic(run,folded){
  const {ids,s,G}=run,h=run.axis==='h',L=this.static,JG=1.6,mode=this.mode;
  const sides=[['N',G.g],['S',-G.g]],term=st=>st.id==='Nangang'||st.id==='Zuoying',blocks=(a,b)=>Math.max(2,Math.round(Math.abs(b.km-a.km)/10));
  run.blocks=blocks;run.term=term;
  ids.forEach((st,i)=>{const zo=G.g+G.L+G.pf+8;const [x1,y1]=this.P(run,s[i]-G.zh,zo),[x2,y2]=this.P(run,s[i]+G.zh,-zo);
   L.zone.append(mEl('rect',{x:Math.min(x1,x2),y:Math.min(y1,y2),width:Math.abs(x2-x1),height:Math.abs(y2-y1),rx:3,fill:MC.panel2,stroke:MC.rule2,'stroke-width':1}));});
  for(const [,off] of sides){
   ids.forEach((st,i)=>{
    const t=term(st),a=t&&i===0?s[i]-12:s[i]-G.zh,b=t&&i===ids.length-1?s[i]+12:s[i]+G.zh;
    this.line(run,L.track,a+JG,off,b-JG,off,MC.track,3);
    if(t){const e=i===0?a:b;this.line(run,L.plat,e,off-6,e,off+6,MC.ink2,2);}
    if(folded&&!t&&((i===0&&!run.first)||(i===ids.length-1&&!run.last))){
     const dir=i===0?-1:1,e=s[i]+dir*G.zh,e2=s[i]+dir*(G.zh+16);this.line(run,L.track,e+dir*JG,off,e2,off,MC.track,3);
     const [ax,ay]=this.P(run,e2,off);L.track.append(mEl('path',{d:dir>0?`M${ax} ${ay-4}l5 4l-5 4z`:`M${ax} ${ay-4}l-5 4l5 4z`,fill:MC.track}));
    }
    if(!t){
     const lo=off+Math.sign(off)*G.L,pts=[this.P(run,s[i]-G.zh+JG,off),this.P(run,s[i]-G.lh,lo),this.P(run,s[i]+G.lh,lo),this.P(run,s[i]+G.zh-JG,off)];
     L.track.append(mEl('polyline',{points:pts.map(p=>p.join(',')).join(' '),fill:'none',stroke:MC.track,'stroke-width':2.4,'stroke-linejoin':'round'}));
     const po=lo+Math.sign(off)*(3+G.pf/2);this.line(run,L.plat,s[i]-G.lh+1,po,s[i]+G.lh-1,po,MC.plat,G.pf);
    }else{const po=off+Math.sign(off)*(4+G.pf/2),a2=i===0?s[i]-6:s[i]-G.zh+6,b2=i===0?s[i]+G.zh-6:s[i]+6;this.line(run,L.plat,a2,po,b2,po,MC.plat,G.pf);}
   });
   for(let i=0;i<ids.length-1;i++){const a=s[i]+G.zh,b=s[i+1]-G.zh,nb=blocks(ids[i],ids[i+1]);
    for(let k=0;k<nb;k++)this.line(run,L.track,a+(b-a)*k/nb+JG,off,a+(b-a)*(k+1)/nb-JG,off,MC.track,3);}
  }
  ids.forEach((st,i)=>{const [x,y]=this.P(run,s[i],0);
   L.label.append(mEl('text',{x,y:y+1,'text-anchor':'middle','font-size':G.name,'font-weight':500,fill:MC.ink,'font-family':'var(--f-cjk)','letter-spacing':'.04em'},st.name));
   const w=this.wx?.[st.id],sub=mode==='phone'&&w&&w.t!=null?w.t.toFixed(1)+'°':st.km.toFixed(1);
   L.label.append(mEl('text',{x,y:y+18,'text-anchor':'middle','font-size':G.sub,fill:MC.muted,'font-family':'var(--f-num)'},sub));});
  for(let i=0;i<ids.length-1;i++){const a=s[i]+G.zh,b=s[i+1]-G.zh;if(b-a<(h?46:40))continue;const [x,y]=this.P(run,(a+b)/2,0);
   L.label.append(mEl('text',{x,y:y+5,'text-anchor':'middle','font-size':13,fill:MC.dim,'font-family':'var(--f-num)'},Math.abs(ids[i+1].km-ids[i].km).toFixed(1)));}
  for(const [side,off] of sides){
   if(h){const [,y]=this.P(run,0,off);L.label.append(mEl('text',{x:14,y:y+5,'font-size':13,fill:MC.ink2,'font-family':'var(--f-cjk)'},side==='N'?'北上':'南下'));
    const ax=46,d=side==='N'?`M${ax+13} ${y}H${ax}m4 -3.5l-4 3.5l4 3.5`:`M${ax} ${y}H${ax+13}m-4 -3.5l4 3.5l-4 3.5`;L.label.append(mEl('path',{d,fill:'none',stroke:MC.muted,'stroke-width':1.2}));}
   else{const [x,y]=this.P(run,-G.zh-26,off);L.label.append(mEl('text',{x,y:y+4,'text-anchor':'middle','font-size':13,fill:MC.ink2,'font-family':'var(--f-cjk)'},side==='N'?'北上':'南下'));
    const d=side==='N'?`M${x} ${y+22}V${y+10}m-3.5 4l3.5 -4l3.5 4`:`M${x} ${y+10}V${y+22}m-3.5 -4l3.5 4l3.5 -4`;L.label.append(mEl('path',{d,fill:'none',stroke:MC.muted,'stroke-width':1.2}));}
  }
  if(h&&run.wxH){
   const y0=run.wxY,wx=this.wx;
   L.wx.append(mEl('line',{x1:0,x2:run.ox+run.len+60,y1:y0,y2:y0,stroke:MC.rule,'stroke-width':1}));
   L.wx.append(mEl('text',{x:14,y:y0+22,'font-size':13,fill:MC.ink2,'font-family':'var(--f-cjk)'},'天氣'));
   if(wx){
    L.wx.append(mEl('text',{x:14,y:y0+39,'font-size':13,fill:/過期/.test(this.wxSlot)?MC.yellow:MC.muted,'font-family':'var(--f-num)'},this.wxSlot));
    let lastX=-1e9;
    ids.forEach((st,i)=>{
     if(folded&&run.first&&i===ids.length-1)return;
     const [x]=this.P(run,s[i],0),w=wx[st.id];if(x-lastX<66)return;lastX=x;
     const g=mEl('g');wxGlyph(g,x-22,y0+17,w?.code??null,6);L.wx.append(g);
     L.wx.append(mEl('text',{x:x-11,y:y0+22,'font-size':15,'font-weight':500,fill:MC.ink,'font-family':'var(--f-num)'},w?.t!=null?w.t.toFixed(1)+'°':'—'));
     L.wx.append(mEl('text',{x,y:y0+39,'text-anchor':'middle','font-size':13,fill:w?.code>=51?MC.ink2:MC.muted,'font-family':'var(--f-cjk)'},w?.label||'—'));
    });
   }else{
    L.wx.append(mEl('line',{x1:run.ox-10,x2:run.ox+run.len+10,y1:y0+24,y2:y0+24,stroke:MC.rule2,'stroke-dasharray':'3 4'}));
    const msg=this.wxNote||'尚未取得沿線天氣',wbox=Math.min(run.len,13*msg.length+34),mid=run.ox+run.len/2;
    L.wx.append(mEl('rect',{x:mid-wbox/2,y:y0+11,width:wbox,height:26,fill:MC.panel}));
    L.wx.append(mEl('circle',{cx:mid-wbox/2+12,cy:y0+24,r:3.5,fill:MC.yellow}));
    L.wx.append(mEl('text',{x:mid-wbox/2+24,y:y0+29,'font-size':13,fill:MC.ink2,'font-family':'var(--f-cjk)'},msg));
   }
  }
 }
 // trains: [{no,dir:'N'|'S',km,dwell}]; own: {no,dir,km,dwell,label,paused,arrived,stops:[km],destKm}|null
 update(trains,own){
  this.layout();
  const L=this.static,G=this.G;for(const k of ['occ','lead','train','tag'])L[k].replaceChildren();
  for(const run of this.runs)run.trains=[];
  const all=own?[...trains,{...own,own:true}]:trains;
  for(const t of all){const run=this.runFor(t.km,t.dwell);run.trains.push({...t,s:this.sOf(run,t.km)});}
  this.ownGlide=null;
  for(const run of this.runs){
   for(const side of ['N','S']){
    const items=run.trains.filter(t=>t.dir===side).sort((a,b)=>a.s-b.s);
    for(const t of items){t.w=run.axis==='h'?(t.own?this.ownTagWidth(t):G.tagW):(t.own?Math.max(42,t.no.length*8.8+16):G.tagH);}
    const gap=6,lo=-G.zh+2,hi=run.len+G.zh-2,blocks=items.map(t=>({ts:[t]}));
    const width=b=>b.ts.reduce((a,t)=>a+t.w,0)+gap*(b.ts.length-1);
    const left=b=>{let o=0,sum=0;for(const t of b.ts){sum+=t.s-(o+t.w/2);o+=t.w+gap;}return Math.min(Math.max(sum/b.ts.length,lo),hi-width(b));};
    for(let merged=true;merged;){merged=false;for(let i=0;i<blocks.length-1;i++){if(left(blocks[i])+width(blocks[i])+gap>left(blocks[i+1])){blocks[i].ts.push(...blocks[i+1].ts);blocks.splice(i+1,1);merged=true;break;}}}
    for(const b of blocks){let x=left(b);for(const t of b.ts){t.c=x+t.w/2;x+=t.w+gap;}}
   }
   this.drawDynamic(run,own);
  }
 }
 ownTagWidth(t){const numW=9+t.no.length*8.8;return Math.round(numW+14+[...t.label].length*14.2+10);}
 drawDynamic(run,own){
  const {ids,s,G}=run,h=run.axis==='h',L=this.static,out=this.out,occ=new Map(),JG=1.6;
  for(const t of run.trains){
   const side=t.dir,col=t.own?MC.own:MC.red;
   if(t.dwell){const i=ids.findIndex(x=>x.id===t.dwell);if(i>=0){occ.set(run.term(ids[i])?`z${i}${side}`:`l${i}${side}`,col);continue;}}
   for(let i=0;i<ids.length;i++)if(Math.abs(t.s-s[i])<=G.zh)occ.set(`z${i}${side}`,col);
   for(let i=0;i<ids.length-1;i++){const a=s[i]+G.zh,b=s[i+1]-G.zh;if(t.s>a&&t.s<b){const nb=run.blocks(ids[i],ids[i+1]);occ.set(`b${i}.${Math.min(nb-1,Math.floor((t.s-a)/(b-a)*nb))}${side}`,col);}}
  }
  for(const [key,col] of occ){
   const m=/^([zlb])(\d+)(?:\.(\d+))?([NS])$/.exec(key),kind=m[1],i=+m[2],off=m[4]==='N'?G.g:-G.g;
   if(kind==='z'){const st=ids[i],t=run.term(st),a=t&&i===0?s[i]-12:s[i]-G.zh,b=t&&i===ids.length-1?s[i]+12:s[i]+G.zh;this.line(run,L.occ,a+JG,off,b-JG,off,col,3.6);}
   else if(kind==='l'){const lo=off+Math.sign(off)*G.L,pts=[this.P(run,s[i]-G.zh+JG,off),this.P(run,s[i]-G.lh,lo),this.P(run,s[i]+G.lh,lo),this.P(run,s[i]+G.zh-JG,off)];
    L.occ.append(mEl('polyline',{points:pts.map(p=>p.join(',')).join(' '),fill:'none',stroke:col,'stroke-width':3.6,'stroke-linejoin':'round'}));}
   else{const k=+m[3],a=s[i]+G.zh,b=s[i+1]-G.zh,nb=run.blocks(ids[i],ids[i+1]);this.line(run,L.occ,a+(b-a)*k/nb+JG,off,a+(b-a)*(k+1)/nb-JG,off,col,3.6);}
  }
  for(const t of run.trains){
   const sign=t.dir==='N'?1:-1,dir=t.dir==='N'?-1:1;
   const st=t.dwell&&this.si[t.dwell],trackOff=st&&!run.term(st)?sign*(G.g+G.L):sign*G.g;
   const len=t.own?20:15,th=t.own?4.6:3.6;
   const nose=this.P(run,t.s+dir*len/2,trackOff),n1=this.P(run,t.s+dir*(len/2-5),trackOff+th),n2=this.P(run,t.s+dir*(len/2-5),trackOff-th),t1=this.P(run,t.s-dir*len/2,trackOff+th),t2=this.P(run,t.s-dir*len/2,trackOff-th);
   const path=mEl('path',{d:`M${nose}L${n1}L${t1}L${t2}L${n2}Z`,fill:t.own?(t.paused?MC.bg:MC.own):MC.ink,stroke:t.own&&t.paused?MC.own:MC.bg,'stroke-width':t.own&&t.paused?1.6:1.4,'stroke-linejoin':'round'});
   L.train.append(path);
   if(t.own&&!t.dwell&&!t.paused)this.ownGlide={run,path,s:t.s};
   const tw=t.own||h?t.w:G.tagW,tH=t.own?24:G.tagH,c=t.c;
   const [cx,cy]=this.P(run,c,sign*(out+(h?tH:tw)/2)),bend=Math.abs(c-t.s)>1;
   const pts=bend?[this.P(run,t.s,trackOff+sign*(th+2)),this.P(run,t.s,sign*(out-12)),this.P(run,c,sign*(out-4)),this.P(run,c,sign*out)]:[this.P(run,t.s,trackOff+sign*(th+2)),this.P(run,t.s,sign*out)];
   L.lead.append(mEl('polyline',{points:pts.map(p=>p.join(',')).join(' '),fill:'none',stroke:t.own?MC.own:'#4A5664','stroke-width':1,'stroke-linejoin':'round'}));
   this.tag(L.tag,cx,cy,tw,tH,t,h?'h':'v');
  }
  if(own&&own.destKm!=null&&!own.arrived){
   const kmLo=ids[0].km,kmHi=ids.at(-1).km,from=Math.min(Math.max(own.km,kmLo),kmHi),to=Math.min(Math.max(own.destKm,kmLo),kmHi),forward=own.dir==='S'?1:-1;
   if((to-from)*forward>0.3){
    const ro=own.dir==='N'?G.g-(h?7:8):-Math.max(G.g-(h?7:8),h?20:26),inRun=own.km>=kmLo-1e-6&&own.km<=kmHi+1e-6;
    const sA=this.sOf(run,from)+(inRun?forward*12:0),sB=this.sOf(run,to),[x1,y1]=this.P(run,sA,ro),[x2,y2]=this.P(run,sB,ro);
    L.lead.append(mEl('line',{x1,y1,x2,y2,stroke:MC.own,'stroke-width':1.4,opacity:.75}));
    for(const km of own.stops||[]){if((km-own.km)*forward<=0.3||km<kmLo||km>kmHi)continue;const [x,y]=this.P(run,this.sOf(run,km),ro);L.lead.append(mEl('circle',{cx:x,cy:y,r:2.6,fill:MC.own,stroke:MC.panel2,'stroke-width':1}));}
   }
  }
 }
 tag(g,cx,cy,w,hgt,t,orient){
  if(t.own){
   const fill=t.paused?MC.bg:MC.own,ink=t.paused?MC.own:MC.ownInk;
   if(orient==='h'){
    const x0=cx-w/2,numW=9+t.no.length*8.8;
    g.append(mEl('rect',{x:x0,y:cy-hgt/2,width:w,height:hgt,rx:2,fill,stroke:t.paused?MC.own:null}));
    g.append(mEl('text',{x:x0+9,y:cy+5.5,'font-size':16,'font-weight':600,fill:ink,'font-family':'var(--f-num)'},t.no));
    g.append(mEl('line',{x1:x0+numW+5,x2:x0+numW+5,y1:cy-hgt/2+5,y2:cy+hgt/2-5,stroke:ink,opacity:.35}));
    g.append(mEl('text',{x:x0+numW+13,y:cy+5,'font-size':14,'font-weight':500,fill:ink,'font-family':'var(--f-cjk)'},t.label));
   }else{
    g.append(mEl('rect',{x:cx-w/2,y:cy-hgt/2,width:w,height:hgt,rx:2,fill,stroke:t.paused?MC.own:null}));
    g.append(mEl('text',{x:cx,y:cy+5.5,'text-anchor':'middle','font-size':15,'font-weight':600,fill:ink,'font-family':'var(--f-num)'},t.no));
    g.append(mEl('text',{x:cx,y:cy+hgt/2+15,'text-anchor':'middle','font-size':13,'font-weight':500,fill:MC.own,'font-family':'var(--f-cjk)'},t.label));
   }
   return;
  }
  g.append(mEl('rect',{x:cx-w/2,y:cy-hgt/2,width:w,height:hgt,rx:2,fill:MC.bg,stroke:t.dwell?MC.ink2:'#3C4855','stroke-width':1}));
  g.append(mEl('text',{x:cx,y:cy+5,'text-anchor':'middle','font-size':14,'font-weight':500,fill:MC.ink,'font-family':'var(--f-num)'},t.no));
 }
 // Per frame: slide our own train body along its run (transform only).
 glide(km){
  const o=this.ownGlide;if(!o)return;
  const d=this.sOf(o.run,km)-o.s,tr=o.run.axis==='h'?`translate(${d.toFixed(2)} 0)`:`translate(0 ${d.toFixed(2)})`;
  if(o.last!==tr){o.path.setAttribute('transform',tr);o.last=tr;}
 }
}

// ui/train-graph
// v2.0 運行圖: time across, stations at true chainage down. Background (all trains of the day, our planned and
// travelled path) is painted on one canvas at most once per minute; the overlay (now line, dots) once per second.
class TrainGraph{
 constructor(bg,fg,stations){this.bg=bg;this.fg=fg;this.st=stations;this.lineKm=stations.at(-1).referenceChainageKm;this.key='';this.box=null;}
 frame(){
  const w=Math.round(this.bg.parentElement.clientWidth),h=Math.round(this.bg.parentElement.clientHeight),dpr=Math.min(2,globalThis.devicePixelRatio||1);
  for(const c of [this.bg,this.fg]){if(c.width!==Math.round(w*dpr)||c.height!==Math.round(h*dpr)){c.width=Math.round(w*dpr);c.height=Math.round(h*dpr);c.style.width=w+'px';c.style.height=h+'px';}}
  return {w,h,dpr};
 }
 geometry(w,h,t0,t1){const L=46,R=12,T=22,B=24;return {L,R,T,B,X:t=>L+(t-t0)/(t1-t0)*(w-L-R),Y:km=>T+km/this.lineKm*(h-T-B)};}
 // fleet: compiled trains; own: {no, planned:[[t,km]], actual:[[t,km]], nodes:[[t,km]], stopIds:Set}|null
 paint({fleet,own,t0,t1,minuteKey}){
  const {w,h,dpr}=this.frame();if(w<60||h<60)return;
  const key=[w,h,dpr,t0,t1,minuteKey,own?.key||''].join('|');if(key===this.key)return;this.key=key;
  const ctx=this.bg.getContext('2d');ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,w,h);
  const g=this.box=this.geometry(w,h,t0,t1);this.t0=t0;this.t1=t1;
  ctx.font='13px "Barlow Semi Condensed","Barlow","Segoe UI",sans-serif';ctx.textBaseline='alphabetic';
  const span=t1-t0,step=span>8*3600000?3600000:span>3*3600000?1800000:600000,major=span>8*3600000?3*3600000:span>3*3600000?3600000:1800000;
  for(let t=Math.ceil(t0/step)*step;t<=t1;t+=step){
   const isMajor=((t+28800000)%major)===0,x=Math.round(g.X(t))+.5;
   ctx.strokeStyle=isMajor?MC.rule2:MC.rule;ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(x,g.T);ctx.lineTo(x,h-g.B);ctx.stroke();
   if(isMajor){ctx.fillStyle=MC.muted;ctx.textAlign='center';ctx.fillText(hhmmss(t).slice(0,5),x,h-6);}
  }
  const ownIds=own?.stopIds||new Set(),order=[...this.st].sort((a,b)=>a.referenceChainageKm-b.referenceChainageKm);let lastY=-99;
  ctx.font='13px "Noto Sans TC","PingFang TC","Microsoft JhengHei",sans-serif';
  order.forEach((s,i)=>{
   const y=Math.round(g.Y(s.referenceChainageKm))+.5;ctx.strokeStyle=MC.rule2;ctx.beginPath();ctx.moveTo(g.L,y);ctx.lineTo(w-g.R,y);ctx.stroke();
   const next=order[i+1],crowded=next&&g.Y(next.referenceChainageKm)-y<15&&ownIds.has(next.id)&&!ownIds.has(s.id);
   if(y-lastY>=15&&!crowded){ctx.fillStyle=ownIds.has(s.id)?MC.ink:MC.ink2;ctx.textAlign='right';ctx.fillText(s.labelZhTW,g.L-8,y+4.5);lastY=y;}
  });
  ctx.save();ctx.beginPath();ctx.rect(g.L,g.T-4,w-g.L-g.R,h-g.T-g.B+8);ctx.clip();
  ctx.lineWidth=1;
  for(const tr of fleet||[]){
   if(tr.no===own?.no||tr.end<t0||tr.start>t1)continue;
   tr.path??=fleetPath(tr);
   ctx.strokeStyle=tr.dir==='N'?'#3B4754':'#2C3640';ctx.beginPath();
   tr.path.forEach(([t,km],i)=>{const x=g.X(t),y=g.Y(km);i?ctx.lineTo(x,y):ctx.moveTo(x,y);});ctx.stroke();
  }
  if(own){
   const line=(pts,width,dash,alpha=1)=>{if(pts.length<2)return;ctx.globalAlpha=alpha;ctx.strokeStyle=MC.own;ctx.lineWidth=width;ctx.setLineDash(dash);ctx.beginPath();pts.forEach(([t,km],i)=>{const x=g.X(t),y=g.Y(km);i?ctx.lineTo(x,y):ctx.moveTo(x,y);});ctx.stroke();ctx.setLineDash([]);ctx.globalAlpha=1;};
   line(own.planned,1.6,[4,3],.85);line(own.actual,2.4,[]);
   for(const [t,km] of own.nodes){const x=g.X(t),y=g.Y(km);ctx.save();ctx.translate(x,y);ctx.rotate(Math.PI/4);ctx.fillStyle=MC.panel;ctx.strokeStyle=MC.own;ctx.lineWidth=1.4;ctx.fillRect(-3.5,-3.5,7,7);ctx.strokeRect(-3.5,-3.5,7,7);ctx.restore();}
  }
  ctx.restore();
 }
 overlay({now,running,ownKm}){
  const g=this.box;if(!g)return;const {w,h,dpr}=this.frame();const ctx=this.fg.getContext('2d');ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,w,h);
  if(now<this.t0||now>this.t1)return;
  const x=Math.round(g.X(now))+.5;ctx.strokeStyle=MC.ink;ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(x,g.T-6);ctx.lineTo(x,h-g.B);ctx.stroke();
  ctx.font='500 13px "Barlow Semi Condensed","Barlow","Segoe UI",sans-serif';ctx.fillStyle=MC.ink;ctx.textAlign='center';ctx.fillText(hhmmss(now).slice(0,5),Math.min(Math.max(x,g.L+16),w-g.R-16),g.T-9);
  ctx.fillStyle=MC.ink2;for(const km of running){ctx.beginPath();ctx.arc(x,g.Y(km),2.2,0,Math.PI*2);ctx.fill();}
  if(ownKm!=null){ctx.beginPath();ctx.arc(x,g.Y(ownKm),5,0,Math.PI*2);ctx.fillStyle=MC.own;ctx.fill();ctx.lineWidth=2;ctx.strokeStyle=MC.panel;ctx.stroke();}
 }
}

// online/live
function networkCaption(state){return {GOOD:'網路良好',FAIR:'網路波動',SLOW:'網路不佳',POOR:'網路糟糕',CHECKING:'連線中'}[state.level]||`無網路連線${Math.floor(state.offlineMs/1000)}秒`;}
// Right-align partial histories so the latest measurement always occupies the same column.
function pingPoints(samples){
 const values=samples.slice(-5).map(s=>s.ms);
 if(!values.length)return [];
 const low=Math.min(...values),high=Math.max(...values),span=high-low;
 return values.map((ms,i)=>({ms,x:76-18*(values.length-1-i),y:span===0?16:27-22*(ms-low)/span}));
}
class SocketNetworkMonitor {
 constructor(env=globalThis){this.env=env;this.clock=()=>env.performance.now();this.socket=null;this.pending=null;this.enabled=false;this.level='CHECKING';this.rtt=null;this.lastSuccessWall=null;this.lastError=null;this.offlineAt=null;this.bytes=0;this.samples=[];this.timer=null;this.connectTimer=null;this.seq=0;this.callback=null;this.lastStart=-Infinity;}
 state(){return {level:this.level,offlineMs:this.offlineAt===null?0:Math.max(0,this.clock()-this.offlineAt)};}
 start(callback){this.callback=callback;this.resume();}
 signal(){this.callback?.();}
 fail(reason,since=this.clock()){this.samples=[];this.level='OFFLINE';this.rtt=null;this.offlineAt??=since;this.lastError=reason;this.signal();}
 offline(){this.env.clearTimeout(this.timer);this.disconnect();this.fail('裝置已離線');}
 schedule(delay=5000){this.env.clearTimeout(this.timer);if(this.enabled)this.timer=this.env.setTimeout(()=>this.tick(),delay);}
 tick(){
  if(!this.enabled||this.pending)return;
  if(!this.socket||this.socket.readyState!==1){if(!this.socket)this.connect();return;}
  const started=this.clock(),id=String(++this.seq);this.lastStart=started;
  const timer=this.env.setTimeout(()=>{if(this.pending?.id!==id)return;this.pending=null;this.fail('WebSocket 回應逾時',started);const socket=this.socket;this.socket=null;socket?.close();this.schedule(0);},10000);
  this.pending={id,started,timer};try{this.socket.send(JSON.stringify({id}));this.bytes+=id.length+9;}catch{this.env.clearTimeout(timer);this.pending=null;this.fail('WebSocket 傳送失敗');this.disconnect();this.schedule();}
 }
 connect(){
  if(!this.enabled)return;if(this.env.navigator?.onLine===false){this.offline();return;}let ws;
  try{ws=new this.env.WebSocket(ENV.wsUrl);this.socket=ws;}catch{this.fail('無法建立 WebSocket');this.schedule();return;}
  this.connectTimer=this.env.setTimeout(()=>{if(this.socket!==ws||ws.readyState===1)return;this.socket=null;ws.close();this.fail('WebSocket 建連逾時');this.schedule();},10000);
  ws.onopen=()=>{if(this.socket!==ws)return;this.env.clearTimeout(this.connectTimer);this.tick();};
  ws.onmessage=e=>{if(this.socket!==ws||!this.pending)return;let message;try{message=JSON.parse(e.data);}catch{return;}const p=this.pending;if(message?.id!==p.id)return;this.env.clearTimeout(p.timer);this.pending=null;const elapsed=this.clock()-p.started;
   if(!Number.isFinite(elapsed)||elapsed<0||elapsed>=10000){this.fail('WebSocket 回應逾時',p.started);}
   else{
    this.lastSuccessWall=Date.now();
    this.samples.push({ms:elapsed,at:this.lastSuccessWall});
    if(this.samples.length>5)this.samples.shift();
    this.rtt=this.samples.reduce((sum,sample)=>sum+sample.ms,0)/this.samples.length;
    this.level=latencyLevel(this.rtt);this.offlineAt=null;this.lastError=null;
    this.bytes+=String(e.data).length;this.signal();
   }
   this.schedule(Math.max(0,5000-(this.clock()-p.started)));
  };
  ws.onerror=()=>{if(this.socket!==ws)return;this.disconnect();this.fail('WebSocket 連線錯誤');this.schedule();};
  ws.onclose=()=>{if(this.socket!==ws)return;this.env.clearTimeout(this.connectTimer);if(this.pending){this.env.clearTimeout(this.pending.timer);this.pending=null;}this.socket=null;if(this.enabled){this.fail('WebSocket 已中斷');this.schedule();}};
 }
 disconnect(){this.env.clearTimeout(this.connectTimer);if(this.pending)this.env.clearTimeout(this.pending.timer);this.pending=null;const ws=this.socket;this.socket=null;ws?.close();}
 suspend(){this.enabled=false;this.env.clearTimeout(this.timer);this.disconnect();this.samples=[];this.rtt=null;if(this.offlineAt===null)this.level='CHECKING';this.signal();}
 resume(){if(this.enabled&&this.socket)return;this.enabled=true;this.env.clearTimeout(this.timer);if(this.offlineAt===null)this.level='CHECKING';this.connect();}
}
function weatherSlot(now){return Math.floor((now-60000)/900000)*900000;}
function weatherSlotText(slot){return new Date(slot+28800000).toISOString().slice(0,16);}
class QuarterHourWeather {
 constructor(){this.lastAttempt=0;this.nextAttempt=0;this.busy=false;this.state='尚未取得';this.bytes=0;this.targetSlot=null;this.lastSatisfiedSlot=null;this.failures=0;this.timer=null;this.fetcher=(...args)=>fetch(...args);}
 async update(stations,online=true,fetcher=this.fetcher,now=Date.now(),force=false){
  if(this.busy||(!force&&now<this.nextAttempt))return null;this.busy=true;this.lastAttempt=now;const target=weatherSlot(now);this.targetSlot=target;const ac=new AbortController(),timer=setTimeout(()=>ac.abort(),10000);
  try{const r=await fetcher(weatherUrl(stations),{signal:ac.signal,credentials:'omit',cache:'no-store'});if(!r.ok)throw Error('HTTP '+r.status);const text=await r.text();this.bytes+=new TextEncoder().encode(text).length;const rows=normalizeWeather(JSON.parse(text),stations,now);const wanted=weatherSlotText(target),fresh=rows.every(w=>w.dataTime.slice(0,16)>=wanted);this.failures=0;
   if(fresh){this.lastSatisfiedSlot=target;this.nextAttempt=target+900000+60000;this.state='已更新 '+wanted.slice(11);}else{this.nextAttempt=now+60000;this.state='等待 '+wanted.slice(11)+'；60秒後重試';}return rows;
  }catch(e){this.failures++;this.nextAttempt=now+60000;this.state=e.name==='AbortError'?'逾時；60秒後重試':'未取得；60秒後重試';return null;}finally{clearTimeout(timer);this.busy=false;}
 }
}

// online/http-ping
// v2.0: HTTP round-trip fallback with the same surface as SocketNetworkMonitor.
// Used where WebSocket to /network-ws is unavailable (e.g. inside a Claude artifact): it times a tiny
// no-store GET of ./health.txt on the page's own origin every 5 s, 10 s timeout, last 5 samples.
class HttpNetworkMonitor {
 constructor(env=globalThis){this.env=env;this.clock=()=>env.performance.now();this.enabled=false;this.level='CHECKING';this.rtt=null;this.lastSuccessWall=null;this.lastError=null;this.offlineAt=null;this.bytes=0;this.samples=[];this.timer=null;this.pending=null;this.seq=0;this.callback=null;this.method='HTTP';}
 state(){return {level:this.level,offlineMs:this.offlineAt===null?0:Math.max(0,this.clock()-this.offlineAt)};}
 start(callback){this.callback=callback;this.resume();}
 signal(){this.callback?.();}
 fail(reason,since=this.clock()){this.samples=[];this.level='OFFLINE';this.rtt=null;this.offlineAt??=since;this.lastError=reason;this.signal();}
 offline(){this.env.clearTimeout(this.timer);this.abort();this.fail('裝置已離線');}
 schedule(delay=5000){this.env.clearTimeout(this.timer);if(this.enabled)this.timer=this.env.setTimeout(()=>this.tick(),delay);}
 abort(){if(this.pending){this.env.clearTimeout(this.pending.timer);try{this.pending.ac?.abort();}catch{}this.pending=null;}}
 async tick(){
  if(!this.enabled||this.pending)return;
  if(this.env.navigator?.onLine===false){this.offline();return;}
  const id=++this.seq,started=this.clock(),ac=typeof this.env.AbortController==='function'?new this.env.AbortController():null;
  const timer=this.env.setTimeout(()=>{if(this.pending?.id!==id)return;this.abort();this.fail('HTTP 回應逾時',started);this.schedule();},10000);
  this.pending={id,started,timer,ac};
  try{
   const url=new URL('./health.txt?probe='+id+'-'+Math.floor(started),this.env.location.href);
   const r=await this.env.fetch(url.href,{cache:'no-store',credentials:'omit',signal:ac?.signal});
   const text=await r.text();
   if(this.pending?.id!==id)return;
   this.env.clearTimeout(timer);this.pending=null;
   if(!r.ok||!text.startsWith('thsr-ok'))throw Error('HTTP '+r.status);
   const elapsed=this.clock()-started;
   if(!Number.isFinite(elapsed)||elapsed<0||elapsed>=10000){this.fail('HTTP 回應逾時',started);}
   else{
    this.lastSuccessWall=Date.now();this.bytes+=text.length+200;
    this.samples.push({ms:elapsed,at:this.lastSuccessWall});if(this.samples.length>5)this.samples.shift();
    this.rtt=this.samples.reduce((s,x)=>s+x.ms,0)/this.samples.length;
    this.level=latencyLevel(this.rtt);this.offlineAt=null;this.lastError=null;this.signal();
   }
   this.schedule(Math.max(0,5000-(this.clock()-started)));
  }catch(e){
   if(this.pending?.id===id){this.env.clearTimeout(timer);this.pending=null;}
   else if(this.pending)return;
   this.fail('HTTP 量測失敗：'+(e?.message||e));this.schedule();
  }
 }
 suspend(){this.enabled=false;this.env.clearTimeout(this.timer);this.abort();this.samples=[];this.rtt=null;if(this.offlineAt===null)this.level='CHECKING';this.signal();}
 resume(){if(this.enabled)return;this.enabled=true;this.env.clearTimeout(this.timer);if(this.offlineAt===null)this.level='CHECKING';this.tick();}
}

// data/timetable
const THSR_IDS=['Nangang','Taipei','Banqiao','Taoyuan','Hsinchu','Miaoli','Taichung','Changhua','Yunlin','Chiayi','Tainan','Zuoying'];
const TDX_IDS=['0990','1000','1010','1020','1030','1035','1040','1043','1047','1050','1060','1070'];
function normalizeTrainNo(value){const v=String(value??'').trim();if(!/^\d{1,4}$/.test(v))throw Error('車次請輸入 1–4 位數字');return String(Number(v));}
function scheduleDate(value){if(!/^\d{4}-\d{2}-\d{2}$/.test(value))throw Error('日期格式錯誤');const t=new Date(value+'T04:00:00Z');if(!Number.isFinite(t.getTime())||t.toISOString().slice(0,10)!==value)throw Error('日期不存在');return t;}
function timeSeconds(text){if(!/^([01]\d|2[0-3]):[0-5]\d(?::[0-5]\d)?$/.test(text))throw Error('時刻格式錯誤：'+text);const [h,m,s=0]=text.split(':').map(Number);return h*3600+m*60+s;}
function clockParts(seconds){if(seconds<0||seconds>=259200)throw Error('時刻跨日範圍錯誤');const n=seconds%86400;return {time:[Math.floor(n/3600),Math.floor(n%3600/60),n%60].map(v=>String(v).padStart(2,'0')).join(':'),day:Math.floor(seconds/86400)};}
function reestimateRow(row){
 if(row.fieldSource?.arrival!=='estimated_dwell'||!row.publishedDeparture)return row;
 if(!Number.isInteger(row.dwellSeconds)||row.dwellSeconds<0||row.dwellSeconds>3600)throw Error('估計停站秒數需為 0–3600 整數');
 const a=clockParts(timeSeconds(row.publishedDeparture)+(row.publishedDepartureDay||0)*86400-row.dwellSeconds);
 return {...row,arrival:a.time,arrivalDay:a.day};
}
function validateSnapshot(input){
 if(!input||input.schemaVersion!==1||!Array.isArray(input.trains)||input.trains.length<1||input.trains.length>20000)throw Error('班表快照格式／筆數錯誤');
 for(const key of ['scheduleVersion','sourceName','sourceURL','verifiedAt','sourceUpdatedAt','validFrom'])if(typeof input[key]!=='string'||!input[key]||input[key].length>1000)throw Error('班表缺來源欄位 '+key);
 if(!/^https:\/\//.test(input.sourceURL)||!Number.isFinite(Date.parse(input.verifiedAt)))throw Error('班表來源或查核時間錯誤');
 scheduleDate(input.validFrom);if(input.validUntil){scheduleDate(input.validUntil);if(input.validUntil<input.validFrom)throw Error('班表有效期錯誤');}
 for(const t of input.trains){
  normalizeTrainNo(t.trainNo);if(!['tdx_daily','tdx_general','thsrc_daily','thsrc_general','thsrc_pdf'].includes(t.sourceKind))throw Error('來源類型錯誤');
  if(t.serviceDate)scheduleDate(t.serviceDate);
  if(t.sourceKind.endsWith('_daily')&&!t.serviceDate)throw Error('每日班表缺營運日期');
  if(!Array.isArray(t.daysOfWeek)||!t.daysOfWeek.length||new Set(t.daysOfWeek).size!==t.daysOfWeek.length||t.daysOfWeek.some(d=>!Number.isInteger(d)||d<1||d>7))throw Error('行駛日錯誤');
  for(const k of ['validFrom','validUntil'])if(t[k])scheduleDate(t[k]);
  if(t.cancelled===true){if(!t.serviceDate)throw Error('停駛記錄必須指定日期');continue;}
  if(!Array.isArray(t.stops)||t.stops.length<2||t.stops.length>12)throw Error('停站數錯誤');
  let prev=-1,lastPos=null,dir=0;
  for(const [i,s]of t.stops.entries()){
   const pos=THSR_IDS.indexOf(s.stationId);if(pos<0)throw Error('未知站點');
   if(lastPos!==null){const d=Math.sign(pos-lastPos);if(d===0||(dir&&dir!==d))throw Error('站序重複或反向');dir=d;}lastPos=pos;
   if(i===0&&!s.departure||i===t.stops.length-1&&!s.arrival)throw Error('始終點到發語義錯誤');
   for(const kind of ['arrival','departure'])if(s[kind]){const day=s[kind+'DayOffset']??0;if(!Number.isInteger(day)||day<0||day>2)throw Error('跨日錯誤');const n=timeSeconds(s[kind])+day*86400;if(n<prev)throw Error('時刻倒退');prev=n;}
   if(t.sourceKind!=='thsrc_pdf'&&i>0&&i<t.stops.length-1&&(!s.arrival||!s.departure))throw Error('TDX 中途站缺到發');
  }
  if(t.direction&&t.direction!==(dir>0?'southbound':'northbound'))throw Error('方向不符');
  if(t.excludedDates){if(!Array.isArray(t.excludedDates)||t.excludedDates.length>1000)throw Error('例外日期錯誤');t.excludedDates.forEach(scheduleDate);}
 }
 if(input.completeDailyDates){if(!Array.isArray(input.completeDailyDates)||input.completeDailyDates.length>1000)throw Error('完整日別日期錯誤');input.completeDailyDates.forEach(scheduleDate);}
 return JSON.parse(JSON.stringify(input));
}
function lookupSchedule(snapshots,date,trainNo,origin,destination){
 const day=scheduleDate(date).getUTCDay()||7,id=normalizeTrainNo(trainNo);let matches=[],seen=false,outOfRange=false;
 const dailyAuthoritative=snapshots.find(db=>db.completeDailyDates?.includes(date)&&date>=db.validFrom&&(!db.validUntil||date<=db.validUntil));
 for(const db of dailyAuthoritative?[dailyAuthoritative]:snapshots){
  const candidates=db.trains.filter(t=>normalizeTrainNo(t.trainNo)===id);if(candidates.length)seen=true;
  if(date<db.validFrom||db.validUntil&&date>db.validUntil){if(candidates.length)outOfRange=true;continue;}
  for(const t of candidates){if(dailyAuthoritative&&t.serviceDate!==date)continue;if(t.validFrom&&date<t.validFrom||t.validUntil&&date>t.validUntil)continue;if(t.serviceDate?t.serviceDate!==date:!t.daysOfWeek.includes(day))continue;if(t.excludedDates?.includes(date))continue;
   matches.push({train:t,snapshot:db,priority:t.serviceDate?4:t.sourceKind.endsWith('_general')?3:1});}
 }
 if(!matches.length)return {status:outOfRange?'OUT_OF_RANGE':seen||dailyAuthoritative?'NOT_RUNNING':'NOT_FOUND'};
 const p=Math.max(...matches.map(x=>x.priority));matches=matches.filter(x=>x.priority===p);const preferred=matches[0].snapshot;matches=matches.filter(x=>x.snapshot===preferred);
 if(matches.length!==1)return {status:'AMBIGUOUS',variants:matches.length};
 const m=matches[0];if(m.train.cancelled)return {status:'NOT_RUNNING'};
 const a=m.train.stops.findIndex(s=>s.stationId===origin),b=m.train.stops.findIndex(s=>s.stationId===destination);
 if(a<0||b<0||a>=b)return {status:'NOT_SERVED',...m};
 return {status:'FOUND',...m,stops:m.train.stops.slice(a,b+1),stale:date>(m.snapshot.verifiedThrough||m.snapshot.verifiedAt.slice(0,10)),regular:!m.train.serviceDate};
}
function scheduleRows(result,dwell=120,overrides={}){
 if(result.status!=='FOUND')throw Error('查無適用班表');
 return result.stops.map(shiftTimetableStop).map((s,i,all)=>{
  const dw=overrides[s.stationId]??dwell;if(!Number.isInteger(dw)||dw<0||dw>3600)throw Error('停站秒數需為 0–3600 整數');
  const row={stationId:s.stationId,dwellSeconds:dw,fieldSource:{},sourceUpdatedAt:result.snapshot.sourceUpdatedAt};
  if(s.departure){row.publishedDeparture=s.departure;row.publishedDepartureDay=s.departureDayOffset??0;}
  if(i<all.length-1){row.departure=s.departure;row.departureDay=s.departureDayOffset??0;row.fieldSource.departure=result.train.sourceKind==='thsrc_pdf'?'thsrc_pdf_departure':result.train.sourceKind;}
  if(i>0){
   if(s.arrival){row.arrival=s.arrival;row.arrivalDay=s.arrivalDayOffset??0;row.fieldSource.arrival=result.train.sourceKind==='thsrc_pdf'?'thsrc_pdf_terminal_arrival':result.train.sourceKind;}
   else{const a=clockParts(timeSeconds(s.departure)+(s.departureDayOffset??0)*86400-dw);row.arrival=a.time;row.arrivalDay=a.day;row.fieldSource.arrival='estimated_dwell';}
  }
  if(s.arrival&&s.departure)row.dwellSeconds=timeSeconds(s.departure)+(s.departureDayOffset??0)*86400-timeSeconds(s.arrival)-(s.arrivalDayOffset??0)*86400;
  return row;
 });
}
function importTDX(raw,meta){
 const list=Array.isArray(raw)?raw:raw.TrainTimetables||raw.GeneralTrainTimetables||raw.DailyTrainTimetables;if(!Array.isArray(list))throw Error('找不到 TDX 班表陣列');
 const trains=list.map(r=>{
  const g=r.GeneralTimetable||r;const info=g.GeneralTrainInfo||r.DailyTrainInfo||r.TrainInfo||{};
  const date=r.TrainDate||g.TrainDate;const sd=g.ServiceDay||r.ServiceDay;
  if(!date&&!sd)throw Error('TDX 定期表缺 ServiceDay，不能假設每日開行');
  const days=date?[1,2,3,4,5,6,7]:['Monday','Tuesday','Wednesday','Thursday','Friday','Saturday','Sunday'].flatMap((k,i)=>Number(sd[k])===1?[i+1]:[]);
  let prev=-1,offset=0;
  const stops=[...(g.StopTimes||r.StopTimes||[])].sort((a,b)=>a.StopSequence-b.StopSequence).map((s,i,a)=>{
   const id=THSR_IDS[TDX_IDS.indexOf(s.StationID)];if(!id)throw Error('未知 TDX StationID '+s.StationID);
   const out={stationId:id};for(const k of ['arrival','departure']){const v=s[k==='arrival'?'ArrivalTime':'DepartureTime'];if(v&&!(i===0&&k==='arrival')&&!(i===a.length-1&&k==='departure')){const n=timeSeconds(v);if(n+offset*86400<prev)offset++;out[k]=v;out[k+'DayOffset']=offset;prev=n+offset*86400;}}
   return out;
  });
  return {trainNo:String(info.TrainNo||r.TrainNo||''),sourceKind:date?'tdx_daily':'tdx_general',...(date?{serviceDate:date}:{}),daysOfWeek:days,direction:THSR_IDS.indexOf(stops.at(-1)?.stationId)>THSR_IDS.indexOf(stops[0]?.stationId)?'southbound':'northbound',stops};
 });
 return validateSnapshot({...meta,schemaVersion:1,trains});
}

// data/thsrc-official
// v2.1.1: the v1.x way of getting one exact service day, done again from the reader's own browser.
// 台灣高鐵官網「時刻表與票價查詢」 is asked once for every pair of the twelve stations as a round trip
// (66 requests). The outward list gives the southbound trains from the northern station to the
// southern one, the return list the northbound trains back. A train's departure at every stop comes
// from the pairs that start there and its arrival from the pairs that end there, so the union rebuilds
// each train's full stop list for that day. The page sends a plain form post, as the site's own page does.
// Whether the browser may read the answer is the site's decision (cross-site reading); when it may not,
// the very first request fails and nothing more is sent.
const THSRC_BASE='https://www.thsrc.com.tw';
const THSRC_CODES=['NanGang','TaiPei','BanQiao','TaoYuan','XinZhu','MiaoLi','TaiZhong','ZhangHua','YunLin','JiaYi','TaiNan','ZuoYing'];
const officialStatus={state:'idle',date:null,detail:'',at:0,requests:0,trains:0};
function thsrcItems(table){const t=table?.TrainItem||table?.TrainItems||table?.Items||[];return Array.isArray(t)?t:[];}
function thsrcLast(list){let best=null;for(const it of list){const v=thsrcHM(it.DepartureTime);if(v&&(!best||v>best))best=v;}return best;}
function thsrcHM(v){const m=/^(\d{1,2}):(\d{2})/.exec(String(v||'').trim());return m?m[1].padStart(2,'0')+':'+m[2]:null;}
async function thsrcPair(fetcher,date,a,b,time){
 const slash=date.replaceAll('-','/');
 const body=new URLSearchParams({SearchType:'R',Lang:'TW',StartStation:THSRC_CODES[a],EndStation:THSRC_CODES[b],OutWardSearchDate:slash,OutWardSearchTime:time.out,ReturnSearchDate:slash,ReturnSearchTime:time.back,DiscountType:''});
 let response;
 try{response=await fetcher(THSRC_BASE+'/TimeTable/Search',{method:'POST',body,credentials:'omit',cache:'no-store',signal:AbortSignal.timeout(20000)});}
 catch(e){const x=Error(e?.name==='TimeoutError'?'官網回應逾時':'瀏覽器沒有讀到官網的回應（多半是官網不允許其他網站讀取，也可能是網路中斷）');x.blocked=e?.name!=='TimeoutError';throw x;}
 if(!response.ok)throw Error('官網回應 HTTP '+response.status);
 let j;try{j=await response.json();}catch{throw Error('官網回應不是班表資料');}
 if(j?.success===false)throw Error('官網查詢未成功');
 const d=j?.data||j?.Data||j;
 return {south:thsrcItems(d?.DepartureTable),north:thsrcItems(d?.DestinationTable||d?.ReturnTable)};
}
function buildOfficialDay(date,answers,now=Date.now()){
 const trains=new Map();
 const note=(dir,item,from,to)=>{
  let no;try{no=normalizeTrainNo(item.TrainNumber??item.TrainNo);}catch{return;}
  const dep=thsrcHM(item.DepartureTime),arr=thsrcHM(item.DestinationTime??item.ArrivalTime);
  if(!dep||!arr)return;
  const key=dir+'|'+no,t=trains.get(key)||{dir,no,dep:{},arr:{}};
  t.dep[from]=dep;t.arr[to]=arr;trains.set(key,t);
 };
 for(const {a,b,south,north} of answers){for(const it of south)note('S',it,THSR_IDS[a],THSR_IDS[b]);for(const it of north)note('N',it,THSR_IDS[b],THSR_IDS[a]);}
 const weekday=((new Date(date+'T12:00:00+08:00').getUTCDay()+6)%7)+1,out=[];let incomplete=0;
 const sec=v=>{const [h,m]=v.split(':').map(Number);return h*3600+m*60;};
 for(const t of trains.values()){
  const order=t.dir==='S'?THSR_IDS:[...THSR_IDS].reverse(),at=order.filter(s=>t.dep[s]||t.arr[s]);
  if(at.length<2){incomplete++;continue;}
  const stops=[];let prev=-1,day=0,ok=true;
  at.forEach((s,k)=>{
   const row={stationId:s},first=k===0,last=k===at.length-1;
   for(const kind of ['arrival','departure']){
    if(kind==='arrival'&&first||kind==='departure'&&last)continue;
    const v=kind==='arrival'?t.arr[s]:t.dep[s];if(!v){ok=false;continue;}
    let x=sec(v)+day*86400;if(x<prev){day++;x+=86400;}
    prev=x;row[kind]=v;if(day)row[kind+'DayOffset']=day;
   }
   stops.push(row);
  });
  if(!ok){incomplete++;continue;}
  out.push({trainNo:t.no,direction:t.dir==='S'?'southbound':'northbound',serviceDate:date,daysOfWeek:[weekday],sourceKind:'thsrc_daily',stops});
 }
 if(out.length<100)throw Error('只拼出 '+out.length+' 班，官網回應可能不完整');
 if(incomplete>out.length*0.05)throw Error(incomplete+' 班停靠時刻不完整');
 out.sort((x,y)=>Number(x.trainNo)-Number(y.trainNo));
 const iso=new Date(now).toISOString();
 return {schemaVersion:1,scheduleVersion:'THSRC-'+date+'-'+iso,sourceName:'台灣高鐵官網（十二站逐站到發查詢）',sourceURL:THSRC_BASE+'/ArticleContent/a3b630bb-1066-4352-a1ef-58c7b4e8ef7c',sourceUpdatedAt:iso.slice(0,10),verifiedAt:iso,validFrom:date,validUntil:date,verifiedThrough:date,completeDailyDates:[date],coverage:'complete_service_day',trains:out};
}
async function fetchOfficialDay(date,{fetcher=fetch,now=Date.now(),parallel=3}={}){
 Object.assign(officialStatus,{state:'running',date,detail:'',at:now,requests:0,trains:0});
 try{
  // The first pair decides two things: whether this browser may read the answers at all, and whether
  // the site answers with the whole day or only a window after the asked time (then later windows are asked too).
  const time={out:'00:00',back:'00:00'};
  const first=await thsrcPair(fetcher,date,0,11,time);officialStatus.requests++;
  const dayLong=list=>(thsrcLast(list)||'')>='22:00';
  const windowed=!(dayLong(first.south)&&dayLong(first.north));
  async function pair(a,b){
   const got={a,b,south:[],north:[]},seen=new Set();
   let t={out:'00:00',back:'00:00'};
   for(let round=0;round<(windowed?30:1);round++){
    const r=round===0&&a===0&&b===11?first:await thsrcPair(fetcher,date,a,b,t);if(!(round===0&&a===0&&b===11))officialStatus.requests++;
    let fresh=0;
    for(const [dir,list] of [['south',r.south],['north',r.north]])for(const it of list){const k=dir+(it.TrainNumber??it.TrainNo);if(!seen.has(k)){seen.add(k);got[dir].push(it);fresh++;}}
    if(!windowed||!fresh)break;
    const next=list=>{const v=thsrcLast(list);if(!v)return '23:59';const [h,m]=v.split(":").map(Number),x=h*60+m;return x>=24*60?'23:59':String(Math.floor(x/60)).padStart(2,'0')+':'+String(x%60).padStart(2,'0');};
    t={out:r.south.length?next(r.south):'23:59',back:r.north.length?next(r.north):'23:59'};
    if(t.out==='23:59'&&t.back==='23:59')break;
   }
   return got;
  }
  const jobs=[];for(let a=0;a<12;a++)for(let b=a+1;b<12;b++)jobs.push([a,b]);
  const answers=[];let next=0;
  await Promise.all(Array.from({length:parallel},async()=>{while(next<jobs.length){const [a,b]=jobs[next++];answers.push(await pair(a,b));}}));
  const snapshot=validateServiceDay(buildOfficialDay(date,answers,now),date);
  Object.assign(officialStatus,{state:'ok',trains:snapshot.trains.length,at:Date.now()});
  return snapshot;
 }catch(error){
  Object.assign(officialStatus,{state:error.blocked?'blocked':'failed',detail:error.message||'官網查詢失敗',at:Date.now()});
  throw error;
 }
}


// data/tdx-browser
// v2.1.2: 交通部運輸資料流通服務平臺 (TDX) DailyTimetable read straight from this browser, without a key.
// One request returns the whole day. TDX allows a small number of keyless requests from each address
// per day, so a device reads each date at most once every six hours (the freshness rule in getServiceDay).
const TDX_DAILY='https://tdx.transportdata.tw/api/basic/v2/Rail/THSR/DailyTimetable/TrainDate/';
const tdxStatus={state:'idle',date:null,detail:'',at:0,trains:0};
async function fetchTdxDay(date,{fetcher=fetch,now=Date.now()}={}){
 Object.assign(tdxStatus,{state:'running',date,detail:'',at:now,trains:0});
 try{
  let r;
  try{r=await fetcher(TDX_DAILY+encodeURIComponent(date)+'?%24format=JSON',{headers:{Accept:'application/json'},credentials:'omit',cache:'no-store',signal:AbortSignal.timeout(25000)});}
  catch(e){const x=Error('瀏覽器沒有讀到 TDX 的回應（可能是網路中斷，或 TDX 不允許本站讀取）');x.blocked=e instanceof TypeError;throw x;}
  if(r.status===429)throw Error('TDX 今天的免金鑰查詢次數已用完（HTTP 429）');
  if(!r.ok)throw Error('TDX 回應 HTTP '+r.status);
  const raw=await r.json();
  const list=Array.isArray(raw)?raw:raw.TrainTimetables||raw.DailyTrainTimetables||[];
  if(!list.length)throw Error('TDX 沒有這一天的班表');
  const updated=list.map(x=>x.UpdateTime).filter(Boolean).sort().at(-1)||new Date(now).toISOString();
  const iso=new Date(now).toISOString();
  const snapshot=validateServiceDay(importTDX(list,{scheduleVersion:'TDX-'+date+'-'+updated,sourceName:'交通部運輸資料流通服務平臺（TDX，由這台裝置讀取）',
   sourceURL:'https://tdx.transportdata.tw/',sourceUpdatedAt:updated.slice(0,10),verifiedAt:iso,validFrom:date,validUntil:date,verifiedThrough:date,completeDailyDates:[date],coverage:'complete_service_day'}),date);
  if(snapshot.trains.length<100)throw Error('TDX 只回了 '+snapshot.trains.length+' 班，不像完整的一天');
  Object.assign(tdxStatus,{state:'ok',trains:snapshot.trains.length,at:Date.now()});
  return snapshot;
 }catch(error){
  Object.assign(tdxStatus,{state:error.blocked?'blocked':'failed',detail:error.message||'TDX 查詢失敗',at:Date.now()});
  throw error;
 }
}

// data/service-day
const dayRequests=new Map(),dayRecords=new Map(),dayFailures=new Map();
function freshDay(record,now=Date.now()) {
 return record&&Number.isFinite(record.checkedAt)&&now>=record.checkedAt&&now-record.checkedAt<6*3600000;
}
function validateServiceDay(input,date) {
 if(input?.validFrom!==date||input?.validUntil!==date||!input.completeDailyDates?.includes(date)||input.trains?.some(t=>t.serviceDate!==date))throw Error('每日班表服務日期不符');
 return validateSnapshot(input);
}
async function getServiceDay(date,{load,save,fetcher=fetch,now=Date.now(),force=false,official=false}={}) {
 if(dayRequests.has(date))return dayRequests.get(date);
 const pending=(async()=>{
  let saved=dayRecords.get(date);
  if(!saved&&load){
   try{const r=await load(date);if(r){validateServiceDay(r.snapshot,date);saved=r;dayRecords.set(date,r);}}catch{}
  }
  // A day already read from the official site stays for six hours; a day from this site's file is
  // replaced as soon as the official lookup may run again (half an hour after it last failed).
  const wantOfficial=official&&(force||!['blocked','failed'].includes(officialStatus.state)||now-officialStatus.at>1800000);
  const wantTdx=official&&(force||!['blocked','failed'].includes(tdxStatus.state)||now-tdxStatus.at>1800000);
  // A day that came from the official site or from TDX (here or in this site's file) is already exact.
  const live=String(saved?.snapshot?.sourceName||'').startsWith('台灣高鐵官網')||saved?.snapshot?.trains?.[0]?.sourceKind==='tdx_daily';
  if(!force&&freshDay(saved,now)&&(live||!(wantOfficial||wantTdx)))return {snapshot:saved.snapshot};
  if(!force&&(dayFailures.get(date)||0)>now)return {snapshot:saved?.snapshot,error:'暫時無法更新'};
  try{
   // v2.1.1: first the official site, read from this browser (the v1.x order); v2.1.2 adds TDX; then this site's own day file.
   let snapshot=null;
   if(wantOfficial){try{snapshot=await fetchOfficialDay(date,{fetcher,now});}catch{}}
   // v2.1.2: then TDX, read from this browser without a key.
   if(!snapshot&&wantTdx){try{snapshot=await fetchTdxDay(date,{fetcher,now});}catch{}}
   if(!snapshot){
    const response=await fetcher('./api/timetable/'+encodeURIComponent(date)+'.json',{cache:'no-store',signal:AbortSignal.timeout(25000)});
    if(!response.ok)throw Error(official&&(tdxStatus.detail||officialStatus.detail)?(tdxStatus.detail||officialStatus.detail):'班表服務暫時無法提供這一天的資料');
    snapshot=validateServiceDay(await response.json(),date);
   }
   const record={checkedAt:Math.min(now,Date.parse(snapshot.verifiedAt)),snapshot};
   dayRecords.set(date,record);dayFailures.delete(date);
   try{await save?.(date,record);}catch{}
   return {snapshot};
  }catch(error){dayFailures.set(date,now+60000);return {snapshot:saved?.snapshot,error:error.message||'暫時無法更新'};}
 })();
 dayRequests.set(date,pending);
 try{return await pending;}finally{dayRequests.delete(date);}
}

// app
const $=id=>document.getElementById(id);
const DATA=window.APP_DATA,stations=DATA.stations.stations,stationById=new Map(stations.map(s=>[s.id,s]));
const ENV=detectEnvironment();
const route={coordinates:DATA.osm.route};route.arcs=arcTable(route.coordinates);
function geometryStations(raw){if(!raw?.geometryVersion)return stations;if(raw.geometryVersion!==DATA.osm.version)throw Error('不支援此旅程的軌道資料版本');return DATA.osm.stations;}
function compileAppTrip(raw,corrections=[]){return compileTrip(raw,geometryStations(raw),corrections);}
function tripStations(){return geometryStations(app.raw);}
// v2.0: the map and the mimic always use the current OSM chainage; legacy trips are converted with photoKm().
function routeForTrip(){route.anchors=DATA.osm.stations.map(s=>{const a=DATA.osm.anchors.find(a=>a.id===s.id);return {km:s.referenceChainageKm,arc:route.arcs[a.index]};});}
function photoKm(km){
 if(!app.raw||app.raw.geometryVersion===DATA.osm.version)return km;
 const old=tripStations(),current=DATA.osm.stations;
 let i=1;while(i<old.length-1&&old[i].referenceChainageKm<km)i++;
 const f=(km-old[i-1].referenceChainageKm)/(old[i].referenceChainageKm-old[i-1].referenceChainageKm);
 return current[i-1].referenceChainageKm+f*(current[i].referenceChainageKm-current[i-1].referenceChainageKm);
}
const app={db:null,trip:null,raw:null,control:{corrections:[],pausedAt:null},settings:normalizePreferences({},stations.map(s=>s.id)),weather:[],history:[],mediaHistory:[],story:null,storyCycle:0,trigger:null,demo:false,demoNow:null,storageError:null,swState:ENV.serviceWorker?'未準備':'託管環境不提供離線快取',lastWall:Date.now(),lastMono:performance.now(),clockWarning:false,sysLog:[],wakeError:null};
const pipeline=new MotionPipeline(),motion=new MotionController(pipeline),net=ENV.websocket?new SocketNetworkMonitor():new HttpNetworkMonitor(),weatherProvider=new QuarterHourWeather();
let scheduleInputTimer,draftRevision=0,scheduleGeneration=0,endpointsChosen=false,availableTermini=null,activeDay=null;
let lastSensorMetrics=-Infinity,sensorMetrics=null,lastCurvePaint=-Infinity;
let lastClockSecond,lastSlowPaint=-Infinity,lastFastPaint=-Infinity;
let editorBase=null,reviewControl=null;
let editorDirty=false,editorSchedule=null,importedSnapshot=null;
let toastTimer,formDraft=[],reviewTrip=null,waveWindow=10,wakeLock=null,renderedMap=false,progressKey=null,weatherTimer=null,wakeWanted=true,wakePending=false,sensorGestureAttempt=false;
let offlineBusy=false;
let lastActivation=-Infinity,rafCalls=0,rafRate=0,renderCost=0;
let frameCount=0,frameAt=performance.now(),displayFps=0,lastFrame=null,lastDemoFrame=null,lastSlow=0;
let mimic=null,graph=null,graphFull=false,fleetCache={date:null,key:'',fleet:[]},eventCache={key:'',list:[]},ownPathCache={key:'',value:null};
function set(id,value){const n=$(id);if(n&&n.textContent!==String(value))n.textContent=value;}
function setHTML(id,html){const n=$(id);if(n&&n._html!==html){n.innerHTML=html;n._html=html;}}
const photoURL=p=>'.'+p.src;
function esc(s){return String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));}
function toast(message){set('toast',message);$('toast').hidden=false;clearTimeout(toastTimer);toastTimer=setTimeout(()=>$('toast').hidden=true,5500);}
function elem(tag,text,cls){const n=document.createElement(tag);if(text!=null)n.textContent=text;if(cls)n.className=cls;return n;}
async function persist(store,key,value){if(!app.db){app.storageError='儲存不可用，請匯出備份';return;}try{await dbPut(app.db,store,key,value);}catch{app.storageError='儲存失敗／空間不足，請匯出備份';toast(app.storageError);}}
function wallNow(){return app.demo?app.demoNow:Date.now();}
function unique(){return globalThis.crypto?.randomUUID?.()||Date.now().toString(36)+'-'+Math.random().toString(36).slice(2);}
function lowMotion(){return app.settings.lowPower||matchMedia?.('(prefers-reduced-motion: reduce)').matches;}
function logSystem(kind,who,text,src='系統'){app.sysLog.push({t:Date.now(),kind,who,text,src});if(app.sysLog.length>60)app.sysLog.shift();}
const WEEKDAYS='日一二三四五六';
function weekday(date){return '週'+WEEKDAYS[new Date(Date.parse(date+'T12:00:00+08:00')).getUTCDay()];}
function clockText(ms){const s=Math.max(0,Math.ceil(ms/1000)),h=Math.floor(s/3600),m=Math.floor(s/60)%60,r=s%60,p=n=>String(n).padStart(2,'0');return h?h+':'+p(m)+':'+p(r):p(m)+':'+p(r);}
function signed(v,d){return v==null||!Number.isFinite(v)?'—':(v>0?'+':v<0?'−':'')+Math.abs(v).toFixed(d);}
function makeOptions(select,value,allow){select.replaceChildren();stations.filter(s=>!allow||allow(s)).forEach(s=>{const o=elem('option',s.labelZhTW);o.value=s.id;select.append(o);});if(value)select.value=value;}
function daySelect(value,label){const s=document.createElement('select');s.setAttribute('aria-label',label);for(let d=Math.min(0,value||0);d<=Math.max(2,value||0);d++){const o=elem('option',d?(d>0?'+':'')+d+'日':'當日');o.value=d;s.append(o);}s.value=value||0;return s;}
function timeInput(value,label){const input=document.createElement('input');input.type='time';input.step='1';input.value=value||'';input.setAttribute('aria-label',label);return input;}
function invalidateReview(){reviewTrip=null;$('review').hidden=true;$('startTrip').hidden=true;$('reviewBtn').hidden=false;}
function readRows(){
 return [...$('stopRows').children].map(row=>{
  const obj={...JSON.parse(row.dataset.meta),stationId:row.querySelector('[data-station-select]')?.value||row.dataset.station};
  for(const node of row.querySelectorAll('[data-field]')){
   obj[node.dataset.field]=node.type==='number'||node.tagName==='SELECT'?Number(node.value):node.value;
  }
  if(obj.arrival&&obj.departure){
   obj.dwellSeconds=timeSeconds(obj.departure)-timeSeconds(obj.arrival)+86400*((obj.departureDay||0)-(obj.arrivalDay||0));
  }
  return obj;
 });
}
function renderRows(){const rows=$('stopRows');rows.replaceChildren();formDraft.forEach((s,i)=>{
 const row=elem('div',null,'stop-row');row.dataset.station=s.stationId;row.dataset.meta=JSON.stringify({fieldSource:s.fieldSource||{},publishedDeparture:s.publishedDeparture,publishedDepartureDay:s.publishedDepartureDay,sourceUpdatedAt:s.sourceUpdatedAt});
 if(i===0||i===formDraft.length-1){row.append(elem('span',stationById.get(s.stationId)?.labelZhTW||'未知','station-lock'));}
 else{const sel=document.createElement('select');makeOptions(sel,s.stationId);sel.dataset.stationSelect='1';sel.setAttribute('aria-label','停靠車站');sel.onchange=()=>{row.dataset.station=sel.value;row.dataset.meta=JSON.stringify({fieldSource:{arrival:'ticket_manual',departure:'ticket_manual'}});editorDirty=true;for(const k of ['arrival','departure']){const n=row.querySelector('[data-field='+k+']');if(n)n.setAttribute('aria-label',stationById.get(sel.value).labelZhTW+(k==='arrival'?'到站':'發車'));}};row.append(sel);}
 for(const kind of ['arrival','departure']){const box=elem('div',null,'timefield');const applicable=kind==='arrival'?i>0:i<formDraft.length-1;if(applicable){const input=timeInput(s[kind],stationById.get(s.stationId)?.labelZhTW+(kind==='arrival'?'到站':'發車'));input.dataset.field=kind;const day=daySelect(s[kind+'Day'],kind+' 跨日');day.dataset.field=kind+'Day';box.append(input,day);const label=s.fieldSource?.[kind];if(label)box.append(elem('small',sourceLabel(label),'field-source'+(label==='estimated_dwell'?' estimated':'')));for(const node of [input,day])node.oninput=()=>{const meta=JSON.parse(row.dataset.meta);meta.fieldSource[kind]='ticket_manual';row.dataset.meta=JSON.stringify(meta);const lab=box.querySelector('.field-source');if(lab){lab.textContent='車票／手動';lab.className='field-source';}};}else box.append(elem('span','—','muted'));row.append(box);}
 const dw=document.createElement('input');dw.type='number';dw.min=0;dw.max=3600;dw.value=s.dwellSeconds??$('dwell').value;dw.dataset.field='dwellSeconds';dw.setAttribute('aria-label','本站停站秒數');
 const terminal=i===0||i===formDraft.length-1;
 dw.disabled=terminal||(s.fieldSource?.arrival!=='estimated_dwell'&&s.fieldSource?.departure!=='estimated_departure'&&!!s.departure);
 if(terminal)dw.value='';
 const field=k=>row.querySelector('[data-field='+k+']');
 dw.oninput=()=>{
  try{
   const meta=JSON.parse(row.dataset.meta),seconds=dw.valueAsNumber;
   if(!Number.isInteger(seconds)||seconds<0||seconds>3600)return;
   if(meta.fieldSource.arrival==='estimated_dwell'&&field('departure')?.value){
    const updated=reestimateRow({...meta,dwellSeconds:seconds,publishedDeparture:field('departure').value,publishedDepartureDay:Number(field('departureDay').value)});
    field('arrival').value=updated.arrival;field('arrivalDay').value=updated.arrivalDay;
   }else if(meta.fieldSource.departure==='estimated_departure'&&field('arrival')?.value){
    const d=clockParts(timeSeconds(field('arrival').value)+86400*Number(field('arrivalDay').value)+seconds);
    field('departure').value=d.time;field('departureDay').value=d.day;
   }
  }catch(e){set('formError',e.message);}
 };
 row.append(dw);
 row.addEventListener('input',event=>{
  if(terminal||event.target===dw)return;
  const arr=field('arrival').value,dep=field('departure').value;
  if(!arr||!dep)return;
  const source=JSON.parse(row.dataset.meta).fieldSource;
  dw.disabled=source.arrival!=='estimated_dwell'&&source.departure!=='estimated_departure';
  const span=timeSeconds(dep)-timeSeconds(arr)+86400*(Number(field('departureDay').value)-Number(field('arrivalDay').value));
  dw.value=span>=0?span:'';
 });
 const remove=elem('button','×','remove');remove.type='button';remove.setAttribute('aria-label','移除停靠站');remove.disabled=i===0||i===formDraft.length-1;remove.onclick=()=>{editorDirty=true;draftRevision++;formDraft=readRows();formDraft.splice(i,1);renderRows();invalidateReview();};row.append(remove);rows.append(row);
 });invalidateReview();}
function endpointsChanged(){endpointsChosen=true;scheduleGeneration++;draftRevision++;if(editorDirty){invalidateReview();set('scheduleStatus','已保留手動時刻。上下站已改變；請核對停站，或按「依日期／車次帶入」重建草稿。');return;}formDraft=[{stationId:$('origin').value},{stationId:$('destination').value}];renderRows();autoSchedule(false);}
function openEditor(){
 const r=app.demo?null:app.raw;$('serviceDate').value=r?.serviceDate||taipeiDate();$('trainNo').value=r?.trainNo||'';makeOptions($('origin'),r?.boardingStationId||'Taipei');makeOptions($('destination'),r?.alightingStationId||'Zuoying');$('dwell').value=r?.dwellDefault??120;$('maxKmh').value=r?.model?.maxKmh??300;endpointsChosen=!!r;availableTermini=null;$('useTermini').hidden=true;
 editorBase=r?app.trip:null;formDraft=r?editableStops(app.trip):[{stationId:$('origin').value},{stationId:$('destination').value}];$('confirmDwell').checked=false;set('formError','');editorDirty=!!r;editorSchedule=r?.scheduleSource||null;renderRows();showScheduleStatus();$('editor').showModal();autoSchedule(false);
}
function gatherTrip(){return {schemaVersion:1,geometryVersion:DATA.osm.version,serviceDate:$('serviceDate').value,trainNo:$('trainNo').value.trim(),boardingStationId:$('origin').value,alightingStationId:$('destination').value,dwellDefault:Number($('dwell').value),scheduleSource:editorSchedule,stops:readRows(),model:{maxKmh:Number($('maxKmh').value)}};}
function reviewSchedule(){try{const edit=prepareTripEdit(gatherTrip(),editorBase,app.control),r=edit.raw,t=compileAppTrip(r,edit.control.corrections);reviewControl=edit.control;if((t.stops.some(s=>s.estimatedDeparture)||r.stops.some(s=>s.fieldSource?.arrival==='estimated_dwell'))&&!$('confirmDwell').checked)throw Error('請核對以上時刻與停站秒數，並勾選確認。');reviewTrip=t;const box=$('review');box.replaceChildren(elem('strong',`${t.origin.labelZhTW} → ${t.destination.labelZhTW} · 約 ${kmLabel(t.distanceKm)} km`),elem('p',`${r.serviceDate}　${r.trainNo} 次　${hhmmss(t.start)} → ${hhmmss(t.end)} · 區間曲線已計算`));const ss=stations.filter(s=>s.orderSouthbound>=Math.min(t.origin.orderSouthbound,t.destination.orderSouthbound)&&s.orderSouthbound<=Math.max(t.origin.orderSouthbound,t.destination.orderSouthbound));if(t.dir<0)ss.reverse();ss.forEach(s=>{const stop=t.stops.find(p=>p.id===s.id);box.append(elem('span',s.labelZhTW+(stop?` ${[stop.arr!==null?'到 '+hhmmss(stop.arr):'',stop.dep!==null?(stop.estimatedDeparture?'估發 ':'發 ')+hhmmss(stop.dep):''].filter(Boolean).join('／')}`:' 通過'),stop?'review-station':'review-station pass-station'));});box.hidden=false;$('startTrip').hidden=false;$('reviewBtn').hidden=true;set('formError','');}catch(e){invalidateReview();set('formError',e.message);}}
async function startRealTrip(){
 if(!reviewTrip)return;
 const raw=reviewTrip.raw,same=!!raw.tripUniqueId;
 await applyTrip({...raw,tripUniqueId:raw.tripUniqueId||unique()},false,reviewControl,same);
 $('editor').close();toast(same?'旅程已更新':'旅程已建立');
}
async function applyTrip(raw,demo=false,control={corrections:[],pausedAt:null},preserve=false){
 app.trip=compileAppTrip(raw,control.corrections);app.raw=raw;app.control=control;app.demo=demo;routeForTrip();
 if(!preserve){app.story=null;app.storyCycle=0;app.trigger=null;app.clockWarning=false;}
 if(!demo){
  if(app.db){try{await saveJourney(app.db,raw,control);}catch{app.storageError='行程儲存失敗，請匯出備份';toast(app.storageError);}}
  else app.storageError='儲存不可用，請匯出備份';
  if(!preserve)await persist('settings','story-'+raw.tripUniqueId,null);
 }
 renderedMap=false;progressKey=null;lastCurvePaint=-Infinity;render();
}
function renderPhoto(photo){
 if(!photo)return;
 app.story=photo;
 const image=$('storyImg');
 const swap=()=>{image.src=photoURL(photo);image.alt=photo.caption;image.classList.remove('swap');};
 if(image.getAttribute('src')&&!lowMotion()&&image.getAttribute('src')!==photoURL(photo)){image.classList.add('swap');setTimeout(swap,200);}else swap();
 const kind=({landmark:'地標',street:'街景',satellite:'衛星影像'}[photo.kind]||'沿線');
 setHTML('storyCategory',`<span>沿線風景　${esc(kind)}　${esc(photo.place||'')}</span><span class="num">${photo.km.toFixed(1)} km</span>`);
 set('storyTitle',photo.title);set('storyText',photo.caption);
 const source=$('storySource');source.replaceChildren();
 for(const [label,url] of [[photo.credit,photo.sourceUrl],[photo.license,photo.licenseUrl]]){
  if(!label)continue;
  if(source.childNodes.length)source.append(document.createTextNode(' · '));
  if(url&&ENV.kind!=='artifact'){const a=elem('a',label);a.href=url;a.title=label;a.target='_blank';a.rel='noopener noreferrer';source.append(a);}
  else source.append(document.createTextNode(label));
 }
 logSystem('sys','照片',photo.title);
}
function pickStory(manual=false){
 const view=app.trip?evaluateTrip(app.trip,wallNow(),app.control):null;
 const km=view?photoKm(view.km):0;
 if(!manual&&app.story&&!photoDue(app.trigger,km))return;
 const ends=app.trip?[photoKm(app.trip.origin.referenceChainageKm),photoKm(app.trip.destination.referenceChainageKm)]:[0,DATA.osm.lengthKm];
 const photo=choosePhoto(DATA.photos,km,{manual,currentId:app.story?.id,recent:app.mediaHistory,start:Math.min(...ends)-1,end:Math.max(...ends)+1});
 if(!photo)return;
 if(!manual||!app.trigger)app.trigger=nextPhotoTrigger(km);
 app.mediaHistory=[...app.mediaHistory.filter(id=>id!==photo.id),photo.id].slice(-60);
 renderPhoto(photo);
 if(app.trip&&!app.demo){
  persist('recentSeen','media',app.mediaHistory);
  persist('settings','story-'+app.raw.tripUniqueId,{id:photo.id,trigger:app.trigger});
 }
}
function svgNode(name,attrs={},text){const e=document.createElementNS('http://www.w3.org/2000/svg',name);Object.entries(attrs).forEach(([k,v])=>{if(v!=null)e.setAttribute(k,v);});if(text!=null)e.textContent=text;return e;}

/* ── map (GIS inset) ── */
let mapState=null;
function buildMap(){
 const svg=$('map'),W=Math.round(svg.clientWidth),H=Math.round(svg.clientHeight);if(W<40||H<40)return;
 svg.replaceChildren();svg.setAttribute('viewBox',`0 0 ${W} ${H}`);routeForTrip();
 const lat0=23.7,k=Math.cos(lat0*Math.PI/180),bb={x0:119.95,x1:122.05,y0:21.88,y1:25.32};
 const sc=Math.min((W-16)/((bb.x1-bb.x0)*k),(H-30)/(bb.y1-bb.y0)),offX=(W-(bb.x1-bb.x0)*k*sc)/2+(W>280?-12:0),offY=10;
 const pr=([lon,lat])=>[offX+(lon-bb.x0)*k*sc,offY+(bb.y1-lat)*sc];
 for(const poly of DATA.osm.land){const step=poly.length>4000?6:poly.length>500?2:1;let d='';for(let i=0;i<poly.length;i+=step){const [x,y]=pr(poly[i]);d+=(i?'L':'M')+x.toFixed(1)+' '+y.toFixed(1);}svg.append(svgNode('path',{d:d+'Z',fill:'#121A22',stroke:'#2A3541','stroke-width':1}));}
 let d='';route.coordinates.forEach((p,i)=>{if(i%2&&i!==route.coordinates.length-1)return;const [x,y]=pr(p);d+=(d?'L':'M')+x.toFixed(1)+' '+y.toFixed(1);});
 svg.append(svgNode('path',{d,fill:'none',stroke:'#5D6976','stroke-width':1.6,'stroke-linejoin':'round'}));
 const show=new Set(H>300?['Nangang','Hsinchu','Taichung','Chiayi','Tainan','Zuoying']:['Nangang','Taichung','Chiayi','Zuoying']);
 const dyn=svgNode('g');
 for(const s of DATA.osm.stations){const [x,y]=pr([s.lon,s.lat]);svg.append(svgNode('circle',{cx:x,cy:y,r:2.6,fill:'#0E1318',stroke:'#B9C2CB','stroke-width':1.2,'data-map-station':s.id}));
  if(show.has(s.id)){const right=s.id==='Nangang';svg.append(svgNode('text',{x:right?x+7:x-7,y:y+(right?-3:4.5),'text-anchor':right?'start':'end','font-size':13,fill:'#B9C2CB','font-family':'var(--f-cjk)'},s.labelZhTW));}}
 svg.append(dyn);
 const km50=50/111.32*sc,sbx=10,sby=H-12;
 svg.append(svgNode('path',{d:`M${sbx} ${sby-4}V${sby}H${sbx+km50}V${sby-4}`,fill:'none',stroke:'#8B97A3','stroke-width':1}));
 svg.append(svgNode('text',{x:sbx+km50+6,y:sby+1,'font-size':13,fill:'#8B97A3','font-family':'var(--f-num)'},'50 km'));
 mapState={W,H,pr,dyn};renderedMap=true;
}
function renderMap(running,own){
 const svg=$('map');if(!renderedMap||!mapState||Math.round(svg.clientWidth)!==mapState.W||Math.round(svg.clientHeight)!==mapState.H)buildMap();if(!mapState)return;
 const {pr,dyn}=mapState,at=km=>pr(pointAtChainage(route,km));dyn.replaceChildren();
 for(const r of running)dyn.append(svgNode('circle',{cx:at(r.km)[0],cy:at(r.km)[1],r:1.8,fill:'#8B97A3'}));
 if(own){
  const a=own.originKm,b=own.km,n=Math.max(2,Math.ceil(Math.abs(b-a)));let d='';
  for(let i=0;i<=n;i++){const [x,y]=at(a+(b-a)*i/n);d+=(i?'L':'M')+x.toFixed(1)+' '+y.toFixed(1);}
  dyn.append(svgNode('path',{d,fill:'none',stroke:MC.own,'stroke-width':2.4,'stroke-linejoin':'round'}));
  const [ox,oy]=at(b);
  dyn.append(svgNode('circle',{cx:ox,cy:oy,r:9,fill:'none',stroke:MC.own,'stroke-width':1,opacity:.6}));
  dyn.append(svgNode('circle',{id:'trainMarker',cx:ox,cy:oy,r:4.2,fill:MC.own,stroke:MC.panel,'stroke-width':1.5}));
  dyn.append(svgNode('text',{x:ox+13,y:oy+5,'font-size':14,'font-weight':600,fill:MC.own,'font-family':'var(--f-num)'},own.no));
 }
}

/* ── weather ── */
// v2.0 (D4): WMO 85/86 are snow showers, 95–99 thunderstorms.
function weatherText(code){if(code===0)return ['☀','晴'];if(code<=3)return ['◒','多雲'];if(code<=48)return ['≋','霧'];if(code<=57)return ['☂','毛毛雨'];if(code<=67)return ['☂','雨'];if(code<=77)return ['❄','降雪'];if(code<=82)return ['☂','陣雨'];if(code<=86)return ['❄','陣雪'];return ['ϟ','雷雨'];}
function weatherForMimic(){
 if(!ENV.weather)return {wx:null,slot:'',note:'此環境封鎖外部氣象來源　沿線天氣需在自架網站開啟'};
 if(!app.weather.length)return {wx:null,slot:'',note:'沿線天氣　'+weatherProvider.state};
 const wx={};for(const w of app.weather){const v=w.values||{};wx[w.stationId]={t:v.temperature_2m??null,code:v.weather_code??null,label:v.weather_code==null?'—':weatherText(v.weather_code)[1]};}
 const newest=Math.max(...app.weather.map(w=>w.fetchedAt)),age=Date.now()-newest,time=app.weather[0].dataTime.slice(11,16);
 const slot=age>3600000?'過期 '+time:net.state().level==='OFFLINE'?'快取 '+time:time;
 return {wx,slot,note:null};
}

/* ── ride quality ── */
const sensorLabels={'needs-gesture':'點一下畫面以授權',idle:'準備中',insecure:'需要 HTTPS 安全環境',unsupported:'此瀏覽器不支援',denied:'權限未允許',listening:'等待感測資料',waiting:'等待有效事件',warming:'暖機中（5 秒）',moving:'裝置移動，暫停統計',measuring:'量測裝置振動',missing:'感測器未回報',paused:'量測已暫停',background:'背景暫停'};
function fitCanvas(canvas){const dpr=Math.min(2,devicePixelRatio||1),w=Math.round(canvas.clientWidth*dpr),h=Math.round(canvas.clientHeight*dpr);if(w>0&&h>0&&(canvas.width!==w||canvas.height!==h)){canvas.width=w;canvas.height=h;}}
function renderSensor(force=false,now=performance.now()){
 if(!ENV.motion)return;
 const update=force||!sensorMetrics||now-lastSensorMetrics>=100;
 if(update){
  lastSensorMetrics=now;sensorMetrics=pipeline.metrics(now);
  // v2.1.4: the large figure is the Richter-magnitude equivalent, aRMS is the small one, and the grade is 中央氣象署's.
  const a=sensorMetrics.accel,q=sensorMetrics.quake,level=q&&CWA_INTENSITY[q.intensity];
  set('vibration',q?q.magnitude.toFixed(2):'—');set('rideRms',a===null?'—':a.toFixed(3));
  const st=sensorMetrics.state;
  setHTML('sensorState',st==='measuring'?'':`<span class="lamp ${st==='denied'||st==='unsupported'||st==='insecure'?'r':'y'}"></span>${esc(sensorLabels[st]||st)}`);
  const tone=q?q.intensity<3?'g':q.intensity<5?'y':'r':'',verdict=$('rideVerdict');
  if(verdict.hidden!==!level)verdict.hidden=!level;if(verdict.dataset.tone!==tone)verdict.dataset.tone=tone;
  if(level){const pct=Math.round(q.position*100);set('rideLevel',level[0]+' '+level[1]);
   if($('rideBar').getAttribute('aria-valuenow')!==String(pct)){$('rideBar').setAttribute('aria-valuenow',pct);$('rideBar').firstElementChild.style.width=pct+'%';}}
  set('rideFeel',level?level[2]:'');
  set('sensorBtn',pipeline.enabled?'暫停量測':'啟用感測器');
 }
 const m=sensorMetrics,samples=m.state==='measuring'?pipeline.data:[];
 const detail=(force||$('infoDialog').open)&&$('detailWave');
 if(!detail){
  const wave=$('wave');fitCanvas(wave);
  const top=drawWave(wave,samples,10,now);
  set('waveScale',top===null?'最近 10 秒':'最近 10 秒　縱軸 0–'+top+' m/s²');
 }else{
  const scale=drawWave(detail,samples,waveWindow,now);
  if(update)set('detailMetrics',[
   sensorLabels[m.state], '原始事件 '+m.hz.toFixed(1)+' Hz，10 秒有效率 '+Math.round(m.coverage*100)+'%',
   m.quake?'芮氏規模 '+m.quake.magnitude.toFixed(2)+'（換算）　描跡最大振幅 '+Math.round(m.quake.trace).toLocaleString('en-US')+' μm':'芮氏規模 —',
   m.quake?'震度 '+CWA_INTENSITY[m.quake.intensity].slice(0,2).join(' ')+'　級內 '+Math.round(m.quake.position*100)+'%　最大加速度 '+m.quake.pga.toFixed(1)+' cm/s²　最大速度 '+m.quake.pgv.toFixed(2)+' cm/s':'震度 —',
   'aRMS '+(m.accel?.toFixed(4)??'—')+' m/s²　角速度 RMS '+(m.rot?.toFixed(3)??'—')+' °/s',
   '裝置 jerk RMS '+(m.jerk?.toFixed(3)??'—')+' m/s³',
   waveWindow+' 秒波形　縱軸 0–'+(scale??'—')+' m/s²',m.fallback?'含重力訊號經高通濾波':'使用去重力加速度'
  ].join('\n'));
 }
}

/* ── link quality ── */
let lastPingKey='';
const LEVEL_TEXT={GOOD:'良好',FAIR:'普通',SLOW:'不佳',POOR:'糟糕',CHECKING:'量測中'};
function renderNetwork(){
 const state=net.state(),n=net.samples.length;
 const caption=state.level==='OFFLINE'?networkCaption(state):n===1?'量測中（第 1 次）':LEVEL_TEXT[state.level]||state.level;
 set('network',state.level==='OFFLINE'||state.level==='CHECKING'||n===1?caption:'網路'+caption);
 set('rtt',net.rtt==null?'—':net.rtt<10?net.rtt.toFixed(1):String(Math.round(net.rtt)));
 $('netLamp').className='lamp '+({GOOD:'g',FAIR:'y',SLOW:'y',POOR:'r',OFFLINE:'r'}[state.level]||'');
 set('linkMethod',ENV.websocket?'WebSocket 往返　每 5 秒':'HTTP 往返 health.txt　每 5 秒');
 set('linkCount',n?'近 '+n+' 次':'');
 const key=net.samples.map(s=>s.at).join(',')+state.level+$('pingChart').clientWidth;if(key===lastPingKey)return;lastPingKey=key;
 const svg=$('pingChart'),W=Math.max(60,svg.clientWidth),H=Math.max(30,svg.clientHeight);svg.setAttribute('viewBox',`0 0 ${W} ${H}`);svg.replaceChildren();
 // v2.1: a small sparkline in the header, as in v1.x.
 const vals=net.samples.slice(-5).map(s=>s.ms),max=Math.max(60,...vals)*1.2,step=(W-6)/4,col={g:MC.green,y:MC.yellow,r:MC.red}[$('netLamp').className.slice(5)]||MC.faint;
 svg.append(svgNode('line',{x1:0,x2:W,y1:H-1,y2:H-1,stroke:MC.rule2,'stroke-width':1}));
 if(vals.length){const off=5-vals.length,pts=vals.map((v,i)=>[3+(i+off)*step,H-3-v/max*(H-6)]);
  if(pts.length>1)svg.append(svgNode('polyline',{points:pts.map(p=>p.map(x=>x.toFixed(1)).join(',')).join(' '),fill:'none',stroke:col,'stroke-width':1.6,'stroke-linejoin':'round','stroke-linecap':'round'}));
  const last=pts.at(-1);svg.append(svgNode('circle',{cx:last[0],cy:last[1],r:2.4,fill:col}));}
 svg.setAttribute('aria-label',vals.length?'最近 '+vals.length+' 次往返（由舊到新） '+vals.map(v=>v.toFixed(1)).join('、')+' 毫秒':'近期往返，尚無有效樣本');
}

/* ── fleet (all trains, timetable estimate) ── */
function serviceDateAt(t){return taipeiDate(t-3600000);}
function fleetFor(date){
 const key=[date,activeDay?.validFrom||'',importedSnapshot?.scheduleVersion||''].join('|');
 if(fleetCache.key!==key){let trains=[];try{trains=trainsForDate([activeDay,importedSnapshot,DATA.timetable].filter(Boolean),date);}catch{}fleetCache={key,date,fleet:compileFleet(trains,date,DATA.osm.stations)};}
 return fleetCache.fleet;
}
function ownTrainNo(){try{return normalizeTrainNo(app.raw?.trainNo);}catch{return null;}}
function ownState(v,now){
 const t=app.trip;if(!t||!v)return null;
 const km=photoKm(v.km),dir=t.dir>0?'S':'N',no=app.demo?'DEMO':app.raw.trainNo;
 let label='本列車',dwell=null;
 if(v.state==='before'){dwell=t.origin.id;label='本列車　'+hhmmss(t.start).slice(0,5)+' 發';}
 else if(v.state==='dwell'){dwell=v.recent.id;label='本列車　停站';}
 else if(v.state==='after'){dwell=t.destination.id;label='已抵達';}
 if(app.control.pausedAt!=null)label='推估已暫停';
 return {no,dir,km,dwell,label,paused:app.control.pausedAt!=null,arrived:v.state==='after',destKm:photoKm(t.destination.referenceChainageKm),originKm:photoKm(t.origin.referenceChainageKm),stops:t.stops.map(s=>photoKm(s.referenceChainageKm))};
}
function renderMimic(now,v){
 if(!mimic)return {running:[],own:null};
 const date=serviceDateAt(now),fleet=app.demo?[]:fleetFor(date);
 const w=weatherForMimic();mimic.setWeather(w.wx,w.slot,w.note);
 mimic.setNote(!app.demo&&!fleet.length?'此日期不在內建時刻表範圍　其他列車無法推估':null);
 const running=app.demo?[]:fleetAt(fleet,now,app.trip&&!app.demo?ownTrainNo():null);
 const own=ownState(v,now);
 mimic.update(running,own);
 const n=running.filter(r=>r.dir==='N').length+(own&&own.dir==='N'?1:0),s=running.filter(r=>r.dir==='S').length+(own&&own.dir==='S'?1:0);
 setHTML('counts',`運行中<b>${n+s}</b>列　北上<b>${n}</b>　南下<b>${s}</b>`);
 set('mimicNote',app.demo?'示範模式不顯示其他列車':'依時刻表推估　非即時追蹤');
 $('mimic').setAttribute('aria-label',own?`本列車 ${own.no} 次 ${v.state==='running'?v.recent.labelZhTW+'—'+v.next.labelZhTW+'間':''} ${own.km.toFixed(1)} km，時速推估 ${v.speed==null?'—':Math.round(v.speed)} km/h；全線運行中 ${n+s} 列`:`路線模擬盤：全線運行中 ${n+s} 列，依時刻表推估`);
 return {running,own,fleet};
}

/* ── cab cluster ── */
let tapeState=null,profState=null;
function buildTape(){
 const tape=$('tape'),w=Math.round(tape.clientWidth);if(w<80)return null;tape.replaceChildren();
 const max=app.raw?.model?.maxKmh??300,x=v=>1+v/300*(w-44);tape.setAttribute('viewBox',`0 0 ${w} 30`);
 tape.append(svgNode('rect',{x:1,y:6,width:x(300)-1,height:6,fill:MC.panel3}));
 const fill=svgNode('rect',{x:1,y:6,width:0,height:6,fill:MC.ink});tape.append(fill);
 for(let v=0;v<=300;v+=50){tape.append(svgNode('line',{x1:x(v),x2:x(v),y1:14,y2:v%100?17:19,stroke:MC.faint}));if(v%100===0&&v<300)tape.append(svgNode('text',{x:x(v),y:30,'text-anchor':v?'middle':'start','font-size':13,fill:MC.muted,'font-family':'var(--f-num)'},v));}
 if(max<300)tape.append(svgNode('line',{x1:x(max),x2:x(max),y1:3,y2:15,stroke:MC.green,'stroke-width':1.4}));
 tape.append(svgNode('rect',{x:x(300)+6,y:1,width:36,height:17,rx:2,fill:'none',stroke:MC.green,'stroke-width':1.2}));
 tape.append(svgNode('text',{x:x(300)+24,y:14.5,'text-anchor':'middle','font-size':14,'font-weight':600,fill:MC.green,'font-family':'var(--f-num)'},max));
 tape.append(svgNode('text',{x:x(300)+24,y:30,'text-anchor':'middle','font-size':13,fill:MC.muted,'font-family':'var(--f-cjk)'},'上限'));
 return {w,fill,x,max};
}
function profileSegment(v){const t=app.trip;if(v.segment)return {seg:v.segment,live:true};if(v.state==='dwell'){const s=t.segments.find(s=>s.from===v.recent);if(s)return {seg:s,live:false};}if(v.state==='before')return {seg:t.segments[0],live:false};return {seg:t.segments.at(-1),live:false};}
function buildProfile(seg,live){
 const svg=$('speedCurve'),W=Math.round(svg.clientWidth),H=Math.round(svg.clientHeight);if(W<80||H<40)return null;svg.replaceChildren();svg.setAttribute('viewBox',`0 0 ${W} ${H}`);
 const L=44,R=46,T=18,B=18,p=seg.profile,Dkm=Math.abs(seg.to.referenceChainageKm-seg.from.referenceChainageKm),X=km=>L+km/Dkm*(W-L-R),Y=v=>T+(1-v/300)*(H-T-B);
 for(const v of [0,150,300]){svg.append(svgNode('line',{x1:L,x2:W-R,y1:Y(v),y2:Y(v),stroke:v===300?MC.rule2:MC.rule,'stroke-dasharray':v===300?'3 3':null}));svg.append(svgNode('text',{x:L-8,y:Y(v)+4,'text-anchor':'end','font-size':13,fill:MC.muted,'font-family':'var(--f-num)'},v));}
 let d='';const N=160;
 for(let i=0;i<=N;i++){const s=sampleMotion(p,p.T*i/N);d+=(i?'L':'M')+X(s.positionMeters/1000).toFixed(1)+' '+Y(Math.min(330,s.estimatedKmh)).toFixed(1);}
 const area=d+`L${X(Dkm)} ${Y(0)}L${X(0)} ${Y(0)}Z`,id='pc'+Math.random().toString(36).slice(2,7);
 const cp=svgNode('clipPath',{id}),clip=svgNode('rect',{x:0,y:0,width:L,height:H});cp.append(clip);svg.append(cp);
 svg.append(svgNode('path',{d:area,fill:MC.own,opacity:.14,'clip-path':`url(#${id})`}));
 svg.append(svgNode('path',{d,fill:'none',stroke:live?MC.ink2:MC.faint,'stroke-width':1.3,'stroke-dasharray':'4 3'}));
 svg.append(svgNode('path',{d,fill:'none',stroke:MC.own,'stroke-width':2,'clip-path':`url(#${id})`}));
 const lo=Math.min(seg.from.referenceChainageKm,seg.to.referenceChainageKm),hi=Math.max(seg.from.referenceChainageKm,seg.to.referenceChainageKm);
 let lastLabel=X(0)+34;const endLabel=X(Dkm)-34;
 for(const st of tripStations())if(st.referenceChainageKm>lo+0.01&&st.referenceChainageKm<hi-0.01){const px=X(Math.abs(st.referenceChainageKm-seg.from.referenceChainageKm));svg.append(svgNode('line',{x1:px,x2:px,y1:Y(300)+2,y2:Y(0),stroke:MC.rule2}));if(px-lastLabel>=34&&endLabel-px>=34){svg.append(svgNode('text',{x:px,y:H-3,'text-anchor':'middle','font-size':13,fill:MC.muted,'font-family':'var(--f-cjk)'},st.labelZhTW));lastLabel=px;}}
 svg.append(svgNode('text',{x:X(0),y:H-3,'font-size':13,fill:MC.ink2,'font-family':'var(--f-cjk)'},seg.from.labelZhTW));
 svg.append(svgNode('text',{x:X(Dkm),y:H-3,'text-anchor':'end','font-size':13,fill:MC.ink2,'font-family':'var(--f-cjk)'},seg.to.labelZhTW));
 svg.append(svgNode('text',{x:L,y:12,'font-size':13,fill:MC.muted,'font-family':'var(--f-cjk)'},(W>440?`區間速度曲線　${seg.from.labelZhTW} ${hhmmss(seg.from.dep).slice(0,5)} → ${seg.to.labelZhTW} ${hhmmss(seg.to.arr).slice(0,5)}　${Dkm.toFixed(1)} km`:`區間速度曲線　${Dkm.toFixed(1)} km`)+(live?'':'　（下一區間）')));
 svg.append(svgNode('text',{x:W-R+8,y:Y(300)+4,'font-size':13,fill:MC.muted,'font-family':'var(--f-num)'},'km/h'));
 const here=svgNode('line',{x1:L,x2:L,y1:Y(300)-2,y2:Y(0),stroke:MC.own,'stroke-width':1}),dot=svgNode('circle',{cx:L,cy:Y(0),r:4.5,fill:MC.own,stroke:MC.panel,'stroke-width':2});
 svg.append(here,dot);
 return {seg,live,W,H,X,Y,clip,here,dot};
}
function renderCab(v,now){
 const t=app.trip,cab=$('cab');
 $('cabEmpty').hidden=!!t;cab.classList.toggle('paused',app.control.pausedAt!=null);
 if(!t){set('speed','—');set('calibrationNote','');return;}
 const paused=app.control.pausedAt!=null;
 set('speed',v.speed===null?'—':Math.round(v.speed));
 const ix=paused?-1:/加速/.test(v.phase)?0:/巡航|惰行/.test(v.phase)?1:/減速/.test(v.phase)?2:3;
 [...$('phase').children].forEach((e,i)=>e.classList.toggle('on',i===ix));
 set('accel',signed(v.accelerationMps2,2));set('jerk',signed(v.jerkMps3,3));
 if(!tapeState||tapeState.w!==Math.round($('tape').clientWidth)||tapeState.max!==(app.raw?.model?.maxKmh??300))tapeState=buildTape();
 if(tapeState)tapeState.fill.setAttribute('width',Math.max(0,tapeState.x(Math.min(300,v.speed||0))-1).toFixed(1));
 const est=s=>s.estimatedArrival?'推估到站':app.control.corrections.some(c=>c.stationId===s.id&&c.kind==='arrival')?'校正到站':'表定到站';
 if(v.state==='after'){set('nextLabel','目的站');set('nextName',t.destination.labelZhTW);setHTML('nextTime','已抵達');set('countdownLabel','旅程');set('countdown','00:00');set('remaining','旅程完成');}
 else if(v.state==='before'){set('nextLabel','始發站');set('nextName',t.origin.labelZhTW);setHTML('nextTime',`表定發車 <span class="num">${hhmmss(t.start)}</span>`);set('countdownLabel','距發車');set('countdown',clockText(t.start-(app.control.pausedAt??now)));set('remaining','');}
 else if(v.state==='dwell'){set('nextLabel','停靠中');set('nextName',v.recent.labelZhTW);setHTML('nextTime',`${v.recent.estimatedDeparture?'推估':'表定'}發車 <span class="num">${hhmmss(v.recent.dep)}</span>`);set('countdownLabel','距發車');set('countdown',clockText(v.recent.dep-(app.control.pausedAt??now)));setHTML('remaining',v.next?`下一站 ${esc(v.next.labelZhTW)}`:'');}
 else{set('nextLabel','下一站');set('nextName',v.next.labelZhTW);setHTML('nextTime',`${est(v.next)} <span class="num">${hhmmss(v.eta)}</span>`);set('countdownLabel','到站倒數');set('countdown',clockText(v.remainingMs));setHTML('remaining',`剩 <span class="num">${Math.abs(v.next.referenceChainageKm-v.km).toFixed(1)}</span> km`);}
 // v2.1: the destination's exit tip stays visible for the whole trip, as in v1.x.
 const tip=v.state==='after'?null:exitTipFor(app.settings,t.destination.id);
 $('exitTip').hidden=!tip;if(tip)setHTML('exitTip',`<span class="lbl">出口提示</span>${esc(t.destination.labelZhTW)} <b class="num">${tip[0]}-${tip[1]}</b> 車之間`);
 const done=t.distanceKm*v.progress,key=t.stops.map(s=>s.id).join()+t.distanceKm;
 if(progressKey!==key){progressKey=key;const o=t.origin.referenceChainageKm;setHTML('tripProg',`<div class="bar"><i id="progFill"></i>${t.stops.map(s=>`<u style="left:${(Math.abs(s.referenceChainageKm-o)/t.distanceKm*100).toFixed(2)}%"></u>`).join('')}</div><div class="row"><span>全程 <span class="num" id="progPct"></span>%</span><span><span class="num" id="progKm"></span> / ${t.distanceKm.toFixed(1)} km</span><span>時刻 <span class="num" id="progTime"></span>%</span></div>`);}
 $('progFill').style.width=(v.progress*100).toFixed(2)+'%';set('progPct',(v.progress*100).toFixed(1));set('progKm',done.toFixed(1));set('progTime',(v.timeProgress*100).toFixed(1));
 const last=app.control.corrections.at(-1);
 const relaxed=v.segment?.profile?.jerkRelaxed||v.segment?.profile?.speedLimitExceeded;
 set('calibrationNote',app.clockWarning?'裝置時鐘曾跳動，請核對時刻':last?stationById.get(last.stationId).labelZhTW+' '+(last.kind==='arrival'?'到站':'發車')+'已校正為 '+hhmmss(last.at):relaxed?'此區間時刻較緊，曲線已放寬衝擊率':'');
 const {seg,live}=profileSegment(v);
 if(!profState||profState.seg!==seg||profState.W!==Math.round($('speedCurve').clientWidth)||profState.H!==Math.round($('speedCurve').clientHeight))profState=buildProfile(seg,live);
 if(profState&&live){const sec=((app.control.pausedAt??now)-seg.from.dep)/1000,s=sampleMotion(seg.profile,Math.max(0,Math.min(seg.profile.T,sec))),x=profState.X(s.positionMeters/1000),y=profState.Y(s.estimatedKmh);
  profState.clip.setAttribute('width',x.toFixed(1));profState.here.setAttribute('x1',x.toFixed(1));profState.here.setAttribute('x2',x.toFixed(1));profState.dot.setAttribute('cx',x.toFixed(1));profState.dot.setAttribute('cy',y.toFixed(1));}
}

/* ── header, status ── */
function renderHeader(v){
 const t=app.trip,title=$('tripTitle');
 const key=t?[app.raw.trainNo,t.origin.id,t.destination.id].join():'none';
 if(title._key!==key){title._key=key;title.replaceChildren();
  if(t){const no=elem('span',app.raw.trainNo,'tn num'),ci=elem('span',' 次　','ci'),ar=elem('span',' → ','ar');title.append(no,ci,document.createTextNode(t.origin.labelZhTW),ar,document.createTextNode(t.destination.labelZhTW));}
  else title.textContent='尚未建立行程';}
 const paused=app.control.pausedAt!=null,cal=app.control.corrections.length>0;
 const trust=app.demo?['DEMO','warn','y']:paused?['推估已暫停','warn','y']:cal?['節點已校正','own','o']:['旅程推估','',''];
 $('trust').hidden=!t;$('trust').className='chip '+trust[1];$('trust').firstElementChild.className='lamp '+trust[2];set('trustText',trust[0]);
 if(t){const src=app.raw.scheduleSource;setHTML('tripSub',[`<span>${esc(app.raw.serviceDate)} ${weekday(app.raw.serviceDate)}</span>`,app.demo?'<span>示範時刻</span>':`<span class="ver-s">${src?esc((src.serviceDate?'當日班表 ':'常態時刻表 ')+src.scheduleVersion):'手動時刻'}</span>`,`<span>${t.stops.length} 個停靠站</span>`,'<span>位置為推估</span>'].join(''));}
 else setHTML('tripSub','<span>選擇日期與車次，或先試看 DEMO</span>');
 $('demoBar').hidden=!app.demo;$('board').classList.toggle('demo-mode',app.demo);
 $('anchorBtn').disabled=!t||app.demo;$('pauseBtn').disabled=!t;$('curveBtn').disabled=!t;
 set('pauseBtn',paused?'繼續推估':'暫停推估');set('editTrip',t?'編輯行程':'建立行程');
 const limits=environmentLimits(ENV);
 const swShort=app.swState==='核心快取就緒'?'已就緒':app.swState.startsWith('下載未完成')?'未完成':'準備中';
 const offline=ENV.serviceWorker?`<span title="${esc(app.swState)}">離線核心 <b>${swShort}</b>${offlinePhotos.count?'　照片 '+offlinePhotos.count+' / '+DATA.photos.length:''}</span>`:'<span>離線快取 <b>託管環境不提供</b></span>';
 const wake=!navigator.wakeLock?.request?'<span>保持醒屏 <b>此環境不支援</b></span>':`<span>保持醒屏 <b>${wakeLock?'開啟':app.wakeError?'未能啟用':'關閉'}</b></span>`;
 setHTML('sysStatus',offline+wake+'<span>位置為推估　非台灣高鐵官方產品</span>');
}
function renderClock(){
 const seconds=Math.floor(Date.now()/1000);
 if(seconds!==lastClockSecond){lastClockSecond=seconds;set('clock',hhmmss(seconds*1000));const d=taipeiDate(seconds*1000);set('clockDate',`${Number(d.slice(5,7))}月${Number(d.slice(8,10))}日 ${weekday(d)}`);}
}

/* ── operations log ── */
function tripEventList(fleet){
 const key=app.trip?[app.raw.tripUniqueId,app.raw.trainNo,JSON.stringify(app.control.corrections),fleet?.length||0,app.demo].join('|'):'';
 if(eventCache.key!==key){eventCache={key,list:app.trip?tripEvents(app.trip,tripStations(),app.control.corrections,app.demo?null:(fleet||[]).filter(f=>f.no!==ownTrainNo())):[]};}
 return eventCache.list;
}
function nowRowText(v){
 const t=app.trip;if(!t)return '尚未建立行程';
 if(v.state==='before')return '等待發車　'+t.origin.labelZhTW;
 if(v.state==='after')return '已抵達　'+t.destination.labelZhTW;
 if(v.state==='dwell')return v.recent.labelZhTW+' 停站';
 const list=tripStations(),km=v.km,dir=t.dir;let prev=v.recent,next=v.next;
 for(const s of list){const d=(s.referenceChainageKm-km)*dir;if(d<=0&&(prev===null||(s.referenceChainageKm-prev.referenceChainageKm)*dir>0))prev=s;if(d>0&&(s.referenceChainageKm-next.referenceChainageKm)*dir<0)next=s;}
 return `${prev.labelZhTW}—${next.labelZhTW}　<span class="num">${photoKm(km).toFixed(1)}</span> km`;
}
function renderLog(v,now,fleet){
 const ul=$('events'),list=tripEventList(fleet),at=app.control.pausedAt??now;
 const future=[];for(const e of list){if(e.t<=at)continue;future.push(e);if(e.kind==='arr'||e.kind==='dep'||(e.kind==='cal'&&future.length))break;if(future.length>=4)break;}
 const past=[...list.filter(e=>e.t<=at),...(app.demo?[]:app.sysLog)].sort((a,b)=>b.t-a.t);
 const row=(e,cls='')=>`<li class="${cls} ${e.kind==='cal'?'cal':e.kind==='lim'?'lim':''}"><span class="t">${hhmmss(e.t)}</span><span class="m ${e.kind}"></span><span class="x"><em>${esc(e.who)}</em>${esc(e.text)}</span><span class="s">${esc(e.src)}</span></li>`;
 const html=future.reverse().map(e=>row(e,'fut')).join('')+`<li class="now"><span class="t">${hhmmss(now)}</span><span class="m"></span><span class="x"><em>現在</em>${nowRowText(v)}</span><span class="s">${app.control.pausedAt!=null?'暫停':'推估'}</span></li>`+past.map(e=>row(e)).join('');
 const pb=ul.parentElement;
 if(ul._html!==html){ul.innerHTML=html;ul._html=html;
  pb.querySelector('.log-more')?.remove();
  const total=ul.children.length;let hidden=0;
  if(getComputedStyle(pb.closest('.panel')).height!=='auto'){const maxH=pb.clientHeight;const lis=[...ul.children];while(lis.length>2&&ul.offsetHeight>maxH-(hidden?26:0)-1){lis.pop().remove();hidden++;}if(hidden&&ul.offsetHeight>maxH-26){ul.lastElementChild?.remove();hidden++;}}
  if(hidden){const more=elem('button',`較早 ${hidden} 筆　共 ${total} 筆事件`,'log-more');more.type='button';more.onclick=showFullLog;pb.append(more);}
 }
}
function showFullLog(){
 const list=[...tripEventList(fleetCache.fleet),...app.sysLog].sort((a,b)=>b.t-a.t);
 info('運轉日誌',body=>{const box=elem('div',null,'full-log');const ul=elem('ul',null,'ev');ul.innerHTML=list.map(e=>`<li class="${e.t>wallNow()?'fut':''}"><span class="t">${hhmmss(e.t)}</span><span class="m ${e.kind}"></span><span class="x"><em>${esc(e.who)}</em>${esc(e.text)}</span><span class="s">${esc(e.src)}</span></li>`).join('');box.append(ul);body.append(box);paragraph(body,'本列車的通過、超越時刻由兩切拋物線模型與其他列車時刻表推估，非實際運轉紀錄。','fine');});
}

/* ── train graph ── */
function ownGraphPaths(now,fleet){
 const t=app.trip;if(!t)return null;
 const minute=Math.floor((app.control.pausedAt??now)/60000);
 const key=[app.raw.tripUniqueId,JSON.stringify(app.control.corrections),minute,app.demo].join('|');
 if(ownPathCache.key===key)return ownPathCache.value;
 const ref=fleet.find(f=>f.no===ownTrainNo());
 const planned=ref&&!app.demo?fleetPath(ref).filter(([tt])=>tt>=t.stops[0].plannedDep-1&&tt<=t.stops.at(-1).plannedArr+1):t.stops.flatMap(s=>[s.plannedArr!=null?[s.plannedArr,photoKm(s.referenceChainageKm)]:null,s.plannedDep!=null?[s.plannedDep,photoKm(s.referenceChainageKm)]:null].filter(Boolean));
 const actual=[],end=Math.min(app.control.pausedAt??now,t.end);
 for(let tt=t.start;tt<end;tt+=60000)actual.push([tt,photoKm(evaluateTrip(t,tt).km)]);
 if(end>t.start)actual.push([end,photoKm(evaluateTrip(t,end).km)]);
 const nodes=app.control.corrections.map(c=>{const s=t.stops.find(x=>x.id===c.stationId);return s?[c.at,photoKm(s.referenceChainageKm)]:null;}).filter(Boolean);
 ownPathCache={key,value:{no:ownTrainNo(),key,planned,actual,nodes,stopIds:new Set(t.stops.map(s=>s.id))}};
 return ownPathCache.value;
}
function renderGraph(now,fleet,running,own){
 if(!graph)return;
 const t=app.trip;let t0,t1;
 if(graphFull||!t){const day=serviceDateAt(now),base=epoch(day,'00:00');if(graphFull){t0=base+5.5*3600000;t1=base+24.75*3600000;}else{t0=Math.floor(now/600000)*600000-3600000;t1=t0+3*3600000;}}
 else{t0=t.start-20*60000;t1=t.end+20*60000;}
 set('graphSub',graphFull?'當日全部班次　全日':t?'行程時段 ±20 分　時間—里程':'目前前後　時間—里程');
 set('graphRange',graphFull?'行程時段':'全日');
 graph.paint({fleet:app.demo?[]:fleet,own:ownGraphPaths(now,fleet),t0,t1,minuteKey:Math.floor(now/60000)});
 graph.overlay({now:app.control.pausedAt??now,running:running.map(r=>r.km),ownKm:own?own.km:null});
}

/* ── render orchestration ── */
// Fast (≈10 Hz): cab numerals and the profile dot. Slow (1 Hz): mimic, log, graph, map, header, status.
function render(force=true){
 const now=wallNow(),v=app.trip?evaluateTrip(app.trip,now,app.control):null;
 renderClock();renderCab(v,now);
 if(force||performance.now()-lastSlowPaint>=1000){
  lastSlowPaint=performance.now();
  renderHeader(v);renderNetwork();
  const {running,own,fleet}=renderMimic(now,v);
  renderLog(v,now,fleet);renderGraph(now,fleet||[],running,own);renderMap(running,own);
  if(app.trip)pickStory();else if(!app.story)pickStory();
  set('storyNext',app.trigger&&app.trip&&v?`約 ${Math.max(0,app.trigger.distanceKm-Math.abs(photoKm(v.km)-app.trigger.km)).toFixed(1)} km 後自動換景`:'依里程自動換景');
 }
 return v;
}
function info(title,builder,chip){set('infoTitle',title);$('infoChip').hidden=!chip;if(chip)set('infoChip',chip);$('infoBody').replaceChildren();builder($('infoBody'));if(!$('infoDialog').open)$('infoDialog').showModal();}
function paragraph(parent,text,cls){const p=elem('p',text,cls);parent.append(p);return p;}
function infoButton(parent,text,handler,cls){const b=elem('button',text,'btn'+(cls?' '+cls:''));b.type='button';b.onclick=handler;parent.append(b);return b;}
function restoreControl(raw,stored){
 const base=compileAppTrip(raw);
 const control=controlForTrip(base,stored);
 try{return {trip:control.corrections.length?compileAppTrip(raw,control.corrections):base,control};}
 catch(error){
  if(stored?.corrections!==undefined)throw error;
  toast('舊校正與本站到發順序衝突，已恢復表定時間。');
  return {trip:base,control:{pausedAt:control.pausedAt,corrections:[]}};
 }
}
function showAnchor(){
 if(!app.trip)return;
 info('到站／發車校正',body=>{
  paragraph(body,'選擇要校正的到站或發車事件並輸入實際時刻，該段預測速度曲線會依此重算。');
  const fields=elem('div',null,'info-select'),station=document.createElement('select'),kind=document.createElement('select');
  station.id='anchorStation';kind.id='anchorEvent';
  for(const s of app.trip.stops){const option=elem('option',s.labelZhTW);option.value=s.id;station.append(option);}
  const v=evaluateTrip(app.trip,wallNow(),app.control);
  station.value=(v.state==='dwell'?v.recent:v.next||v.recent).id;
  for(const [label,input] of [['停靠站',station],['校正事件',kind]]){const l=elem('label',label);l.append(input);fields.append(l);}
  body.append(fields);
  const date=document.createElement('input');date.id='anchorDate';date.type='date';
  const clock=timeInput('','校正時間（時分秒）');clock.id='anchorTime';
  const offset=document.createElement('input');offset.id='anchorSeconds';offset.type='number';offset.step='1';offset.min='-86400';offset.max='86400';
  // #anchorStatus keeps the text "表定 HH:MM:SS　目前 HH:MM:SS" (e2e); the strip shows it as three cells.
  const strip=elem('div',null,'cmp'),status=elem('span',null,'cmp-pair');status.id='anchorStatus';const targetCell=elem('div',null,'d');strip.append(status,targetCell);
  const neighbor=elem('p','','fine');neighbor.id='anchorNeighbor';
  const rule=paragraph(elem('div'),'','fine');
  const nodes=elem('div',null,'nodes');nodes.style.setProperty('--n',app.trip.stops.length);
  const errorBox=elem('p','','warning');errorBox.setAttribute('role','alert');
  const eventStop=()=>app.trip.stops.find(s=>s.id===station.value);
  const baseTime=()=>eventStop()[kind.value==='arrival'?'plannedArr':'plannedDep'];
  function writeClock(at){date.value=taipeiDate(at);clock.value=hhmmss(at);}
  function target(){try{return epoch(date.value,clock.value);}catch{return null;}}
  function syncOffset(){const at=target();offset.value=at==null?'':String(Math.round((at-baseTime())/1000));paintStatus();}
  date.oninput=clock.oninput=syncOffset;
  offset.oninput=()=>{const value=offset.valueAsNumber;if(Number.isInteger(value)&&Math.abs(value)<=86400){writeClock(baseTime()+value*1000);paintStatus();}};
  function paintStatus(){
   const s=eventStop(),current=kind.value==='arrival'?s.arr:s.dep,at=target();
   status.replaceChildren();
   for(const [label,val,sep] of [['表定',baseTime(),''],['目前',current,'　']]){
    const cell=elem('div');if(sep)cell.append(elem('span',sep,'sep0'));cell.append(elem('span',label,'lbl'));cell.append(document.createTextNode(' '));cell.append(elem('b',val==null?'—':hhmmss(val)));status.append(cell);
   }
   targetCell.replaceChildren(elem('span','校正為','lbl'),elem('b',at==null?'—':hhmmss(at)));
   const dwell=Math.round((s.plannedDep-s.plannedArr)/1000);
   rule.textContent=s.plannedArr!=null&&s.plannedDep!=null?`若只校正到站且晚於發車，發車會順延以保留停站 ${dwell} 秒，並標示為推估；若只校正發車且早於到站，到站同樣前移。兩者都校正時以輸入為準。`:'';
  }
  function refreshDelta(){
   const s=eventStop(),arrival=kind.value==='arrival',current=arrival?s.arr:s.dep,i=app.trip.stops.indexOf(s);
   writeClock(current);syncOffset();errorBox.textContent='';
   const neighbors=[];
   if(arrival&&i>0){const prev=app.trip.stops[i-1];neighbors.push(prev.labelZhTW+'發車 '+hhmmss(prev.dep));}
   if(arrival&&s.dep!==null)neighbors.push(s.labelZhTW+'發車 '+hhmmss(s.dep));
   if(!arrival&&s.arr!==null)neighbors.push(s.labelZhTW+'到站 '+hhmmss(s.arr));
   if(!arrival&&i+1<app.trip.stops.length){const next=app.trip.stops[i+1];neighbors.push(next.labelZhTW+'到站 '+hhmmss(next.arr));}
   neighbor.textContent='相鄰時刻　'+neighbors.join('　·　');
   paintNodes();
  }
  function paintNodes(){
   nodes.replaceChildren();const nowT=wallNow();
   for(const s of app.trip.stops){
    const n=elem('button',null,'node'+(s.id===station.value?' sel':'')+((s.dep??s.arr)<=nowT?' done':''));n.type='button';n.append(elem('b',s.labelZhTW));
    for(const [k,val,est] of [['arrival',s.arr,s.estimatedArrival],['departure',s.dep,s.estimatedDeparture]]){
     const c=app.control.corrections.some(x=>x.stationId===s.id&&x.kind===k);n.append(elem('span',val==null?'—':hhmmss(val).slice(0,5),'num'+(c?' c':est?' e':'')));
    }
    n.onclick=()=>{station.value=s.id;refreshKind();};nodes.append(n);
   }
  }
  function refreshKind(){
   const s=eventStop(),prev=kind.value;kind.replaceChildren();
   for(const [key,label,val] of [['arrival','到站',s.arr],['departure','發車',s.dep]]){
    if(val!==null){const option=elem('option',label);option.value=key;kind.append(option);}
   }
   if([...kind.options].some(o=>o.value===prev))kind.value=prev;
   if(v.state==='dwell'&&s.id===v.recent.id)kind.value='departure';refreshDelta();
  }
  station.onchange=refreshKind;kind.onchange=refreshDelta;
  async function commit(list){
   try{
    const trip=compileAppTrip(app.raw,list);
    app.trip=trip;app.control={...app.control,corrections:list};lastCurvePaint=-Infinity;profState=null;
    await persist('anchors',app.raw.tripUniqueId,app.control);
    $('infoDialog').close();render();
   }catch(error){errorBox.textContent=error.message;}
  }
  const otherNodes=()=>app.control.corrections.filter(c=>c.stationId!==station.value||c.kind!==kind.value);
  const setNode=at=>commit(correctEvent(app.control.corrections,station.value,kind.value,at,baseTime()));
  const absolute=elem('div',null,'info-select anchor-inputs');
  for(const [label,input] of [['校正日期（台灣時間）',date],['校正時間（時：分：秒）',clock]]){
   const field=elem('label',label);field.append(input);absolute.append(field);
  }
  const relative=elem('details',null,'anchor-offset');relative.append(elem('summary','依與表定的秒數差調整'));
  const relativeLabel=elem('label','比表定晚（秒，提早填負數）');relativeLabel.append(offset);relative.append(relativeLabel);
  body.append(strip,absolute,relative,neighbor,rule,nodes,elem('p','每站上列為到站、下列為發車；藍字為已校正節點，黃字為推估。各節點可獨立還原。','fine'));
  const actions=elem('div',null,'info-actions');
  infoButton(actions,'套用到這個節點',()=>{
   try{
    if(relative.open&&(!Number.isInteger(offset.valueAsNumber)||Math.abs(offset.valueAsNumber)>86400))throw Error('請輸入 −86400 至 86400 之間的整數秒。');
    setNode(epoch(date.value,clock.value));
   }catch(error){errorBox.textContent=error.message;}
  },'primary');
  infoButton(actions,'以現在時間校正',()=>setNode(Math.floor(Date.now()/1000)*1000));
  if(app.control.corrections.length){
   infoButton(actions,'還原此節點',()=>commit(otherNodes()));
   infoButton(actions,'還原所有校正',()=>commit([]),'danger');
  }
  body.append(actions,errorBox);
  refreshKind();
 },app.raw.trainNo+' 次');
}
function showCurve(){
 if(!app.trip)return;
 const v=evaluateTrip(app.trip,wallNow(),app.control);
 const {seg}=profileSegment(v);
 const p=seg.profile;
 info(seg.from.labelZhTW+' → '+seg.to.labelZhTW+'　速度曲線',body=>{
  const chart=elem('canvas',null,'model-chart');chart.width=1200;chart.height=260;chart.id='curveDetail';
  chart.setAttribute('aria-label','從發車到抵達的預測時速');
  body.append(chart);
  const axis=elem('div',null,'row fine');axis.append(elem('span','發車 '+hhmmss(seg.from.dep)),elem('span','預測峰值 '+(p.vPeakMps*3.6).toFixed(1)+' km/h'),elem('span','抵達 '+hhmmss(seg.to.arr)));body.append(axis);
  const cmp=elem('div',null,'cmp');
  for(const [l,val] of [['峰值加速度',('+'+p.a.toFixed(3))+' m/s²'],['峰值減速度','−'+p.b.toFixed(3)+' m/s²'],[p.table?'巡航與惰行':'巡航',Math.round(p.tCruise)+' 秒']]){const c=elem('div');c.append(elem('span',l,'lbl'),elem('b',val));cmp.append(c);}
  body.append(cmp);
  if(p.table){
   paragraph(body,'本區間以表定時刻推算：最快可行 '+Math.ceil(p.minSeconds)+' 秒，表定 '+Math.round(p.T)+' 秒，多出的時間用惰行與較低的巡航速度吸收，所以不一定會開到 300 km/h。');
   paragraph(body,'模型依 700T 的恆功率牽引特性加速，常用煞車約 0.45 m/s²。'+(p.zoneLimited?'南港到板橋的台北地下段設計營運最高約 130 km/h，本段經過這一段。':'營運最高 300 km/h。'));
  }else{
  paragraph(body,'牽引 jerk 峰值 '+p.tractionJerkMps3.toFixed(3)+' m/s³，煞車 jerk 峰值 '+p.brakingJerkMps3.toFixed(3)+' m/s³（絕對值）。本區間最短可行時間 '+Math.ceil(p.minSeconds)+' 秒，表定 '+Math.round(p.T)+' 秒。');
  paragraph(body,'加速與減速各用兩段相切拋物線。中點的速度與加速度連續，jerk 在此換號。');
  }
  if(p.jerkRelaxed)paragraph(body,'本段時刻較緊，模型放寬了實測推得的 jerk 參考值。','fine');
  if(p.speedLimitExceeded)paragraph(body,'手動校正使本段的預測峰值超過一般速度上限。','fine');
  drawSpeedCurve(chart,seg,((app.control.pausedAt??wallNow())-seg.from.dep)/1000);
 });
}
// v2.0: <a download> in the self-hosted page; inside a Claude artifact the downloads capability, else the clipboard.
async function downloadJSON(name,value){
 const text=JSON.stringify(value);
 if(ENV.kind==='artifact'){
  try{const d=await window.claude?.use?.('downloads');if(d){await d.save({filename:name,data:text});toast('備份檔已交給瀏覽器下載');return;}}catch(e){if(e?.code==='declined'){toast('已取消下載');return;}}
  try{await navigator.clipboard.writeText(text);toast('此環境無法直接下載，備份 JSON 已複製到剪貼簿');return;}catch{}
  info('匯出備份',body=>{paragraph(body,'此環境無法下載檔案。請全選下方文字並複製，存成 '+name+'。');const ta=elem('textarea',null,'copy-box');ta.value=text;ta.readOnly=true;body.append(ta);ta.select();});
  return;
 }
 const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([text],{type:'application/json'}));a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000);
}
function backup(){if(!app.raw||app.demo)return toast('請先建立正式行程；DEMO 不存入備份。');downloadJSON('thsr-journey-backup.json',exportEnvelope({trip:app.raw,control:app.control,settings:app.settings,history:app.history,mediaHistory:app.mediaHistory,weather:app.weather,timetableSnapshot:importedSnapshot}));}
function validateBackup(payload){if(payload.trip?.TEST_ONLY)throw Error('DEMO 不可匯入正式旅程');const trip=compileAppTrip(payload.trip);if(typeof payload.trip.tripUniqueId!=='string'||payload.trip.tripUniqueId.length>80)throw Error('行程ID錯誤');restoreControl(payload.trip,payload.control);if(payload.history&&(!Array.isArray(payload.history)||payload.history.length>1000))throw Error('歷史格式錯誤');if(payload.mediaHistory&&!Array.isArray(payload.mediaHistory))throw Error('圖片歷史格式錯誤');if(payload.weather&&(!Array.isArray(payload.weather)||payload.weather.length>12||payload.weather.some(w=>!stationById.has(w.stationId)||!Number.isFinite(w.fetchedAt)||typeof w.dataTime!=='string'||!/^\d{4}-\d{2}-\d{2}T\d{2}:\d{2}/.test(w.dataTime)||!w.values||['temperature_2m','relative_humidity_2m','precipitation','weather_code','wind_speed_10m'].some(k=>w.values[k]!==null&&!Number.isFinite(w.values[k])))))throw Error('天氣快取格式錯誤');return trip;}
async function importBackup(file){try{if(!file||file.size>MAX_BACKUP_BYTES)throw Error('匯入檔超過 18 MiB');const p=readEnvelope(await file.text());validateBackup(p);const importedPrefs=normalizePreferences(p.settings||{},stations.map(s=>s.id),true);const snapshot=p.timetableSnapshot?validateSnapshot(p.timetableSnapshot):null;const {control}=restoreControl(p.trip,p.control);await applyTrip(p.trip,false,control);importedSnapshot=snapshot;await persist('settings','timetable-snapshot',snapshot);app.weather=p.weather||[];await persist('weatherCache','route',app.weather);app.history=[];app.mediaHistory=(p.mediaHistory||[]).filter(id=>DATA.photos.some(m=>m.id===id)).slice(-60);app.settings=importedPrefs;await persist('recentSeen','stories',app.history);await persist('recentSeen','media',app.mediaHistory);await persist('settings','preferences',app.settings);$('infoDialog').close();render();activatePage();toast('備份已匯入');}catch(e){toast('匯入拒絕：'+e.message);}}
function environmentList(body){
 const list=elem('div',null,'env-list');
 const rows=[[ENV.websocket?'連線品質（WebSocket 往返）':'連線品質（HTTP 往返本站）',ENV.kind!=='artifact','沙盒內只能量測 HTTP 往返'],['沿線天氣',ENV.weather,'需連到 Open-Meteo（外部網站）'],['乘坐品質感測',ENV.motion,'沙盒不提供 devicemotion'],['離線快取',ENV.serviceWorker,'託管環境不提供離線快取'],['當日班表更新',ENV.serviceDay,'使用內建時刻表（此環境無法取得當日班表）'],['保持醒屏',!!navigator.wakeLock?.request,'此環境不支援保持醒屏'],['備份匯出',true,ENV.kind==='artifact'?'下載功能（不可用時複製到剪貼簿）':'檔案下載']];
 for(const [name,ok,why] of rows){const a=elem('span');a.append(elem('span',null,'lamp '+(ok?'g':'y')),document.createTextNode(name));list.append(a,elem('span',ok?(name==='備份匯出'?why:'可用'):why));}
 body.append(list);
}
function showEnvironment(){info('執行環境',body=>{paragraph(body,ENV.kind==='artifact'?'目前在 Claude 成品的沙盒中執行。下列功能受沙盒限制，畫面會明確標示，不以假資料代替。':'目前在自架網站執行，全部功能可用。');environmentList(body);},ENV.label);}
function showNetwork(){info('連線品質',body=>{const st=net.state();
 paragraph(body,(ENV.websocket?'每 5 秒以 WebSocket 往返量測一次。':'每 5 秒向本站的 health.txt 量測一次 HTTP 往返。GitHub Pages 是靜態網站，沒有 WebSocket 伺服器，所以用同一台主機的 HTTP 往返代表網路延遲。')+'燈號與毫秒數採最近五筆的平均，十秒逾時。');
 body.append(elem('pre',['狀態 '+(st.level==='OFFLINE'?networkCaption(st):LEVEL_TEXT[st.level]||st.level),'平均 '+(net.rtt==null?'—':net.rtt.toFixed(1)+' ms'),'最近 '+net.samples.map(x=>x.ms.toFixed(0)).join('、')+' ms',net.lastError?'最後錯誤 '+net.lastError:''].filter(Boolean).join('\n')));
});}
function officialText(){const st=officialStatus;
 if(st.state==='running')return '查詢中（已送出 '+st.requests+' 次）';
 if(st.state==='ok')return '成功：'+st.date+' 共 '+st.trains+' 班（'+st.requests+' 次查詢）';
 if(st.state==='blocked'||st.state==='failed')return '未成功：'+st.detail;
 return activeDay?.trains?.[0]?.sourceKind==='thsrc_daily'&&activeDay.sourceName?.includes('官網')?'今天已用官網資料':'這次開啟尚未查詢';}
function tdxText(){const st=tdxStatus;
 if(st.state==='running')return '查詢中';
 if(st.state==='ok')return '成功：'+st.date+' 共 '+st.trains+' 班';
 if(st.state==='blocked'||st.state==='failed')return '未成功：'+st.detail;
 return activeDay?.trains?.[0]?.sourceKind==='tdx_daily'?'今天已用 TDX 資料':'官網成功時不需要查詢';}
function showSettings(){info('設定與本地資料',body=>{
 // v2.1: the environment line moved here from the header.
 const limits=environmentLimits(ENV),envRow=elem('div',null,'env-row');
 const lamp=elem('span',null,'lamp '+(limits.length?'y':'g'));envRow.append(lamp,elem('b',ENV.label),elem('span',limits.length?limits.length+' 項功能受限':'全部功能可用'));
 const envBtn=elem('button','查看','btn small');envBtn.type='button';envBtn.onclick=showEnvironment;envRow.append(envBtn);
 body.append(elem('h2','執行環境'),envRow);
 // v2.1.1: the official-site day lookup runs in this browser; its last result is shown here so it can be checked on the device.
 if(ENV.kind==='self'){
  body.append(elem('h2','當日班表（由這台裝置查詢）'));
  const offRow=elem('div',null,'env-row'),st=officialStatus;
  offRow.append(elem('span',null,'lamp '+({ok:'g',running:'y',idle:'y'}[st.state]||'r')),elem('span','高鐵官網　'+officialText()));
  const tdxRow=elem('div',null,'env-row');
  tdxRow.append(elem('span',null,'lamp '+({ok:'g',running:'y',idle:'y'}[tdxStatus.state]||'r')),elem('span','TDX　'+tdxText()));
  const offBtn=elem('button','立即查詢今天','btn small');offBtn.type='button';offBtn.disabled=st.state==='running';
  offBtn.onclick=async()=>{offBtn.disabled=true;offRow.children[1].textContent='高鐵官網　查詢中…';const t=setInterval(()=>{offRow.children[1].textContent='高鐵官網　'+officialText();tdxRow.children[1].textContent='TDX　'+tdxText();},700);
   const date=taipeiDate(),r=await fetchServiceDate(date,true);clearInterval(t);if(r.snapshot&&date===taipeiDate())activeDay=r.snapshot;
   logSystem(officialStatus.state==='ok'?'ok':'lim','官網班表',officialText());
   if(tdxStatus.state!=='idle')logSystem(tdxStatus.state==='ok'?'ok':'lim','TDX 班表',tdxText());showSettings();};
  offRow.append(offBtn);body.append(offRow,tdxRow);
  paragraph(body,'先向台灣高鐵官網「時刻表與票價查詢」逐站查詢當天十二站到發（66 組起訖）。官網不允許本站讀取時，改向交通部運輸資料流通服務平臺（TDX）讀取當天到發，不需要金鑰，每台裝置每天只讀幾次。兩者都不行時，用本站每天兩次整理的班表檔。','fine');
 }
 body.append(elem('h2','顯示'));
 const disp=elem('div',null,'info-actions');
 infoButton(disp,app.settings.saveData?'省流量：開':'省流量：關',async()=>{app.settings.saveData=!app.settings.saveData;await persist('settings','preferences',app.settings);showSettings();});
 infoButton(disp,app.settings.lowPower?'低動效：開':'低動效：關',async()=>{app.settings.lowPower=!app.settings.lowPower;document.body.classList.toggle('low-motion',app.settings.lowPower);await persist('settings','preferences',app.settings);showSettings();});
 body.append(disp);paragraph(body,'低動效：儀表每秒更新一次，照片不淡入淡出。省流量：照片隨瀏覽快取，不預先下載全線。','fine');
 body.append(elem('h2','出口提示'));
 const ex=elem('div',null,'info-select'),cars=document.createElement('input');cars.type='number';cars.min=2;cars.max=30;cars.value=app.settings.carriageCount;
 const lc=elem('label','總車廂數');lc.append(cars);ex.append(lc);
 const dest=app.trip?.destination.id||'Zuoying',car=document.createElement('input');car.type='number';car.min=1;car.placeholder='空白＝不提示';car.value=app.settings.exitTipsByStation[dest]??'';
 const ld=elem('label',stationById.get(dest)?.labelZhTW+' 下車最近出口車廂');ld.append(car);ex.append(ld);body.append(ex);
 const exErr=paragraph(body,'','warning');
 infoButton(body,'儲存出口提示',async()=>{try{const tips={...app.settings.exitTipsByStation,[dest]:car.value===''?null:Number(car.value)};app.settings=normalizePreferences({...app.settings,carriageCount:Number(cars.value),exitTipsByStation:tips},stations.map(s=>s.id),true);await persist('settings','preferences',app.settings);toast('出口提示已儲存');}catch(e){exErr.textContent=e.message;}});
 body.append(elem('h2','資料'));
 paragraph(body,'行程、節點校正與看過的照片儲存在這部裝置。'+(ENV.kind==='artifact'?'匯出使用下載功能；不可用時改為複製到剪貼簿。':'匯出為 JSON 檔（含 checksum）。'));
 const data=elem('div',null,'info-actions');infoButton(data,'匯出 JSON 備份',backup);infoButton(data,'匯入 JSON 備份',()=>$('importFile').click());body.append(data);
 body.append(elem('h2','環境'));environmentList(body);
 body.append(elem('h2','診斷'));
 const live=elem('p','','diagnostic');live.id='liveDiag';body.append(live);
 body.append(elem('pre',`版本 ${DATA.version}\n建置 ${DATA.buildId}\n環境 ${ENV.label}\nCSS viewport ${visualViewport?.width||innerWidth} × ${visualViewport?.height||innerHeight} · DPR ${devicePixelRatio}\n里程版本 ${app.raw?.geometryVersion||(app.raw?'v1基線（保留原旅程）':DATA.osm.version)}\n${ENV.websocket?'WebSocket':'HTTP'} 往返 ${net.state().level} · ${net.rtt==null?'—':Math.floor(net.rtt)} ms · 近 ${net.samples.length} 筆\n探針錯誤 ${net.lastError||'無'}\n最近成功 ${net.lastSuccessWall?hhmm(net.lastSuccessWall):'尚無'}\nOpen-Meteo ${ENV.weather?weatherProvider.state:'此環境不可用'}\n預置沿線照片 ${DATA.photos.length} 張\n本工作階段資料 ${net.bytes+weatherProvider.bytes} bytes\n離線核心 ${app.swState}\n醒屏 ${wakeLock?'開啟':app.wakeError?'失敗：'+app.wakeError:'關閉'}\n本地儲存 ${app.storageError||'正常／目前可用'}\n${navigator.userAgent}`,'diagnostic'));
 body.append(elem('h2','危險區'));
 paragraph(body,'Safari 可能清除本地資料，請定期備份。清除後無法還原。','fine');
 let armTimer=null;
 const clear=infoButton(body,'清除此應用所有本地資料',async()=>{
  if(!clear.classList.contains('armed')){clear.classList.add('armed');clear.textContent='再按一次以永久刪除行程、校正與快取';clearTimeout(armTimer);armTimer=setTimeout(()=>{clear.classList.remove('armed');clear.textContent='清除此應用所有本地資料';},6000);return;}
  clearTimeout(armTimer);clear.disabled=true;
  try{
   motion.stop();app.db?.close();
   if(globalThis.indexedDB)await new Promise((resolve,reject)=>{const r=indexedDB.deleteDatabase(DB_NAME);r.onsuccess=resolve;r.onerror=()=>reject(r.error);r.onblocked=()=>toast('請先關閉其他本網站分頁');});
   // v2.0 (D11): CacheStorage and service workers may be unavailable (non-secure origins, sandbox).
   try{if(globalThis.caches)for(const k of await caches.keys())if(k.startsWith('thsr-'))await caches.delete(k);}catch{}
   try{if(navigator.serviceWorker?.getRegistrations)for(const r of await navigator.serviceWorker.getRegistrations())if(r.scope===new URL('./',location.href).href)await r.unregister();}catch{}
  }finally{location.reload();}
 },'danger');
});}
let offlinePhotos={count:0,total:0},offlineMessageListening=false;
function reportPhotoCache(){
 const line=$('photoCacheStatus');
 if(line)line.textContent='離線照片 '+offlinePhotos.count+' / '+DATA.photos.length+' 張';
 const bar=$('photoCacheBar');if(bar)bar.style.width=(offlinePhotos.count/DATA.photos.length*100).toFixed(1)+'%';
}
async function cachePhotos(all=true){
 if(!ENV.serviceWorker)return;
 if(!offlineMessageListening){
  navigator.serviceWorker.addEventListener('message',e=>{
   if(e.data?.type==='PHOTO_PROGRESS'&&e.data.build===DATA.buildId){
    offlinePhotos={count:e.data.count,total:e.data.total};reportPhotoCache();
   }
  });offlineMessageListening=true;
 }
 const reg=await navigator.serviceWorker.ready;
 reg.active?.postMessage({type:all?'CACHE_PHOTOS':'PHOTO_STATUS',build:DATA.buildId});
}
function prepareOffline(){
 info('離線準備',body=>{
  if(!ENV.serviceWorker){
   paragraph(body,'託管環境不提供離線快取。');
   paragraph(body,'此版本每次開啟都需要網路。要離線使用，請開啟自架網站並加入主畫面。','fine');
   return;
  }
  paragraph(body,'核心包含高鐵軌道、內建到發時刻及全線照片目錄。下載照片後，離線也能依里程換景。');
  const status=elem('p','核心快取　'+app.swState);body.append(status);
  const count=elem('p');count.id='photoCacheStatus';const bar=elem('div',null,'prog');const fill=elem('i');fill.id='photoCacheBar';bar.append(fill);body.append(count,bar);reportPhotoCache();
  cachePhotos(false).catch(()=>{});
  const acts=elem('div',null,'info-actions');
  infoButton(acts,'更新核心與下載全線照片',async()=>{
   await registerSW();status.textContent='核心快取　'+app.swState;
   await cachePhotos(true);
  },'primary');
  if(ENV.weather)infoButton(acts,'更新沿途天氣',async()=>{await updateOnline(true);toast(weatherProvider.state);});
  body.append(acts);
 });
}
function externalLink(body,label,url){
 const p=elem('p');
 if(ENV.kind==='artifact'&&/^https?:/.test(url)){p.append(document.createTextNode(label+'　'));const c=elem('span',url,'num');p.append(c);const b=elem('button','複製連結','btn small ghost');b.type='button';b.onclick=async()=>{try{await navigator.clipboard.writeText(url);toast('已複製連結');}catch{toast(url);}};p.append(b);}
 else{const a=elem('a',label+' ↗');a.href=url;a.target='_blank';a.rel='noopener noreferrer';p.append(a);}
 body.append(p);
}
function showSources(){
 info('資料來源與計算方式',body=>{
  body.append(elem('h2','時刻表'));
  appendTimetableSources(body);
  body.append(elem('h2','速度、加速度與衝擊率'));
  paragraph(body,'v2.1 起逐段依站間里程、發車與到站時刻，以分區限速推算速度曲線。南港到板橋的台北地下段設計營運最高約 130 km/h，其餘路段營運最高 300 km/h。');
  paragraph(body,'加速依 700T 的恆功率牽引特性（起步約 0.55 m/s²，高速時漸小），常用煞車約 0.45 m/s²。表定時間有餘裕時，先在高速後惰行（最多 4 分鐘），仍有餘裕才降低巡航速度，所以短站距與寬鬆班次不會開到 300 km/h。時刻太緊而算不出時，退回舊版的兩切拋物線模型。');
  paragraph(body,'舊版模型的 jerk 參考值 0.061、0.067 m/s³ 來自 805 次車上 GPS 的 21 秒擬合視窗。','fine');
  externalLink(body,'台北地下段 130 km/h 與惰行運轉說明','https://uptogo.com.tw/%E6%97%85%E9%81%8A/%E4%BA%A4%E9%80%9A%E9%81%8B%E8%BC%B8/%E5%8F%B0%E7%81%A3%E9%AB%98%E9%90%B5%E9%80%9F%E5%BA%A6%E5%A4%9A%E5%B0%91%EF%BC%9F/');
  externalLink(body,'805 次車上量測紀錄','https://mnya.tw/yo/word/2583.html');
  externalLink(body,'805 次 GPS 原始軌跡','https://www.openstreetmap.org/user/Cheng-Chi%20Feng/traces/3803409');
  body.append(elem('h2','路線模擬盤與運行圖'));
  paragraph(body,'其他列車依當日（或常態）時刻表與同一運動模型推估，非即時追蹤。模擬盤區段約每 10 公里一段，為示意分段，非實際號誌閉塞。站距採半等距、半實際里程的示意比例。');
  body.append(elem('h2','沿線里程與照片'));
  paragraph(body,'南港起算，沿 OSM 軌道量測至左營共 '+DATA.osm.lengthKm.toFixed(2)+' km（'+DATA.osm.version+'）。照片卡附拍攝地或影像中心對應里程、來源與授權。');
  externalLink(body,'© OpenStreetMap contributors · ODbL','https://www.openstreetmap.org/copyright');
  const search=document.createElement('input');search.type='search';search.placeholder='搜尋照片標題、地點或作者（共 '+DATA.photos.length+' 張）';body.append(search);
  const list=elem('div',null,'photo-list');body.append(list);
  const paint=()=>{const q=search.value.trim();list.replaceChildren();for(const p of DATA.photos.filter(p=>!q||[p.title,p.place,p.credit].join(' ').includes(q)).slice(0,80)){const d=elem('div');d.append(elem('b',p.title),document.createTextNode('　'+p.km.toFixed(1)+' km　'+p.credit+' · '+p.license));list.append(d);}};
  search.oninput=paint;paint();
  body.append(elem('h2','裝置與天氣'));
  paragraph(body,'乘坐品質取最近 10 秒的三軸加速度，經 1.5–8 Hz 濾波。大字換算成芮氏地震規模，震度級別依中央氣象署地震震度分級表，小字 aRMS 是均方根，單位為 m/s²。');
  externalLink(body,'中央氣象署地震百問：如何計算規模','https://scweb.cwa.gov.tw/zh-tw/guidance/faqdetail/27');
  externalLink(body,'中央氣象署地震震度分級表','https://www.cwa.gov.tw/Data/service/hottopic/20230817_SC_NewInt.pdf');
  externalLink(body,'Device Orientation and Motion','https://www.w3.org/TR/orientation-event/');
  externalLink(body,'Open-Meteo · CC BY 4.0','https://open-meteo.com/en/docs');
  paragraph(body,'本程式非台灣高鐵官方產品，所有位置均為推估。','legal');
 });
}
function showSensorDetails(){
 info('裝置振動量測',body=>{
  paragraph(body,'把裝置放在固定位置，可減少手部動作對讀數的影響。以下都取最近 10 秒、1.5–8 Hz 的三軸合成振動。');
  const actions=elem('div',null,'info-actions');
  infoButton(actions,'重新暖機 5 秒',()=>{pipeline.warm(performance.now());renderSensor(true);});
  infoButton(actions,'切換 10／60 秒波形',()=>{waveWindow=waveWindow===10?60:10;renderSensor(true);});body.append(actions);
  const chart=elem('canvas',null,'sensor-chart');chart.id='detailWave';chart.width=1000;chart.height=240;body.append(chart,elem('pre'));body.lastChild.id='detailMetrics';
  paragraph(body,'波形的縱軸隨視窗內最大振幅調整。取樣間隔超過 0.5 秒會重新暖機。','fine');
  body.append(elem('h2','芮氏規模怎麼換算'));
  paragraph(body,'依中央氣象署「地震百問」的定義：標準扭力式地震儀（週期 0.8 秒、倍率 2800、阻尼 0.8）記錄的最大振幅取對數，再加上距離修正量，就是規模。本程式讓同一具地震儀跟著車廂的實測振動擺動，算出描跡的最大振幅。');
  paragraph(body,'距離修正假設震央距離為 0 公里、震源深度為 '+QUAKE_SOURCE.depthKm+' 公里，採用臺灣地震的修正式 0.00716R＋log R＋0.39（Shin, 1993；R 為震源距離，振幅以毫米計）。所以大字的意思是「正下方發生這個規模的地震，會留下一樣大的描跡」，是換算值，不表示發生了地震。aRMS 是加速度均方根，單位 m/s²。');
  externalLink(body,'臺灣地震規模的距離修正式（引自 Chen 等人，2003）','https://web.ntnu.edu.tw/~kjchen/published%20papers/2003%20Temporal%20.pdf');
  body.append(elem('h2','震度分級與車上感受'));
  paragraph(body,'震度下方的橫條是這一級之內的位置：50% 剛好是這個震度，越往左越接近前一級，越往右越接近下一級。');
  const levels=elem('ul',null,'levels');for(const [grade,name,feeling] of CWA_INTENSITY){const li=elem('li');li.append(elem('b',grade+' '+name),elem('span',feeling));levels.append(li);}body.append(levels);
  paragraph(body,'級別、名稱與判定方式依交通部中央氣象署地震震度分級表（109 年 1 月 1 日公告修正）：4 級以下看最大加速度，5 級以上看最大速度。車上感受由本程式依各級程度改寫，非官方原文。列車的加減速與過彎屬低頻，已濾除，不計入震度。','fine');
  externalLink(body,'中央氣象署地震百問：如何計算規模','https://scweb.cwa.gov.tw/zh-tw/guidance/faqdetail/27');
  externalLink(body,'中央氣象署地震震度分級表','https://www.cwa.gov.tw/Data/service/hottopic/20230817_SC_NewInt.pdf');
  renderSensor(true);
 });
}
async function updateOnline(force=false){if(!ENV.weather)return;const before=weatherProvider.state;const rows=await weatherProvider.update(DATA.osm.stations,true,undefined,Date.now(),force);if(rows){app.weather=rows;await persist('weatherCache','route',rows);logSystem('ok','天氣','更新沿線 '+rows.length+' 站');}else if(weatherProvider.state!==before&&/未取得|逾時/.test(weatherProvider.state))logSystem('lim','天氣',weatherProvider.state,'受限');scheduleWeather();}
// v2.0 (D9): never re-poll faster than every 5 s (v1.3.1 looped at 50 ms while a request was in flight).
function scheduleWeather(){clearTimeout(weatherTimer);if(document.hidden||!ENV.weather)return;weatherTimer=setTimeout(()=>updateOnline(false),Math.max(5000,weatherProvider.nextAttempt-Date.now()));}
async function registerSW(){if(offlineBusy)return;if(!ENV.serviceWorker||location.protocol==='file:'){app.swState=ENV.kind==='artifact'?'託管環境不提供離線快取':'此環境不支援離線快取';return;}offlineBusy=true;try{const registration=await navigator.serviceWorker.register('./sw.js');
 // v2.0 (D3): offline, update() rejects although the installed core cache is complete.
 try{await registration.update();}catch{}
 const worker=registration.installing||registration.waiting;
 if(worker&&worker.state!=='activated'){await new Promise((resolve,reject)=>{const timeout=setTimeout(()=>reject(Error('背景下載仍在進行')),20000);worker.addEventListener('statechange',()=>{if(worker.state==='activated'){clearTimeout(timeout);resolve();}else if(worker.state==='redundant'){clearTimeout(timeout);reject(Error('離線核心安裝失敗'));}});});}
 await navigator.serviceWorker.ready;const name='thsr-shell-'+DATA.buildId;if(!await caches.has(name))throw Error('新版核心仍在下載');const cache=await caches.open(name);const checks=await Promise.all(DATA.shellFiles.map(f=>cache.match(new URL(f,location.href).href)));if(checks.some(r=>!r))throw Error('核心檔案尚未齊全');if(app.swState!=='核心快取就緒')logSystem('ok','離線','核心快取就緒');app.swState='核心快取就緒';set('offlineBtn','離線準備');cachePhotos(!app.settings.saveData).catch(()=>{});}catch(e){app.swState='下載未完成：'+e.message;set('offlineBtn','重試離線準備');}finally{offlineBusy=false;}}
async function requestWake(){if(!wakeWanted||wakeLock||wakePending||document.hidden||!navigator.wakeLock?.request)return;wakePending=true;try{wakeLock=await navigator.wakeLock.request('screen');app.wakeError=null;set('wakeBtn','醒屏已啟用');wakeLock.addEventListener('release',()=>{wakeLock=null;set('wakeBtn','保持醒屏');});}catch(e){app.wakeError=e.message||String(e);}finally{wakePending=false;}}
// v2.0 (D7): a manual "保持醒屏" off is kept when returning to the page.
function activatePage(){if(document.hidden||performance.now()-lastActivation<400)return;lastActivation=performance.now();app.lastWall=Date.now();app.lastMono=performance.now();net.resume();if(ENV.motion){motion.visibility(false);motion.activate(true);}requestWake();registerSW();updateOnline(true);refreshActiveDay();}
function animationFrame(now){requestAnimationFrame(animationFrame);rafCalls++;
 if(document.hidden){lastFrame=null;lastDemoFrame=null;return;}
 const interval=1000/60;
 if(lastFrame===null)lastFrame=now;
 if(now+.6<lastFrame)return;
 // Keep short timing overruns as credit so jitter on a 60 Hz display does not discard its next frame.
 lastFrame=Math.max(lastFrame,now-2*interval)+interval;
 const elapsed=lastDemoFrame===null?0:Math.min(100,now-lastDemoFrame);
 lastDemoFrame=now;if(app.demo)app.demoNow+=elapsed;
 if(now-lastSlow>=1000){refreshActiveDay();const wall=Date.now();if(Math.abs((wall-app.lastWall)-(now-app.lastMono))>5000)app.clockWarning=true;app.lastWall=wall;app.lastMono=now;lastSlow=now;displayFps=frameCount*1000/(now-frameAt);rafRate=rafCalls*1000/(now-frameAt);frameAt=now;frameCount=0;rafCalls=0;const diag=$('liveDiag');if(diag)diag.textContent=`畫面 ${displayFps.toFixed(1)} fps／rAF ${rafRate.toFixed(1)} · 繪製 ${renderCost.toFixed(1)}ms · ${ENV.websocket?'WebSocket':'HTTP'} ${net.state().level} · ${net.rtt==null?'—':net.rtt.toFixed(1)} ms · ${ENV.weather?weatherProvider.state:'天氣不可用'}`;}
 frameCount++;
 const started=performance.now();renderClock();renderSensor(false,now);
 // v2.0 (D5): 低動效 updates the board once per second; otherwise cab numerals at 10 Hz and our train glides per frame.
 const low=lowMotion(),fastStep=low?1000:100;
 if(now-lastFastPaint>=fastStep){lastFastPaint=now;render(false);}
 if(!low&&app.trip&&mimic&&!$('infoDialog').open){const v=evaluateTrip(app.trip,wallNow(),app.control);mimic.glide(photoKm(v.km));}
 renderCost=performance.now()-started;}
// v2.0 (D6): leaving DEMO restores the real trip's photo and auto-switch trigger from storage.
async function exitDemo(){
 app.demo=false;eventCache.key='';ownPathCache.key='';progressKey=null;profState=null;
 const r=app.db?await dbGet(app.db,'trips','active'):null;
 if(r){
  try{
   app.raw=r;Object.assign(app,restoreControl(r,await dbGet(app.db,'anchors',r.tripUniqueId)));
   const s=await dbGet(app.db,'settings','story-'+r.tripUniqueId),photo=s&&DATA.photos.find(x=>x.id===s.id);
   if(photo){app.trigger=s.trigger;renderPhoto(photo);}else{app.story=null;app.trigger=null;}
  }catch(e){app.raw=null;app.trip=null;app.control={corrections:[],pausedAt:null};toast('已儲存的行程無法開啟：'+e.message);}
 }else{app.raw=null;app.trip=null;app.control={corrections:[],pausedAt:null};}
 render();
}
function demoTrip(){return {schemaVersion:1,geometryVersion:DATA.osm.version,TEST_ONLY:true,serviceDate:taipeiDate(),trainNo:'DEMO-777',boardingStationId:'Taipei',alightingStationId:'Zuoying',tripUniqueId:'demo',dwellDefault:120,stops:[{stationId:'Taipei',departure:'10:00'},{stationId:'Banqiao',arrival:'10:09',departure:'10:11'},{stationId:'Taichung',arrival:'11:04',departure:'11:06'},{stationId:'Zuoying',arrival:'12:05'}]};}
async function startDemo(){const r=demoTrip();app.demoNow=Date.parse(r.serviceDate+'T10:38:00+08:00');await applyTrip(r,true);if($('editor').open)$('editor').close();}
function wire(){document.querySelectorAll('[data-close]').forEach(b=>b.onclick=()=>b.closest('dialog').close());$('editTrip').onclick=openEditor;$('cabCreate').onclick=openEditor;$('origin').onchange=endpointsChanged;$('destination').onchange=endpointsChanged;$('tripForm').onsubmit=e=>{e.preventDefault();reviewSchedule();};$('tripForm').oninput=e=>{invalidateReview();if(e.target.closest('#stopRows')){editorDirty=true;draftRevision++;}};$('tripForm').onchange=invalidateReview;for(const field of ['serviceDate','trainNo']){$(field).onchange=()=>autoSchedule(false);$(field).oninput=()=>{invalidateReview();clearTimeout(scheduleInputTimer);if(editorDirty)showScheduleStatus('日期／車次已改，手動時刻保留；請按「依日期／車次帶入」明確取代草稿。');scheduleInputTimer=setTimeout(()=>autoSchedule(false),400);};}$('loadSchedule').onclick=()=>autoSchedule(true);
 $('useTermini').onclick=()=>{if(!availableTermini)return;$('origin').value=availableTermini[0];$('destination').value=availableTermini[1];endpointsChosen=true;autoSchedule(true);};$('importSchedule').onclick=()=>$('scheduleFile').click();$('scheduleFile').onchange=importScheduleFile;$('dwell').onchange=()=>{invalidateReview();set('scheduleStatus','預設停站已改；請按「依日期／車次帶入」重算估計到站，或逐站編輯。');};$('startTrip').onclick=startRealTrip;
 $('addStop').onclick=()=>{editorDirty=true;draftRevision++;formDraft=readRows();const o=stations.findIndex(s=>s.id===$('origin').value),d=stations.findIndex(s=>s.id===$('destination').value),dir=Math.sign(d-o);const candidate=stations.filter((s,i)=>(i-o)*dir>0&&(d-i)*dir>0&&!formDraft.some(r=>r.stationId===s.id));if(!candidate.length)return toast('沒有可加入的中間站');if(dir<0)candidate.reverse();formDraft.splice(-1,0,{stationId:candidate[0].id});formDraft.sort((a,b)=>(stationById.get(a.stationId).orderSouthbound-stationById.get(b.stationId).orderSouthbound)*dir);renderRows();};
 $('demoBtn').onclick=startDemo;$('cabDemo').onclick=startDemo;
 $('exitDemo').onclick=exitDemo;
 $('pauseBtn').onclick=async()=>{if(!app.trip)return;app.control.pausedAt=app.control.pausedAt==null?wallNow():null;if(!app.demo)await persist('anchors',app.raw.tripUniqueId,app.control);render();};$('anchorBtn').onclick=showAnchor;
 $('sensorBtn').onclick=async()=>{if(!ENV.motion)return;if(pipeline.enabled)motion.stop();else await motion.activate();renderSensor(true);};$('sensorDetail').onclick=showSensorDetails;$('curveBtn').onclick=showCurve;
 $('newStory').onclick=()=>pickStory(true);
 $('graphRange').onclick=()=>{graphFull=!graphFull;render();};
 $('photoView').onclick=()=>{
  const p=app.story;if(!p)return;
  info(p.title,body=>{
   const img=elem('img',null,'photo-large');img.src=photoURL(p);img.alt=p.caption;body.append(img);
   paragraph(body,p.caption);paragraph(body,'南港起 '+p.km.toFixed(2)+' km · 距對應路線點 '+Math.round(p.offsetKm*1000)+' 公尺','fine');
   externalLink(body,p.credit,p.sourceUrl);externalLink(body,p.license,p.licenseUrl);if(p.modification)paragraph(body,p.modification,'fine');
  });
 };
 $('settingsBtn').onclick=showSettings;$('link').onclick=showNetwork;$('sourcesBtn').onclick=showSources;$('offlineBtn').onclick=prepareOffline;$('importFile').onchange=async e=>{await importBackup(e.target.files[0]);e.target.value='';};
 $('moreBtn').onclick=()=>info('更多',body=>{const a=elem('div',null,'info-actions');infoButton(a,'離線準備',prepareOffline);infoButton(a,wakeLock?'關閉醒屏':'保持醒屏',()=>{$('wakeBtn').click();$('infoDialog').close();});infoButton(a,'資料來源',showSources);infoButton(a,'設定與資料',showSettings);body.append(a);paragraph(body,'v'+DATA.version+'　位置為推估　非台灣高鐵官方產品','fine');});
 $('wakeBtn').onclick=async()=>{if(!navigator.wakeLock?.request){app.wakeError='此環境不支援保持醒屏';toast(app.wakeError);return;}if(wakeLock){wakeWanted=false;await wakeLock.release();wakeLock=null;set('wakeBtn','保持醒屏');}else{wakeWanted=true;await requestWake();if(!wakeLock)toast('保持醒屏未能啟用：'+(app.wakeError||'瀏覽器拒絕'));}render();};
 document.addEventListener('pointerdown',()=>{if(ENV.motion&&!pipeline.enabled&&pipeline.state==='needs-gesture'&&!sensorGestureAttempt){sensorGestureAttempt=true;motion.activate().finally(()=>sensorGestureAttempt=false);}requestWake();},{passive:true});
 // v2.1: samples taken while a finger is on the glass measure the hand, not the train.
 // They are left out of the window; the reading itself keeps running.
 let touches=0;const touchHold=()=>pipeline.touch(performance.now(),touches>0?60000:600);
 document.addEventListener('touchstart',e=>{touches=e.touches.length;touchHold();},{passive:true});
 document.addEventListener('touchmove',touchHold,{passive:true});
 for(const k of ['touchend','touchcancel'])document.addEventListener(k,e=>{touches=e.touches.length;pipeline.touchUntil=0;touchHold();},{passive:true});
 document.addEventListener('visibilitychange',()=>{if(ENV.motion)motion.visibility(document.hidden);if(document.hidden){net.suspend();clearTimeout(weatherTimer);}else activatePage();});window.addEventListener('pageshow',activatePage);
 window.addEventListener('offline',()=>net.offline());
 window.addEventListener('online',()=>{if(!document.hidden){net.resume();refreshActiveDay();}});
 let resizeTimer;window.addEventListener('resize',()=>{clearTimeout(resizeTimer);resizeTimer=setTimeout(()=>{tapeState=null;profState=null;lastPingKey='';if(graph)graph.key='';render();},120);});
 window.addEventListener('unhandledrejection',()=>toast('操作未完成，請重試；必要時匯出備份。'));
}
function bootEnvironment(){
 document.body.classList.toggle('low-motion',app.settings.lowPower);document.body.dataset.env=ENV.kind;
 if(!ENV.motion){$('ride').classList.add('blocked');$('rideBlocked').hidden=false;$('sensorBtn').disabled=true;$('sensorDetail').hidden=true;set('rideSub','裝置振動　受限');set('waveScale','');}
 else set('rideSub','裝置振動　實測');
 if(!navigator.wakeLock?.request){$('wakeBtn').disabled=true;$('wakeBtn').title='此環境不支援保持醒屏';}
 logSystem('sys','行程',app.trip?'開啟 '+app.raw.trainNo+' 次':'旅途留白 v'+DATA.version+' 啟動');
 logSystem('ok','網路',ENV.websocket?'WebSocket 往返量測':'HTTP 往返量測（本站 health.txt）');
 for(const l of environmentLimits(ENV))logSystem('lim',l.name,l.reason,'受限');
 const share=document.querySelector('claude-share');if(share&&customElements.get?.('claude-share'))share.classList.add('available');
}
async function boot(){try{app.db=await openDB();const [r,prefs,h,m,w,tt]=await Promise.all([dbGet(app.db,'trips','active'),dbGet(app.db,'settings','preferences'),dbGet(app.db,'recentSeen','stories'),dbGet(app.db,'recentSeen','media'),dbGet(app.db,'weatherCache','route'),dbGet(app.db,'settings','timetable-snapshot')]);app.settings=normalizePreferences(prefs||{},stations.map(s=>s.id));if(tt){try{importedSnapshot=validateSnapshot(tt);}catch{toast('匯入班表快照格式錯誤，改用內建班表');}}app.history=[];app.mediaHistory=m||[];app.weather=w||[];if(r){
  // v2.0 (D2): a stored trip that cannot be opened (e.g. another geometry version) no longer stops the board.
  try{app.raw=r;Object.assign(app,restoreControl(r,await dbGet(app.db,'anchors',r.tripUniqueId)));}catch(e){app.raw=null;app.trip=null;app.control={corrections:[],pausedAt:null};toast('已儲存的行程無法開啟：'+e.message+'。請重新建立或匯入備份。');}
  if(app.trip){const s=await dbGet(app.db,'settings','story-'+r.tripUniqueId);if(s){const photo=DATA.photos.find(x=>x.id===s.id);if(photo){app.trigger=restorePhotoTrigger(s.trigger,photoKm(evaluateTrip(app.trip,wallNow(),app.control).km));renderPhoto(photo);if(app.trigger!==s.trigger)await persist('settings','story-'+r.tripUniqueId,{id:photo.id,trigger:app.trigger});}}}}}catch(e){app.storageError='本地資料不可用或需復原：'+e.message;toast(app.storageError);}
 routeForTrip();$('loading').hidden=true;$('board').hidden=false;
 mimic=new MimicBoard($('mimic'),DATA.osm.stations);graph=new TrainGraph($('graphBg'),$('graphFg'),DATA.osm.stations);
 wire();bootEnvironment();render();net.callback=renderNetwork;activatePage();requestAnimationFrame(animationFrame);
}
boot().catch(e=>{$('loading').hidden=false;$('loading').querySelector('span').textContent='啟動失敗：'+e.message+'。若資料已被清除，首次需連線。';const retry=elem('button','重新載入','btn');retry.onclick=()=>location.reload();$('loading').append(retry);});

function sourceLabel(value){return {ticket_manual:'車票／手動',calibrated:'已手動校正',tdx_daily:'TDX 每日到發',tdx_general:'TDX 常規到發',thsrc_daily:'高鐵當日到發',thsrc_general:'高鐵常規到發',thsrc_pdf_departure:'官方 PDF 發車',thsrc_pdf_terminal_arrival:'官方 PDF 終點到站',estimated_dwell:'估計到站 · 停站假設',estimated_departure:'估計發車 · 停站假設'}[value]||'手動';}
function scheduleSummary(meta){return `${meta.sourceName} · ${meta.scheduleVersion}\n有效起日 ${meta.validFrom}；迄日 ${meta.validUntil||'官方未指定'} · 查核 ${meta.verifiedAt}\n${meta.sourceUpdatedAt?'來源發行／更新 '+meta.sourceUpdatedAt+' · ':''}資料類型：${meta.sourceKind==='thsrc_pdf'?'官方發車／終點到站，中途缺到站時標記估計':'表列預定到站與發車'}`;}
function scheduleMetadata(result){const {snapshot:s,train:t}=result;return {sourceName:s.sourceName,sourceURL:s.sourceURL,scheduleVersion:s.scheduleVersion,sourceUpdatedAt:s.sourceUpdatedAt,verifiedAt:s.verifiedAt,validFrom:s.validFrom,validUntil:s.validUntil||null,verifiedThrough:s.verifiedThrough||s.verifiedAt.slice(0,10),sourceKind:t.sourceKind,variant:t.variant||null,serviceDate:t.serviceDate||null,daysOfWeek:t.daysOfWeek,completenessStatus:s.completenessStatus||'使用者匯入資料；未核驗完整涵蓋率'};}
function showScheduleStatus(message){const el=$('scheduleStatus');el.textContent=message||(editorSchedule?'班表：'+editorSchedule.scheduleVersion:ENV.serviceDay?'填入日期、車次與上下車站，自動載入班表。':'使用內建時刻表（此環境無法取得當日班表）。填入日期與車次即可帶入。');el.classList.remove('warning');}
function fetchServiceDate(date,force=false){
 if(!ENV.serviceDay)return Promise.resolve({snapshot:null,error:null,unavailable:true});
 return getServiceDay(date,{force,official:ENV.kind==='self',
  load:app.db?(d=>dbGet(app.db,'settings','service-day-'+d)):null,
  save:app.db?((d,r)=>dbPut(app.db,'settings','service-day-'+d,r)):null
 });
}
let lastRefreshDate='',lastRefreshAt=0;
function refreshActiveDay(){
 const date=taipeiDate(),now=Date.now();
 if(!ENV.serviceDay||document.hidden||navigator.onLine===false||date===lastRefreshDate&&now-lastRefreshAt<6*3600000)return;
 lastRefreshDate=date;lastRefreshAt=now;
 fetchServiceDate(date).then(r=>{if(r.error)lastRefreshAt=now-6*3600000+60000;if(r.snapshot&&date===lastRefreshDate)activeDay=r.snapshot;});
}
async function autoSchedule(explicit=false){
 clearTimeout(scheduleInputTimer);invalidateReview();
 const request=++scheduleGeneration,date=$('serviceDate').value,no=$('trainNo').value.trim(),revision=draftRevision;
 $('useTermini').hidden=true;availableTermini=null;
 if(!date||!no){showScheduleStatus();if(!editorDirty&&editorSchedule){editorSchedule=null;formDraft=[{stationId:$('origin').value},{stationId:$('destination').value}];renderRows();}return;}
 const candidates=day=>[day,importedSnapshot,DATA.timetable].filter(Boolean);
 function use(snapshots,note='',canReplace=explicit){
  let result=lookupSchedule(snapshots,date,no,$('origin').value,$('destination').value);
  if(result.status==='NOT_SERVED'){
   availableTermini=[result.train.stops[0].stationId,result.train.stops.at(-1).stationId];
   if(!endpointsChosen&&!editorDirty){
    $('origin').value=availableTermini[0];$('destination').value=availableTermini[1];
    result=lookupSchedule(snapshots,date,no,...availableTermini);
   }else $('useTermini').hidden=false;
  }
  if(result.status!=='FOUND'){
   if(!editorDirty&&editorSchedule){editorSchedule=null;formDraft=[{stationId:$('origin').value},{stationId:$('destination').value}];renderRows();}
   const reasons={NOT_FOUND:'查無此車次。',NOT_RUNNING:'此日班表未列這個車次。',OUT_OF_RANGE:'這天超出已取得班表的有效期。',AMBIGUOUS:'資料含多個車次變體。',NOT_SERVED:'此車次未依所選方向停靠這兩站。'};
   showScheduleStatus([reasons[result.status],note,'可手動輸入到發時刻。'].filter(Boolean).join(' '));return;
  }
  $('useTermini').hidden=true;
  if(editorDirty&&!canReplace){
   showScheduleStatus('已保留手動時刻。按「依日期／車次帶入」可套用 '+result.snapshot.sourceName+'。');return;
  }
  const rows=scheduleRows(result,Number($('dwell').value));
  if(canReplace)editorBase=null;
  const changed=editorDirty||JSON.stringify(rows)!==JSON.stringify(formDraft);
  editorSchedule=scheduleMetadata(result);formDraft=rows;editorDirty=false;if(changed)renderRows();
  showScheduleStatus([date+'　'+no+' 次　'+rows.length+' 個停靠站',editorSchedule.sourceName,result.regular?'常規行駛日參考':'當日班表',note].filter(Boolean).join(' · '));
 }
 try{
  use(candidates(activeDay?.validFrom===date?activeDay:null),ENV.serviceDay?'確認當日資料中':'');
  const result=await fetchServiceDate(date,explicit);
  if(request!==scheduleGeneration||!$('editor').open||date!==$('serviceDate').value||no!==$('trainNo').value.trim())return;
  if(result.snapshot)activeDay=result.snapshot;
  if(draftRevision!==revision)return;
  use(candidates(result.snapshot),result.unavailable?'使用內建時刻表（此環境無法取得當日班表）':result.error?(result.snapshot?'使用最近取得的當日快取':'線上日別更新未取得，使用內建或匯入資料'):'',explicit);
 }catch(error){if(request===scheduleGeneration)showScheduleStatus('無法帶入班表。'+error.message);}
}
async function importScheduleFile(event){
 try{const file=event.target.files[0];if(!file)return;if(file.size>16*1024*1024)throw Error('班表檔請小於 16 MiB');const input=JSON.parse(await file.text());const snapshot=input.tdxData?importTDX(input.tdxData,input.metadata):validateSnapshot(input);importedSnapshot=snapshot;await persist('settings','timetable-snapshot',snapshot);autoSchedule(false);toast(`已儲存 ${snapshot.trains.length} 筆班表；優先日別 TDX，再定期 TDX，最後官方 PDF。匯入來源未經數位驗簽。`);
 }catch(e){toast('班表匯入拒絕：'+e.message);}finally{event.target.value='';}
}
function appendTimetableSources(body){
 paragraph(body,'當日班表：先由你的瀏覽器向台灣高鐵官網逐站查詢當天到發（v1.x 的方式）；官網不允許本站讀取時，由你的瀏覽器直接讀交通部運輸資料流通服務平臺（TDX）當天到發；再不行，用本站每天兩次整理的檔案（TDX 或內建完整日）。'+(DATA.timetable.completeDailyDates?.length?'內建 '+DATA.timetable.completeDailyDates.length+' 個完整當日班表日期。':''),'source-note');for(const db of [DATA.timetable,...(activeDay?[activeDay]:[]),...(importedSnapshot?[importedSnapshot]:[])]){
  paragraph(body,scheduleSummary({...db,sourceKind:db.trains[0]?.sourceKind})+`\n${db.trains.length} 筆班次記錄`,'source-note');
  externalLink(body,'時刻表原始來源',db.sourceURL);
 }
 if(ENV.kind==='artifact')paragraph(body,'標準班表更新程式（ZIP）請在自架網站下載。','fine');else externalLink(body,'當日班表如何更新（GitHub 說明）','https://github.com/Salmon-AIGC/-lvtu-liubai#當日班表');
 if(app.raw?.scheduleSource)paragraph(body,'本旅程來源：\n'+scheduleSummary(app.raw.scheduleSource)+'\n逐欄手動修正優先；標籤保留於備份。','source-note');
 paragraph(body,'連線品質由左至右繪出最近五筆有效的'+(ENV.websocket?' WebSocket ':' HTTP（health.txt）')+'往返時間。燈號與毫秒數採這些樣本的平均，重新連線後從第一筆開始。每五秒量測一次，十秒逾時。','fine');
}

})();
