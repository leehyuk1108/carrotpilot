// Pages for operator announcements: the subscribe page (/notify, installable on iPhone), its service worker and
// manifest, and the operator page (/admin, behind Cloudflare Access). Announcement text is always set with
// textContent, never as HTML.

const STYLE = `:root{color-scheme:light dark;--bg:#f7f4f0;--fg:#1f1b17;--muted:#6f665d;--card:#fff;--line:#e3dbd2;--accent:#e8731c;--ok:#2f7d4f}
@media (prefers-color-scheme:dark){:root{--bg:#151210;--fg:#f2ece6;--muted:#a69c92;--card:#201c18;--line:#3a332c}}
*{box-sizing:border-box}[hidden]{display:none!important}body{margin:0;background:var(--bg);color:var(--fg);font:16px/1.55 system-ui,-apple-system,"Apple SD Gothic Neo",sans-serif;
padding:24px max(16px,env(safe-area-inset-right)) 32px max(16px,env(safe-area-inset-left))}
main{max-width:34rem;margin:0 auto;display:grid;gap:16px}h1{font-size:1.35rem;margin:0}h2{font-size:1rem;margin:0}
.card{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:16px;display:grid;gap:10px}
p{margin:0}.muted{color:var(--muted);font-size:.92rem}button{font:inherit;font-weight:600;padding:12px 14px;border-radius:10px;border:0;
background:var(--accent);color:#fff}button.secondary{background:transparent;color:var(--fg);border:1px solid var(--line)}button:disabled{opacity:.5}
input,textarea{font:inherit;padding:10px 12px;border:1px solid var(--line);border-radius:10px;background:transparent;color:inherit;width:100%}
textarea{min-height:7rem;resize:vertical}ol{margin:0;padding-left:1.2rem}li{margin:.2rem 0}
.ann{border-top:1px solid var(--line);padding-top:10px}.ann:first-child{border-top:0;padding-top:0}.ann time{color:var(--muted);font-size:.85rem}
.ann p{white-space:pre-wrap}#status{min-height:1.4em}.ok{color:var(--ok)}`;

const CSP = "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src 'self'; connect-src 'self'; manifest-src 'self'; worker-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'";

export function htmlPage(title, body, script, status = 200) {
  const html = `<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover"><meta name="robots" content="noindex"><title>${title}</title><link rel="manifest" href="/manifest.webmanifest"><link rel="apple-touch-icon" href="/apple-touch-icon.png"><meta name="theme-color" content="#e8731c"><meta name="apple-mobile-web-app-capable" content="yes"><style>${STYLE}</style></head><body>${body}<script>${script}</script></body></html>`;
  return new Response(html, {
    status,
    headers: { "content-type": "text/html; charset=utf-8", "cache-control": "no-store", "content-security-policy": CSP, "x-frame-options": "DENY", "referrer-policy": "no-referrer" },
  });
}

const RENDER_LIST = `
function fmt(t){try{return new Date(t).toLocaleString('ko-KR',{dateStyle:'medium',timeStyle:'short'})}catch(e){return ''}}
function renderList(el, items){el.textContent='';if(!items.length){const p=document.createElement('p');p.className='muted';p.textContent='아직 공지가 없습니다.';el.appendChild(p);return}
for(const a of items){const d=document.createElement('div');d.className='ann';const h=document.createElement('h2');h.textContent=a.title;const tm=document.createElement('time');tm.textContent=fmt(a.created);const b=document.createElement('p');b.textContent=a.body;d.append(h,tm,b);el.appendChild(d)}}
async function loadList(){try{const r=await fetch('/api/v1/announcements',{cache:'no-store'});const d=await r.json();renderList(document.getElementById('list'),d.items||[])}catch(e){}}`;

export function notifyPage() {
  const body = `<main>
<h1>HL파일럿 공지 알림</h1>
<p class="muted">운영자가 공지를 올리면 이 폰으로 알림이 옵니다. 업데이트 알림은 보내지 않습니다.</p>
<section class="card" id="iosBox" hidden><h2>아이폰은 먼저 홈 화면에 추가하세요</h2>
<ol><li>Safari 아래쪽 <b>공유</b> 버튼을 누릅니다.</li><li><b>홈 화면에 추가</b>를 누릅니다.</li><li>홈 화면에 생긴 <b>당근 공지</b> 아이콘으로 이 페이지를 다시 열고 아래 버튼을 누릅니다.</li></ol>
<p class="muted">아이폰은 iOS 16.4 이상, 홈 화면에서 연 경우에만 웹 알림을 받을 수 있습니다.</p></section>
<section class="card"><button id="on">공지 알림 받기</button><button id="off" class="secondary" hidden>알림 끄기</button><p id="status" role="status" aria-live="polite"></p></section>
<section class="card"><h2>최근 공지</h2><div id="list"></div></section>
</main>`;
  const script = `${RENDER_LIST}
const statusEl=document.getElementById('status');const on=document.getElementById('on');const off=document.getElementById('off');
const isIOS=/iPhone|iPad|iPod/.test(navigator.userAgent);const standalone=window.matchMedia('(display-mode: standalone)').matches||navigator.standalone===true;
const supported='serviceWorker' in navigator && 'PushManager' in window && 'Notification' in window;
function say(t,ok){statusEl.textContent=t;statusEl.className=ok?'ok':''}
function u8(b){const p='='.repeat((4-b.length%4)%4);const s=atob((b+p).replace(/-/g,'+').replace(/_/g,'/'));return Uint8Array.from(s,c=>c.charCodeAt(0))}
async function current(){if(!supported)return null;const reg=await navigator.serviceWorker.register('/sw.js');await navigator.serviceWorker.ready;return {reg,sub:await reg.pushManager.getSubscription()}}
async function refresh(){if(isIOS&&!standalone){document.getElementById('iosBox').hidden=false}
if(!supported){on.disabled=true;say(isIOS&&!standalone?'홈 화면에 추가한 뒤 그 아이콘으로 열어 주세요.':'이 브라우저는 웹 알림을 지원하지 않습니다.');return}
try{const c=await current();const subscribed=!!(c&&c.sub);on.hidden=subscribed;off.hidden=!subscribed;if(subscribed)say('이 폰은 공지 알림을 받고 있습니다.',true)}catch(e){say('준비하지 못했습니다: '+e.message)}}
on.addEventListener('click',async()=>{on.disabled=true;say('');try{const perm=await Notification.requestPermission();if(perm!=='granted'){say('알림이 허용되지 않았습니다. 브라우저 설정에서 이 사이트 알림을 허용해 주세요.');return}
const k=await (await fetch('/api/v1/push/vapid')).json();const c=await current();const sub=c.sub||await c.reg.pushManager.subscribe({userVisibleOnly:true,applicationServerKey:u8(k.key)});
const dongle=new URLSearchParams(location.search).get('d')||'';let r=null;try{r=await fetch('/api/v1/push/subscribe',{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify({subscription:sub.toJSON(),dongle_id:/^[0-9a-f]{16}$/.test(dongle)?dongle:undefined})})}catch(e){r=null}
if(!r||!r.ok){const err=r?((await r.json().catch(()=>({}))).error||r.status):'network';await sub.unsubscribe().catch(()=>{});throw new Error(err)}say('공지 알림을 켰습니다.',true)}catch(e){say('켜지 못했습니다: '+e.message)}finally{on.disabled=false;refresh()}});
off.addEventListener('click',async()=>{off.disabled=true;try{const c=await current();if(c&&c.sub){await fetch('/api/v1/push/unsubscribe',{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify({endpoint:c.sub.endpoint})});await c.sub.unsubscribe()}say('공지 알림을 껐습니다.',true)}catch(e){say('끄지 못했습니다: '+e.message)}finally{off.disabled=false;refresh()}});
refresh();loadList();`;
  return htmlPage("당근 공지 알림", body, script);
}

export function adminPage() {
  const body = `<main>
<h1>공지 보내기</h1>
<p class="muted">보내면 공지 알림을 켠 모든 폰으로 알림이 갑니다. 되돌릴 수 없습니다.</p>
<section class="card"><label for="t">제목</label><input id="t" maxlength="80" autocomplete="off">
<label for="b">내용</label><textarea id="b" maxlength="1000"></textarea>
<button id="send">공지 보내기</button><p id="status" role="status" aria-live="polite"></p><p class="muted" id="stats"></p></section>
<section class="card"><h2>보낸 공지</h2><div id="list"></div></section>
</main>`;
  const script = `${RENDER_LIST}
const statusEl=document.getElementById('status');function say(t,ok){statusEl.textContent=t;statusEl.className=ok?'ok':''}
async function stats(){try{const d=await (await fetch('/api/v1/admin/stats',{cache:'no-store'})).json();document.getElementById('stats').textContent='알림 받는 폰: '+(d.subscribers??'-')+'대'+(d.sending?' · 보내는 중':'')}catch(e){}}
let armed=false;document.getElementById('send').addEventListener('click',async(ev)=>{const title=document.getElementById('t').value.trim();const body=document.getElementById('b').value.trim();
if(!title||!body){say('제목과 내용을 모두 쓰세요.');return}if(!armed){armed=true;ev.target.textContent='한 번 더 누르면 보냅니다';setTimeout(()=>{armed=false;ev.target.textContent='공지 보내기'},5000);return}
armed=false;ev.target.textContent='공지 보내기';ev.target.disabled=true;try{const r=await fetch('/api/v1/admin/announce',{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify({title,body})});const d=await r.json().catch(()=>({}));
if(!r.ok)throw new Error(d.error||r.status);say('보냈습니다. 알림 받는 폰 '+d.recipients+'대에 차례로 갑니다.',true);document.getElementById('t').value='';document.getElementById('b').value='';loadList();stats()}catch(e){say('보내지 못했습니다: '+e.message)}finally{ev.target.disabled=false}});
loadList();stats();`;
  return htmlPage("공지 보내기", body, script);
}

export const SERVICE_WORKER = `self.addEventListener('install',()=>self.skipWaiting());
self.addEventListener('activate',(e)=>e.waitUntil(self.clients.claim()));
self.addEventListener('push',(event)=>{event.waitUntil((async()=>{let a=null;
try{const r=await fetch('/api/v1/announcements/latest',{cache:'no-store'});if(r.ok)a=await r.json()}catch(e){}
const title=(a&&a.title)||'HL파일럿 공지';const body=(a&&a.body)||'새 공지가 있습니다.';
await self.registration.showNotification(title,{body,icon:'/icon-192.png',badge:'/icon-192.png',tag:a&&a.id?'ann-'+a.id:'ann',data:{url:'/notify'}})})())});
self.addEventListener('notificationclick',(event)=>{event.notification.close();event.waitUntil((async()=>{
const all=await self.clients.matchAll({type:'window',includeUncontrolled:true});for(const c of all){if(new URL(c.url).pathname==='/notify'){return c.focus()}}
return self.clients.openWindow('/notify')})())});
`;

export const MANIFEST = JSON.stringify({
  name: "HL파일럿 공지",
  short_name: "당근 공지",
  start_url: "/notify",
  scope: "/",
  display: "standalone",
  background_color: "#f7f4f0",
  theme_color: "#e8731c",
  icons: [
    { src: "/icon-192.png", sizes: "192x192", type: "image/png" },
    { src: "/icon-512.png", sizes: "512x512", type: "image/png" },
  ],
});
