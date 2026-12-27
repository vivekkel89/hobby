/*
  ESP32 AC Controller v3.8
  SHT31 + IR LED + LCD 16x2 (I2C) + Web UI + History + Open-Meteo
  v3.8: CORS headers and optional API password (X-API-Key) on /api/... calls
  Wiring: SHT31 SDA->21, SCL->22 | IR -> GPIO 4 | LCD 0x27 -> SDA/SCL/5V/GND
*/
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Wire.h>
#include <LittleFS.h>
#include <ESPmDNS.h>
#include <time.h>
#include <math.h>
#include <Adafruit_SHT31.h>
#include <LiquidCrystal_I2C.h>
#include <IRremoteESP8266.h>
#include <IRsend.h>

// ---------- CONFIG ----------
const char* WIFI_SSID = "Starlink_IOT";
const char* WIFI_PASS = "Thrissur@IOT";
const uint8_t IR_PIN = 4;
const long GMT_OFFSET_SEC = 19800; // UTC+5:30

// ---------- API ACCESS ----------
// Password for /api/... calls. Clients send it in the X-API-Key header.
// Set a value to turn the check on. "" = no password.
const char* API_PASSWORD = "";
// Origin allowed to call /api/... from a browser page. "*" = any site.
// Use "http://localhost:8123" to allow only the local dashboard page.
const char* CORS_ORIGIN  = "*";

const char* OUT_LAT = "10.503";
const char* OUT_LON = "76.224";
const uint32_t WEATHER_MS       = 15UL * 60000UL;
const uint32_t OUT_STALE_MS     = 90UL * 60000UL;
const uint32_t MIN_CHANGE_MS    = 1UL  * 60000UL;
const uint32_t COMPRESSOR_GAP_MS= 5UL  * 60000UL;
const uint32_t FAN_TIMEOUT_MS   = 5UL  * 60000UL;
const uint32_t HEARTBEAT_MS     = 15UL * 60000UL;
const uint32_t LOG_MS           = 5UL  * 60000UL;
const uint32_t SAVE_MS          = 30UL * 60000UL;
const float TEMP_OFFSET = 0.0f, RH_OFFSET = 0.0f;

// ---------- IR RAW CODES ----------
const uint16_t RAW_COOL[] PROGMEM = {4488, 4382, 572, 1578, 572, 506, 578, 1570, 574, 1578, 570, 508, 570, 508, 574, 1576, 572, 508, 570, 506, 572, 1580, 572, 506, 578, 500, 572, 1580, 570, 1576, 574, 504, 574, 1578, 570, 508, 570, 1578, 572, 506, 572, 1578, 570, 1578, 570, 1578, 570, 1580, 570, 1578, 570, 1578, 572, 506, 572, 1578, 570, 508, 572, 506, 572, 508, 572, 508, 570, 508, 570, 1580, 570, 508, 570, 508, 572, 1580, 572, 506, 574, 508, 570, 506, 572, 508, 572, 508, 574, 1580, 570, 1576, 572, 508, 572, 1578, 572, 1576, 572, 1578, 574, 1574, 572, 5170, 4456, 4406, 548, 1600, 550, 528, 550, 1600, 550, 1600, 550, 530, 548, 530, 548, 1602, 550, 532, 546, 532, 546, 1602, 550, 528, 550, 534, 544, 1602, 548, 1602, 548, 530, 548, 1602, 546, 534, 546, 1602, 550, 534, 544, 1602, 548, 1600, 548, 1602, 550, 1602, 544, 1604, 546, 1602, 546, 532, 552, 1600, 544, 534, 550, 530, 548, 530, 546, 536, 544, 534, 546, 1602, 546, 532, 546, 536, 546, 1604, 546, 532, 546, 532, 546, 534, 546, 534, 544, 534, 544, 1606, 544, 1602, 546, 532, 546, 1604, 546, 1604, 546, 1604, 542, 1606, 544};
const uint16_t RAW_DRY[]  PROGMEM = {4462, 4408, 546, 1602, 550, 530, 548, 1600, 552, 1598, 550, 528, 550, 530, 550, 1600, 548, 530, 548, 534, 548, 1598, 550, 530, 548, 534, 546, 1600, 550, 1598, 550, 530, 550, 1600, 548, 530, 550, 530, 548, 534, 548, 1598, 550, 1602, 546, 1600, 550, 1602, 546, 1600, 546, 1602, 548, 1602, 550, 1600, 546, 534, 546, 532, 546, 532, 546, 532, 550, 534, 546, 1600, 548, 532, 548, 534, 544, 1606, 544, 534, 544, 1606, 546, 532, 546, 532, 546, 532, 550, 1604, 544, 1602, 548, 534, 544, 1606, 544, 536, 544, 1604, 546, 1602, 546, 5192, 4432, 4408, 548, 1600, 548, 534, 546, 1604, 546, 1600, 548, 534, 546, 532, 546, 1606, 544, 534, 546, 530, 550, 1600, 548, 534, 546, 532, 546, 1606, 546, 1600, 548, 532, 544, 1606, 544, 534, 544, 536, 546, 530, 548, 1604, 546, 1602, 546, 1604, 546, 1604, 544, 1606, 544, 1604, 544, 1604, 544, 1604, 546, 532, 546, 532, 546, 534, 546, 534, 548, 532, 544, 1606, 544, 534, 544, 536, 544, 1606, 544, 534, 546, 1604, 546, 534, 546, 532, 546, 534, 548, 1602, 544, 1606, 544, 534, 544, 1604, 546, 534, 544, 1604, 546, 1604, 546};
const uint16_t RAW_FAN[]  PROGMEM = {4482, 4386, 570, 1578, 568, 512, 570, 1582, 566, 1580, 570, 512, 566, 514, 566, 1584, 566, 514, 566, 512, 568, 1578, 568, 512, 568, 510, 570, 1582, 568, 1580, 568, 514, 566, 1580, 570, 1584, 564, 514, 566, 1582, 566, 1584, 568, 1580, 568, 1584, 564, 1584, 566, 1586, 564, 512, 566, 1582, 566, 512, 568, 512, 566, 512, 572, 508, 566, 512, 570, 510, 568, 1606, 544, 1584, 566, 1606, 546, 512, 568, 508, 568, 1608, 540, 512, 566, 538, 544, 508, 570, 510, 566, 536, 544, 1608, 544, 1606, 540, 538, 540, 1610, 540, 1608, 540, 5196, 4428, 4412, 544, 1606, 544, 534, 544, 1604, 546, 1604, 544, 536, 542, 540, 542, 1604, 544, 534, 544, 536, 544, 1606, 544, 538, 540, 538, 540, 1606, 546, 1604, 542, 536, 544, 1606, 544, 1606, 542, 538, 542, 1608, 540, 1608, 540, 1606, 542, 1610, 540, 1606, 542, 1608, 544, 534, 544, 1606, 542, 536, 546, 534, 546, 534, 542, 538, 540, 538, 544, 534, 544, 1606, 544, 1604, 544, 1604, 542, 536, 546, 534, 546, 1606, 540, 538, 544, 534, 544, 536, 542, 540, 538, 540, 544, 1604, 544, 1604, 540, 538, 546, 1604, 540, 1608, 544};
const uint16_t RAW_OFF[]  PROGMEM = {4460, 4410, 546, 1600, 548, 534, 544, 1602, 548, 1604, 548, 528, 552, 532, 546, 1602, 546, 532, 546, 532, 548, 1602, 550, 530, 548, 530, 548, 1604, 544, 1602, 548, 530, 552, 1600, 546, 532, 546, 1606, 544, 1604, 546, 1604, 544, 1602, 550, 528, 550, 1600, 550, 1598, 552, 1598, 548, 530, 548, 530, 548, 534, 548, 530, 550, 1600, 548, 530, 550, 532, 546, 1600, 552, 1600, 546, 1602, 550, 530, 548, 530, 550, 530, 548, 532, 546, 534, 548, 528, 550, 528, 550, 532, 546, 1602, 548, 1604, 546, 1602, 550, 1602, 546, 1600, 550, 5190, 4430, 4410, 544, 1602, 548, 532, 546, 1606, 544, 1602, 546, 532, 550, 528, 550, 1600, 546, 532, 548, 530, 550, 1600, 546, 534, 550, 530, 546, 1602, 546, 1604, 546, 534, 546, 1602, 546, 534, 550, 1600, 544, 1604, 548, 1600, 550, 1600, 546, 532, 548, 1602, 550, 1600, 550, 1602, 544, 534, 546, 530, 550, 530, 550, 530, 548, 1600, 546, 536, 546, 532, 546, 1602, 548, 1600, 548, 1600, 548, 532, 546, 536, 542, 534, 548, 538, 540, 536, 546, 534, 546, 530, 546, 532, 550, 1598, 548, 1600, 550, 1600, 550, 1604, 544, 1602, 546};
const uint16_t RAW_DISP[] PROGMEM = {4484, 4406, 548, 1602, 550, 532, 546, 1604, 546, 1600, 550, 530, 548, 1602, 548, 530, 548, 1604, 544, 534, 544, 1604, 546, 532, 546, 534, 546, 1602, 550, 534, 544, 1602, 548, 532, 546, 1604, 544, 1604, 546, 1602, 546, 1604, 550, 528, 546, 1604, 546, 534, 548, 1602, 544, 534, 544, 534, 546, 532, 550, 528, 550, 1600, 546, 532, 546, 1604, 548, 530, 550, 1600, 546, 534, 548, 1600, 546, 532, 552, 528, 550, 1600, 546, 534, 546, 1604, 544, 534, 548, 1600, 546, 534, 546, 1602, 550, 1600, 546, 532, 546, 1604, 550, 528, 546, 5196, 4428, 4412, 544, 1606, 546, 532, 546, 1604, 546, 1604, 544, 534, 544, 1606, 544, 536, 544, 1604, 544, 532, 548, 1604, 546, 532, 546, 532, 546, 1604, 544, 534, 544, 1606, 544, 534, 546, 1604, 544, 1602, 546, 1604, 546, 1602, 546, 534, 548, 1602, 546, 532, 550, 1600, 544, 534, 546, 532, 550, 532, 546, 532, 546, 1604, 544, 534, 546, 1604, 548, 530, 550, 1600, 546, 534, 548, 1600, 544, 534, 546, 532, 546, 1604, 546, 534, 546, 1604, 544, 534, 544, 1606, 544, 534, 550, 1600, 546, 1604, 546, 532, 550, 1600, 546, 534, 548};

enum AcState : uint8_t { ST_OFF, ST_COOL, ST_FAN, ST_DRY };
const char* const stateName[] = {"OFF", "COOLING", "FAN", "DRY"};

// ---------- HISTORY ----------
constexpr uint16_t HIST_N = 2016;
constexpr int16_t OUT_NONE = -32768;
constexpr uint16_t HIST_MAGIC = 0xAC58;
struct Rec { uint32_t ts; int16_t t; int16_t h; int16_t o; uint8_t st; uint8_t pad; };
struct Meta { uint16_t magic; uint16_t head; uint16_t count; };
Rec hist[HIST_N];
uint16_t histHead = 0, histCount = 0;
bool histDirty = false;

Adafruit_SHT31 sht31;
LiquidCrystal_I2C lcd(0x27, 16, 2);
bool lcdOk = false;
IRsend irsend(IR_PIN);
WebServer server(80);
Preferences prefs;

static bool mockSensor = true;

float curT = NAN, curH = NAN;
volatile float outT = NAN;
volatile uint32_t outMs = 0;

float targetHighT = 28.5f;
float targetLowT  = 27.0f;
bool autoMode    = true;
bool useFeels    = true;
bool useOutdoor  = true;
bool useDryMode  = false;
bool heartbeatOn = true;

AcState acState = ST_OFF;
uint32_t lastChange = 0, lastSend = 0, lastRead = 0;
uint32_t lastLog = 0, lastSave = 0, lastWifi = 0, lastDisp = 0;
uint32_t fanStartTime = 0, lastCompToggle = 0;
uint32_t timerEndMs = 0;
bool timerActive = false;
bool compActive = false, compInit = false, firstRun = true;

const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'><meta name='theme-color' content='#111111'><title>AC Controller</title><style>body{font-family:system-ui;margin:16px auto;padding:0;background:#111;color:#eee;max-width:460px}.card{background:#1d1d1d;border-radius:14px;padding:16px;margin-bottom:14px}.big{font-size:34px;font-weight:600}.row{display:flex;justify-content:space-around;text-align:center}.lbl{color:#999;font-size:13px}input[type=range]{width:100%}button{padding:9px 13px;border:0;border-radius:10px;background:#333;color:#eee;font-size:15px;margin:3px;cursor:pointer}button.on{background:#2a7}.st{font-size:20px;text-align:center}canvas{width:100%;height:200px;display:block;margin-top:8px}.lg span{margin-right:10px;font-size:12px;color:#999}.lg i{display:inline-block;width:10px;height:10px;border-radius:2px;margin-right:4px}</style></head><body>
<div class='card'><div class='row'><div><div class='big' id='t'>--</div><div class='lbl'>Temp &deg;C</div></div><div><div class='big' id='f'>--</div><div class='lbl'>Feels</div></div><div><div class='big' id='h'>--</div><div class='lbl'>RH %</div></div></div><div class='lbl' style='text-align:center;margin-top:10px'>Outside: <b id='o' style='color:#eee'>--</b> &deg;C <span id='hint' style='color:#EF9F27'></span></div><div class='st' style='margin-top:8px'>AC: <b id='s'>OFF</b> <span id='tmr' style='font-size:14px;color:#60a5fa'></span></div></div>
<div class='card'><div class='lbl'>Max <span class='ml'>Feels-Like</span> (Cool &ge;): <b id='thv'>28.5</b> &deg;C</div><input type='range' id='tth' min='20' max='40' step='0.5' value='28.5' oninput='ed=1;thv.textContent=(+this.value).toFixed(1)' onchange='save()'><div class='lbl' style='margin-top:8px'>Min <span class='ml'>Feels-Like</span> (Fan &le;): <b id='tlv'>27.0</b> &deg;C</div><input type='range' id='ttl' min='20' max='40' step='0.5' value='27.0' oninput='ed=1;tlv.textContent=(+this.value).toFixed(1)' onchange='save()'><div style='margin-top:10px'><label><input type='checkbox' id='au' onchange='save()'> Auto control</label></div><div style='margin-top:6px'><label><input type='checkbox' id='dm' onchange='save()'> Use DRY mode</label></div><div style='margin-top:6px'><label><input type='checkbox' id='fe' onchange='save()'> Use feels-like temperature</label></div><div style='margin-top:6px'><label><input type='checkbox' id='ue' onchange='save()'> Adapt to outdoor temperature (hint)</label></div><div style='margin-top:6px'><label><input type='checkbox' id='hb' onchange='save()'> Heartbeat pulse (15m)</label></div></div>
<div class='card'><div class='lbl'>Manual (turns Auto off)</div><button onclick="man('cool')">Cool</button><button onclick="man('fan')">Fan</button><button onclick="man('dry')">Dry</button><button onclick="man('off')">Off</button><div class='lbl' style='margin-top:8px'>Cool Timer &rarr; Off (min)</div><button onclick='setTmr(5)'>5</button><button onclick='setTmr(10)'>10</button><button onclick='setTmr(15)'>15</button><button onclick='setTmr(0)'>Cancel</button></div>
<div class='card'><button onclick='disp()' style='background:#2563eb'>Display Toggle</button></div>
<div class='card'><div style='display:flex;justify-content:space-between;align-items:center'><b>History</b><div><button class='rg' data-h='6' onclick='lh(6)'>6h</button><button class='rg on' data-h='24' onclick='lh(24)'>24h</button><button class='rg' data-h='168' onclick='lh(168)'>7d</button></div></div><canvas id='c'></canvas><div class='lg' style='margin-top:6px'><span><i style='background:#EF9F27'></i>Temp</span><span><i style='background:#D85A30'></i>Feels</span><span><i style='background:#378ADD'></i>RH</span><span><i style='background:#97A3AB'></i>Outside</span><br><span><i style='background:rgba(55,138,221,.3)'></i>Cool</span><span><i style='background:rgba(50,205,50,.8)'></i>Fan</span><span><i style='background:rgba(29,158,117,.3)'></i>Dry</span></div><div style='margin-top:8px'><label class='lbl'><input type='checkbox' id='so' onchange='lastD&&draw(lastD)'> Show outside</label></div></div>
<script>let ed=0,hrs=24,lastD=null,KEY=localStorage.getItem('acKey')||'';const feels=(t,h)=>t+0.33*(h/100*6.105*Math.exp(17.27*t/(237.7+t)))-4;
async function api(u){let r=await fetch(u,KEY?{headers:{'X-API-Key':KEY}}:{});if(r.status===401){const k=prompt('API password');if(k==null)throw new Error('no key');KEY=k;localStorage.setItem('acKey',k);r=await fetch(u,{headers:{'X-API-Key':KEY}});}return r;}
async function poll(){try{const r=await(await api('/api/status')).json();t.textContent=r.t.toFixed(1);f.textContent=r.f.toFixed(1);h.textContent=r.h.toFixed(0);s.textContent=r.state;o.textContent=r.o==null?'--':r.o.toFixed(1);hint.textContent=r.hint?'· cooler outside, open window':'';tmr.textContent=r.tmr>0?`(${Math.ceil(r.tmr/60)}m left)`:'';document.querySelectorAll('.ml').forEach(el=>el.textContent=r.feels?'Feels-Like':'Temp');if(!ed){tth.value=r.tth.toFixed(1);ttl.value=r.ttl.toFixed(1);thv.textContent=r.tth.toFixed(1);tlv.textContent=r.ttl.toFixed(1);au.checked=r.auto;dm.checked=r.dry;fe.checked=r.feels;ue.checked=r.uo;hb.checked=r.hb;}}catch(e){}}
async function save(){await api(`/api/set?tth=${tth.value}&ttl=${ttl.value}&auto=${au.checked?1:0}&dry=${dm.checked?1:0}&feels=${fe.checked?1:0}&out=${ue.checked?1:0}&hb=${hb.checked?1:0}`);ed=0;poll();}
async function man(m){await api('/api/manual?m='+m);poll();}
async function setTmr(m){await api('/api/timer?min='+m);poll();}
async function disp(){await api('/api/display');}
async function lh(n){hrs=n;document.querySelectorAll('.rg').forEach(b=>b.classList.toggle('on',b.dataset.h==n));const d=await(await api('/api/history?hours='+n)).json();lastD=d;draw(d);}
function draw(d){const dp=devicePixelRatio||1,W=c.clientWidth||300,H=200;c.width=W*dp;c.height=H*dp;const g=c.getContext('2d');g.scale(dp,dp);const P=d.p;g.font='11px system-ui';g.fillStyle='#999';if(!P||P.length<2){g.fillText('Collecting data... (every 5 min)',8,24);return;}const t0=P[0][0],t1=P[P.length-1][0],L=35,R=20,T=10,B=20,w=W-L-R,h=H-T-B,so=document.getElementById('so').checked,ov=P.map(p=>p[4]==null?null:p[4]/10),tv=P.map(p=>p[1]/10),hv=P.map(p=>p[2]/10),fv=tv.map((v,i)=>feels(v,hv[i])),all=tv.concat(fv,so?ov.filter(v=>v!=null):[]),lo=Math.floor(Math.min(...all)-1),hi=Math.ceil(Math.max(...all)+1),X=x=>L+(x-t0)/(t1-t0)*w,Y=v=>T+h-(v-lo)/(hi-lo)*h,st=Math.max(1,Math.round((hi-lo)/4));g.strokeStyle='rgba(255,255,255,.08)';g.fillStyle='#777';for(let v=Math.ceil(lo);v<=hi;v+=st){const py=Y(v);g.beginPath();g.setLineDash([3,3]);g.moveTo(L,py);g.lineTo(W-R,py);g.stroke();g.setLineDash([]);g.fillText(v+'\u00b0C',2,py+3);}for(let i=0;i<P.length-1;i++){const s=P[i][3];if(s&&P[i+1][0]-P[i][0]<=d.step*3){g.fillStyle=s==1?'rgba(55,138,221,.22)':s==2?'rgba(50,205,50,.8)':s==3?'rgba(29,158,117,.22)':'rgba(255,255,255,.05)';g.fillRect(X(P[i][0]),T,Math.max(1,X(P[i+1][0])-X(P[i][0])),h);}}const ln=(v,Yf,col,dash)=>{g.beginPath();g.strokeStyle=col;g.lineWidth=2;g.setLineDash(dash||[]);let pen=0;for(let i=0;i<P.length;i++){if(v[i]==null){pen=0;continue;}if(i&&P[i][0]-P[i-1][0]>d.step*3)pen=0;const px=X(P[i][0]),py=Yf(v[i]);pen?g.lineTo(px,py):g.moveTo(px,py);pen=1;}g.stroke();g.setLineDash([]);};ln(hv,Y,'#378ADD');if(so)ln(ov,Y,'#97A3AB',[5,3]);ln(fv,Y,'#D85A30');ln(tv,Y,'#EF9F27');const f=x=>{const D=new Date(x*1000);return(hrs>24?D.toLocaleDateString([],{day:'numeric',month:'short'})+' ':'')+D.toLocaleTimeString([],{hour:'2-digit',minute:'2-digit'});};g.textAlign='left';g.fillText(f(t0),L,H-4);g.textAlign='right';g.fillText(f(t1),W-R,H-4);}
poll();lh(24);setInterval(poll,3000);setInterval(()=>lh(hrs),60000);</script></body></html>)HTML";

// ---------- HELPERS ----------
float feelsLike(float t, float rh) {
  float e = rh * 0.01f * 6.105f * expf(17.27f * t / (237.7f + t));
  return t + 0.33f * e - 4.0f;
}
float controlTemp() { return useFeels ? feelsLike(curT, curH) : curT; }
bool outdoorValid() { return outMs != 0 && (millis() - outMs) < OUT_STALE_MS && !isnan((float)outT); }
bool windowHint() {
  return useOutdoor && outdoorValid() && !isnan(curT) && !isnan(curH) &&
         (float)outT <= curT - 2.0f && controlTemp() > targetLowT;
}
bool isComp(AcState s) { return s == ST_COOL || s == ST_DRY; }
AcState coolModeState() { return useDryMode ? ST_DRY : ST_COOL; }

bool canToggleComp(AcState target, uint32_t now, bool manual) {
  if (manual || !compInit || isComp(target) == compActive) return true;
  return (now - lastCompToggle) >= COMPRESSOR_GAP_MS;
}

time_t nowTs() { time_t t = time(nullptr); return t > 1700000000 ? t : 0; }

template <size_t N>
void sendRawP(const uint16_t (&buf)[N]) {
  uint16_t tmp[N];
  memcpy_P(tmp, buf, sizeof(tmp));
  irsend.sendRaw(tmp, N, 38);
}

void sendStateIR(AcState s) {
  if (s == ST_COOL) sendRawP(RAW_COOL);
  else if (s == ST_FAN) sendRawP(RAW_FAN);
  else if (s == ST_DRY) sendRawP(RAW_DRY);
  else sendRawP(RAW_OFF);
}

void applyState(AcState s, bool force = false, bool manual = false) {
  uint32_t now = millis();
  if (!force && s == acState) return;
  bool prevC = compActive, nextC = isComp(s);
  acState = s;
  sendStateIR(s);
  lastChange = lastSend = now;
  if (!compInit) { compActive = nextC; lastCompToggle = now; compInit = true; }
  else if (nextC != prevC) { compActive = nextC; if (!manual) lastCompToggle = now; }
  Serial.printf("[AC] -> %s%s\n", stateName[s], manual ? " (Man)" : "");
}

bool fetchOutdoor() {
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  String url = String("https://api.open-meteo.com/v1/forecast?latitude=") + OUT_LAT +
               "&longitude=" + OUT_LON + "&current=temperature_2m";
  if (!http.begin(client, url)) return false;
  http.setTimeout(8000);
  bool ok = false;
  if (http.GET() == 200) {
    String body = http.getString();
    int c = body.indexOf("\"current\":{");
    const char* key = "\"temperature_2m\":";
    int p = c >= 0 ? body.indexOf(key, c) : -1;
    if (p >= 0) {
      float v = body.substring(p + strlen(key)).toFloat();
      if (v > -20.0f && v < 60.0f) { outT = v; outMs = millis(); ok = true; }
    }
  }
  http.end();
  return ok;
}

void weatherTask(void*) {
  for (;;) {
    uint32_t w = (WiFi.status() == WL_CONNECTED) ? (fetchOutdoor() ? WEATHER_MS : 60000) : 10000;
    vTaskDelay(pdMS_TO_TICKS(w));
  }
}

void logPoint() {
  time_t ts = nowTs();
  if (!ts || isnan(curT) || isnan(curH)) return;
  Rec &r = hist[histHead];
  r = { (uint32_t)ts, (int16_t)lroundf(curT * 10.0f), (int16_t)lroundf(curH * 10.0f),
        outdoorValid() ? (int16_t)lroundf((float)outT * 10.0f) : OUT_NONE, (uint8_t)acState, 0 };
  histHead = (histHead + 1) % HIST_N;
  if (histCount < HIST_N) histCount++;
  histDirty = true;
}

void saveHistory() {
  if (!histDirty) return;
  File f = LittleFS.open("/hist.bin", "w");
  if (!f) return;
  Meta m = { HIST_MAGIC, histHead, histCount };
  f.write((const uint8_t*)&m, sizeof(m));
  f.write((const uint8_t*)hist, sizeof(hist));
  f.close();
  histDirty = false;
}

void loadHistory() {
  File f = LittleFS.open("/hist.bin", "r");
  if (!f) return;
  Meta m;
  if (f.read((uint8_t*)&m, sizeof(m)) == sizeof(m) && m.magic == HIST_MAGIC &&
      m.head < HIST_N && m.count <= HIST_N && f.read((uint8_t*)hist, sizeof(hist)) == sizeof(hist)) {
    histHead = m.head; histCount = m.count;
  }
  f.close();
}

void control() {
  uint32_t now = millis();
  if (timerActive && (int32_t)(now - timerEndMs) >= 0) {
    timerActive = false;
    applyState(ST_OFF, true, true);
  }
  if (isnan(curT) || isnan(curH)) return;

  if (!autoMode) {
    if (heartbeatOn && now - lastSend > HEARTBEAT_MS) applyState(acState, true, false);
    return;
  }

  AcState want = acState;
  float ct = controlTemp();
  if (ct >= targetHighT) want = coolModeState();
  else if (ct <= targetLowT) want = ST_FAN;

  if (want == ST_FAN) {
    if (acState != ST_FAN) fanStartTime = now;
    else if (now - fanStartTime >= FAN_TIMEOUT_MS) want = ST_OFF;
  } else {
    fanStartTime = now;
  }

  if (firstRun) {
    firstRun = false;
    lastChange = now - MIN_CHANGE_MS;
    compActive = isComp(acState);
    lastCompToggle = now - COMPRESSOR_GAP_MS;
    compInit = true;
  }

  if (want != acState && (now - lastChange >= MIN_CHANGE_MS) && canToggleComp(want, now, false)) {
    applyState(want, false, false);
  } else if (want == acState && heartbeatOn && now - lastSend > HEARTBEAT_MS) {
    applyState(acState, true, false);
  }
}

// Adds CORS headers. Call this before every API reply.
void apiHeaders() {
  server.sendHeader("Access-Control-Allow-Origin", CORS_ORIGIN);
  server.sendHeader("Access-Control-Allow-Headers", "X-API-Key");
  server.sendHeader("Access-Control-Allow-Methods", "GET, OPTIONS");
  server.sendHeader("Cache-Control", "no-store");
}

// True when no password is set, or the X-API-Key header matches it.
bool apiAllowed() {
  if (API_PASSWORD[0] == '\0') return true;
  if (!server.hasHeader("X-API-Key")) return false;
  String got = server.header("X-API-Key");
  size_t n = strlen(API_PASSWORD);
  if (got.length() != n) return false;
  uint8_t diff = 0;
  for (size_t i = 0; i < n; i++) diff |= (uint8_t)got[i] ^ (uint8_t)API_PASSWORD[i];
  return diff == 0;
}

// Guard for API handlers. Sends 401 when the password is wrong or missing.
bool requireApi() {
  if (apiAllowed()) return true;
  apiHeaders();
  server.send(401, "text/plain", "unauthorized");
  return false;
}

void handleNotFound() {
  // Browser preflight for cross-origin API calls.
  if (server.method() == HTTP_OPTIONS && server.uri().startsWith("/api/")) {
    apiHeaders();
    server.send(200, "text/plain", "");
    return;
  }
  server.send(404, "text/plain", "not found");
}

void handleStatus() {
  if (!requireApi()) return;
  char buf[380], ob[12];
  float t = isnan(curT) ? 0.0f : curT, h = isnan(curH) ? 0.0f : curH;
  if (outdoorValid()) snprintf(ob, sizeof(ob), "%.1f", (float)outT); else strcpy(ob, "null");
  uint32_t rem = timerActive ? ((int32_t)(timerEndMs - millis()) > 0 ? (timerEndMs - millis()) / 1000 : 0) : 0;
  snprintf(buf, sizeof(buf),
    "{\"t\":%.2f,\"h\":%.1f,\"f\":%.2f,\"o\":%s,\"tth\":%.1f,\"ttl\":%.1f,"
    "\"auto\":%s,\"dry\":%s,\"feels\":%s,\"uo\":%s,\"hb\":%s,\"hint\":%s,\"state\":\"%s\",\"tmr\":%lu}",
    t, h, feelsLike(t, h), ob, targetHighT, targetLowT,
    autoMode ? "true" : "false", useDryMode ? "true" : "false",
    useFeels ? "true" : "false", useOutdoor ? "true" : "false", heartbeatOn ? "true" : "false",
    windowHint() ? "true" : "false", stateName[acState], (unsigned long)rem);
  apiHeaders();
  server.send(200, "application/json", buf);
}

void savePrefs() {
  prefs.putFloat("tth", targetHighT);
  prefs.putFloat("ttl", targetLowT);
  prefs.putBool("auto", autoMode);
  prefs.putBool("dry", useDryMode);
  prefs.putBool("feels", useFeels);
  prefs.putBool("out", useOutdoor);
  prefs.putBool("hb", heartbeatOn);
}

void handleSet() {
  if (!requireApi()) return;
  if (server.hasArg("tth")) targetHighT = constrain(server.arg("tth").toFloat(), 20.0f, 40.0f);
  if (server.hasArg("ttl")) targetLowT  = constrain(server.arg("ttl").toFloat(), 20.0f, 40.0f);
  if (targetLowT > targetHighT) {
    if (server.hasArg("tth") && !server.hasArg("ttl")) targetLowT = targetHighT;
    else targetHighT = targetLowT;
  }
  if (server.hasArg("auto"))  autoMode    = server.arg("auto") == "1";
  if (server.hasArg("dry"))   useDryMode  = server.arg("dry") == "1";
  if (server.hasArg("feels")) useFeels    = server.arg("feels") == "1";
  if (server.hasArg("out"))   useOutdoor  = server.arg("out") == "1";
  if (server.hasArg("hb"))    heartbeatOn = server.arg("hb") == "1";
  savePrefs();
  apiHeaders();
  server.send(200, "text/plain", "ok");
}

void handleManual() {
  if (!requireApi()) return;
  timerActive = false;
  autoMode = false;
  prefs.putBool("auto", false);
  String m = server.arg("m");
  AcState s = (m == "cool") ? ST_COOL : (m == "fan") ? ST_FAN : (m == "dry") ? ST_DRY : ST_OFF;
  applyState(s, true, true);
  apiHeaders();
  server.send(200, "text/plain", "ok");
}

void handleTimer() {
  if (!requireApi()) return;
  int mins = server.arg("min").toInt();
  if (mins <= 0) {
    timerActive = false;
  } else {
    mins = constrain(mins, 1, 240);
    autoMode = false;
    prefs.putBool("auto", false);
    timerEndMs = millis() + (uint32_t)mins * 60000UL;
    timerActive = true;
    applyState(coolModeState(), true, true);
  }
  apiHeaders();
  server.send(200, "text/plain", "ok");
}

void handleHistory() {
  if (!requireApi()) return;
  int hours = constrain(server.hasArg("hours") ? server.arg("hours").toInt() : 24, 1, 168);
  time_t now = nowTs();
  uint32_t from = now ? (uint32_t)now - (uint32_t)hours * 3600UL : 0;

  uint16_t n = 0;
  for (uint16_t i = 0; i < histCount; i++) {
    if (hist[(histHead + HIST_N - histCount + i) % HIST_N].ts >= from) n++;
  }
  uint16_t stride = max<uint16_t>(1, (n + 399) / 400);

  apiHeaders();
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "application/json", "");
  String chunk;
  chunk.reserve(1024);
  chunk = "{\"step\":" + String(300UL * stride) + ",\"p\":[";
  bool first = true;
  uint16_t k = 0;
  for (uint16_t i = 0; i < histCount; i++) {
    const Rec &r = hist[(histHead + HIST_N - histCount + i) % HIST_N];
    if (r.ts < from || ((k++ % stride) != 0)) continue;
    char b[72];
    if (r.o == OUT_NONE)
      snprintf(b, sizeof(b), "%s[%lu,%d,%d,%d,null]", first ? "" : ",", (unsigned long)r.ts, r.t, r.h, r.st);
    else
      snprintf(b, sizeof(b), "%s[%lu,%d,%d,%d,%d]", first ? "" : ",", (unsigned long)r.ts, r.t, r.h, r.st, r.o);
    first = false;
    chunk += b;
    if (chunk.length() > 900) { server.sendContent(chunk); chunk = ""; }
  }
  chunk += "]}";
  server.sendContent(chunk);
  server.sendContent("");
}

void updateDisplay() {
  if (!lcdOk) return;
  Wire.beginTransmission(0x27);
  if (Wire.endTransmission() != 0) { lcdOk = false; return; }

  char row1[17], row2[17], timeStr[6] = "--:--", dateStr[7] = "--/--";
  time_t now = nowTs();
  if (now > 0) {
    struct tm ti;
    localtime_r(&now, &ti);
    strftime(timeStr, sizeof(timeStr), "%H:%M", &ti);
    strftime(dateStr, sizeof(dateStr), "%d-%b", &ti);
  }
  const char* st = (acState == ST_COOL) ? "COOL" : (acState == ST_FAN) ? "FAN" : (acState == ST_DRY) ? "DRY" : "OFF";
  snprintf(row1, sizeof(row1), "T%.1f H%d%% %s", isnan(curT) ? 0.0f : curT, isnan(curH) ? 0 : (int)lroundf(curH), timeStr);
  snprintf(row2, sizeof(row2), "AC: %-4s | %s", st, dateStr);
  lcd.setCursor(0, 0); lcd.print(row1);
  lcd.setCursor(0, 1); lcd.print(row2);
}

void enhancedSerialLog() {
  time_t ts = nowTs();
  if (!ts) return;
  struct tm ti;
  localtime_r(&ts, &ti);
  char tb[24], ob[8];
  strftime(tb, sizeof(tb), "%Y-%m-%d %H:%M:%S", &ti);
  if (outdoorValid()) snprintf(ob, sizeof(ob), "%.1f", (float)outT); else strcpy(ob, "N/A");
  Serial.printf("[LOG] %s | T:%.1f F:%.1f H:%.0f%% Out:%s St:%s %s\n",
                tb, isnan(curT) ? 0.0f : curT, controlTemp(), isnan(curH) ? 0.0f : curH,
                ob, stateName[acState], autoMode ? "Auto" : "Man");
}

void setup() {
  Serial.begin(115200);
  irsend.begin();
  prefs.begin("ac", false);

  targetHighT = constrain(prefs.getFloat("tth", 28.5f), 20.0f, 40.0f);
  targetLowT  = constrain(prefs.getFloat("ttl", 27.0f), 20.0f, 40.0f);
  if (targetLowT > targetHighT) targetLowT = targetHighT;
  autoMode    = prefs.getBool("auto", true);
  useDryMode  = prefs.getBool("dry", false);
  useFeels    = prefs.getBool("feels", true);
  useOutdoor  = prefs.getBool("out", true);
  heartbeatOn = prefs.getBool("hb", true);

  if (LittleFS.begin(true)) loadHistory();

  Wire.begin(21, 22);
  Wire.setClock(100000);
  sht31.begin(0x44);

  Wire.beginTransmission(0x27);
  if (Wire.endTransmission() == 0) {
    lcd.init(); lcd.backlight(); lcdOk = true;
    lcd.setCursor(0, 0); lcd.print("AC Controller");
    lcd.setCursor(0, 1); lcd.print("Booting...");
  }

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) delay(500);
  if (WiFi.status() == WL_CONNECTED) Serial.println(WiFi.localIP());
  if (MDNS.begin("ac-controller")) Serial.println("http://ac-controller.local");

  configTime(GMT_OFFSET_SEC, 0, "pool.ntp.org", "time.google.com");

  static const char* apiHdrKeys[] = { "X-API-Key" };
  server.collectHeaders(apiHdrKeys, 1);
  server.on("/", []() { server.send_P(200, "text/html", PAGE); });
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/set", HTTP_GET, handleSet);
  server.on("/api/manual", HTTP_GET, handleManual);
  server.on("/api/timer", HTTP_GET, handleTimer);
  server.on("/api/display", HTTP_GET, []() {
    if (!requireApi()) return;
    apiHeaders();
    sendRawP(RAW_DISP);
    server.send(200, "text/plain", "ok");
  });
  server.on("/api/history", HTTP_GET, handleHistory);
  server.onNotFound(handleNotFound);
  server.begin();

  xTaskCreatePinnedToCore(weatherTask, "weather", 12288, NULL, 1, NULL, 0);
}

void loop() {
  server.handleClient();
  uint32_t now = millis();

  if (WiFi.status() != WL_CONNECTED && now - lastWifi > 30000) { lastWifi = now; WiFi.reconnect(); }

  if (now - lastRead >= 5000) {
    lastRead = now;
    float t = sht31.readTemperature(), h = sht31.readHumidity();
    if (!isnan(t) && !isnan(h)) { curT = t + TEMP_OFFSET; curH = h + RH_OFFSET; }
    else if (mockSensor) { curT = 28.5f + TEMP_OFFSET; curH = 65.0f + RH_OFFSET; }
    else { curT = NAN; curH = NAN; }
    control();
  }

  if (now - lastLog >= LOG_MS)  { lastLog = now; logPoint(); enhancedSerialLog(); }
  if (now - lastSave >= SAVE_MS){ lastSave = now; saveHistory(); }
  if (now - lastDisp >= 1000)   { lastDisp = now; updateDisplay(); }
}
