#include <Arduino.h>
#include <math.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <WiFiManager.h>        // To save wifi password, instead of hard coding
#include <ESPAsyncWebServer.h>  // For web server
#include <HTTPClient.h>         // Node-Red
#include <Wire.h>               // I2C communication
#include <SPI.h>
#include <SPIFFS.h>          // File system
#include <HardwareSerial.h>  // Serial communication
#include "time.h"            // Time management
#include <esp_sntp.h>        // Silent background SNTP sync callback
#include <U8g2lib.h>         // OLED display
#include <Preferences.h>     // To store users' settings
#include <Adafruit_AHT10.h>  // For temperature, humidity
#include <Dusk2Dawn.h>       // For Sunset & Sunrise
#include <esp_task_wdt.h>    // Hardware watchdog timer
#include <new>               // Safe non-throwing allocation for /upload JSON body

// -- RS485 Setup
#define RXD2 16
#define TXD2 17
#define RS485_EN 4
#define LED_PIN 2
#define BUZZER 32
HardwareSerial rs485(1);
unsigned long lastModbusPoll = 0;
unsigned long lastValidModbus = 0;
unsigned long lastModbusReset = 0;
uint8_t modbusFailCount = 0;
const uint8_t MODBUS_FAIL_LIMIT = 10;
bool sensorDataStale = false;

// -- NTC Setup
unsigned long lastNTCReadTime = 0;

// -- Global variables for settings (No heap String members -> cross-core safe)
Preferences preferences;
struct DeviceSettings {
  uint8_t tempPrecision;      // 0,1,2
  uint8_t humidityPrecision;  // 0,1,2
  uint32_t ahtInterval;       // >=1

  float ntcResistance;  // 100..65535 (fits 16-bit Modbus register)
  float betaConstant;
  float ntcOffset;
  uint32_t ntcInterval;

  uint8_t luxPercentageMode;  // 0 auto, 1 manual
  uint32_t maxLuxValue;
  uint32_t minLuxValue;
  uint32_t luxInterval;
  uint32_t luxUpdateThreshold;
  uint32_t luxSaveInterval;

  uint8_t enableMDNS;  // 1 = ON (default), 0 = deleted/off
  char mdnsHost[36];   // Hostname without ".local

  uint8_t enableNodeRed;  // 0 or 1
  char nodeRedIP[64];
  uint16_t nodeRedPort;
  uint32_t nodeRedInterval;

  uint8_t enableRS485;      // 0 = disabled, 1 = enabled
  uint8_t modbusDeviceID;   // 1-247
  uint32_t modbusBaudRate;  // 9600, 19200, 38400, 57600, 115200
  uint32_t modbusInterval;  // seconds (share interval)

  long gmtOffset;       // seconds
  uint8_t clockFormat;  // 12 or 24

  float latitude;
  float longitude;
  float tzOffset;  // timezone offset in hours (e.g. 5.5 for +5:30)

  char placeStart[12];
  char placeEnd[12];
};

DeviceSettings settings;
DeviceSettings stagedSettings;
portMUX_TYPE settingsMux = portMUX_INITIALIZER_UNLOCKED;

// -- Deferred Action Flags (Safe execution outside async_tcp thread)
volatile bool pendingSaveAndSync = false;
volatile bool pendingLuxReset = false;
volatile bool pendingFactoryReset = false;
volatile bool pendingMdnsUpdate = false;
volatile bool pendingRestart = false;
volatile bool pendingWiFiConnect = false;
volatile bool pendingWiFiForget = false;
volatile bool pendingTimeSync = false;

// -- Silent NTP Sync Tracking
time_t lastNtpSyncEpoch = 0;
uint32_t ntpSyncCounter = 0;
uint32_t lastHandledNtpSync = 0;

uint8_t prevEnableRS485 = 0;
uint8_t prevSlaveDeviceID = 1;
uint32_t prevSlaveBaudRate = 115200;

// -- Feedback LED Setup
bool ledState = false;
unsigned long ledStartTime = 0;
unsigned long ledDuration = 50;
const unsigned long ledDurationRX = 60;   // receive blink
const unsigned long ledDurationTX = 120;  // transmit blink

// -- Buzzer Feedback
bool buzzerState = false;
unsigned long buzzerStartTime = 0;
unsigned long buzzerDuration = 100;

// -- LCD Setup
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
unsigned long lastLCDUpdate = 0;
unsigned long lastLCDInitRefresh = 0;

// -- Temperature and Humidity sensor setup
Adafruit_AHT10 aht;
bool ahtConnected = false;
uint8_t ahtFailCount = 0;
const uint8_t AHT_FAIL_LIMIT = 5;
unsigned long lastAHTReadTime = 0;
unsigned long lastAHTReinitTime = 0;

// -- Sunset and Sunrise setup
int sunriseMinutes = -1;
int sunsetMinutes = -1;
char sunriseStr[6] = "--:--";
char sunsetStr[6] = "--:--";
bool ntpSynced = false;
int lastCalcDay = -1;

// -- Light sensor (LUX) setup
bool luxConnected = false;
unsigned long lastLuxReadTime = 0;
unsigned long lastLuxSaveTime = 0;
float luxFiltered = 0;  // EMA filtered value
bool luxInitialized = false;
float previousLux = 0;
long luxDiff = 0;

// -- Sensor Values Storage
float ntcTemp = 0.0f;
float ahtTemp = 0.0f;
float humidity = 0.0f;
uint32_t luxValue = 0;
uint8_t sunlightPercentage = 0;

// -- Serial Output
unsigned long lastSerialPrint = 0;

// -- Time Management
const char *ntpServer = "pool.ntp.org";
const char *ntpServer2 = "time.nist.gov";
const int daylightOffset_sec = 0;
unsigned long lastNtpCheck = 0;

// -- Web Server
AsyncWebServer server(80);
bool webServerStarted = false;

// -- Node-Red
bool nodeRedConnected = false;
int httpResponseCode = 0;

// -- Node-RED Real-Time Ping State
volatile bool pendingNodeRedPing = false;
char nrPingTargetIP[64] = "";
uint16_t nrPingTargetPort = 1880;
bool nrPingInProgress = false;
bool nrPingHasResult = false;
bool nrPingTcpOk = false;
bool nrPingHttpOk = false;
int nrPingHttpCode = 0;
uint32_t nrPingLatencyMs = 0;
unsigned long nrLastPushMs = 0;
uint32_t nrLastPushLatencyMs = 0;

// -- /upload Wireless Flash Uploader (Fixed Auth: esp / 456456, Max 3 Attempts, No Forget)
bool spiffsMounted = false;
SemaphoreHandle_t fsMutex = nullptr;
SemaphoreHandle_t uploadAuthMutex = nullptr;

static constexpr size_t MAX_SMALL_JSON_BYTES = 1024;
static constexpr uint32_t MIN_FREE_HEAP_FOR_UPLOAD = 16000;
static constexpr uint8_t UPLOAD_AUTH_MAX_ATTEMPTS = 3;
static constexpr unsigned long UPLOAD_SESSION_TTL_MS = 900000UL;  // 15 min inactivity timeout

const char *UPLOAD_ADMIN_ID = "esp";
const char *UPLOAD_ADMIN_PASS = "456456";

uint8_t uploadAuthFailedAttempts = 0;
bool uploadAuthLocked = false;          // Resets ONLY on fresh hardware restart
char uploadSessionToken[65] = "";       // 256-bit random hex token (64 chars + NUL)
IPAddress uploadSessionIp(0, 0, 0, 0);  // Token bound to client IP
unsigned long uploadSessionLastSeenMs = 0;

struct FsFileUploadSession {
  bool active = false;
  AsyncWebServerRequest *owner = nullptr;
  File file;
  char path[36] = "";
  size_t bytesWritten = 0;
  bool fileOpened = false;
  bool ok = false;
  char errorMsg[64] = "";
};
FsFileUploadSession fsUploadSession;

struct SmallJsonBody {
  char data[MAX_SMALL_JSON_BYTES + 1];
  size_t len = 0;
  bool overflow = false;
};

static const char UPLOAD_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Solar Weather Flash Uploader</title>
<style>
  :root{--bg:#0d1117;--card:#161b22;--bd:#30363d;--tx:#e6edf3;--mut:#8b949e;--acc:#2f81f7;--ok:#3fb950;--warn:#d29922;--err:#f85149}
  *{box-sizing:border-box;font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
  body{margin:0;background:var(--bg);color:var(--tx);padding:20px}
  .wrap{max-width:720px;margin:0 auto}
  .card{background:var(--card);border:1px solid var(--bd);border-radius:12px;padding:18px;margin-bottom:16px}
  .hidden{display:none!important}
  h1{margin:0 0 6px;font-size:20px;display:flex;justify-content:space-between;align-items:center;gap:10px;flex-wrap:wrap}
  .sub{color:var(--mut);font-size:13px;margin:0 0 14px}
  .field{margin-bottom:12px}
  .field label{display:block;font-size:12px;color:var(--mut);margin-bottom:5px;font-weight:600}
  .field input{width:100%;background:#0d1117;border:1px solid var(--bd);border-radius:8px;padding:10px 12px;color:var(--tx);font-size:14px;outline:none}
  .field input:focus{border-color:var(--acc)}
  .alert{padding:10px 12px;border-radius:8px;font-size:13px;margin-bottom:12px;border:1px solid var(--bd);background:#0d1117}
  .alert.err{border-color:rgba(248,81,73,.5);background:rgba(248,81,73,.1);color:#ffa198}
  .alert.ok{border-color:rgba(63,185,80,.5);background:rgba(63,185,80,.1);color:#7ee787}
  .alert.warn{border-color:rgba(210,153,34,.5);background:rgba(210,153,34,.1);color:#f2cc60}
  .stats{display:grid;grid-template-columns:repeat(auto-fit,minmax(140px,1fr));gap:10px;margin-bottom:12px}
  .stat{background:#0d1117;border:1px solid var(--bd);border-radius:8px;padding:10px}
  .stat b{display:block;font-size:15px;margin-top:2px}
  .stat span{font-size:11px;color:var(--mut);text-transform:uppercase}
  .bar{height:8px;background:#21262d;border-radius:99px;overflow:hidden}
  .bar>div{height:100%;background:var(--acc);width:0%;transition:width .18s}
  .drop{border:2px dashed var(--bd);border-radius:10px;padding:24px 16px;text-align:center;cursor:pointer;transition:.15s}
  .drop.over{border-color:var(--acc);background:rgba(47,129,247,.08)}
  .drop.has-files{border-color:var(--ok);background:rgba(63,185,80,.04);text-align:left;padding:16px}
  .dz-head{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px;gap:8px;flex-wrap:wrap}
  .dz-list{display:flex;flex-direction:column;gap:6px;max-height:220px;overflow:auto}
  .dz-item{display:flex;align-items:center;justify-content:space-between;gap:10px;background:#0d1117;border:1px solid var(--bd);border-radius:8px;padding:7px 10px;font-size:13px}
  .dz-name{font-family:ui-monospace,Consolas,monospace;word-break:break-all}
  .dz-meta{display:flex;align-items:center;gap:8px;flex-shrink:0}
  .dz-sz{font-family:ui-monospace,Consolas,monospace;font-size:12px;color:var(--mut)}
  .dz-rm{background:transparent;border:1px solid rgba(248,81,73,.4);color:var(--err);border-radius:6px;padding:2px 7px;font-size:12px;cursor:pointer}
  .row{display:flex;gap:10px;flex-wrap:wrap;margin-top:12px;align-items:center}
  button,a.btn{background:var(--acc);color:#fff;border:0;border-radius:8px;padding:9px 14px;font-size:14px;font-weight:600;cursor:pointer;text-decoration:none;display:inline-flex;align-items:center;gap:6px}
  button.sec,a.sec{background:#21262d;border:1px solid var(--bd);color:var(--tx)}
  button.del{background:transparent;border:1px solid rgba(248,81,73,.4);color:var(--err);padding:4px 9px;font-size:12px}
  button:disabled{opacity:.5;cursor:not-allowed}
  #log{margin-top:12px;font-family:ui-monospace,Consolas,monospace;font-size:12px;background:#0d1117;border:1px solid var(--bd);border-radius:8px;padding:10px;max-height:160px;overflow:auto;white-space:pre-wrap;display:none}
  table{width:100%;border-collapse:collapse;font-size:13px}
  th,td{text-align:left;padding:8px 6px;border-bottom:1px solid var(--bd)}
  th{color:var(--mut);font-weight:600;font-size:12px}
  td.sz{font-family:ui-monospace,Consolas,monospace;color:var(--mut);white-space:nowrap}
  td.act{text-align:right;white-space:nowrap}
</style>
</head>
<body>
<div class="wrap">
  <div class="card" id="authCard" style="max-width:440px;margin:32px auto">
    <h1><span>Protected Flash Uploader</span></h1>
    <p class="sub">Sign in with Admin credentials. Maximum 3 failed attempts before a fresh hardware restart is required.</p>
    <div id="authMsg" class="alert hidden"></div>
    <form id="loginForm" onsubmit="doLogin(event)">
      <div class="field">
        <label for="uName">Admin Username</label>
        <input id="uName" type="text" autocomplete="username" required>
      </div>
      <div class="field">
        <label for="uPass">Password</label>
        <input id="uPass" type="password" autocomplete="current-password" required>
      </div>
      <div class="row">
        <button id="loginBtn" type="submit">Unlock</button>
      </div>
    </form>
  </div>

  <div id="uploaderApp" class="hidden">
    <div class="card">
      <h1>
        <span>Flash Storage Uploader</span>
        <span style="display:flex;gap:8px;flex-wrap:wrap">
          <a class="btn sec" href="/">Open Home</a>
          <button class="sec" onclick="rebootDevice()">Reboot</button>
          <button class="del" onclick="doLogout()">Logout</button>
        </span>
      </h1>
      <p class="sub">Drop all <b>.gz</b> / web files from your <code>data/</code> folder here to upload directly into SPIFFS flash.</p>
      <div class="stats">
        <div class="stat"><span>Board / FS</span><b id="stBoard">-</b></div>
        <div class="stat"><span>Storage Used</span><b id="stUsed">-</b></div>
        <div class="stat"><span>Storage Free</span><b id="stFree">-</b></div>
        <div class="stat"><span>Free Heap</span><b id="stHeap">-</b></div>
      </div>
      <div class="bar"><div id="stBar"></div></div>
    </div>

    <div class="card">
      <div class="drop" id="dropZone" onclick="fileInput.click()">
        <div id="dzEmpty">
          <div style="font-size:15px;font-weight:600">Drag &amp; drop the files here</div>
          <div style="font-size:12px;color:var(--mut);margin-top:4px">Supports multiple files (index.html.gz, config.html.gz, dashboard.svg.gz, settings.svg.gz)</div>
        </div>
        <div id="dzFilled" class="hidden">
          <div class="dz-head">
            <span style="font-size:13px;font-weight:600;color:var(--ok)" id="dzSummary">0 files ready to upload</span>
            <span style="font-size:12px;color:var(--mut)">Click or drop more files to add</span>
          </div>
          <div id="dropFileList" class="dz-list"></div>
        </div>
        <input id="fileInput" type="file" multiple style="display:none">
      </div>
      <div class="row">
        <button id="upBtn" onclick="uploadQueued()" disabled>Upload (0)</button>
        <button id="clrBtn" class="sec" onclick="clearQueue()" disabled>Clear Queue</button>
        <button class="sec" onclick="loadList()">Refresh List</button>
        <span id="upStatus" style="font-size:13px;color:var(--mut)"></span>
      </div>
      <div class="bar" style="margin-top:10px"><div id="upBar"></div></div>
      <div id="log"></div>
    </div>

    <div class="card">
      <h1 style="font-size:16px;margin-bottom:10px"><span>Files in Flash (<span id="fCount">0</span>)</span></h1>
      <table>
        <thead><tr><th>Path</th><th>Size</th><th style="text-align:right">Action</th></tr></thead>
        <tbody id="fBody"><tr><td colspan="3" style="color:var(--mut)">Loading...</td></tr></tbody>
      </table>
    </div>
  </div>
</div>
<script>
let authToken = '';
let queued = [];

const authCard = document.getElementById('authCard');
const authMsg = document.getElementById('authMsg');
const loginBtn = document.getElementById('loginBtn');
const uploaderApp = document.getElementById('uploaderApp');

const dropZone = document.getElementById('dropZone');
const dzEmpty = document.getElementById('dzEmpty');
const dzFilled = document.getElementById('dzFilled');
const dzSummary = document.getElementById('dzSummary');
const dropFileList = document.getElementById('dropFileList');
const fileInput = document.getElementById('fileInput');
const upBtn = document.getElementById('upBtn');
const clrBtn = document.getElementById('clrBtn');
const upStatus = document.getElementById('upStatus');
const upBar = document.getElementById('upBar');
const logEl = document.getElementById('log');

function escHtml(s){
  return String(s).replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
}
function fmtBytes(b){
  if(b >= 1048576) return (b/1048576).toFixed(2)+' MB';
  if(b >= 1024) return (b/1024).toFixed(1)+' KB';
  return b+' B';
}
function showAuthAlert(type, msg){
  authMsg.className = 'alert ' + type;
  authMsg.textContent = msg;
  authMsg.classList.remove('hidden');
}
function authHeaders(){
  return authToken ? { 'X-Upload-Token': authToken } : {};
}
function lockUiToAuth(msg){
  authToken = '';
  uploaderApp.classList.add('hidden');
  authCard.classList.remove('hidden');
  if(msg) showAuthAlert('err', msg);
}
function addLog(msg){
  logEl.style.display='block';
  logEl.textContent += msg + '\n';
  logEl.scrollTop = logEl.scrollHeight;
}

function renderDropZone(){
  upBtn.textContent = 'Upload (' + queued.length + ')';
  upBtn.disabled = queued.length === 0;
  clrBtn.disabled = queued.length === 0;
  if(!queued.length){
    dropZone.classList.remove('has-files');
    dzEmpty.classList.remove('hidden');
    dzFilled.classList.add('hidden');
    dropFileList.innerHTML = '';
    return;
  }
  const totalBytes = queued.reduce((s, f) => s + f.size, 0);
  dropZone.classList.add('has-files');
  dzEmpty.classList.add('hidden');
  dzFilled.classList.remove('hidden');
  dzSummary.textContent = queued.length + ' file' + (queued.length > 1 ? 's' : '') + ' ready (' + fmtBytes(totalBytes) + ')';
  dropFileList.innerHTML = queued.map((f, idx) =>
    '<div class="dz-item" onclick="event.stopPropagation()">' +
      '<span class="dz-name">' + escHtml(f.name) + '</span>' +
      '<span class="dz-meta"><span class="dz-sz">' + fmtBytes(f.size) + '</span>' +
      '<button type="button" class="dz-rm" title="Remove" onclick="removeQueued(' + idx + ',event)">&times;</button></span>' +
    '</div>'
  ).join('');
}
function addFilesToQueue(fileList){
  const incoming = Array.from(fileList || []);
  for(const f of incoming){
    const existingIdx = queued.findIndex(x => x.name === f.name);
    if(existingIdx >= 0) queued[existingIdx] = f;
    else queued.push(f);
  }
  fileInput.value = '';
  renderDropZone();
}
function removeQueued(idx, ev){
  if(ev) ev.stopPropagation();
  queued.splice(idx, 1);
  renderDropZone();
}
function clearQueue(){
  queued = [];
  fileInput.value = '';
  renderDropZone();
}

fileInput.addEventListener('change', e => addFilesToQueue(e.target.files));
dropZone.addEventListener('dragover', e => { e.preventDefault(); dropZone.classList.add('over'); });
dropZone.addEventListener('dragleave', () => dropZone.classList.remove('over'));
dropZone.addEventListener('drop', e => {
  e.preventDefault();
  dropZone.classList.remove('over');
  addFilesToQueue(e.dataTransfer.files);
});

async function checkAuthStatus(){
  try{
    const r = await fetch('/api/upload-auth/status', { cache:'no-store' });
    const d = await r.json();
    if(d.locked){
      loginBtn.disabled = true;
      showAuthAlert('err', 'LOCKED: Maximum 3 failed attempts reached. A fresh hardware restart of the ESP32 is required.');
    } else {
      loginBtn.disabled = false;
      if(d.failedAttempts > 0){
        showAuthAlert('warn', 'Failed attempts: ' + d.failedAttempts + '/3. Remaining: ' + d.remainingAttempts);
      }
    }
  }catch(e){}
}

async function doLogin(ev){
  ev.preventDefault();
  const username = document.getElementById('uName').value.trim();
  const password = document.getElementById('uPass').value;
  loginBtn.disabled = true;
  try{
    const r = await fetch('/api/upload-auth/login', {
      method:'POST',
      headers:{'Content-Type':'application/json'},
      body: JSON.stringify({ username, password })
    });
    const d = await r.json();
    if(r.ok && d.ok && d.token){
      authToken = d.token;
      document.getElementById('uPass').value = '';
      authMsg.classList.add('hidden');
      authCard.classList.add('hidden');
      uploaderApp.classList.remove('hidden');
      await loadList();
      return;
    }
    if(d.locked){
      loginBtn.disabled = true;
      showAuthAlert('err', d.error || 'LOCKED after 3 failed attempts. Fresh hardware restart required.');
    } else {
      loginBtn.disabled = false;
      showAuthAlert('err', (d.error || 'Invalid credentials') + ' (' + d.remainingAttempts + ' attempt(s) left)');
    }
  }catch(e){
    loginBtn.disabled = false;
    showAuthAlert('err', 'Connection error: ' + e.message);
  }
}

async function doLogout(){
  try{ await fetch('/api/upload-auth/logout', { method:'POST', headers: authHeaders() }); }catch(e){}
  clearQueue();
  lockUiToAuth('');
  showAuthAlert('ok', 'Logged out securely.');
}

async function uploadQueued(){
  if(!queued.length || !authToken) return;
  upBtn.disabled = true;
  clrBtn.disabled = true;
  logEl.textContent = '';
  let okCount = 0;
  for(let i=0;i<queued.length;i++){
    const f = queued[i];
    upStatus.textContent = 'Uploading ' + (i+1) + '/' + queued.length + ': ' + f.name;
    upBar.style.width = Math.round((i / queued.length) * 100) + '%';
    const fd = new FormData();
    fd.append('file', f, f.name);
    try{
      const r = await fetch('/api/fs/upload', { method:'POST', headers: authHeaders(), body:fd });
      if(r.status === 401){ lockUiToAuth('Session expired. Please login again.'); return; }
      const j = await r.json();
      if(r.ok && j.ok){
        okCount++;
        addLog('[OK] ' + j.path + ' (' + fmtBytes(j.bytes) + ')');
      } else {
        addLog('[ERR] ' + f.name + ': ' + (j.error || r.status));
      }
    }catch(err){
      addLog('[ERR] ' + f.name + ': ' + err.message);
    }
  }
  upBar.style.width = '100%';
  upStatus.textContent = 'Done: ' + okCount + '/' + queued.length + ' uploaded.';
  clearQueue();
  await loadList();
}

async function delFile(path){
  if(!confirm('Delete ' + path + '?')) return;
  const r = await fetch('/api/fs/delete?path=' + encodeURIComponent(path), { method:'POST', headers: authHeaders() });
  if(r.status === 401){ lockUiToAuth('Session expired. Please login again.'); return; }
  if(r.ok) await loadList();
}

async function rebootDevice(){
  if(!confirm('Reboot device now?')) return;
  const r = await fetch('/api/fs/reboot', { method:'POST', headers: authHeaders() });
  if(r.status === 401){ lockUiToAuth('Session expired. Please login again.'); return; }
  upStatus.textContent = 'Rebooting...';
}

async function loadList(){
  try{
    const r = await fetch('/api/fs/list', { cache:'no-store', headers: authHeaders() });
    if(r.status === 401){ lockUiToAuth('Session expired. Please login again.'); return; }
    const d = await r.json();
    document.getElementById('stBoard').textContent = d.board + ' / ' + d.fsType;
    document.getElementById('stUsed').textContent = fmtBytes(d.usedBytes) + ' / ' + fmtBytes(d.totalBytes);
    document.getElementById('stFree').textContent = fmtBytes(d.freeBytes);
    document.getElementById('stHeap').textContent = fmtBytes(d.freeHeap);
    const pct = d.totalBytes ? Math.min(100, (d.usedBytes / d.totalBytes) * 100) : 0;
    document.getElementById('stBar').style.width = pct.toFixed(1) + '%';
    document.getElementById('fCount').textContent = d.files.length;
    const tb = document.getElementById('fBody');
    if(!d.files.length){
      tb.innerHTML = '<tr><td colspan="3" style="color:var(--mut)">No files in flash yet. Upload your data/ files above.</td></tr>';
      return;
    }
    d.files.sort((a,b)=>a.name.localeCompare(b.name));
    tb.innerHTML = d.files.map(f =>
      '<tr><td>' + escHtml(f.name) + '</td><td class="sz">' + fmtBytes(f.size) +
      '</td><td class="act"><button class="del" onclick="delFile(\'' + f.name.replace(/\\/g,'\\\\').replace(/'/g,"\\'") + '\')">Delete</button></td></tr>'
    ).join('');
  }catch(e){
    document.getElementById('fBody').innerHTML = '<tr><td colspan="3" style="color:var(--err)">Failed to read flash list</td></tr>';
  }
}

checkAuthStatus();
</script>
</body>
</html>)rawliteral";

// -- Welcome Message
const char MSG_WELCOME[] PROGMEM = "ESP";
const char MSG_SUBTITLE[] PROGMEM = "SPV - LOG";
const char MSG_DEVELOPER[] PROGMEM = "developed by M.Maity";

// Forward declarations
uint32_t spiffsTotalBytes = 0;
uint32_t spiffsUsedBytes = 0;

// Forward declarations
void calculateSunriseSunset();
void sendSettingsToSlave(uint8_t targetDeviceID, uint32_t targetBaudRate);
void applyMDNS();
void setReceiveMode();
void drawCenteredStr(int y, const char *str, const uint8_t *font);
void executeNodeRedPing();

//////////////////////   SAFE HELPERS   //////////////////////

float safeJsonFloat(float v) {
  return (isnan(v) || isinf(v)) ? 0.0f : v;
}

void sanitizeSafeStr(char *str, size_t maxLen) {
  if (!str || maxLen == 0) return;
  str[maxLen - 1] = '\0';
  for (size_t i = 0; str[i] != '\0'; i++) {
    if (str[i] == '"' || str[i] == '\\' || (uint8_t)str[i] < 32) {
      str[i] = '\0';
      break;
    }
  }
}

void getDefaultMDNS(char *out, size_t len) {
  uint64_t mac = ESP.getEfuseMac();  // Built into Arduino core, works before WiFi.begin()
  snprintf(out, len, "mysolar-%02x%02x", (uint8_t)(mac >> 32), (uint8_t)(mac >> 40));
}

void sanitizeMDNSHost(char *str, size_t maxLen) {
  if (!str || maxLen == 0) return;
  str[maxLen - 1] = '\0';
  // Strip ".local" suffix if user typed it
  char *dot = strcasestr(str, ".local");
  if (dot) *dot = '\0';

  size_t w = 0;
  for (size_t r = 0; str[r] != '\0' && w < 32; r++) {
    char c = tolower((unsigned char)str[r]);
    if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || (c == '-' && w > 0)) {
      str[w++] = c;
    }
  }
  while (w > 0 && str[w - 1] == '-') w--;  // No trailing hyphen
  str[w] = '\0';
}

//////////////////////   BLINK FEEDBACK LED   //////////////////////

void triggerLED(unsigned long duration) {
  digitalWrite(LED_PIN, HIGH);
  ledState = true;
  ledStartTime = millis();
  ledDuration = duration;
}

void updateLED() {
  // Fast blink pattern when transmitter is not responding
  if (sensorDataStale) {
    static unsigned long lastStaleToggle = 0;
    if (millis() - lastStaleToggle >= 100) {  // 100ms on/off = rapid blink
      lastStaleToggle = millis();
      ledState = !ledState;
      digitalWrite(LED_PIN, ledState ? HIGH : LOW);
    }
    return;
  }

  // Normal single-blink for TX/RX feedback
  if (ledState && millis() - ledStartTime >= ledDuration) {
    digitalWrite(LED_PIN, LOW);
    ledState = false;
  }
}

//////////////////////   BLINK FEEDBACK BUZZER   //////////////////////

void triggerBuzzer(unsigned long duration) {
  digitalWrite(BUZZER, HIGH);
  buzzerState = true;
  buzzerStartTime = millis();
  buzzerDuration = duration;
}

void updateBuzzer() {
  if (buzzerState && millis() - buzzerStartTime >= buzzerDuration) {
    digitalWrite(BUZZER, LOW);
    buzzerState = false;
  }
}

//////////////////////   DEFAULT SETTINGS   //////////////////////

void setDefaultSettings(DeviceSettings &cfg) {
  cfg.tempPrecision = 1;
  cfg.humidityPrecision = 0;
  cfg.ahtInterval = 1000;

  cfg.ntcResistance = 10000.0f;
  cfg.betaConstant = 3435.0f;
  cfg.ntcOffset = 0.0f;
  cfg.ntcInterval = 1000;

  cfg.luxPercentageMode = 0;
  cfg.maxLuxValue = 100;
  cfg.minLuxValue = 1;
  cfg.luxInterval = 1000;
  cfg.luxUpdateThreshold = 200;
  cfg.luxSaveInterval = 300;

  cfg.enableMDNS = 1;
  getDefaultMDNS(cfg.mdnsHost, sizeof(cfg.mdnsHost));

  cfg.enableNodeRed = 0;
  cfg.nodeRedIP[0] = '\0';
  cfg.nodeRedPort = 1880;
  cfg.nodeRedInterval = 10000;

  cfg.enableRS485 = 0;
  cfg.modbusDeviceID = 1;
  cfg.modbusBaudRate = 115200;
  cfg.modbusInterval = 2000;

  cfg.gmtOffset = 19800;
  cfg.clockFormat = 24;

  cfg.latitude = 22.5726f;
  cfg.longitude = 88.3639f;
  cfg.tzOffset = 5.5f;

  cfg.placeStart[0] = '\0';
  cfg.placeEnd[0] = '\0';
}

//////////////////////   SANITIZE SETTINGS   //////////////////////

void sanitizeSettings(DeviceSettings &cfg) {
  if (cfg.tempPrecision > 2) cfg.tempPrecision = 1;
  if (cfg.humidityPrecision > 2) cfg.humidityPrecision = 0;
  if (cfg.ahtInterval < 100) cfg.ahtInterval = 100;
  if (cfg.ntcInterval < 100) cfg.ntcInterval = 100;

  if (isnan(cfg.ntcResistance) || cfg.ntcResistance < 100.0f || cfg.ntcResistance > 65535.0f)
    cfg.ntcResistance = 10000.0f;
  if (isnan(cfg.betaConstant) || cfg.betaConstant <= 0.0f || cfg.betaConstant > 65535.0f)
    cfg.betaConstant = 3435.0f;
  if (isnan(cfg.ntcOffset) || cfg.ntcOffset < -50.0f || cfg.ntcOffset > 50.0f)
    cfg.ntcOffset = 0.0f;

  if (cfg.luxPercentageMode > 1) cfg.luxPercentageMode = 0;
  if (cfg.luxInterval < 100) cfg.luxInterval = 100;
  if (cfg.luxUpdateThreshold < 10) cfg.luxUpdateThreshold = 10;
  if (cfg.luxSaveInterval < 300) cfg.luxSaveInterval = 300;
  if (cfg.luxPercentageMode == 1 && cfg.maxLuxValue <= cfg.minLuxValue) {
    cfg.maxLuxValue = cfg.minLuxValue + 100;
  }

  if (cfg.nodeRedPort == 0) cfg.nodeRedPort = 1880;
  if (cfg.nodeRedInterval < 100) cfg.nodeRedInterval = 100;

  if (cfg.modbusDeviceID < 1 || cfg.modbusDeviceID > 247) cfg.modbusDeviceID = 1;
  if (cfg.modbusBaudRate == 0) cfg.modbusBaudRate = 115200;
  if (cfg.modbusInterval < 100) cfg.modbusInterval = 100;

  if (cfg.clockFormat != 12 && cfg.clockFormat != 24) cfg.clockFormat = 24;
  if (isnan(cfg.latitude) || cfg.latitude < -90.0f || cfg.latitude > 90.0f) cfg.latitude = 22.5726f;
  if (isnan(cfg.longitude) || cfg.longitude < -180.0f || cfg.longitude > 180.0f) cfg.longitude = 88.3639f;
  if (isnan(cfg.tzOffset) || cfg.tzOffset < -12.0f || cfg.tzOffset > 14.0f) cfg.tzOffset = 5.5f;

  if (cfg.enableMDNS > 1) cfg.enableMDNS = 1;
  sanitizeMDNSHost(cfg.mdnsHost, sizeof(cfg.mdnsHost));
  if (cfg.enableMDNS && cfg.mdnsHost[0] == '\0') {
    getDefaultMDNS(cfg.mdnsHost, sizeof(cfg.mdnsHost));
  }
  sanitizeSafeStr(cfg.nodeRedIP, sizeof(cfg.nodeRedIP));
  sanitizeSafeStr(cfg.placeStart, sizeof(cfg.placeStart));
  sanitizeSafeStr(cfg.placeEnd, sizeof(cfg.placeEnd));
}

//////////////////////   LOAD SETTINGS   //////////////////////

void loadSettings() {
  Serial.println("\n========== LOADING SETTINGS ==========");

  DeviceSettings loaded;
  setDefaultSettings(loaded);

  preferences.begin("device", true);  // read-only

  loaded.tempPrecision = preferences.getUChar("tPrec", 1);
  loaded.humidityPrecision = preferences.getUChar("hPrec", 0);
  loaded.ahtInterval = preferences.getULong("ahtMs", 1000);

  loaded.ntcResistance = preferences.getFloat("ntcR", 10000.0f);
  loaded.betaConstant = preferences.getFloat("beta", 3435.0f);
  loaded.ntcOffset = preferences.getFloat("ntcOff", 0.0f);
  loaded.ntcInterval = preferences.getULong("ntcMs", 1000);

  loaded.luxPercentageMode = preferences.getUChar("luxMode", 0);
  loaded.maxLuxValue = preferences.getULong("luxMax", 100);
  loaded.minLuxValue = preferences.getULong("luxMin", 1);
  loaded.luxInterval = preferences.getULong("luxMs", 1000);
  loaded.luxUpdateThreshold = preferences.getULong("luxThr", 200);
  loaded.luxSaveInterval = preferences.getULong("luxSave", 300);

  loaded.enableMDNS = preferences.getUChar("mdnsEn", 1);
  if (preferences.isKey("mdnsHost")) {
    preferences.getString("mdnsHost", loaded.mdnsHost, sizeof(loaded.mdnsHost));
  }

  loaded.enableNodeRed = preferences.getUChar("nrEn", 0);
  if (preferences.isKey("nrIP")) {
    preferences.getString("nrIP", loaded.nodeRedIP, sizeof(loaded.nodeRedIP));
  }
  loaded.nodeRedPort = preferences.getUInt("nrPort", 1880);
  loaded.nodeRedInterval = preferences.getULong("nrMs", 10000);

  loaded.enableRS485 = preferences.getUChar("rsEn", 0);
  loaded.modbusDeviceID = preferences.getUChar("rsID", 1);
  loaded.modbusBaudRate = preferences.getULong("rsBaud", 115200);
  loaded.modbusInterval = preferences.getULong("rsMs", 2000);

  loaded.gmtOffset = preferences.getLong("gmt", 19800);
  loaded.clockFormat = preferences.getUChar("clkFmt", 24);

  loaded.latitude = preferences.getFloat("lat", 22.5726f);
  loaded.longitude = preferences.getFloat("lon", 88.3639f);
  loaded.tzOffset = preferences.getFloat("tzOff", 5.5f);

  if (preferences.isKey("plStart")) {
    preferences.getString("plStart", loaded.placeStart, sizeof(loaded.placeStart));
  }
  if (preferences.isKey("plEnd")) {
    preferences.getString("plEnd", loaded.placeEnd, sizeof(loaded.placeEnd));
  }

  preferences.end();

  sanitizeSettings(loaded);

  portENTER_CRITICAL(&settingsMux);
  settings = loaded;
  stagedSettings = loaded;
  portEXIT_CRITICAL(&settingsMux);

  prevEnableRS485 = settings.enableRS485;
  prevSlaveDeviceID = settings.modbusDeviceID;
  prevSlaveBaudRate = settings.modbusBaudRate;

  Serial.println("=======================================\n");
}

//////////////////////   SAVE SETTINGS   //////////////////////

void saveSettings() {
  portENTER_CRITICAL(&settingsMux);
  sanitizeSettings(settings);
  DeviceSettings snap = settings;
  portEXIT_CRITICAL(&settingsMux);

  preferences.begin("device", false);  // write mode

  preferences.putUChar("tPrec", snap.tempPrecision);
  preferences.putUChar("hPrec", snap.humidityPrecision);
  preferences.putULong("ahtMs", snap.ahtInterval);

  preferences.putFloat("ntcR", snap.ntcResistance);
  preferences.putFloat("beta", snap.betaConstant);
  preferences.putFloat("ntcOff", snap.ntcOffset);
  preferences.putULong("ntcMs", snap.ntcInterval);

  preferences.putUChar("luxMode", snap.luxPercentageMode);
  preferences.putULong("luxMax", snap.maxLuxValue);
  preferences.putULong("luxMin", snap.minLuxValue);
  preferences.putULong("luxMs", snap.luxInterval);
  preferences.putULong("luxThr", snap.luxUpdateThreshold);
  preferences.putULong("luxSave", snap.luxSaveInterval);

  preferences.putUChar("mdnsEn", snap.enableMDNS);
  preferences.putString("mdnsHost", snap.mdnsHost);

  preferences.putUChar("nrEn", snap.enableNodeRed);
  preferences.putString("nrIP", snap.nodeRedIP);
  preferences.putUInt("nrPort", snap.nodeRedPort);
  preferences.putULong("nrMs", snap.nodeRedInterval);

  preferences.putUChar("rsEn", snap.enableRS485);
  preferences.putUChar("rsID", snap.modbusDeviceID);
  preferences.putULong("rsBaud", snap.modbusBaudRate);
  preferences.putULong("rsMs", snap.modbusInterval);

  preferences.putLong("gmt", snap.gmtOffset);
  preferences.putUChar("clkFmt", snap.clockFormat);

  preferences.putFloat("lat", snap.latitude);
  preferences.putFloat("lon", snap.longitude);
  preferences.putFloat("tzOff", snap.tzOffset);

  preferences.putString("plStart", snap.placeStart);
  preferences.putString("plEnd", snap.placeEnd);

  preferences.end();
  Serial.println("Settings Saved to NVS");
}

// Lightweight NVS helper so Auto-LUX calibration doesn't rewrite all 28 NVS keys
void saveLuxBounds() {
  portENTER_CRITICAL(&settingsMux);
  uint32_t maxL = settings.maxLuxValue;
  uint32_t minL = settings.minLuxValue;
  portEXIT_CRITICAL(&settingsMux);

  preferences.begin("device", false);
  preferences.putULong("luxMax", maxL);
  preferences.putULong("luxMin", minL);
  preferences.end();
}

//////////////////////   I2C RECOVERY & AHT RE-INIT   //////////////////////

void recoverI2CBus() {
  Serial.println("[I2C] Recovering I2C bus...");
  Wire.end();
  delay(5);

  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, OUTPUT);

  // Clock SCL up to 16 times to release any slave holding SDA low
  for (int i = 0; i < 16; i++) {
    digitalWrite(SCL, LOW);
    delayMicroseconds(10);
    digitalWrite(SCL, HIGH);
    delayMicroseconds(10);
  }

  // Generate I2C STOP condition (SDA LOW -> SCL HIGH -> SDA HIGH)
  pinMode(SDA, OUTPUT);
  digitalWrite(SDA, LOW);
  delayMicroseconds(10);
  digitalWrite(SCL, HIGH);
  delayMicroseconds(10);
  digitalWrite(SDA, HIGH);
  delayMicroseconds(10);

  Wire.begin();
  Wire.setTimeOut(100);  // 100ms timeout prevents I2C lockups

  // Re-sync OLED I2C interface without clearing screen content
  u8g2.initInterface();
  Serial.println("[I2C] Bus recovery complete");
}

void reinitAHT10() {
  Serial.println("[AHT10] Attempting sensor re-initialization...");
  recoverI2CBus();
  delay(20);
  if (aht.begin()) {
    ahtConnected = true;
    ahtFailCount = 0;
    Serial.println("[AHT10] Re-initialization successful!");
  } else {
    ahtConnected = false;
    Serial.println("[AHT10] Re-initialization failed.");
  }
}

//////////////////////   WIFI SETUP   //////////////////////

bool connectToSavedWiFi() {
  Serial.println("\n==============================");
  Serial.println("WiFi Connection Started");
  Serial.println("==============================");

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(0, 12, "Connecting WiFi...");
  u8g2.sendBuffer();

  WiFiManager wm;
  bool success = false;

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin();

  const int MAX_ATTEMPTS = 5;
  for (int attempts = 0; attempts < MAX_ATTEMPTS; attempts++) {
    char attemptStr[16];
    snprintf(attemptStr, sizeof(attemptStr), "Attempt: %d/5", attempts + 1);

    u8g2.drawStr(0, 24, attemptStr);
    u8g2.sendBuffer();
    Serial.printf("[INFO] %s\n", attemptStr);

    // Poll every 250ms up to 2s per attempt so association is caught right through the end
    for (int step = 0; step < 8; step++) {
      if (WiFi.status() == WL_CONNECTED) {
        Serial.println("\n[SUCCESS] Connected to Saved WiFi");
        Serial.printf("SSID       : %s\n", WiFi.SSID().c_str());
        Serial.printf("IP Address : %s\n", WiFi.localIP().toString().c_str());
        Serial.println("==============================\n");

        u8g2.clearBuffer();
        u8g2.drawStr(0, 12, "WiFi Connected!");
        u8g2.drawStr(0, 24, "SSID:");
        u8g2.drawStr(0, 36, WiFi.SSID().c_str());
        u8g2.drawStr(0, 48, "IP:");
        u8g2.drawStr(0, 60, WiFi.localIP().toString().c_str());
        u8g2.sendBuffer();

        delay(2000);
        return true;
      }
      delay(250);
    }
  }

  // Failed to connect -> launch Config Portal
  Serial.println("\n[WARNING] No saved WiFi found!");
  Serial.println("[INFO] Starting Config Portal...");

  u8g2.clearBuffer();
  u8g2.drawStr(0, 12, "No Saved WiFi!");
  u8g2.drawStr(0, 24, "Starting AP...");
  u8g2.drawStr(0, 36, "AP IP:");
  u8g2.drawStr(0, 48, "192.168.4.1");
  u8g2.drawStr(0, 60, "Connect & Setup");
  u8g2.sendBuffer();

  delay(1500);

  wm.setConfigPortalTimeout(60);
  success = wm.autoConnect("Solar Weather");

  if (success) {
    WiFi.setAutoReconnect(true);
    u8g2.clearBuffer();
    u8g2.drawStr(0, 12, "WiFi Connected!");
    u8g2.drawStr(0, 24, "SSID:");
    u8g2.drawStr(0, 36, WiFi.SSID().c_str());
    u8g2.drawStr(0, 48, "IP:");
    u8g2.drawStr(0, 60, WiFi.localIP().toString().c_str());
    u8g2.sendBuffer();

    delay(2000);
    return true;
  } else {
    Serial.println("\n[ERROR] Config Portal Timeout!");
    u8g2.clearBuffer();
    u8g2.drawStr(0, 12, "Time over!");
    u8g2.sendBuffer();

    delay(1000);
    WiFi.mode(WIFI_STA);  // Return cleanly to STA mode for background reconnects
    return false;
  }
}

void safeReboot(const char *oledMsg) {
  Serial.printf("\n[SYSTEM] %s\n", oledMsg);
  triggerLED(100);
  triggerBuzzer(100);

  // Wait 500ms while feeding WDT so AsyncWebServer flushes HTTP 200 OK cleanly
  unsigned long t = millis();
  while (millis() - t < 500) {
    esp_task_wdt_reset();
    updateLED();
    updateBuzzer();
    delay(10);
  }

  // Safely idle RS485 transceiver and GPIO outputs
  setReceiveMode();
  rs485.flush();
  digitalWrite(LED_PIN, LOW);
  digitalWrite(BUZZER, LOW);

  u8g2.clearBuffer();
  drawCenteredStr(35, oledMsg, u8g2_font_t0_14_tr);
  u8g2.sendBuffer();

  // Unmount file system & mDNS cleanly (Wi-Fi NVS credentials untouched)
  MDNS.end();
  SPIFFS.end();
  delay(100);
  ESP.restart();
}

void startSafeWiFiPortal(bool wipeCredentials) {
  Serial.printf("\n[WiFi] Starting AP Portal for 300s (Forget=%s)\n", wipeCredentials ? "YES" : "NO");
  triggerLED(100);
  triggerBuzzer(100);

  // Allow HTTP 200 response to reach browser before stopping AsyncWebServer
  unsigned long t = millis();
  while (millis() - t < 600) {
    esp_task_wdt_reset();
    updateLED();
    updateBuzzer();
    delay(10);
  }

  setReceiveMode();
  rs485.flush();
  digitalWrite(LED_PIN, LOW);
  digitalWrite(BUZZER, LOW);

  // Pause 12s loopTask WDT during the 300s captive portal window
  esp_task_wdt_delete(NULL);

  // Release Port 80 so WiFiManager's portal server has zero port conflicts
  MDNS.end();
  if (webServerStarted) {
    server.end();
  }
  delay(100);

  WiFiManager wm;
  WiFi.setAutoReconnect(false);

  if (wipeCredentials) {
    wm.resetSettings();
    WiFi.disconnect(false, true);  // Erase saved SSID & password from NVS
  } else {
    WiFi.disconnect(false, false);  // Disconnect current session only; preserve NVS
  }
  delay(200);

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(0, 12, wipeCredentials ? "WiFi Forgotten!" : "Connect WiFi AP");
  u8g2.drawStr(0, 24, "AP: Solar Weather");
  u8g2.drawStr(0, 36, "IP: 192.168.4.1");
  u8g2.drawStr(0, 48, "Timeout: 300s");
  u8g2.drawStr(0, 60, "Connect & Setup");
  u8g2.sendBuffer();

  wm.setConfigPortalTimeout(300);
  bool connected = wm.startConfigPortal("Solar Weather");

  if (connected && WiFi.status() == WL_CONNECTED) {
    Serial.println("[WiFi] Connected via Portal! Restarting automatically...");
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x12_tf);
    u8g2.drawStr(0, 20, "WiFi Connected!");
    u8g2.drawStr(0, 36, WiFi.SSID().c_str());
    u8g2.drawStr(0, 52, "Restarting...");
    u8g2.sendBuffer();
    delay(1000);
    SPIFFS.end();
    delay(100);
    ESP.restart();
  } else {
    Serial.println("[WiFi] 300s AP Timeout. Returning to normal mode...");
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x12_tf);
    u8g2.drawStr(0, 24, "AP Timeout (300s)");
    u8g2.drawStr(0, 42, wipeCredentials ? "Offline Mode" : "Reconnecting...");
    u8g2.sendBuffer();
    delay(1000);

    WiFi.mode(WIFI_STA);
    if (!wipeCredentials) {
      WiFi.setAutoReconnect(true);
      WiFi.begin();
    }
    if (webServerStarted) {
      server.begin();
    }
    applyMDNS();

    lastValidModbus = millis();
    lastModbusReset = millis();

    esp_task_wdt_add(NULL);
    esp_task_wdt_reset();
  }
}

//////////////////////   TIME SETUP (BOOT & SILENT BACKGROUND)   //////////////////////

// Runs silently in lwIP background thread whenever NTP server replies
void onNtpSyncCallback(struct timeval *tv) {
  time_t syncedNow = (tv && tv->tv_sec > 0) ? tv->tv_sec : time(nullptr);
  portENTER_CRITICAL(&settingsMux);
  lastNtpSyncEpoch = syncedNow;
  ntpSyncCounter++;
  ntpSynced = true;
  portEXIT_CRITICAL(&settingsMux);
}

void formatSyncTimestamp(time_t ep, char *out, size_t len) {
  if (ep < 1735689600) {  // Before 2025 -> ignore unsynced / 2024 fallback time
    strlcpy(out, "Not synced yet", len);
    return;
  }
  struct tm ti;
  localtime_r(&ep, &ti);
  strftime(out, len, "%d %b %Y %H:%M:%S", &ti);  // e.g. 03 Oct 2026 16:32:56
}

// Silent background NTP trigger - never blocks loop() or touches OLED
void syncNTPInBackground() {
  if (WiFi.status() == WL_CONNECTED) {
    configTime(settings.gmtOffset, daylightOffset_sec, ntpServer, ntpServer2);
    Serial.println("[NTP] Background SNTP sync configured/triggered.");
  }
}

// Uses year 2024 as fallback so >= 2025 checks only pass after genuine NTP sync
void applyFallbackTimeIfUnsynced() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 10) || timeinfo.tm_year < (2024 - 1900)) {
    struct tm tm = { 0 };
    tm.tm_year = 2024 - 1900;
    tm.tm_mon = 0;
    tm.tm_mday = 1;
    tm.tm_hour = 12;
    tm.tm_min = 0;
    tm.tm_sec = 0;
    tm.tm_isdst = -1;

    time_t t = mktime(&tm);
    struct timeval now = { .tv_sec = t, .tv_usec = 0 };
    settimeofday(&now, nullptr);
    Serial.println("[TIME] Fallback time applied (01/01/2024 12:00:00).");
  }
}

// Used only once during setup() to display boot status on OLED
void configDateTimeBoot() {
  Serial.println("\n==============================");
  Serial.println("Date & Time Configuration");
  Serial.println("==============================");

  if (WiFi.status() != WL_CONNECTED) {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x12_tf);
    u8g2.drawStr(0, 24, "No WiFi!");
    u8g2.drawStr(0, 36, "Time not synced!");
    u8g2.drawStr(0, 48, "Starting offline...");
    u8g2.sendBuffer();

    delay(1500);
    applyFallbackTimeIfUnsynced();
    return;
  }

  configTime(settings.gmtOffset, daylightOffset_sec, ntpServer, ntpServer2);

  int attempts = 0;
  const int MAX_ATTEMPTS = 5;
  struct tm timeinfo;

  while (attempts < MAX_ATTEMPTS) {
    char attemptStr[16];
    snprintf(attemptStr, sizeof(attemptStr), "Attempt: %d/5", attempts + 1);

    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x12_tf);
    u8g2.drawStr(0, 12, "Syncing Time...");
    u8g2.drawStr(0, 24, attemptStr);
    u8g2.sendBuffer();

    if (getLocalTime(&timeinfo, 1000) && timeinfo.tm_year >= (2025 - 1900)) {
      ntpSynced = true;
      Serial.println("[SUCCESS] Time synced from NTP server.");
      break;
    }
    attempts++;
  }

  if (ntpSynced && getLocalTime(&timeinfo, 10)) {
    char timeStr[24];
    char dateStr[24];
    char gmtStr[30];

    strftime(timeStr, sizeof(timeStr), "Time: %H:%M:%S", &timeinfo);
    strftime(dateStr, sizeof(dateStr), "Date: %d.%m.%Y", &timeinfo);
    strftime(gmtStr, sizeof(gmtStr), "GMT: %z %Z", &timeinfo);

    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_t0_14_tr);
    u8g2.drawStr(0, 16, timeStr);
    u8g2.drawStr(0, 32, dateStr);
    u8g2.drawStr(0, 62, gmtStr);
    u8g2.sendBuffer();
    delay(1500);
  } else {
    applyFallbackTimeIfUnsynced();
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x12_tf);
    u8g2.drawStr(0, 12, "Time not synced!");
    u8g2.drawStr(0, 24, "Syncing in bg...");
    u8g2.drawStr(0, 48, "Starting offline...");
    u8g2.sendBuffer();
    delay(1500);
  }
}

//////////////////////   /upload AUTH & SAFE SPIFFS HELPERS   //////////////////////

String sanitizeUploadPath(String raw) {
  raw.trim();
  int slash = raw.lastIndexOf('/');
  int bslash = raw.lastIndexOf('\\');
  int cut = (slash > bslash) ? slash : bslash;
  if (cut >= 0)
    raw = raw.substring(cut + 1);
  raw.trim();
  // SPIFFS max path length on ESP32 is 31 chars including leading '/'
  if (raw.isEmpty() || raw.indexOf("..") >= 0 || raw.length() > 30)
    return "";
  return String("/") + raw;
}

bool secureEquals(const char *a, const char *b) {
  if (!a || !b)
    return false;
  size_t la = strlen(a);
  size_t lb = strlen(b);
  size_t maxLen = (la > lb) ? la : lb;
  uint8_t diff = (uint8_t)(la ^ lb);
  for (size_t i = 0; i < maxLen; i++) {
    uint8_t ca = (i < la) ? (uint8_t)a[i] : 0;
    uint8_t cb = (i < lb) ? (uint8_t)b[i] : 0;
    diff |= (uint8_t)(ca ^ cb);
  }
  return diff == 0;
}

bool extractJsonString(const char *json, const char *key, String &out) {
  if (!json || !key) return false;
  char pattern[40];
  snprintf(pattern, sizeof(pattern), "\"%s\"", key);
  const char *p = strstr(json, pattern);
  if (!p) return false;
  p += strlen(pattern);
  while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
  if (*p != ':') return false;
  p++;
  while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
  if (*p != '"') return false;
  p++;
  out = "";
  while (*p && *p != '"') {
    if (*p == '\\' && *(p + 1)) p++;
    out += *p++;
  }
  return (*p == '"');
}

// Strict fixed credentials check: esp / 456456 (no Forget option)
bool verifyUploadCredentials(const String &user, const String &pass) {
  String cleanUser = user;
  cleanUser.trim();
  cleanUser.toLowerCase();
  String cleanPass = pass;
  cleanPass.trim();
  if (cleanUser.isEmpty() || cleanPass.isEmpty())
    return false;
  return secureEquals(cleanUser.c_str(), UPLOAD_ADMIN_ID) && secureEquals(cleanPass.c_str(), UPLOAD_ADMIN_PASS);
}

void generateUploadSessionToken(IPAddress clientIp) {
  uint8_t raw[32];
  esp_fill_random(raw, sizeof(raw));
  static const char HEX_CHARS[] = "0123456789abcdef";
  for (int i = 0; i < 32; i++) {
    uploadSessionToken[i * 2] = HEX_CHARS[(raw[i] >> 4) & 0x0F];
    uploadSessionToken[i * 2 + 1] = HEX_CHARS[raw[i] & 0x0F];
  }
  uploadSessionToken[64] = '\0';
  uploadSessionIp = clientIp;
  uploadSessionLastSeenMs = millis();
}

void invalidateUploadSession() {
  memset(uploadSessionToken, 0, sizeof(uploadSessionToken));
  uploadSessionIp = IPAddress(0, 0, 0, 0);
  uploadSessionLastSeenMs = 0;
}

bool isUploadRequestAuthorized(AsyncWebServerRequest *req) {
  if (!req || !uploadAuthMutex)
    return false;
  if (!req->hasHeader("X-Upload-Token"))
    return false;
  String hdr = req->getHeader("X-Upload-Token")->value();
  if (hdr.length() != 64)
    return false;

  bool ok = false;
  if (xSemaphoreTake(uploadAuthMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    if (!uploadAuthLocked && uploadSessionToken[0] != '\0') {
      bool expired = (millis() - uploadSessionLastSeenMs) > UPLOAD_SESSION_TTL_MS;
      bool ipMatch = (req->client() && req->client()->remoteIP() == uploadSessionIp);
      if (!expired && ipMatch && secureEquals(uploadSessionToken, hdr.c_str())) {
        uploadSessionLastSeenMs = millis();
        ok = true;
      } else if (expired) {
        invalidateUploadSession();
      }
    }
    xSemaphoreGive(uploadAuthMutex);
  }
  return ok;
}

void handleSmallJsonBody(AsyncWebServerRequest *req, uint8_t *data, size_t len,
                         size_t index, size_t total) {
  if (index == 0) {
    SmallJsonBody *buf = new (std::nothrow) SmallJsonBody();
    req->_tempObject = buf;
    req->onDisconnect([req]() {
      if (req->_tempObject) {
        delete static_cast<SmallJsonBody *>(req->_tempObject);
        req->_tempObject = nullptr;
      }
    });
    if (buf && total > MAX_SMALL_JSON_BYTES) {
      buf->overflow = true;
    }
  }

  SmallJsonBody *buf = static_cast<SmallJsonBody *>(req->_tempObject);
  if (!buf || buf->overflow)
    return;

  if (buf->len + len > MAX_SMALL_JSON_BYTES) {
    buf->overflow = true;
    return;
  }

  memcpy(buf->data + buf->len, data, len);
  buf->len += len;
  buf->data[buf->len] = '\0';
}

void abortFsFileUploadIfOwner(AsyncWebServerRequest *req) {
  if (!fsMutex)
    return;
  if (xSemaphoreTake(fsMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
    if (fsUploadSession.active && fsUploadSession.owner == req) {
      if (fsUploadSession.file)
        fsUploadSession.file.close();
      if (spiffsMounted && fsUploadSession.fileOpened && fsUploadSession.path[0] != '\0' && SPIFFS.exists(fsUploadSession.path)) {
        SPIFFS.remove(fsUploadSession.path);
      }
      fsUploadSession.active = false;
      fsUploadSession.owner = nullptr;
      fsUploadSession.fileOpened = false;
    }
    xSemaphoreGive(fsMutex);
  }
}

void handleFsFileUploadChunk(AsyncWebServerRequest *req, const String &filename,
                             size_t index, uint8_t *data, size_t len, bool final) {
  if (!fsMutex)
    return;

  if (index == 0) {
    if (!isUploadRequestAuthorized(req))
      return;
    if (xSemaphoreTake(fsMutex, pdMS_TO_TICKS(1000)) != pdTRUE)
      return;

    if (fsUploadSession.active) {
      xSemaphoreGive(fsMutex);
      return;
    }

    fsUploadSession.active = true;
    fsUploadSession.owner = req;
    fsUploadSession.bytesWritten = 0;
    fsUploadSession.fileOpened = false;
    fsUploadSession.ok = false;
    fsUploadSession.path[0] = '\0';
    fsUploadSession.errorMsg[0] = '\0';

    req->onDisconnect([req]() {
      abortFsFileUploadIfOwner(req);
    });

    String cleanPath = sanitizeUploadPath(filename);
    if (!spiffsMounted) {
      strlcpy(fsUploadSession.errorMsg, "SPIFFS not mounted", sizeof(fsUploadSession.errorMsg));
    } else if (ESP.getFreeHeap() < MIN_FREE_HEAP_FOR_UPLOAD) {
      strlcpy(fsUploadSession.errorMsg, "Low memory - retry shortly", sizeof(fsUploadSession.errorMsg));
    } else if (cleanPath.isEmpty()) {
      strlcpy(fsUploadSession.errorMsg, "Invalid or too-long filename (max 30 chars)", sizeof(fsUploadSession.errorMsg));
    } else {
      strlcpy(fsUploadSession.path, cleanPath.c_str(), sizeof(fsUploadSession.path));
      if (SPIFFS.exists(fsUploadSession.path))
        SPIFFS.remove(fsUploadSession.path);
      fsUploadSession.file = SPIFFS.open(fsUploadSession.path, "w");
      if (!fsUploadSession.file) {
        strlcpy(fsUploadSession.errorMsg, "Failed to create file in SPIFFS", sizeof(fsUploadSession.errorMsg));
      } else {
        fsUploadSession.fileOpened = true;
        fsUploadSession.ok = true;
      }
    }
    xSemaphoreGive(fsMutex);
  }

  if (len > 0) {
    if (xSemaphoreTake(fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
      if (fsUploadSession.active && fsUploadSession.owner == req && fsUploadSession.ok && fsUploadSession.file) {
        size_t written = fsUploadSession.file.write(data, len);
        fsUploadSession.bytesWritten += written;
        if (written != len) {
          fsUploadSession.ok = false;
          strlcpy(fsUploadSession.errorMsg, "Flash write failed (SPIFFS full)", sizeof(fsUploadSession.errorMsg));
        }
      }
      xSemaphoreGive(fsMutex);
    }
  }

  if (final) {
    if (xSemaphoreTake(fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
      if (fsUploadSession.active && fsUploadSession.owner == req) {
        if (fsUploadSession.file) {
          fsUploadSession.file.flush();
          fsUploadSession.file.close();
        }
        if (!fsUploadSession.ok && fsUploadSession.fileOpened && fsUploadSession.path[0] != '\0' && SPIFFS.exists(fsUploadSession.path)) {
          SPIFFS.remove(fsUploadSession.path);
        }
        if (spiffsMounted) {
          spiffsTotalBytes = SPIFFS.totalBytes();
          spiffsUsedBytes = SPIFFS.usedBytes();
        }
        Serial.printf("[UPLOAD] %s -> %s (%u B)\n",
                      fsUploadSession.ok ? "OK" : "FAIL",
                      fsUploadSession.path,
                      (unsigned)fsUploadSession.bytesWritten);
      }
      xSemaphoreGive(fsMutex);
    }
  }
}

void sendWebFile(AsyncWebServerRequest *request, const char *path, const char *contentType) {
  if (ESP.getFreeHeap() < 12000) {
    request->send(503, "text/plain", "Low memory");
    return;
  }

  String gzPath = String(path) + ".gz";
  bool noStore = (strcmp(contentType, "text/html") == 0);

  if (spiffsMounted && SPIFFS.exists(gzPath)) {
    AsyncWebServerResponse *response = request->beginResponse(SPIFFS, gzPath, contentType);
    response->addHeader("Content-Encoding", "gzip");
    if (noStore) response->addHeader("Cache-Control", "no-store");
    request->send(response);
    return;
  }

  if (spiffsMounted && SPIFFS.exists(path)) {
    AsyncWebServerResponse *response = request->beginResponse(SPIFFS, path, contentType);
    if (noStore) response->addHeader("Cache-Control", "no-store");
    request->send(response);
    return;
  }

  if (strcmp(path, "/index.html") == 0) {
    Serial.println("[HTTP] /index.html missing -> redirecting to /upload");
    request->redirect("/upload");
    return;
  }

  request->send(404, "text/plain", "File not found (open /upload to add files)");
}

//////////////////////   SERVER SETUP   //////////////////////

void setupWebServer() {
  if (webServerStarted)
    return;  // Already started — never re-add handlers to avoid memory leaks!

  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    sendWebFile(request, "/index.html", "text/html");
  });
  server.on("/index.html", HTTP_GET, [](AsyncWebServerRequest *request) {
    sendWebFile(request, "/index.html", "text/html");
  });
  server.on("/config.html", HTTP_GET, [](AsyncWebServerRequest *request) {
    sendWebFile(request, "/config.html", "text/html");
  });
  server.on("/dashboard.svg", HTTP_GET, [](AsyncWebServerRequest *request) {
    sendWebFile(request, "/dashboard.svg", "image/svg+xml");
  });
  server.on("/settings.svg", HTTP_GET, [](AsyncWebServerRequest *request) {
    sendWebFile(request, "/settings.svg", "image/svg+xml");
  });

  // --- Built-in Wireless Flash Uploader (/upload) ---
  server.on("/upload", HTTP_GET, [](AsyncWebServerRequest *req) {
    size_t totalLen = sizeof(UPLOAD_HTML) - 1;
    AsyncWebServerResponse *res = req->beginChunkedResponse(
      "text/html",
      [totalLen](uint8_t *buffer, size_t maxLen, size_t index) -> size_t {
        if (index >= totalLen) return 0;
        size_t toCopy = totalLen - index;
        if (toCopy > maxLen) toCopy = maxLen;
        memcpy_P(buffer, UPLOAD_HTML + index, toCopy);
        return toCopy;
      });
    res->addHeader("Cache-Control", "no-store");
    req->send(res);
  });

  // --- GET /api/upload-auth/status ---
  server.on("/api/upload-auth/status", HTTP_GET, [](AsyncWebServerRequest *req) {
    bool locked = false;
    uint8_t failed = 0;
    if (uploadAuthMutex && xSemaphoreTake(uploadAuthMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
      locked = uploadAuthLocked;
      failed = uploadAuthFailedAttempts;
      xSemaphoreGive(uploadAuthMutex);
    }
    uint8_t rem = (failed >= UPLOAD_AUTH_MAX_ATTEMPTS) ? 0 : (UPLOAD_AUTH_MAX_ATTEMPTS - failed);
    char json[128];
    snprintf(json, sizeof(json),
             "{\"locked\":%s,\"failedAttempts\":%u,\"remainingAttempts\":%u}",
             locked ? "true" : "false", failed, rem);
    AsyncWebServerResponse *res = req->beginResponse(200, "application/json", json);
    res->addHeader("Cache-Control", "no-store");
    req->send(res);
  });

  // --- POST /api/upload-auth/login (esp / 456456, Max 3 failed attempts -> hardware restart required) ---
  server.on(
    "/api/upload-auth/login", HTTP_POST,
    [](AsyncWebServerRequest *req) {
      SmallJsonBody *buf = static_cast<SmallJsonBody *>(req->_tempObject);
      String user, pass;
      if (buf && !buf->overflow && buf->len > 0) {
        extractJsonString(buf->data, "username", user);
        extractJsonString(buf->data, "password", pass);
      }
      if (buf) {
        delete buf;
        req->_tempObject = nullptr;
      }

      bool alreadyLocked = false;
      if (uploadAuthMutex && xSemaphoreTake(uploadAuthMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
        alreadyLocked = uploadAuthLocked;
        xSemaphoreGive(uploadAuthMutex);
      }
      if (alreadyLocked) {
        req->send(423, "application/json",
                  "{\"ok\":false,\"locked\":true,\"remainingAttempts\":0,"
                  "\"error\":\"Locked after 3 failed attempts. Fresh hardware restart required.\"}");
        return;
      }

      bool valid = verifyUploadCredentials(user, pass);
      int httpCode = 401;
      char json[220];
      json[0] = '\0';

      if (uploadAuthMutex && xSemaphoreTake(uploadAuthMutex, pdMS_TO_TICKS(300)) == pdTRUE) {
        if (valid) {
          uploadAuthFailedAttempts = 0;
          IPAddress ip = req->client() ? req->client()->remoteIP() : IPAddress(0, 0, 0, 0);
          generateUploadSessionToken(ip);
          snprintf(json, sizeof(json), "{\"ok\":true,\"token\":\"%s\"}", uploadSessionToken);
          httpCode = 200;
        } else {
          if (uploadAuthFailedAttempts < UPLOAD_AUTH_MAX_ATTEMPTS)
            uploadAuthFailedAttempts++;
          if (uploadAuthFailedAttempts >= UPLOAD_AUTH_MAX_ATTEMPTS) {
            uploadAuthLocked = true;
            invalidateUploadSession();
          }
          uint8_t rem = (uploadAuthFailedAttempts >= UPLOAD_AUTH_MAX_ATTEMPTS)
                          ? 0
                          : (UPLOAD_AUTH_MAX_ATTEMPTS - uploadAuthFailedAttempts);
          snprintf(json, sizeof(json),
                   "{\"ok\":false,\"locked\":%s,\"remainingAttempts\":%u,\"error\":\"%s\"}",
                   uploadAuthLocked ? "true" : "false", rem,
                   uploadAuthLocked ? "Maximum attempts reached. Fresh hardware restart required."
                                    : "Invalid admin username or password");
          httpCode = uploadAuthLocked ? 423 : 401;
        }
        xSemaphoreGive(uploadAuthMutex);
      }

      AsyncWebServerResponse *res = req->beginResponse(httpCode, "application/json", json);
      res->addHeader("Cache-Control", "no-store");
      req->send(res);
    },
    nullptr, handleSmallJsonBody);

  // --- POST /api/upload-auth/logout ---
  server.on("/api/upload-auth/logout", HTTP_POST, [](AsyncWebServerRequest *req) {
    if (isUploadRequestAuthorized(req) && uploadAuthMutex && xSemaphoreTake(uploadAuthMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
      invalidateUploadSession();
      xSemaphoreGive(uploadAuthMutex);
    }
    req->send(200, "application/json", "{\"ok\":true}");
  });

  // --- POST /api/fs/reboot ---
  server.on("/api/fs/reboot", HTTP_POST, [](AsyncWebServerRequest *req) {
    if (!isUploadRequestAuthorized(req)) {
      req->send(401, "application/json", "{\"ok\":false,\"error\":\"Unauthorized\"}");
      return;
    }
    req->send(200, "application/json", "{\"ok\":true,\"msg\":\"Restarting...\"}");
    pendingRestart = true;
  });

  // --- GET /api/fs/list ---
  server.on("/api/fs/list", HTTP_GET, [](AsyncWebServerRequest *req) {
    if (!isUploadRequestAuthorized(req)) {
      req->send(401, "application/json", "{\"ok\":false,\"error\":\"Unauthorized\"}");
      return;
    }
    uint32_t totalB = spiffsMounted ? SPIFFS.totalBytes() : 0;
    uint32_t usedB = spiffsMounted ? SPIFFS.usedBytes() : 0;
    uint32_t freeB = (totalB > usedB) ? (totalB - usedB) : 0;

    AsyncResponseStream *res = req->beginResponseStream("application/json");
    res->addHeader("Cache-Control", "no-store");
    res->printf("{\"board\":\"ESP32-Dev\",\"fsType\":\"%s\",\"usedBytes\":%lu,\"totalBytes\":%lu,\"freeBytes\":%lu,\"freeHeap\":%lu,\"files\":[",
                spiffsMounted ? "SPIFFS" : "UNMOUNTED",
                (unsigned long)usedB, (unsigned long)totalB,
                (unsigned long)freeB, (unsigned long)ESP.getFreeHeap());

    bool first = true;
    if (spiffsMounted && fsMutex && xSemaphoreTake(fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
      File root = SPIFFS.open("/");
      if (root) {
        for (File f = root.openNextFile(); f; f = root.openNextFile()) {
          if (f.isDirectory()) continue;
          String name = String(f.name());
          if (!name.startsWith("/")) name = String("/") + name;
          name.replace("\\", "\\\\");
          name.replace("\"", "\\\"");
          if (!first) res->print(",");
          first = false;
          res->printf("{\"name\":\"%s\",\"size\":%lu}", name.c_str(), (unsigned long)f.size());
        }
        root.close();
      }
      xSemaphoreGive(fsMutex);
    }
    res->print("]}");
    req->send(res);
  });

  // --- POST /api/fs/upload ---
  server.on(
    "/api/fs/upload", HTTP_POST,
    [](AsyncWebServerRequest *req) {
      if (!isUploadRequestAuthorized(req)) {
        req->send(401, "application/json", "{\"ok\":false,\"error\":\"Unauthorized\"}");
        return;
      }
      bool ok = false;
      size_t bytes = 0;
      char path[40] = "";
      char err[72] = "";

      if (fsMutex && xSemaphoreTake(fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
        if (fsUploadSession.active && fsUploadSession.owner == req) {
          if (fsUploadSession.file) {
            fsUploadSession.file.flush();
            fsUploadSession.file.close();
          }
          ok = fsUploadSession.ok;
          bytes = fsUploadSession.bytesWritten;
          strlcpy(path, fsUploadSession.path, sizeof(path));
          strlcpy(err, fsUploadSession.errorMsg, sizeof(err));
          fsUploadSession.active = false;
          fsUploadSession.owner = nullptr;
          fsUploadSession.fileOpened = false;
        } else {
          strlcpy(err, "No file received or uploader busy", sizeof(err));
        }
        xSemaphoreGive(fsMutex);
      } else {
        strlcpy(err, "Storage busy", sizeof(err));
      }

      char json[192];
      if (ok) {
        triggerLED(100);
        triggerBuzzer(100);
        snprintf(json, sizeof(json), "{\"ok\":true,\"path\":\"%s\",\"bytes\":%lu}", path, (unsigned long)bytes);
      } else {
        snprintf(json, sizeof(json), "{\"ok\":false,\"error\":\"%s\"}", err[0] ? err : "Upload failed");
      }
      AsyncWebServerResponse *res = req->beginResponse(ok ? 200 : 500, "application/json", json);
      res->addHeader("Cache-Control", "no-store");
      req->send(res);
    },
    handleFsFileUploadChunk);

  // --- POST /api/fs/delete?path=/filename ---
  server.on("/api/fs/delete", HTTP_POST, [](AsyncWebServerRequest *req) {
    if (!isUploadRequestAuthorized(req)) {
      req->send(401, "application/json", "{\"ok\":false,\"error\":\"Unauthorized\"}");
      return;
    }
    if (!spiffsMounted || !req->hasParam("path")) {
      req->send(400, "application/json", "{\"ok\":false,\"error\":\"Missing path\"}");
      return;
    }
    String p = sanitizeUploadPath(req->getParam("path")->value());
    if (p.isEmpty()) {
      req->send(400, "application/json", "{\"ok\":false,\"error\":\"Invalid path\"}");
      return;
    }

    bool removed = false;
    if (fsMutex && xSemaphoreTake(fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
      if (SPIFFS.exists(p.c_str())) {
        removed = SPIFFS.remove(p.c_str());
        spiffsTotalBytes = SPIFFS.totalBytes();
        spiffsUsedBytes = SPIFFS.usedBytes();
      }
      xSemaphoreGive(fsMutex);
    }

    if (removed) {
      triggerLED(100);
      triggerBuzzer(100);
      req->send(200, "application/json", "{\"ok\":true}");
    } else {
      req->send(404, "application/json", "{\"ok\":false,\"error\":\"File not found\"}");
    }
  });

  // Zero-heap stack-allocated JSON response
  server.on("/sensor.json", HTTP_GET, [](AsyncWebServerRequest *request) {
    portENTER_CRITICAL(&settingsMux);
    uint8_t tP = settings.tempPrecision;
    uint8_t hP = settings.humidityPrecision;
    float lat = settings.latitude;
    float lon = settings.longitude;
    float tz = settings.tzOffset;
    float sNtc = safeJsonFloat(ntcTemp);
    float sAht = safeJsonFloat(ahtTemp);
    float sHum = safeJsonFloat(humidity);
    uint32_t sLux = luxValue;
    uint8_t sSun = sunlightPercentage;
    bool sStale = sensorDataStale;
    int srMin = sunriseMinutes;
    int ssMin = sunsetMinutes;
    char srBuf[6], ssBuf[6];
    memcpy(srBuf, sunriseStr, sizeof(srBuf));
    memcpy(ssBuf, sunsetStr, sizeof(ssBuf));
    portEXIT_CRITICAL(&settingsMux);

    char json[384];
    snprintf(json, sizeof(json),
             "{\"ntcTemp\":%.*f,\"ahtTemp\":%.*f,\"humidity\":%.*f,"
             "\"lux\":%lu,\"sunlight\":%u,\"tempPrecision\":%u,\"humPrecision\":%u,"
             "\"sunrise\":\"%s\",\"sunset\":\"%s\",\"sunriseMin\":%d,\"sunsetMin\":%d,"
             "\"latitude\":%.4f,\"longitude\":%.4f,\"tzOffset\":%.2f,\"sensorStale\":%s}",
             tP, sNtc, tP, sAht, hP, sHum,
             (unsigned long)sLux, sSun, tP, hP,
             srBuf, ssBuf, srMin, ssMin,
             safeJsonFloat(lat), safeJsonFloat(lon), safeJsonFloat(tz),
             sStale ? "true" : "false");

    request->send(200, "application/json", json);
  });

  // Thread-safe staged save (never mutates active settings directly on Core 0)
  server.on("/save", HTTP_POST, [](AsyncWebServerRequest *request) {
    DeviceSettings next;
    portENTER_CRITICAL(&settingsMux);
    next = pendingSaveAndSync ? stagedSettings : settings;
    portEXIT_CRITICAL(&settingsMux);

    // -------- TEMPERATURE --------
    if (request->hasParam("tempPrecision", true))
      next.tempPrecision = request->getParam("tempPrecision", true)->value().toInt();
    if (request->hasParam("humidityPrecision", true))
      next.humidityPrecision = request->getParam("humidityPrecision", true)->value().toInt();
    if (request->hasParam("ahtInterval", true))
      next.ahtInterval = strtoul(request->getParam("ahtInterval", true)->value().c_str(), nullptr, 10);

    // -------- NTC --------
    if (request->hasParam("ntcResistance", true))
      next.ntcResistance = request->getParam("ntcResistance", true)->value().toFloat();
    if (request->hasParam("betaConstant", true))
      next.betaConstant = request->getParam("betaConstant", true)->value().toFloat();
    if (request->hasParam("ntcOffset", true))
      next.ntcOffset = request->getParam("ntcOffset", true)->value().toFloat();
    if (request->hasParam("ntcInterval", true))
      next.ntcInterval = strtoul(request->getParam("ntcInterval", true)->value().c_str(), nullptr, 10);

    // -------- LUX --------
    uint8_t previousLuxMode = next.luxPercentageMode;
    if (request->hasParam("luxMode", true))
      next.luxPercentageMode = request->getParam("luxMode", true)->value().toInt();

    if (previousLuxMode == 1 && next.luxPercentageMode == 0) {
      next.maxLuxValue = 0;
      next.minLuxValue = 0;
    } else {
      if (request->hasParam("maxLuxValue", true))
        next.maxLuxValue = strtoul(request->getParam("maxLuxValue", true)->value().c_str(), nullptr, 10);
      if (request->hasParam("minLuxValue", true))
        next.minLuxValue = strtoul(request->getParam("minLuxValue", true)->value().c_str(), nullptr, 10);
    }
    if (request->hasParam("luxInterval", true))
      next.luxInterval = strtoul(request->getParam("luxInterval", true)->value().c_str(), nullptr, 10);
    if (request->hasParam("luxUpdateThreshold", true))
      next.luxUpdateThreshold = strtoul(request->getParam("luxUpdateThreshold", true)->value().c_str(), nullptr, 10);
    if (request->hasParam("luxSaveInterval", true))
      next.luxSaveInterval = strtoul(request->getParam("luxSaveInterval", true)->value().c_str(), nullptr, 10);

    // -------- MDNS --------
    next.enableMDNS = request->hasParam("enableMDNS", true) ? 1 : 0;
    if (request->hasParam("mdnsHost", true)) {
      strlcpy(next.mdnsHost, request->getParam("mdnsHost", true)->value().c_str(), sizeof(next.mdnsHost));
    }

    // -------- NODE RED --------
    next.enableNodeRed = request->hasParam("enableNodeRed", true) ? 1 : 0;
    if (request->hasParam("nodeRedIP", true)) {
      strlcpy(next.nodeRedIP, request->getParam("nodeRedIP", true)->value().c_str(), sizeof(next.nodeRedIP));
    }
    if (request->hasParam("nodeRedPort", true))
      next.nodeRedPort = request->getParam("nodeRedPort", true)->value().toInt();
    if (request->hasParam("nodeRedInterval", true))
      next.nodeRedInterval = strtoul(request->getParam("nodeRedInterval", true)->value().c_str(), nullptr, 10);

    // -------- RS485 --------
    next.enableRS485 = request->hasParam("enableRS485", true) ? 1 : 0;
    if (request->hasParam("modbusDeviceID", true))
      next.modbusDeviceID = request->getParam("modbusDeviceID", true)->value().toInt();
    if (request->hasParam("modbusBaudRate", true))
      next.modbusBaudRate = strtoul(request->getParam("modbusBaudRate", true)->value().c_str(), nullptr, 10);
    if (request->hasParam("modbusInterval", true))
      next.modbusInterval = strtoul(request->getParam("modbusInterval", true)->value().c_str(), nullptr, 10);

    // -------- CLOCK & LOCATION --------
    if (request->hasParam("clockFormat", true))
      next.clockFormat = request->getParam("clockFormat", true)->value().toInt();
    if (request->hasParam("latitude", true))
      next.latitude = request->getParam("latitude", true)->value().toFloat();
    if (request->hasParam("longitude", true))
      next.longitude = request->getParam("longitude", true)->value().toFloat();

    if (request->hasParam("tzOffset", true)) {
      next.tzOffset = request->getParam("tzOffset", true)->value().toFloat();
    }
    if (request->hasParam("gmtOffset", true) && request->getParam("gmtOffset", true)->value().length() > 0) {
      next.gmtOffset = request->getParam("gmtOffset", true)->value().toInt();
      next.tzOffset = next.gmtOffset / 3600.0f;
    } else {
      next.gmtOffset = (long)round(next.tzOffset * 3600.0f);
    }

    // -------- PLACEMENT DATE RANGE --------
    if (request->hasParam("placeStart", true)) {
      strlcpy(next.placeStart, request->getParam("placeStart", true)->value().c_str(), sizeof(next.placeStart));
    }
    if (request->hasParam("placeEnd", true)) {
      strlcpy(next.placeEnd, request->getParam("placeEnd", true)->value().c_str(), sizeof(next.placeEnd));
    }

    sanitizeSettings(next);

    portENTER_CRITICAL(&settingsMux);
    stagedSettings = next;
    pendingSaveAndSync = true;  // Handled safely in loop() on Core 1
    portEXIT_CRITICAL(&settingsMux);

    request->send(200, "text/plain", "Settings Saved");
  });

  server.on("/settings.json", HTTP_GET, [](AsyncWebServerRequest *request) {
    DeviceSettings snap;
    portENTER_CRITICAL(&settingsMux);
    snap = settings;
    portEXIT_CRITICAL(&settingsMux);

    char defMdns[36];
    getDefaultMDNS(defMdns, sizeof(defMdns));

    char json[960];
    snprintf(json, sizeof(json),
             "{\"tempPrecision\":%u,\"humidityPrecision\":%u,\"ahtInterval\":%lu,"
             "\"ntcResistance\":%lu,\"betaConstant\":%lu,\"ntcOffset\":%.2f,\"ntcInterval\":%lu,"
             "\"luxMode\":%u,\"maxLuxValue\":%lu,\"minLuxValue\":%lu,\"luxInterval\":%lu,"
             "\"luxUpdateThreshold\":%lu,\"luxSaveInterval\":%lu,"
             "\"enableMDNS\":%u,\"mdnsHost\":\"%s\",\"defaultMdns\":\"%s\","
             "\"enableNodeRed\":%u,\"nodeRedIP\":\"%s\",\"nodeRedPort\":%u,\"nodeRedInterval\":%lu,"
             "\"enableRS485\":%u,\"modbusDeviceID\":%u,\"modbusBaudRate\":%lu,\"modbusInterval\":%lu,"
             "\"gmtOffset\":%ld,\"clockFormat\":%u,"
             "\"latitude\":%.6f,\"longitude\":%.6f,\"tzOffset\":%.2f,"
             "\"placeStart\":\"%s\",\"placeEnd\":\"%s\"}",
             snap.tempPrecision, snap.humidityPrecision, (unsigned long)snap.ahtInterval,
             (unsigned long)round(snap.ntcResistance), (unsigned long)round(snap.betaConstant),
             safeJsonFloat(snap.ntcOffset), (unsigned long)snap.ntcInterval,
             snap.luxPercentageMode, (unsigned long)snap.maxLuxValue, (unsigned long)snap.minLuxValue, (unsigned long)snap.luxInterval,
             (unsigned long)snap.luxUpdateThreshold, (unsigned long)snap.luxSaveInterval,
             snap.enableMDNS, snap.mdnsHost, defMdns,
             snap.enableNodeRed, snap.nodeRedIP, snap.nodeRedPort, (unsigned long)snap.nodeRedInterval,
             snap.enableRS485, snap.modbusDeviceID, (unsigned long)snap.modbusBaudRate, (unsigned long)snap.modbusInterval,
             snap.gmtOffset, snap.clockFormat,
             safeJsonFloat(snap.latitude), safeJsonFloat(snap.longitude), safeJsonFloat(snap.tzOffset),
             snap.placeStart, snap.placeEnd);

    request->send(200, "application/json", json);
  });

  // mDNS Modify / Reset / Delete endpoint
  server.on("/mdns", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (!request->hasParam("action", true)) {
      request->send(400, "text/plain", "Missing action");
      return;
    }
    String act = request->getParam("action", true)->value();
    DeviceSettings next;
    portENTER_CRITICAL(&settingsMux);
    next = pendingMdnsUpdate ? stagedSettings : settings;
    portEXIT_CRITICAL(&settingsMux);

    if (act == "modify") {
      next.enableMDNS = request->hasParam("enableMDNS", true) ? 1 : 0;
      if (request->hasParam("mdnsHost", true)) {
        strlcpy(next.mdnsHost, request->getParam("mdnsHost", true)->value().c_str(), sizeof(next.mdnsHost));
      }
      sanitizeSettings(next);
    } else if (act == "reset") {
      next.enableMDNS = 1;
      getDefaultMDNS(next.mdnsHost, sizeof(next.mdnsHost));
    } else if (act == "delete") {
      next.enableMDNS = 0;
      next.mdnsHost[0] = '\0';
    }

    portENTER_CRITICAL(&settingsMux);
    stagedSettings = next;
    pendingMdnsUpdate = true;
    portEXIT_CRITICAL(&settingsMux);

    request->send(200, "text/plain", "mDNS Updated Successfully");
  });

  // Real-Time CPU Temp, RAM, SPIFFS, Uptime & CPU Clock endpoint
  server.on("/stats.json", HTTP_GET, [](AsyncWebServerRequest *request) {
    float cpuTemp = safeJsonFloat(temperatureRead());
    uint32_t ramTotal = ESP.getHeapSize();
    uint32_t ramFree = ESP.getFreeHeap();
    uint32_t ramUsed = (ramTotal > ramFree) ? (ramTotal - ramFree) : 0;
    uint32_t uptimeSec = millis() / 1000UL;
    uint32_t cpuFreq = ESP.getCpuFreqMHz();

    char json[256];
    snprintf(json, sizeof(json),
             "{\"cpuTemp\":%.1f,\"ramUsed\":%lu,\"ramTotal\":%lu,"
             "\"spiffsUsed\":%lu,\"spiffsTotal\":%lu,\"uptime\":%lu,\"cpuFreq\":%lu}",
             cpuTemp, (unsigned long)ramUsed, (unsigned long)ramTotal,
             (unsigned long)spiffsUsedBytes, (unsigned long)spiffsTotalBytes,
             (unsigned long)uptimeSec, (unsigned long)cpuFreq);
    request->send(200, "application/json", json);
  });

  // Safe Device Restart endpoint (blocked if /upload is locked out so physical restart is enforced)
  server.on("/restart", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (uploadAuthLocked) {
      request->send(423, "text/plain", "Locked - physical hardware restart required");
      return;
    }
    pendingRestart = true;
    request->send(200, "text/plain", "Restarting Device Safely");
  });

  // Real-Time Node-RED Ping Trigger (tests current form IP/Port without blocking Core 0)
  server.on("/nodered-ping", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (WiFi.status() != WL_CONNECTED) {
      request->send(503, "application/json", "{\"ok\":false,\"error\":\"WiFi disconnected\"}");
      return;
    }
    char targetIP[64];
    uint16_t targetPort = 1880;
    portENTER_CRITICAL(&settingsMux);
    strlcpy(targetIP, settings.nodeRedIP, sizeof(targetIP));
    targetPort = settings.nodeRedPort;
    portEXIT_CRITICAL(&settingsMux);

    if (request->hasParam("ip", true)) {
      strlcpy(targetIP, request->getParam("ip", true)->value().c_str(), sizeof(targetIP));
      sanitizeSafeStr(targetIP, sizeof(targetIP));
    }
    if (request->hasParam("port", true)) {
      int p = request->getParam("port", true)->value().toInt();
      if (p >= 1 && p <= 65535) targetPort = (uint16_t)p;
    }
    if (strlen(targetIP) < 7) {
      request->send(400, "application/json", "{\"ok\":false,\"error\":\"Invalid IP address\"}");
      return;
    }

    portENTER_CRITICAL(&settingsMux);
    strlcpy(nrPingTargetIP, targetIP, sizeof(nrPingTargetIP));
    nrPingTargetPort = targetPort;
    nrPingInProgress = true;
    pendingNodeRedPing = true;
    portEXIT_CRITICAL(&settingsMux);

    request->send(200, "application/json", "{\"ok\":true,\"pinging\":true}");
  });

  // Real-Time Node-RED Status & Ping Telemetry
  server.on("/nodered-status.json", HTTP_GET, [](AsyncWebServerRequest *request) {
    bool nrEn, nrConn, pinging, hasRes, tcpOk, httpOk;
    int lastCode, pingCode;
    uint32_t pingMs, pushMs;
    unsigned long lastPushAt;

    portENTER_CRITICAL(&settingsMux);
    nrEn = (settings.enableNodeRed == 1);
    nrConn = nodeRedConnected;
    lastCode = httpResponseCode;
    pinging = nrPingInProgress;
    hasRes = nrPingHasResult;
    tcpOk = nrPingTcpOk;
    httpOk = nrPingHttpOk;
    pingCode = nrPingHttpCode;
    pingMs = nrPingLatencyMs;
    pushMs = nrLastPushLatencyMs;
    lastPushAt = nrLastPushMs;
    portEXIT_CRITICAL(&settingsMux);

    long pushAgoSec = (lastPushAt > 0) ? (long)((millis() - lastPushAt) / 1000UL) : -1;
    bool wifiOk = (WiFi.status() == WL_CONNECTED);

    char json[320];
    snprintf(json, sizeof(json),
             "{\"wifiOk\":%s,\"enabled\":%s,\"connected\":%s,\"lastCode\":%d,"
             "\"lastPushAgo\":%ld,\"lastPushMs\":%lu,\"pinging\":%s,\"hasResult\":%s,"
             "\"tcpOk\":%s,\"httpOk\":%s,\"pingCode\":%d,\"pingMs\":%lu}",
             wifiOk ? "true" : "false", nrEn ? "true" : "false", nrConn ? "true" : "false",
             lastCode, pushAgoSec, (unsigned long)pushMs,
             pinging ? "true" : "false", hasRes ? "true" : "false",
             tcpOk ? "true" : "false", httpOk ? "true" : "false",
             pingCode, (unsigned long)pingMs);

    AsyncWebServerResponse *res = request->beginResponse(200, "application/json", json);
    res->addHeader("Cache-Control", "no-store");
    request->send(res);
  });

  // Real-Time Wi-Fi Signal % & Status endpoint (matches OLED % formula)
  server.on("/wifi.json", HTTP_GET, [](AsyncWebServerRequest *request) {
    bool isConn = (WiFi.status() == WL_CONNECTED);
    int rssi = isConn ? WiFi.RSSI() : -100;
    int pct = isConn ? constrain(2 * (rssi + 100), 0, 100) : 0;

    char ssidBuf[36] = "";
    char ipBuf[20] = "0.0.0.0";
    if (isConn) {
      strlcpy(ssidBuf, WiFi.SSID().c_str(), sizeof(ssidBuf));
      sanitizeSafeStr(ssidBuf, sizeof(ssidBuf));
      strlcpy(ipBuf, WiFi.localIP().toString().c_str(), sizeof(ipBuf));
    }

    char json[192];
    snprintf(json, sizeof(json),
             "{\"connected\":%s,\"ssid\":\"%s\",\"ip\":\"%s\",\"rssi\":%d,\"signal\":%d}",
             isConn ? "true" : "false", ssidBuf, ipBuf, rssi, pct);
    request->send(200, "application/json", json);
  });

  // Connect WiFi / Forget WiFi AP trigger endpoint
  server.on("/wifi-action", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (!request->hasParam("action", true)) {
      request->send(400, "text/plain", "Missing action");
      return;
    }
    String act = request->getParam("action", true)->value();
    if (act == "connect") {
      pendingWiFiConnect = true;
      request->send(200, "text/plain", "AP Started for 300s");
    } else if (act == "forget") {
      pendingWiFiForget = true;
      request->send(200, "text/plain", "WiFi Wiped & AP Started for 300s");
    } else {
      request->send(400, "text/plain", "Invalid action");
    }
  });

  // Silent Background Time Sync trigger & status endpoints
  server.on("/sync-time", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (WiFi.status() != WL_CONNECTED) {
      request->send(503, "application/json", "{\"ok\":false,\"msg\":\"WiFi disconnected\"}");
      return;
    }
    uint32_t curCount;
    portENTER_CRITICAL(&settingsMux);
    curCount = ntpSyncCounter;
    portEXIT_CRITICAL(&settingsMux);

    pendingTimeSync = true;  // Triggers non-blocking SNTP in loop()

    char json[64];
    snprintf(json, sizeof(json), "{\"ok\":true,\"syncCount\":%lu}", (unsigned long)curCount);
    request->send(200, "application/json", json);
  });

  server.on("/time-status.json", HTTP_GET, [](AsyncWebServerRequest *request) {
    time_t syncEp;
    uint32_t sCount;
    bool synced;
    portENTER_CRITICAL(&settingsMux);
    syncEp = lastNtpSyncEpoch;
    sCount = ntpSyncCounter;
    synced = ntpSynced;
    portEXIT_CRITICAL(&settingsMux);

    char lastSyncStr[32];
    formatSyncTimestamp(syncEp, lastSyncStr, sizeof(lastSyncStr));

    char json[128];
    snprintf(json, sizeof(json),
             "{\"synced\":%s,\"syncCount\":%lu,\"lastSync\":\"%s\"}",
             synced ? "true" : "false", (unsigned long)sCount, lastSyncStr);
    request->send(200, "application/json", json);
  });

  server.on("/reset", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (uploadAuthLocked) {
      request->send(423, "text/plain", "Locked - physical hardware restart required");
      return;
    }
    pendingFactoryReset = true;
    request->send(200, "text/plain", "Reset to Default Successful");
  });

  server.on("/reset-lux", HTTP_POST, [](AsyncWebServerRequest *request) {
    pendingLuxReset = true;
    request->send(200, "text/plain", "LUX Settings Reset Successfully!");
  });

  server.begin();
  webServerStarted = true;
}

//////////////////////   WIFI & SILENT NTP MONITOR   //////////////////////

void checkWiFiAndStartServer() {
  static unsigned long lastCheck = 0;
  static bool wasConnected = (WiFi.status() == WL_CONNECTED);
  static unsigned long lastReconnectAttempt = 0;

  if (millis() - lastCheck < 3000)
    return;  // Check every 3s
  lastCheck = millis();

  bool isConnected = (WiFi.status() == WL_CONNECTED);

  // WiFi Just Connected (or Reconnected)
  if (isConnected && !wasConnected) {
    Serial.println("\n[WiFi] Connected!");
    Serial.printf("[WiFi] SSID: %s | IP: %s\n", WiFi.SSID().c_str(), WiFi.localIP().toString().c_str());

    if (!webServerStarted) {
      Serial.println("[WiFi] Starting WebServer...");
      setupWebServer();
    }
    applyMDNS();

    syncNTPInBackground();
  }

  // WiFi Lost
  if (!isConnected && wasConnected) {
    Serial.println("\n[WiFi] Disconnected! WebServer remains bound for reconnect.");
  }

  // Attempt non-blocking Reconnect every 15s
  if (!isConnected) {
    if (millis() - lastReconnectAttempt > 15000UL) {
      lastReconnectAttempt = millis();
      Serial.println("[WiFi] Attempting non-blocking reconnection...");
      WiFi.reconnect();
    }
  }

  // Confirm genuine background NTP sync (year >= 2025 ignores 2024 fallback time)
  if (isConnected && !ntpSynced && (millis() - lastNtpCheck > 5000UL)) {
    lastNtpCheck = millis();
    struct tm timeinfo;
    if (getLocalTime(&timeinfo, 5) && timeinfo.tm_year >= (2025 - 1900)) {
      ntpSynced = true;
      Serial.println("[NTP] Background time sync confirmed!");
      calculateSunriseSunset();
    }
  }

  wasConnected = isConnected;
}

//////////////////////   PROCESS DEFERRED WEB ACTIONS   //////////////////////

void processPendingWebActions() {
  if (pendingSaveAndSync) {
    portENTER_CRITICAL(&settingsMux);
    settings = stagedSettings;
    pendingSaveAndSync = false;
    portEXIT_CRITICAL(&settingsMux);

    saveSettings();

    if (settings.enableRS485) {
      if (!prevEnableRS485) {
        // Freshly enabled RS485: reset timers so stale/watchdog don't falsely fire
        lastValidModbus = millis();
        lastModbusReset = millis();
        lastModbusPoll = 0;
        modbusFailCount = 0;
        sensorDataStale = false;
      }
      sendSettingsToSlave(prevSlaveDeviceID, prevSlaveBaudRate);
    } else {
      rs485.updateBaudRate(settings.modbusBaudRate);
      prevSlaveDeviceID = settings.modbusDeviceID;
      prevSlaveBaudRate = settings.modbusBaudRate;
      sensorDataStale = false;
      modbusFailCount = 0;
    }
    prevEnableRS485 = settings.enableRS485;

    applyMDNS();
    syncNTPInBackground();
    calculateSunriseSunset();
    triggerLED(100);
    triggerBuzzer(100);
    Serial.println("[SYSTEM] Settings Saved & Synced Successfully");
  }

  if (pendingMdnsUpdate) {
    portENTER_CRITICAL(&settingsMux);
    settings = stagedSettings;
    pendingMdnsUpdate = false;
    portEXIT_CRITICAL(&settingsMux);

    saveSettings();
    applyMDNS();
    triggerLED(100);
    triggerBuzzer(100);
    Serial.println("[mDNS] Updated & Saved to NVS");
  }

  if (pendingLuxReset) {
    pendingLuxReset = false;

    portENTER_CRITICAL(&settingsMux);
    settings.luxPercentageMode = 0;  // Auto
    settings.maxLuxValue = 0;        // 0 triggers auto-init on next sample
    settings.minLuxValue = 0;
    settings.luxInterval = 1000;
    settings.luxUpdateThreshold = 200;
    settings.luxSaveInterval = 300;
    portEXIT_CRITICAL(&settingsMux);

    luxInitialized = false;  // Re-seed EMA filter cleanly on next sample

    saveSettings();
    if (settings.enableRS485) {
      sendSettingsToSlave(prevSlaveDeviceID, prevSlaveBaudRate);
    }
    triggerLED(100);
    triggerBuzzer(100);
    Serial.println("[LUX] Settings Reset & Saved to NVS");
  }

  if (pendingTimeSync) {
    pendingTimeSync = false;
    syncNTPInBackground();  // Zero blocking, zero OLED interruption
  }

  if (pendingNodeRedPing) {
    pendingNodeRedPing = false;
    executeNodeRedPing();
  }

  if (pendingRestart) {
    pendingRestart = false;
    safeReboot("Restarting...");
  }

  if (pendingWiFiConnect) {
    pendingWiFiConnect = false;
    startSafeWiFiPortal(false);
  }

  if (pendingWiFiForget) {
    pendingWiFiForget = false;
    startSafeWiFiPortal(true);
  }

  if (pendingFactoryReset) {
    pendingFactoryReset = false;
    Serial.println("\n===== EXECUTING SETTINGS RESET (WIFI PRESERVED) =====");

    // Clears ONLY "device" settings namespace — Wi-Fi NVS credentials stay intact
    preferences.begin("device", false);
    preferences.clear();
    preferences.end();

    DeviceSettings defaults;
    setDefaultSettings(defaults);
    portENTER_CRITICAL(&settingsMux);
    settings = defaults;
    stagedSettings = defaults;
    portEXIT_CRITICAL(&settingsMux);

    saveSettings();
    if (prevEnableRS485) {
      sendSettingsToSlave(prevSlaveDeviceID, prevSlaveBaudRate);
    }

    safeReboot("Resetting...");
  }
}

//////////////////////   WELCOME MESSAGE   //////////////////////

void welcomeMsg() {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_ncenB18_tr);
  u8g2.drawStr(0, 22, MSG_WELCOME);
  u8g2.setFont(u8g2_font_ncenR12_tr);
  u8g2.drawStr(0, 40, MSG_SUBTITLE);
  u8g2.setFont(u8g2_font_t0_11_tr);
  u8g2.drawStr(2, 60, MSG_DEVELOPER);
  u8g2.sendBuffer();
}

void drawCenteredStr(int y, const char *str, const uint8_t *font) {
  u8g2.setFont(font);
  int16_t strWidth = u8g2.getStrWidth(str);
  int16_t x = (128 - strWidth) / 2;
  u8g2.drawStr(x, y, str);
}

//////////////////////   SUNRISE & SUNSET CALCULATION   //////////////////////

void calculateSunriseSunset() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 10)) {
    Serial.println("[SUN] Cannot calculate - time not available");
    return;
  }

  int tzHours = (int)settings.tzOffset;
  int tzRemainder = (int)round((settings.tzOffset - tzHours) * 60.0f);

  Dusk2Dawn location(settings.latitude, settings.longitude, tzHours);

  int year = timeinfo.tm_year + 1900;
  int month = timeinfo.tm_mon + 1;
  int day = timeinfo.tm_mday;

  int sr = location.sunrise(year, month, day, false);
  int ss = location.sunset(year, month, day, false);

  int newSrMin = -1;
  int newSsMin = -1;
  char newSrStr[6] = "--:--";
  char newSsStr[6] = "--:--";

  if (sr >= 0 && ss >= 0) {
    newSrMin = (sr + tzRemainder + 1440) % 1440;
    newSsMin = (ss + tzRemainder + 1440) % 1440;
    snprintf(newSrStr, sizeof(newSrStr), "%02d:%02d", newSrMin / 60, newSrMin % 60);
    snprintf(newSsStr, sizeof(newSsStr), "%02d:%02d", newSsMin / 60, newSsMin % 60);
  }

  portENTER_CRITICAL(&settingsMux);
  sunriseMinutes = newSrMin;
  sunsetMinutes = newSsMin;
  memcpy(sunriseStr, newSrStr, sizeof(sunriseStr));
  memcpy(sunsetStr, newSsStr, sizeof(sunsetStr));
  portEXIT_CRITICAL(&settingsMux);

  lastCalcDay = day;
}

//////////////////////   CALCULATE PRECISION   //////////////////////

float applyPrecision(float value, uint8_t precision) {
  if (isnan(value) || isinf(value)) return 0.0f;
  if (precision == 0)
    return round(value);
  if (precision == 1)
    return round(value * 10.0f) / 10.0f;
  if (precision == 2)
    return round(value * 100.0f) / 100.0f;
  return value;
}

void handleNTC() {
  unsigned long currentMillis = millis();
  if (currentMillis - lastNTCReadTime >= settings.ntcInterval) {
    lastNTCReadTime = currentMillis;
    ntcTemp = applyPrecision(ntcTemp, settings.tempPrecision);
  }
}

//////////////////////   AHT10 WITH I2C FALLBACK   //////////////////////

void handleAHT() {
  unsigned long currentMillis = millis();
  if (currentMillis - lastAHTReadTime < settings.ahtInterval)
    return;
  lastAHTReadTime = currentMillis;

  if (ahtConnected) {
    sensors_event_t humidityEvent, tempEvent;
    if (aht.getEvent(&humidityEvent, &tempEvent) && !isnan(tempEvent.temperature) && !isnan(humidityEvent.relative_humidity)) {
      ahtFailCount = 0;
      ahtTemp = applyPrecision(tempEvent.temperature, settings.tempPrecision);
      humidity = applyPrecision(humidityEvent.relative_humidity, settings.humidityPrecision);
    } else {
      ahtFailCount++;
      Serial.printf("[AHT10] Read failed (%u/%u)\n", ahtFailCount, AHT_FAIL_LIMIT);
      if (ahtFailCount >= AHT_FAIL_LIMIT) {
        reinitAHT10();
      }
    }
  } else {
    // Periodically retry initializing disconnected AHT10 every 30s
    if (currentMillis - lastAHTReinitTime >= 30000UL) {
      lastAHTReinitTime = currentMillis;
      reinitAHT10();
    }
  }
}

//////////////////////   CALCULATE LUX   //////////////////////

void handleLUX() {
  unsigned long currentMillis = millis();

  if (currentMillis - lastLuxReadTime < settings.luxInterval)
    return;
  lastLuxReadTime = currentMillis;

  if (!luxInitialized) {
    luxFiltered = (float)luxValue;
    previousLux = luxFiltered;
    luxInitialized = true;
  } else {
    luxFiltered = (luxFiltered * 0.6f) + (luxValue * 0.4f);
  }

  luxDiff = (long)(luxFiltered - previousLux);
  previousLux = luxFiltered;

  // ====================== AUTO MODE =========================
  if (settings.luxPercentageMode == 0) {
    uint32_t threshold = settings.luxUpdateThreshold;
    uint32_t saveInterval = settings.luxSaveInterval * 1000UL;
    bool updated = false;

    portENTER_CRITICAL(&settingsMux);
    // Initialize min/max on first valid reading or after reset
    if ((settings.maxLuxValue <= 1 && settings.minLuxValue <= 1) && luxFiltered > 0.0f) {
      settings.maxLuxValue = (uint32_t)luxFiltered + 10;
      settings.minLuxValue = (uint32_t)luxFiltered;
      updated = true;
    }

    // Update MAX
    if (luxFiltered > (float)(settings.maxLuxValue + threshold)) {
      settings.maxLuxValue = (uint32_t)luxFiltered;
      updated = true;
    }

    // Update MIN (allows night readings near 0 lux without getting trapped at threshold=200)
    if (luxFiltered < (float)settings.minLuxValue && (((float)settings.minLuxValue - luxFiltered >= (float)threshold) || luxFiltered <= 5.0f)) {
      settings.minLuxValue = (uint32_t)luxFiltered;
      updated = true;
    }
    portEXIT_CRITICAL(&settingsMux);

    // NVS Save Protection (writes only luxMin & luxMax)
    if (updated && (currentMillis - lastLuxSaveTime > saveInterval)) {
      saveLuxBounds();
      lastLuxSaveTime = currentMillis;
      Serial.println("[LUX] AUTO: Min/Max updated & saved");
    }
  }

  // ================== PERCENTAGE CALC =======================
  uint32_t minLux = settings.minLuxValue;
  uint32_t maxLux = settings.maxLuxValue;

  if (maxLux > minLux) {
    float percent = ((luxFiltered - (float)minLux) * 100.0f) / (float)(maxLux - minLux);
    percent = constrain(percent, 0.0f, 100.0f);
    sunlightPercentage = (uint8_t)(percent + 0.5f);
  } else {
    sunlightPercentage = 0;
  }
}

//////////////////////   RS485 CONTROL   //////////////////////

void setTransmitMode() {
  digitalWrite(RS485_EN, HIGH);
}
void setReceiveMode() {
  digitalWrite(RS485_EN, LOW);
}

void resetRS485UART() {
  Serial.println("[RS485] Resetting UART...");
  rs485.flush();
  while (rs485.available())
    rs485.read();
  setReceiveMode();
  delay(5);
  rs485.end();
  delay(10);
  rs485.begin(settings.modbusBaudRate, SERIAL_8N1, RXD2, TXD2);
  rs485.setTimeout(2);
  setReceiveMode();
  modbusFailCount = 0;
  Serial.println("[RS485] UART reset complete");
}

//////////////////////   NODE RED SHARE   //////////////////////

void sendDataToNodeRed() {
  static unsigned long lastUpdate = 0;

  // Let any active 100ms buzzer/LED pulse finish cleanly before a potentially blocking HTTP call
  if (buzzerState || (ledState && !sensorDataStale))
    return;

  if (millis() - lastUpdate < (settings.nodeRedInterval))
    return;
  lastUpdate = millis();

  if (!settings.enableNodeRed || strlen(settings.nodeRedIP) < 7) {
    nodeRedConnected = false;
    return;
  }

  if (WiFi.status() != WL_CONNECTED) {
    nodeRedConnected = false;
    return;
  }

  char url[112];
  snprintf(url, sizeof(url), "http://%s:%u/solar-data", settings.nodeRedIP, settings.nodeRedPort);

  WiFiClient client;
  client.setTimeout(1500);  // Short 1.5s LAN timeout prevents long loop() stalls

  HTTPClient http;
  http.setConnectTimeout(1500);
  http.setTimeout(1500);
  http.setReuse(false);

  if (!http.begin(client, url)) {
    nodeRedConnected = false;
    return;
  }

  http.addHeader("Content-Type", "application/json");

  char jsonPayload[200];
  snprintf(jsonPayload, sizeof(jsonPayload),
           "{\"ntcTemp\":%.*f,"
           "\"ahtTemp\":%.*f,"
           "\"humidity\":%.*f,"
           "\"lux\":%.1f,"
           "\"sunlight\":%.1f}",
           settings.tempPrecision, safeJsonFloat(ntcTemp),
           settings.tempPrecision, safeJsonFloat(ahtTemp),
           settings.humidityPrecision, safeJsonFloat(humidity),
           (float)luxValue,
           (float)sunlightPercentage);

  unsigned long t0 = millis();
  int code = http.POST((uint8_t *)jsonPayload, strlen(jsonPayload));
  uint32_t elapsed = millis() - t0;
  http.end();

  portENTER_CRITICAL(&settingsMux);
  httpResponseCode = code;
  nodeRedConnected = (code == 200);
  nrLastPushMs = millis();
  nrLastPushLatencyMs = elapsed;
  portEXIT_CRITICAL(&settingsMux);
}

void executeNodeRedPing() {
  esp_task_wdt_reset();

  char targetIP[64];
  uint16_t targetPort = 1880;
  char savedIP[64];
  uint16_t savedPort = 1880;

  portENTER_CRITICAL(&settingsMux);
  strlcpy(targetIP, nrPingTargetIP, sizeof(targetIP));
  targetPort = nrPingTargetPort;
  strlcpy(savedIP, settings.nodeRedIP, sizeof(savedIP));
  savedPort = settings.nodeRedPort;
  portEXIT_CRITICAL(&settingsMux);

  if (WiFi.status() != WL_CONNECTED || strlen(targetIP) < 7) {
    portENTER_CRITICAL(&settingsMux);
    nrPingTcpOk = false;
    nrPingHttpOk = false;
    nrPingHttpCode = -2;
    nrPingLatencyMs = 0;
    nrPingHasResult = true;
    nrPingInProgress = false;
    portEXIT_CRITICAL(&settingsMux);
    return;
  }

  // Step 1: Real TCP port reachability test
  WiFiClient probeClient;
  unsigned long t0 = millis();
  bool tcpOk = probeClient.connect(targetIP, targetPort, 1500);
  uint32_t totalMs = millis() - t0;
  probeClient.stop();
  esp_task_wdt_reset();

  int code = -1;
  bool httpOk = false;

  // Step 2: End-to-end HTTP POST test to /solar-data if TCP port is open
  if (tcpOk) {
    char url[112];
    snprintf(url, sizeof(url), "http://%s:%u/solar-data", targetIP, targetPort);

    WiFiClient httpClient;
    httpClient.setTimeout(1500);
    HTTPClient http;
    http.setConnectTimeout(1500);
    http.setTimeout(1500);
    http.setReuse(false);

    if (http.begin(httpClient, url)) {
      http.addHeader("Content-Type", "application/json");
      char jsonPayload[200];
      snprintf(jsonPayload, sizeof(jsonPayload),
               "{\"ntcTemp\":%.*f,\"ahtTemp\":%.*f,\"humidity\":%.*f,\"lux\":%.1f,\"sunlight\":%.1f}",
               settings.tempPrecision, safeJsonFloat(ntcTemp),
               settings.tempPrecision, safeJsonFloat(ahtTemp),
               settings.humidityPrecision, safeJsonFloat(humidity),
               (float)luxValue, (float)sunlightPercentage);

      unsigned long tHttp = millis();
      code = http.POST((uint8_t *)jsonPayload, strlen(jsonPayload));
      totalMs = millis() - tHttp;
      httpOk = (code == 200);
      http.end();
    }
  }
  esp_task_wdt_reset();

  portENTER_CRITICAL(&settingsMux);
  nrPingTcpOk = tcpOk;
  nrPingHttpOk = httpOk;
  nrPingHttpCode = code;
  nrPingLatencyMs = totalMs;
  nrPingHasResult = true;
  nrPingInProgress = false;
  // Sync live OLED indicator if testing the currently saved Node-RED host
  if (strcmp(targetIP, savedIP) == 0 && targetPort == savedPort) {
    httpResponseCode = code;
    nodeRedConnected = httpOk;
  }
  portEXIT_CRITICAL(&settingsMux);

  Serial.printf("[NODE-RED PING] %s:%u -> TCP:%s HTTP:%d (%lu ms)\n",
                targetIP, targetPort, tcpOk ? "OK" : "FAIL", code, (unsigned long)totalMs);
}

//////////////////////   SERIAL OUTPUT   //////////////////////

void serialOutput() {
  unsigned long currentMillis = millis();
  if (currentMillis - lastSerialPrint < 2000)
    return;
  lastSerialPrint = currentMillis;

  Serial.println("\n========================================");
  Serial.println("           Sensor Data Report");
  Serial.println("========================================");
  Serial.printf("NTC Temperature  : %.2f °C\n", ntcTemp);
  Serial.printf("AHT Temperature  : %.2f °C\n", ahtTemp);
  Serial.printf("Humidity         : %.2f %%\n", humidity);
  Serial.println("----------------------------------------");
  Serial.printf("Light Intensity  : %lu lux\n", (unsigned long)luxValue);
  Serial.printf("Filtered Lux     : %.2f lux\n", luxFiltered);
  Serial.printf("Sunlight Level   : %u %%\n", sunlightPercentage);
  Serial.printf("Sensor Stale     : %s\n", sensorDataStale ? "YES" : "No");
  Serial.println("----------------------------------------");
  Serial.printf("Sunrise          : %s\n", sunriseStr);
  Serial.printf("Sunset           : %s\n", sunsetStr);
  Serial.println("========================================\n");
}

//////////////////////   DISPLAY LCD (NO GHOST PIXELS)   //////////////////////

void displayLCD() {
  unsigned long nowMs = millis();

  // Throttle OLED redraws to 250ms (4 FPS) to prevent I2C bus saturation & SH1106 page corruption
  if (nowMs - lastLCDUpdate < 250)
    return;
  lastLCDUpdate = nowMs;

  // Periodically refresh SH1106 controller registers every 60s to clear any EMI state glitches
  if (nowMs - lastLCDInitRefresh > 60000UL) {
    lastLCDInitRefresh = nowMs;
    u8g2.initInterface();
  }

  u8g2.clearBuffer();
  u8g2.setFontMode(0);
  u8g2.setDrawColor(1);
  u8g2.setFont(u8g2_font_6x12_tf);

  // Draw divider lines
  u8g2.drawHLine(0, 0, 128);
  u8g2.drawVLine(50, 0, 40);
  u8g2.drawHLine(0, 40, 128);

  // ================= RIGHT COLUMN (Clipped to x=52..127, y=1..39) =================
  u8g2.setClipWindow(52, 1, 127, 39);

  struct tm timeinfo;
  bool hasTime = getLocalTime(&timeinfo, 5);
  char timeStr[16] = "--:-- -----";
  if (hasTime) {
    if (settings.clockFormat == 12) {
      strftime(timeStr, sizeof(timeStr), "%I:%M %b%e", &timeinfo);
    } else {
      strftime(timeStr, sizeof(timeStr), "%H:%M %b%e", &timeinfo);
    }
  }
  u8g2.drawStr(53, 12, timeStr);

  char sunRiseSetStr[16];
  snprintf(sunRiseSetStr, sizeof(sunRiseSetStr), "%s %s", sunriseStr, sunsetStr);
  u8g2.drawStr(53, 24, sunRiseSetStr);

  char noonRemStr[16] = "--:-- --h--m";
  if (sunriseMinutes >= 0 && sunsetMinutes > sunriseMinutes) {
    int noonMin = (sunriseMinutes + sunsetMinutes) / 2;
    int noonH = (noonMin / 60) % 24;
    int noonM = noonMin % 60;

    int remMin = 0;
    if (hasTime) {
      int nowMin = timeinfo.tm_hour * 60 + timeinfo.tm_min;
      if (nowMin < sunriseMinutes) {
        remMin = sunsetMinutes - sunriseMinutes;
      } else if (nowMin < sunsetMinutes) {
        remMin = sunsetMinutes - nowMin;
      } else {
        remMin = 0;
      }
    }
    remMin = constrain(remMin, 0, 1440);
    int remH = remMin / 60;
    int remM = remMin % 60;

    snprintf(noonRemStr, sizeof(noonRemStr), "%02d:%02d %dh%02dm", noonH, noonM, remH, remM);
  }
  u8g2.drawStr(53, 36, noonRemStr);

  // ================= LEFT COLUMN (Clipped to x=0..49, y=1..39) =================
  u8g2.setClipWindow(0, 1, 49, 39);

  char ntcStr[16];
  snprintf(ntcStr, sizeof(ntcStr), "S:%.*f", settings.tempPrecision, safeJsonFloat(ntcTemp));
  u8g2.drawStr(0, 12, ntcStr);

  char ahtStr[16];
  snprintf(ahtStr, sizeof(ahtStr), "R:%.*f", settings.tempPrecision, safeJsonFloat(ahtTemp));
  u8g2.drawStr(0, 24, ahtStr);

  char humStr[16];
  snprintf(humStr, sizeof(humStr), "H:%.*f", settings.humidityPrecision, safeJsonFloat(humidity));
  u8g2.drawStr(0, 36, humStr);

  // Restore full screen clip window for bottom section
  u8g2.setMaxClipWindow();

  // ================= ROW 4: LUX, DIFF & WIFI BARS =================
  char luxStr[16];
  snprintf(luxStr, sizeof(luxStr), "LX: %lu", (unsigned long)luxValue);
  u8g2.drawStr(0, 52, luxStr);

  char diffStr[12];
  long clampedDiff = constrain(luxDiff, -99999L, 99999L);
  if (clampedDiff > 0)
    snprintf(diffStr, sizeof(diffStr), "+%ld", clampedDiff);
  else
    snprintf(diffStr, sizeof(diffStr), "%ld", clampedDiff);
  u8g2.drawStr(74, 52, diffStr);

  if (WiFi.status() == WL_CONNECTED) {
    int rssi = WiFi.RSSI();
    int wifiSignal = constrain(2 * (rssi + 100), 0, 100);
    int activeBars = (wifiSignal * 8 + 99) / 100;

    const uint8_t baseX = 120;
    const uint8_t baseY = 52;

    for (int i = 0; i < activeBars; i++) {
      uint8_t barHeight = i + 1;
      u8g2.drawVLine(baseX + i, baseY - barHeight + 1, barHeight);
    }

    if (settings.enableNodeRed && nodeRedConnected && httpResponseCode == 200) {
      u8g2.drawBox(baseX, baseY - 7, 2, 2);
    }
  }

  // ================= ROW 5: SUNLIGHT % PROGRESS BAR (y <= 63) =================
  char sunStr[16];
  snprintf(sunStr, sizeof(sunStr), "SUN: %u%%", sunlightPercentage);
  u8g2.drawStr(0, 63, sunStr);

  int barWidth = map(constrain(sunlightPercentage, 0, 100), 0, 100, 0, 60);
  u8g2.drawFrame(64, 55, 64, 8);
  if (barWidth > 0) {
    u8g2.drawBox(66, 57, barWidth, 4);
  }

  u8g2.sendBuffer();
}

//////////////////////   RS485 MODBUS MASTER   //////////////////////

uint16_t modbusCRC(uint8_t *buf, int len) {
  uint16_t crc = 0xFFFF;
  for (int pos = 0; pos < len; pos++) {
    crc ^= buf[pos];
    for (int i = 8; i != 0; i--) {
      if ((crc & 0x0001) != 0) {
        crc >>= 1;
        crc ^= 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

void sendModbusRequest(uint8_t id, uint16_t reg, uint16_t count) {
  while (rs485.available())
    rs485.read();
  delayMicroseconds(200);

  uint8_t frame[8];
  frame[0] = id;
  frame[1] = 0x03;
  frame[2] = reg >> 8;
  frame[3] = reg & 0xFF;
  frame[4] = count >> 8;
  frame[5] = count & 0xFF;

  uint16_t crc = modbusCRC(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = crc >> 8;

  setTransmitMode();
  delayMicroseconds(150);
  triggerLED(ledDurationTX);
  rs485.write(frame, 8);
  rs485.flush();
  delayMicroseconds(500);
  setReceiveMode();
  delayMicroseconds(150);
  while (rs485.available())
    rs485.read();  // Discard TX->RX transceiver switching glitch
}

void sendSettingsToSlave(uint8_t targetDeviceID, uint32_t targetBaudRate) {
  uint32_t safeBaud = (targetBaudRate > 0) ? targetBaudRate : 115200;

  // Ensure Master transmits at the Slave's current baud rate first
  if (safeBaud != settings.modbusBaudRate) {
    rs485.updateBaudRate(safeBaud);
    delay(10);
  }

  uint8_t frame[32];
  frame[0] = targetDeviceID;  // Address Slave by its active ID
  frame[1] = 0x10;            // Write Multiple Registers
  frame[2] = 0x00;
  frame[3] = 0x00;
  frame[4] = 0x00;
  frame[5] = 0x09;  // 9 registers
  frame[6] = 18;    // 18 bytes

  int idx = 7;
  uint16_t val;

  val = (uint16_t)constrain(round(settings.ntcResistance), 100.0f, 65535.0f);
  frame[idx++] = val >> 8;
  frame[idx++] = val & 0xFF;

  val = (uint16_t)constrain(round(settings.betaConstant), 1.0f, 65535.0f);
  frame[idx++] = val >> 8;
  frame[idx++] = val & 0xFF;

  val = (uint16_t)((int16_t)round(settings.ntcOffset * 100.0f));
  frame[idx++] = val >> 8;
  frame[idx++] = val & 0xFF;

  val = (uint16_t)constrain(settings.ntcInterval / 100UL, 1UL, 65535UL);
  frame[idx++] = val >> 8;
  frame[idx++] = val & 0xFF;

  val = (uint16_t)constrain(settings.luxInterval / 100UL, 1UL, 65535UL);
  frame[idx++] = val >> 8;
  frame[idx++] = val & 0xFF;

  val = settings.modbusDeviceID;  // New Slave ID inside payload
  frame[idx++] = val >> 8;
  frame[idx++] = val & 0xFF;

  val = (uint16_t)(settings.modbusBaudRate >> 16);
  frame[idx++] = val >> 8;
  frame[idx++] = val & 0xFF;

  val = (uint16_t)(settings.modbusBaudRate & 0xFFFF);
  frame[idx++] = val >> 8;
  frame[idx++] = val & 0xFF;

  val = (uint16_t)constrain(settings.modbusInterval / 100UL, 1UL, 65535UL);
  frame[idx++] = val >> 8;
  frame[idx++] = val & 0xFF;

  uint16_t crc = modbusCRC(frame, idx);
  frame[idx++] = crc & 0xFF;
  frame[idx++] = crc >> 8;

  while (rs485.available())
    rs485.read();

  setTransmitMode();
  delayMicroseconds(150);
  triggerLED(ledDurationTX);
  rs485.write(frame, idx);
  rs485.flush();
  delayMicroseconds(500);
  setReceiveMode();
  delayMicroseconds(150);
  while (rs485.available())
    rs485.read();

  Serial.println("[MODBUS] Settings sent to slave");

  uint8_t buffer[32];
  int rIdx = 0;
  unsigned long startTime = millis();
  unsigned long lastByteTime = 0;
  const unsigned long RESPONSE_TIMEOUT = 800;
  const unsigned long FRAME_TIMEOUT = max(10UL, 40000UL / safeBaud + 3);

  while (millis() - startTime < RESPONSE_TIMEOUT) {
    esp_task_wdt_reset();
    updateLED();
    updateBuzzer();
    if (rs485.available()) {
      if (rIdx < (int)sizeof(buffer)) {
        buffer[rIdx++] = rs485.read();
        lastByteTime = millis();
      } else {
        break;
      }
    } else if (rIdx > 0 && millis() - lastByteTime >= FRAME_TIMEOUT) {
      break;
    }
  }

  // Switch Master UART to the newly configured baud rate
  if (settings.modbusBaudRate != safeBaud) {
    delay(20);
    rs485.updateBaudRate(settings.modbusBaudRate);
    delay(10);
  }
  prevSlaveDeviceID = settings.modbusDeviceID;
  prevSlaveBaudRate = settings.modbusBaudRate;

  // Strip any leading noise bytes before [targetDeviceID][0x10]
  int startOffset = -1;
  for (int i = 0; i <= rIdx - 8; i++) {
    if (buffer[i] == targetDeviceID && buffer[i + 1] == 0x10) {
      startOffset = i;
      break;
    }
  }

  if (startOffset < 0) {
    Serial.println("[MODBUS] No valid confirmation from slave");
    return;
  }

  uint8_t *pkt = &buffer[startOffset];
  uint16_t crcR = pkt[6] | (pkt[7] << 8);
  uint16_t crcC = modbusCRC(pkt, 6);

  if (crcR == crcC) {
    Serial.println("[MODBUS] Slave confirmed settings saved successfully!");
    triggerLED(1000);
    lastValidModbus = millis();
    sensorDataStale = false;
  } else {
    Serial.printf("[MODBUS] Settings ACK CRC error (got: %04X, calc: %04X)\n", crcR, crcC);
  }
}

void readModbusResponse() {
  uint8_t buffer[40];
  int index = 0;
  unsigned long startTime = millis();
  unsigned long lastByteTime = 0;
  uint32_t activeBaud = (settings.modbusBaudRate > 0) ? settings.modbusBaudRate : 115200;
  const unsigned long RESPONSE_TIMEOUT = 450;
  const unsigned long FRAME_TIMEOUT = max(8UL, 40000UL / activeBaud + 2);

  while (millis() - startTime < RESPONSE_TIMEOUT) {
    if (rs485.available()) {
      if (index < (int)sizeof(buffer)) {
        buffer[index++] = rs485.read();
        lastByteTime = millis();
      } else {
        break;
      }
    } else if (index > 0 && millis() - lastByteTime >= FRAME_TIMEOUT) {
      break;
    }
    updateLED();
    updateBuzzer();
  }

  if (index == 0) {
    Serial.println("[MODBUS] No response");
    modbusFailCount++;
    return;
  }

  // Locate valid frame header [modbusDeviceID][0x03] to ignore any leading TX/RX noise bytes
  int offset = -1;
  for (int i = 0; i <= index - 5; i++) {
    if (buffer[i] == settings.modbusDeviceID && buffer[i + 1] == 0x03) {
      offset = i;
      break;
    }
  }

  if (offset < 0) {
    Serial.println("[MODBUS] Invalid header or frame too short");
    modbusFailCount++;
    return;
  }

  uint8_t *frame = &buffer[offset];
  int frameLen = index - offset;
  uint8_t byteCount = frame[2];
  int expectedLen = 3 + byteCount + 2;

  if (frameLen < expectedLen) {
    Serial.println("[MODBUS] Incomplete frame");
    modbusFailCount++;
    return;
  }

  uint16_t crcReceived = frame[expectedLen - 2] | (frame[expectedLen - 1] << 8);
  uint16_t crcCalc = modbusCRC(frame, expectedLen - 2);

  if (crcReceived != crcCalc) {
    Serial.printf("[MODBUS] CRC error (got: %04X, calc: %04X)\n", crcReceived, crcCalc);
    modbusFailCount++;
    return;
  }

  triggerLED(ledDurationRX);
  modbusFailCount = 0;
  lastValidModbus = millis();
  sensorDataStale = false;

  if (byteCount >= 8) {
    int16_t rawTemp = (int16_t)((frame[3] << 8) | frame[4]);
    float parsedTemp = rawTemp / 100.0f;
    uint16_t luxHi = (frame[5] << 8) | frame[6];
    uint16_t luxLo = (frame[7] << 8) | frame[8];
    uint32_t parsedLux = ((uint32_t)luxHi << 16) | luxLo;

    portENTER_CRITICAL(&settingsMux);
    ntcTemp = parsedTemp;
    luxValue = parsedLux;
    portEXIT_CRITICAL(&settingsMux);
  }
  if (byteCount >= 10) {
    luxConnected = ((frame[9] << 8) | frame[10]) > 0;
  }
}

void handleModbus() {
  if (!settings.enableRS485) {
    sensorDataStale = false;
    modbusFailCount = 0;
    return;
  }

  uint32_t staleTimeout = max(15000UL, settings.modbusInterval * 3UL);
  uint32_t watchdogTimeout = max(30000UL, settings.modbusInterval * 6UL);

  if (lastValidModbus > 0 && (millis() - lastValidModbus > staleTimeout) && !sensorDataStale) {
    sensorDataStale = true;
    Serial.println("[RS485] Sensor data is STALE - transmitter not responding");
  }

  // Separate lastModbusReset from lastValidModbus so UART resets never mask stale detection!
  if ((modbusFailCount >= MODBUS_FAIL_LIMIT) || (lastValidModbus > 0 && (millis() - lastValidModbus > watchdogTimeout) && (millis() - lastModbusReset > watchdogTimeout))) {
    Serial.println("[RS485] Bus recovery triggered -> resetting UART");
    resetRS485UART();
    lastModbusReset = millis();
    lastModbusPoll = millis();
    return;
  }

  if (millis() - lastModbusPoll >= settings.modbusInterval) {
    lastModbusPoll = millis();
    setReceiveMode();
    while (rs485.available())
      rs485.read();

    sendModbusRequest(settings.modbusDeviceID, 0, 5);
    readModbusResponse();
  }
}

void applyMDNS() {
  MDNS.end();
  if (WiFi.status() != WL_CONNECTED) return;
  if (settings.enableMDNS && settings.mdnsHost[0] != '\0') {
    if (MDNS.begin(settings.mdnsHost)) {
      MDNS.addService("http", "tcp", 80);
      Serial.printf("[mDNS] Active: http://%s.local\n", settings.mdnsHost);
    }
  } else {
    Serial.println("[mDNS] Disabled / Deleted");
  }
}

//////////////////////   SETUP   //////////////////////

void setup() {
  Serial.begin(115200);
  fsMutex = xSemaphoreCreateMutex();
  uploadAuthMutex = xSemaphoreCreateMutex();
  pinMode(RS485_EN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(BUZZER, OUTPUT);

  digitalWrite(BUZZER, HIGH);
  delay(100);
  digitalWrite(BUZZER, LOW);
  delay(100);

  Wire.begin();
  Wire.setTimeOut(100);  // 100ms I2C timeout prevents bus hang
  u8g2.begin();

  welcomeMsg();
  delay(2000);

  // --- Storage Init ---
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_t0_14_tr);
  u8g2.drawStr(0, 18, "Settings Init:");
  u8g2.sendBuffer();
  loadSettings();
  u8g2.clearBuffer();
  u8g2.drawStr(0, 18, "Settings Init: OK");
  u8g2.sendBuffer();
  delay(800);

  // --- SPIFFS ---
  u8g2.clearBuffer();
  spiffsMounted = SPIFFS.begin(true, "/spiffs", 10);
  if (!spiffsMounted) {
    u8g2.drawStr(0, 18, "SPIFFS: ERROR");
    Serial.println("[ERROR] SPIFFS Mount Failed!");
  } else {
    spiffsTotalBytes = SPIFFS.totalBytes();
    spiffsUsedBytes = SPIFFS.usedBytes();
    u8g2.drawStr(0, 18, "SPIFFS: OK");
    Serial.println("[SUCCESS] SPIFFS Mounted Successfully.");
  }
  u8g2.sendBuffer();
  delay(800);

  // --- RS485 modbus receiving mode ---
  setReceiveMode();
  rs485.begin(settings.modbusBaudRate, SERIAL_8N1, RXD2, TXD2);
  rs485.setTimeout(2);
  lastValidModbus = millis();
  lastModbusReset = millis();

  // --- AHT Sensor Init ---
  u8g2.clearBuffer();
  if (!aht.begin()) {
    ahtConnected = false;
    u8g2.drawStr(0, 18, "AHT10: ERROR");
    Serial.println("[ERROR] AHT10 not detected!");
  } else {
    ahtConnected = true;
    u8g2.drawStr(0, 18, "AHT10: OK");
    Serial.println("[SUCCESS] AHT10 detected successfully.");
  }
  u8g2.sendBuffer();
  delay(800);

  // --- WiFi Setup ---
  connectToSavedWiFi();
  delay(500);

  // --- Server Setup ---
  setupWebServer();
  applyMDNS();
  if (WiFi.status() == WL_CONNECTED) {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x12_tf);
    if (webServerStarted) {
      u8g2.drawStr(0, 12, "Server Started!");
      u8g2.drawStr(0, 24, "IP Address:");
      u8g2.drawStr(0, 36, WiFi.localIP().toString().c_str());
      Serial.printf("[UPLOAD] Flash Uploader: http://%s/upload\n", WiFi.localIP().toString().c_str());
    } else {
      u8g2.drawStr(0, 12, "Server Skipped!");
      u8g2.drawStr(0, 24, "Missing .gz files");
    }
    u8g2.sendBuffer();
    delay(1500);
  }

  // --- Time Setup ---
  sntp_set_time_sync_notification_cb(onNtpSyncCallback);
  configDateTimeBoot();

  // --- Sunrise & Sunset Calculation ---
  calculateSunriseSunset();

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(0, 12, "Sunrise & Sunset");
  char sunBuf[28];
  snprintf(sunBuf, sizeof(sunBuf), "Sunrise : %s", sunriseStr);
  u8g2.drawStr(0, 32, sunBuf);
  snprintf(sunBuf, sizeof(sunBuf), "Sunset  : %s", sunsetStr);
  u8g2.drawStr(0, 48, sunBuf);
  u8g2.sendBuffer();
  delay(1500);

  // --- Ready ---
  u8g2.clearBuffer();
  drawCenteredStr(35, "System Ready!", u8g2_font_t0_14_tr);
  u8g2.sendBuffer();
  delay(1000);
  u8g2.clearBuffer();

  // --- Enable Hardware Watchdog (12s timeout + Core 0 idle supervision) ---
  esp_task_wdt_config_t wdt_config = {
    .timeout_ms = 12000,
    .idle_core_mask = (1 << 0),
    .trigger_panic = true
  };
  if (esp_task_wdt_reconfigure(&wdt_config) != ESP_OK) {
    esp_task_wdt_init(&wdt_config);
  }
  esp_task_wdt_add(NULL);
}

//////////////////////   LOOP   //////////////////////

void loop() {
  esp_task_wdt_reset();

  processPendingWebActions();
  handleModbus();
  handleNTC();
  handleAHT();
  handleLUX();

  // 1. Recalculate sunrise/sunset immediately after any silent background NTP sync
  uint32_t curSync;
  portENTER_CRITICAL(&settingsMux);
  curSync = ntpSyncCounter;
  portEXIT_CRITICAL(&settingsMux);
  if (curSync != lastHandledNtpSync) {
    lastHandledNtpSync = curSync;
    calculateSunriseSunset();
  }

  // 2. Also recalculate at midnight when the calendar day rolls over (even if offline)
  struct tm timeinfo;
  if (getLocalTime(&timeinfo, 5) && timeinfo.tm_mday != lastCalcDay) {
    if (timeinfo.tm_year >= (2025 - 1900)) {
      ntpSynced = true;
    }
    calculateSunriseSunset();
  }

  serialOutput();
  displayLCD();
  checkWiFiAndStartServer();
  sendDataToNodeRed();

  updateLED();
  updateBuzzer();
}