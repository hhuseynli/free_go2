/*
 * WEMOS D1 R32 (ESP32) - Kart verici (card dispenser)
 * WiFi-yə qoşulur + veb panel + Python üçün REST API
 *
 * Pinlər:
 *   Servo                     -> GPIO33  (180 = dayanma yeri, 0 = kartı çıxarır)
 *   IR çıxış sensoru          -> GPIO4   (maneə VAR  = kart çıxışdadır)
 *   IR kart-yığını sensoru    -> GPIO32  (maneə YOXDUR = kartlar bitib)
 *   RGB LED                   -> GPIO19 (qırmızı), GPIO23 (yaşıl), GPIO18 (mavi)
 *
 * Kitabxana: ESP32Servo
 *
 * İlk WiFi şəbəkəsi və hotspot-un parolu secrets.h faylındadır (nümunə: secrets.example.h).
 * WiFi-yə qoşula bilməsə "KartVerici-XXXX" hotspot-unu açır: ona qoşulun, http://192.168.4.1 açılır,
 * şəbəkənin adını və parolunu yazın. Son qoşulduğu şəbəkələr yadda qalır (elektrik kəsiləndən sonra da).
 * Panel: http://<IP>  və ya  http://carddispenser.local
 *
 * API (parametrlər query və ya form kimi göndərilə bilər):
 *   GET       /api/status
 *   GET|POST  /api/dispense            (istəyə görə force=1)
 *   GET|POST  /api/servo?angle=0..180
 *   GET|POST  /api/rgb?r=0..255&g=0..255&b=0..255   (avto LED rejimini söndürür)
 *   GET|POST  /api/led?auto=1|0                     (avto LED rejimi: vəziyyətə görə)
 *   GET       /api/wifi                             (qoşulduğu, yadda olan və tapılan şəbəkələr; parollar heç vaxt verilmir)
 *   GET|POST  /api/wifi/scan                        (şəbəkələri axtarır, nəticə 2-4 san sonra /api/wifi-da)
 *   POST      /api/wifi         ssid=..&pass=..      (qoşulur; alınmasa köhnə şəbəkəyə qayıdır)
 *   POST      /api/wifi/forget  ssid=..             (yaddaşdan silir)
 */

#include <WiFi.h>
#include <ESPmDNS.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <esp_http_server.h>
#include <esp_system.h>
#include <ESP32Servo.h>
#include "secrets.h"          // WIFI_SSID, WIFI_PASS, AP_PASS

// ---------------- Ayarlar ----------------
// WiFi (2.4 GHz şəbəkə olmalıdır, ESP32 5 GHz dəstəkləmir)
const char* HOST_NAME = "carddispenser";   // http://carddispenser.local

// IP hər dəfə dəyişməsin istəyirsinizsə true edin və aşağıdakı ünvanları şəbəkənizə görə yazın
const bool USE_STATIC_IP = false;
IPAddress STATIC_IP(192, 168, 1, 50);
IPAddress GATEWAY(192, 168, 1, 1);
IPAddress SUBNET(255, 255, 255, 0);
IPAddress DNS_SERVER(8, 8, 8, 8);

#define SERVO_PIN    33
#define EXIT_IR_PIN  4     // kartın çıxdığı yer
#define STACK_IR_PIN 32    // kartların olduğu bölmənin içi

// RGB LED: sizin LED-də pin-rəng uyğunluğu belədir
#define LED_R 19
#define LED_G 23
#define LED_B 18
const bool LED_COMMON_ANODE = false;

// IR modulları maneə görəndə DO-nu LOW edir. Əksinə olsa false edin.
const bool IR_ACTIVE_LOW = true;

// Servo mövqeləri
const int SERVO_REST = 180;   // dayanma yeri
const int SERVO_PUSH = 0;     // kartı çıxarır

// Vaxtlar (ms)
const unsigned long PUSH_HOLD_MS    = 700;    // servo 0-da nə qədər dayanır
const unsigned long SETTLE_MS       = 500;    // servo geri qayıdana qədər minimum gözləmə
const unsigned long EXIT_TIMEOUT_MS = 2500;   // geri qayıtdıqdan sonra çıxış sensorunu gözləmə limiti
const unsigned long TAKE_TIMEOUT_MS = 10000;  // kart bu müddətdə götürülməsə LED yaşıldan qırmızıya keçir

// WiFi vaxtları (ms)
const unsigned long TRY_MS       = 12000;   // yadda olan şəbəkəyə bir cəhd
const unsigned long TRY_NEW_MS   = 20000;   // yeni yazılan şəbəkəyə cəhd
const unsigned long AP_BOOT_MS   = 45000;   // işə düşəndən sonra yadda olan şəbəkəyə bu qədər ardıcıl cəhd edir, hotspot yalnız sonra açılır
const unsigned long REST_BOOT_MS = 500;     // bu müddətdə cəhdlər arası fasilə
const unsigned long REST_MS      = 5000;    // bütün şəbəkələr alınmadısa, növbəti cəhdə qədər
const unsigned long REST_AP_MS   = 30000;   // hotspot açıq olanda
const unsigned long AP_BUSY_MS   = 300000;  // hotspot-da kimsə varsa, cəhdlər ona mane olmasın deyə ən çox bu qədər gözləyir
const unsigned long AP_AFTER_MS  = 120000;  // işləyən WiFi itəndən nə qədər sonra hotspot açılır (router yenidən başlaya bilər)
const unsigned long AP_CLOSE_MS  = 60000;   // qoşulandan sonra hotspot nə qədər açıq qalır (telefon nəticəni görsün)

// ---------------- Qlobal ----------------
// Veb server ayrıca task-da işləyir. Ümumi dəyişənlərə toxunan hər kəs əvvəl Lock götürür.
// Lock saxlayarkən heç nə göndərilmir: yavaş telefon kart çıxarmanı dayandıra bilməz.
SemaphoreHandle_t mtx;
struct Lock {
  Lock()  { xSemaphoreTake(mtx, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(mtx); }
};
httpd_handle_t server = nullptr;

struct Net  { char ssid[33]; char pass[65]; };
struct Seen { char ssid[33]; int8_t rssi; bool lock; };
const int NETS = 3, SEEN = 10;
Net nets[NETS];                    // yadda olan şəbəkələr, birinci = son qoşulduğu
int netN = 0;
Net cand;                          // paneldən gələn yeni şəbəkə
bool candReady = false;
Seen seen[SEEN];
int seenN = 0;
bool wantScan = false, scanning = false;
const char* wifiResult = "none";   // none | trying | ok | failed: paneldən yazılan son şəbəkə
bool wifiOn = false, apOn = false;
char curSsid[33] = "", curIp[16] = "0.0.0.0", apName[24] = "";
int curRssi = 0;

Servo myServo;

int servoAngle = SERVO_REST;
uint8_t ledR = 0, ledG = 0, ledB = 0;

// ---------------- RGB LED (PWM) ----------------
#define PWM_FREQ 5000
#define PWM_RES  8
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_ATTACH(pin, ch) ledcAttach(pin, PWM_FREQ, PWM_RES)
  #define PWM_WRITE(pin, ch, val) ledcWrite(pin, val)
#else
  #define PWM_ATTACH(pin, ch) do { ledcSetup(ch, PWM_FREQ, PWM_RES); ledcAttachPin(pin, ch); } while (0)
  #define PWM_WRITE(pin, ch, val) ledcWrite(ch, val)
#endif

void setLed(uint8_t r, uint8_t g, uint8_t b) {
  ledR = r; ledG = g; ledB = b;
  if (LED_COMMON_ANODE) { r = 255 - r; g = 255 - g; b = 255 - b; }
  PWM_WRITE(LED_R, 0, r);
  PWM_WRITE(LED_G, 1, g);
  PWM_WRITE(LED_B, 2, b);
}

// ---------------- Avtomatik LED (vəziyyət göstəricisi) ----------------
// Avto rejimdə LED vəziyyətə görə yanır və ya yanıb-sönür:
//   Yaşıl (sabit)                 - hazırdır, kart çıxara bilər
//   Mavi (sürətli yanıb-sönür)    - kart çıxarılır
//   Yaşıl (yanıb-sönür)           - kart çıxdı, götürülməsi gözlənilir (TAKE_TIMEOUT_MS qədər)
//   Qırmızı (yanıb-sönür)         - kart vaxtında götürülmədi, götürülənə qədər davam edir
//   Bənövşəyi (sürətli)           - XƏTA: kart çıxarılmadan çıxış sensoru maneə görüb
//   Qırmızı (sürətli, 3 san)      - kart çıxmadı (ilişib?)
//   Qırmızı (sürətli, 2,5 san)    - kartlar bitdiyi üçün imtina
//   Sarı (sürətli, 2,5 san)       - çıxışdakı kart götürülmədiyi üçün imtina
//   Turkuaz (sürətli / yavaş)     - WiFi-yə qoşulur / hotspot açıqdır, şəbəkə yazılmasını gözləyir
//   Qırmızı (yavaş)               - kartlar bitib
// /api/rgb ilə əl ilə rəng verilsə avto rejim söndürülür, /api/led?auto=1 geri qaytarır.
bool autoLed = true;
unsigned long ovUntil = 0, ovHalf = 150;
uint8_t ovR = 0, ovG = 0, ovB = 0;

void ledOverlay(uint8_t r, uint8_t g, uint8_t b, unsigned long halfPeriodMs, unsigned long durationMs) {
  ovR = r; ovG = g; ovB = b;
  ovHalf = halfPeriodMs;
  ovUntil = millis() + durationMs;
}

// ---------------- Servo ----------------
void servoWrite(int angle) {
  servoAngle = constrain(angle, 0, 180);
  myServo.write(servoAngle);
}

// ---------------- IR sensorlar (filtrli) ----------------
// Qeyd: funksiyalar struct-un daxilindədir ki, Arduino IDE-nin avtomatik
// prototip yaratması "'Ir' was not declared" xətası verməsin.
struct Ir {
  uint8_t pin;
  unsigned long holdMs;     // vəziyyət bu qədər sabit qalmalıdır
  bool raw;
  bool stable;              // true = maneə var
  unsigned long changedAt;

  bool readObstacle() {
    int v = digitalRead(pin);
    return IR_ACTIVE_LOW ? (v == LOW) : (v == HIGH);
  }

  void init() {
    pinMode(pin, INPUT);
    raw = stable = readObstacle();
    changedAt = millis();
  }

  void update() {
    bool r = readObstacle();
    if (r != raw) { raw = r; changedAt = millis(); }
    if (raw != stable && millis() - changedAt >= holdMs) stable = raw;
  }
};

Ir exitIr  = { EXIT_IR_PIN,  40,  false, false, 0 };
Ir stackIr = { STACK_IR_PIN, 300, false, false, 0 };

// ---------------- Kart çıxarma prosesi ----------------
enum State { ST_IDLE, ST_PUSH, ST_WAIT_EXIT };
State state = ST_IDLE;
unsigned long stateT0 = 0;
bool exitSeen = false;
volatile int wifiWhy = 0;
bool second = false;               // kart çıxmadı: bir dəfə də itələyir
uint32_t secondCount = 0, boots = 0, wifiDrops = 0;    // status üçün: ikinci itələmə, neçə dəfə işə düşüb (yaddaşda), WiFi neçə dəfə itib

// Çıxış sensoru izləməsi
bool cardExpected = false;         // bizim çıxardığımız kart çıxışdadır və götürülməyi gözləyir
unsigned long cardOutAt = 0;       // kartın çıxdığı an
bool unexpectedObstacle = false;   // çıxarma proseси olmadan çıxış sensoru maneə görüb (XƏTA)

const char* lastResult = "none";   // none | pending | success | no_card_out | empty | exit_blocked | unexpected_obstacle
uint32_t dispenseId = 0;
uint32_t okCount = 0, failCount = 0;

void finishDispense(const char* result) {
  lastResult = result;
  if (strcmp(result, "success") == 0) {
    okCount++;
    cardExpected = true;
    cardOutAt = millis();
    ledOverlay(0, 255, 0, 200, 1500);
  } else {
    failCount++;
    ledOverlay(255, 0, 0, 120, 3000);
  }
  state = ST_IDLE;
}

// Uğurlu başlayırsa nullptr, əks halda xətanın kodunu qaytarır
const char* startDispense(bool force) {
  if (state != ST_IDLE) return "busy";
  if (!force && !stackIr.stable) {
    lastResult = "empty";
    ledOverlay(255, 0, 0, 120, 2500);
    return "empty";
  }
  if (!force && unexpectedObstacle) {
    lastResult = "unexpected_obstacle";
    return "unexpected_obstacle";
  }
  if (!force && exitIr.stable) {
    lastResult = "exit_blocked";
    ledOverlay(255, 160, 0, 120, 2500);
    return "exit_blocked";
  }

  dispenseId++;
  exitSeen = second = false;
  unexpectedObstacle = false;
  lastResult = "pending";
  state = ST_PUSH;
  stateT0 = millis();
  servoWrite(SERVO_PUSH);
  return nullptr;
}

void dispenseTick() {
  if (state == ST_IDLE) return;
  unsigned long now = millis();

  if (exitIr.stable) exitSeen = true;   // kart çıxış sensorundan keçdi / orada dayanıb

  if (state == ST_PUSH) {
    if (now - stateT0 >= PUSH_HOLD_MS) {
      servoWrite(SERVO_REST);
      state = ST_WAIT_EXIT;
      stateT0 = now;
    }
  } else if (state == ST_WAIT_EXIT) {
    unsigned long el = now - stateT0;
    if (exitSeen && el >= SETTLE_MS)      finishDispense("success");
    else if (el >= EXIT_TIMEOUT_MS) {
      if (second || exitIr.raw || !stackIr.stable) { finishDispense("no_card_out"); return; }
      second = true;                                 // eyni sorğu, dispenseId dəyişmir: ən çox iki itələmə
      secondCount++;
      state = ST_PUSH;
      stateT0 = now;
      servoWrite(SERVO_PUSH);
    }
  }
}

// Çıxış sensorunu çıxarma prosesindən kənarda izləyir
void exitTick() {
  bool obst = exitIr.stable;

  if (state != ST_IDLE) {               // proses gedərkən maneə normaldır
    unexpectedObstacle = false;
    return;
  }

  if (cardExpected) {
    if (!obst) cardExpected = false;    // kart götürüldü
    unexpectedObstacle = false;
  } else {
    bool was = unexpectedObstacle;
    unexpectedObstacle = obst;          // kart çıxarılmayıb, amma maneə var -> XƏTA
    if (obst && !was) Serial.println("XETA: kart cixarilmadan cixis sensoru manee gorur!");
    if (!obst && was) Serial.println("Xeta aradan qalxdi (manee yox oldu).");
  }
}

// "clear" | "waiting" | "overdue" | "unexpected_obstacle"
const char* exitState() {
  if (unexpectedObstacle) return "unexpected_obstacle";
  if (cardExpected) return (millis() - cardOutAt < TAKE_TIMEOUT_MS) ? "waiting" : "overdue";
  return "clear";
}

// ---------------- LED vəziyyət göstəricisi ----------------
void ledTick() {
  if (!autoLed) return;
  unsigned long now = millis();
  uint8_t r = 0, g = 0, b = 0;

  if (state != ST_IDLE) {                         // kart çıxarılır: mavi, sürətli
    if ((now / 150) % 2 == 0) b = 255;
  } else if (now < ovUntil) {                     // qısa nəticə bildirişi
    if ((now / ovHalf) % 2 == 0) { r = ovR; g = ovG; b = ovB; }
  } else if (unexpectedObstacle) {                // XƏTA: bənövşəyi, sürətli
    if ((now / 100) % 2 == 0) { r = 255; b = 255; }
  } else if (cardExpected) {                      // kart çıxışda, götürülməyi gözlənilir
    if (now - cardOutAt < TAKE_TIMEOUT_MS) {
      if ((now / 200) % 2 == 0) g = 255;          // yaşıl yanıb-sönür
    } else {
      if ((now / 250) % 2 == 0) r = 255;          // qırmızı yanıb-sönür, götürülənə qədər
    }
  } else if (!wifiOn) {                           // WiFi yoxdur: turkuaz, qoşulanda sürətli, hotspot açıqdırsa yavaş
    if ((now / (apOn ? 700 : 250)) % 2 == 0) { g = 255; b = 255; }
  } else if (!stackIr.stable) {                   // kartlar bitib: qırmızı, yavaş
    if ((now / 500) % 2 == 0) r = 255;
  } else {                                        // hazırdır: yaşıl, sabit
    g = 255;
  }

  if (r != ledR || g != ledG || b != ledB) setLed(r, g, b);
}

// ---------------- Veb panel ----------------
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="az">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Kart Verici</title>
<style>
  body{font-family:Arial,sans-serif;background:#10151c;color:#e8eef5;margin:0;padding:16px;max-width:480px;margin:auto}
  h1{font-size:20px;text-align:center}
  .card{background:#1a222c;border-radius:12px;padding:16px;margin:12px 0}
  .card h2{margin:0 0 10px;font-size:16px;color:#7fc8ff}
  .row{display:flex;justify-content:space-between;align-items:center;margin:8px 0}
  .badge{padding:6px 14px;border-radius:20px;font-weight:bold;font-size:14px}
  .ok{background:#1f6f3a}.warn{background:#b3261e}.info{background:#8a6d00}
  input[type=range]{width:100%}
  input[type=text],input[type=password],select{width:100%;box-sizing:border-box;padding:12px;margin:4px 0;border-radius:8px;border:1px solid #3a4756;background:#10151c;color:#e8eef5;font-size:16px}
  #wifiMsg{margin:8px 0;color:#7fc8ff}
  input[type=color]{width:64px;height:40px;border:none;background:none}
  button{background:#2b6cb0;color:#fff;border:none;border-radius:8px;padding:10px 14px;margin:3px;font-size:14px}
  button:active{background:#1e4e82}
  #dispBtn{width:100%;font-size:20px;padding:16px;background:#1f8a4c}
  small{color:#8fa0b3}
</style>
</head>
<body>
<h1>Kart Verici</h1>

<div class="card">
  <button id="dispBtn" onclick="dispense()">KART ÇIXAR</button>
  <div class="row"><span>Nəticə</span><span id="result" class="badge info">-</span></div>
  <div class="row"><span>Çıxarılan / Uğursuz</span><b><span id="okc">0</span> / <span id="failc">0</span></b></div>
</div>

<div class="card">
  <h2>Sensorlar</h2>
  <div class="row"><span>Kartlar (GPIO32)</span><span id="stack" class="badge ok">...</span></div>
  <div class="row"><span>Çıxış (GPIO4)</span><span id="exit" class="badge ok">...</span></div>
</div>

<div class="card">
  <h2>Şəbəkə</h2>
  <div class="row"><span>IP</span><b id="apip">-</b></div>
  <div class="row"><span>Ad</span><b id="host">-</b></div>
  <div class="row"><span>WiFi</span><b id="ssid">-</b></div>
  <div class="row"><span>Siqnal</span><b id="rssi">-</b></div>
  <div class="row"><span>Başqa şəbəkə</span><button onclick="scan()" id="scanBtn">Axtar</button></div>
  <select id="nets" onchange="if(this.value)ssidIn.value=this.value" hidden></select>
  <input id="ssidIn" type="text" maxlength="32" placeholder="Şəbəkənin adı" autocomplete="off" autocapitalize="off">
  <input id="passIn" type="password" maxlength="64" placeholder="Parol" autocomplete="off">
  <button onclick="join()" style="width:100%">Qoşul və yadda saxla</button>
  <div id="wifiMsg"></div>
  <small>Yalnız 2.4 GHz. Alınmasa əvvəlki şəbəkəyə qayıdır. Yadda olanlar: <span id="saved">-</span></small>
</div>

<div class="card">
  <h2>Servo (GPIO33)</h2>
  <div class="row"><span>Bucaq</span><b><span id="angleVal">180</span>°</b></div>
  <input type="range" id="angle" min="0" max="180" value="180">
  <div>
    <button onclick="setAngle(180)">Dayanma (180°)</button>
    <button onclick="setAngle(0)">İtele (0°)</button>
  </div>
</div>

<div class="card">
  <h2>RGB LED</h2>
  <div class="row"><span>Rejim</span><b id="ledmode">-</b></div>
  <div class="row"><span>Rəng seç</span><input type="color" id="color" value="#000000"></div>
  <div>
    <button onclick="setRGB(255,0,0)">Qırmızı</button>
    <button onclick="setRGB(0,255,0)">Yaşıl</button>
    <button onclick="setRGB(0,0,255)">Mavi</button>
    <button onclick="setRGB(255,255,255)">Ağ</button>
    <button onclick="setRGB(0,0,0)">Söndür</button>
    <button onclick="ledAuto()" style="background:#1f8a4c">Avto rejim</button>
  </div>
  <small>Avto rejim: yaşıl sabit = hazır; mavi yanıb-sönür = çıxarılır; yaşıl yanıb-sönür = kart çıxdı, götürün; qırmızı yanıb-sönür = kart götürülməyib; bənövşəyi = xəta (kənar maneə); qırmızı yavaş = kartlar bitib.</small>
</div>

<script>
const RESULTS={
  none:['-','info'], pending:['Çıxarılır...','info'],
  success:['Kart uğurla çıxdı','ok'], no_card_out:['Kart çıxmadı (ilişib?)','warn'],
  empty:['Kartlar bitib','warn'], exit_blocked:['Çıxışdakı kart götürülməyib','warn'],
  unexpected_obstacle:['XƏTA: çıxışda kənar maneə','warn'],
  busy:['Məşğuldur','info']
};
const EXIT_STATES={
  clear:['Yoxdur','ok'], waiting:['Kart var, götürün','info'],
  overdue:['Götürülməyib!','warn'], unexpected_obstacle:['XƏTA: kənar maneə','warn']
};
function showResult(code){
  const r=RESULTS[code]||[code,'info'];
  const el=document.getElementById('result');
  el.textContent=r[0]; el.className='badge '+r[1];
}

async function dispense(){
  try{
    const r=await fetch('/api/dispense',{method:'POST'});
    const j=await r.json();
    if(!j.ok) showResult(j.error); else showResult('pending');
  }catch(e){}
}

const angle=document.getElementById('angle');
const angleVal=document.getElementById('angleVal');
const color=document.getElementById('color');
let sendTimer=null;

function setAngle(a){
  angle.value=a; angleVal.textContent=a;
  fetch('/api/servo?angle='+a).catch(()=>{});
}
angle.addEventListener('input',()=>{
  angleVal.textContent=angle.value;
  clearTimeout(sendTimer);
  sendTimer=setTimeout(()=>fetch('/api/servo?angle='+angle.value).catch(()=>{}),40);
});

function hex(r,g,b){return '#'+[r,g,b].map(x=>x.toString(16).padStart(2,'0')).join('');}
function setRGB(r,g,b){
  color.value=hex(r,g,b);
  fetch('/api/rgb?r='+r+'&g='+g+'&b='+b).catch(()=>{});
}
function ledAuto(){
  fetch('/api/led?auto=1').catch(()=>{});
}
color.addEventListener('input',()=>{
  const v=color.value;
  setRGB(parseInt(v.substr(1,2),16),parseInt(v.substr(3,2),16),parseInt(v.substr(5,2),16));
});

function badge(id,good,textGood,textBad){
  const el=document.getElementById(id);
  el.textContent=good?textGood:textBad;
  el.className='badge '+(good?'ok':'warn');
}

async function poll(){
  try{
    const r=await fetch('/api/status'); const s=await r.json();
    document.getElementById('apip').textContent=s.ip;
    document.getElementById('host').textContent=s.host;
    document.getElementById('ssid').textContent=s.ssid;
    document.getElementById('rssi').textContent=s.rssi+' dBm';
    document.getElementById('okc').textContent=s.dispensed;
    document.getElementById('failc').textContent=s.failed;
    document.getElementById('ledmode').textContent=s.led_auto?'Avto (vəziyyətə görə)':'Əl ilə';
    badge('stack',s.cards_available,'Kartlar var','KARTLAR BİTİB');
    const ex=document.getElementById('exit');
    const es=EXIT_STATES[s.exit_state]||[s.exit_state,'info'];
    ex.textContent=es[0]; ex.className='badge '+es[1];
    showResult(s.state==='dispensing'?'pending':(s.error?s.error:s.last_result));
    document.getElementById('dispBtn').disabled=(s.state==='dispensing');
    wait=s.state==='dispensing'||s.exit_state==='waiting'?300:1000;
  }catch(e){wait=2000;}
  setTimeout(poll,wait);                 // növbəti sorğu yalnız bu bitəndən sonra
}
let wait=1000; poll();

const ssidIn=document.getElementById('ssidIn'),passIn=document.getElementById('passIn');
const msg=t=>document.getElementById('wifiMsg').textContent=t;
async function wifi(){
  const w=await (await fetch('/api/wifi')).json();
  document.getElementById('saved').textContent=w.saved.join(', ')||'-';
  return w;
}
async function scan(){
  const b=document.getElementById('scanBtn'); b.disabled=true; msg('Axtarılır...');
  try{
    await fetch('/api/wifi/scan',{method:'POST'});
    let w; for(let i=0;i<12;i++){ await new Promise(r=>setTimeout(r,1000)); try{w=await wifi(); if(!w.scanning)break;}catch(e){} }
    const l=document.getElementById('nets'); l.textContent=''; l.add(new Option('Şəbəkəni seçin',''));
    for(const n of w.networks) l.add(new Option(n.ssid+(n.lock?'':' (parolsuz)')+'  '+n.rssi+' dBm',n.ssid));
    l.hidden=false; msg(w.networks.length?'':'Şəbəkə tapılmadı');
  }catch(e){msg('Alınmadı, yenidən cəhd edin');}
  b.disabled=false;
}
async function join(){
  const name=ssidIn.value;
  try{
    const r=await fetch('/api/wifi',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'ssid='+encodeURIComponent(name)+'&pass='+encodeURIComponent(passIn.value)});
    const j=await r.json(); if(!j.ok){msg(j.error==='bad_password'?'Parol ən azı 8 simvoldur':'Şəbəkənin adını yazın');return;}
  }catch(e){msg('Alınmadı, yenidən cəhd edin');return;}
  msg('"'+name+'" şəbəkəsinə qoşulur...');
  for(let i=0;i<30;i++){
    await new Promise(r=>setTimeout(r,1000));
    try{const w=await wifi();
      if(w.result==='ok'){passIn.value='';msg('Qoşuldu və yadda saxlanıldı. IP: '+w.ip);return;}
      if(w.result==='failed'){msg('Qoşulmadı. Ad və parolu yoxlayın.');return;}
    }catch(e){}
  }
  msg('Cavab yoxdur. LED yaşıldırsa qoşulub: telefonu "'+name+'" şəbəkəsinə keçirin və http://carddispenser.local açın.');
}
wifi().catch(()=>{});
</script>
</body>
</html>
)rawliteral";

// ---------------- Handler-lər ----------------
// Hamısı bir httpd task-ında növbə ilə işləyir, ona görə buferlər ortaqdır (yaddaş parçalanmır, String yoxdur).
char out[1536];
size_t outN;
char form[420];                                    // sorğunun gövdəsi və ya query

void put(const char* fmt, ...) {
  va_list a; va_start(a, fmt);
  int n = vsnprintf(out + outN, sizeof(out) - outN, fmt, a);
  va_end(a);
  if (n > 0) outN = min(outN + (size_t)n, sizeof(out) - 1);
}

void putText(const char* t) {                      // JSON mətni, dırnaqla
  put("\"");
  for (; *t; t++) {
    if (*t == '"' || *t == '\\') put("\\%c", *t);
    else if ((uint8_t)*t < 32) put("\\u%04x", *t);
    else put("%c", *t);
  }
  put("\"");
}

esp_err_t reply(httpd_req_t* r, const char* status) {
  httpd_resp_set_status(r, status);
  httpd_resp_set_type(r, "application/json");
  httpd_resp_set_hdr(r, "Cache-Control", "no-store");
  return httpd_resp_send(r, out, outN);
}

esp_err_t replyError(httpd_req_t* r, const char* status, const char* error) {
  outN = 0; put("{\"ok\":false,\"error\":\"%s\"}", error);
  return reply(r, status);
}

int hexVal(char c) {
  return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
}

void readForm(httpd_req_t* r) {                    // parametrlər: gövdə varsa ondan, yoxsa query-dən
  form[0] = 0;
  if (r->content_len > 0 && r->content_len < sizeof(form)) {
    size_t n = 0;
    while (n < r->content_len) {
      int k = httpd_req_recv(r, form + n, r->content_len - n);
      if (k <= 0) break;
      n += k;
    }
    form[n] = 0;
  }
  if (!form[0] && httpd_req_get_url_query_str(r, form, sizeof(form)) != ESP_OK) form[0] = 0;
}

bool arg(const char* key, char* to, size_t size) { // false: belə parametr yoxdur və ya çox uzundur
  size_t kl = strlen(key), n = 0;
  to[0] = 0;
  const char* p = form;
  while (p && *p) {
    if (strncmp(p, key, kl) == 0 && p[kl] == '=') {
      for (p += kl + 1; *p && *p != '&'; p++) {
        char c = *p;
        if (c == '+') c = ' ';
        else if (c == '%' && hexVal(p[1]) >= 0 && hexVal(p[2]) >= 0) { c = hexVal(p[1]) * 16 + hexVal(p[2]); p += 2; }
        if (n + 1 >= size) { to[0] = 0; return false; }
        to[n++] = c;
      }
      to[n] = 0;
      return true;
    }
    p = strchr(p, '&');
    if (p) p++;
  }
  return false;
}

int argInt(const char* key, int other) {
  char v[12];
  return arg(key, v, sizeof(v)) ? atoi(v) : other;
}

esp_err_t handleRoot(httpd_req_t* r) {
  httpd_resp_set_type(r, "text/html; charset=utf-8");
  return httpd_resp_send(r, INDEX_HTML, HTTPD_RESP_USE_STRLEN);     // birbaşa flash-dan
}

esp_err_t handleStatus(httpd_req_t* r) {
  outN = 0;
  {
    Lock l;
    put("{\"ok\":true,\"ip\":\"%s\",\"host\":\"%s.local\",\"ssid\":", curIp, HOST_NAME);
    putText(curSsid);
    put(",\"wifi_connected\":%s,\"rssi\":%d,\"hotspot\":%s,", wifiOn ? "true" : "false", wifiOn ? curRssi : 0, apOn ? "true" : "false");
    put("\"state\":\"%s\",\"last_result\":\"%s\",\"dispense_id\":%u,", state == ST_IDLE ? "idle" : "dispensing", lastResult, (unsigned)dispenseId);
    put("\"cards_available\":%s,\"card_at_exit\":%s,\"exit_state\":\"%s\",", stackIr.stable ? "true" : "false", exitIr.stable ? "true" : "false", exitState());
    put("\"error\":%s,\"servo\":%d,\"rgb\":[%d,%d,%d],", unexpectedObstacle ? "\"unexpected_obstacle\"" : "null", servoAngle, ledR, ledG, ledB);
    put("\"led_auto\":%s,\"dispensed\":%u,\"failed\":%u,", autoLed ? "true" : "false", (unsigned)okCount, (unsigned)failCount);
  }
  put("\"wifi_why\":%d,\"channel\":%d,", (int)wifiWhy, (int)WiFi.channel());
  put("\"boots\":%u,\"wifi_drops\":%u,\"second_push\":%u,", (unsigned)boots, (unsigned)wifiDrops, (unsigned)secondCount);
  put("\"uptime_s\":%lu,\"heap\":%u,\"heap_min\":%u,\"reset\":%d}", millis() / 1000, (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(), (int)esp_reset_reason());
  return reply(r, "200 OK");
}

esp_err_t handleDispense(httpd_req_t* r) {
  readForm(r);
  bool force = argInt("force", 0) == 1;
  const char* err; unsigned id;
  { Lock l; err = startDispense(force); id = dispenseId; }
  if (err) return replyError(r, "409 Conflict", err);
  outN = 0; put("{\"ok\":true,\"state\":\"dispensing\",\"id\":%u}", id);
  return reply(r, "202 Accepted");
}

esp_err_t handleServo(httpd_req_t* r) {
  readForm(r);
  bool busy; int a = argInt("angle", -1);
  {
    Lock l;
    busy = state != ST_IDLE;
    if (!busy && a >= 0) servoWrite(a);
    a = servoAngle;
  }
  if (busy) return replyError(r, "409 Conflict", "busy");
  outN = 0; put("{\"ok\":true,\"servo\":%d}", a);
  return reply(r, "200 OK");
}

esp_err_t handleRGB(httpd_req_t* r) {
  readForm(r);
  int cr = constrain(argInt("r", 0), 0, 255), cg = constrain(argInt("g", 0), 0, 255), cb = constrain(argInt("b", 0), 0, 255);
  { Lock l; autoLed = false; setLed(cr, cg, cb); }   // əl ilə rəng verildi, avto rejim söndü
  outN = 0; put("{\"ok\":true,\"led_auto\":false,\"rgb\":[%d,%d,%d]}", cr, cg, cb);
  return reply(r, "200 OK");
}

esp_err_t handleLed(httpd_req_t* r) {
  readForm(r);
  int a = argInt("auto", -1); bool on;
  { Lock l; if (a >= 0) autoLed = (a == 1); on = autoLed; }
  outN = 0; put("{\"ok\":true,\"led_auto\":%s}", on ? "true" : "false");
  return reply(r, "200 OK");
}

esp_err_t handleWifi(httpd_req_t* r) {
  outN = 0;
  {
    Lock l;
    put("{\"ok\":true,\"connected\":%s,\"ip\":\"%s\",\"rssi\":%d,\"ssid\":", wifiOn ? "true" : "false", curIp, wifiOn ? curRssi : 0);
    putText(curSsid);
    put(",\"hotspot\":%s,\"hotspot_ssid\":\"%s\",\"result\":\"%s\",\"scanning\":%s,\"saved\":[", apOn ? "true" : "false", apName, wifiResult, wantScan || scanning ? "true" : "false");
    for (int i = 0; i < netN; i++) { if (i) put(","); putText(nets[i].ssid); }
    put("],\"networks\":[");
    for (int i = 0; i < seenN && outN < sizeof(out) - 260; i++) {     // sığmayan şəbəkə JSON-u pozmasın
      put(i ? ",{\"ssid\":" : "{\"ssid\":"); putText(seen[i].ssid);
      put(",\"rssi\":%d,\"lock\":%s}", seen[i].rssi, seen[i].lock ? "true" : "false");
    }
    put("]}");
  }
  return reply(r, "200 OK");
}

esp_err_t handleScan(httpd_req_t* r) {
  { Lock l; wantScan = true; }
  outN = 0; put("{\"ok\":true,\"scanning\":true}");
  return reply(r, "202 Accepted");
}

esp_err_t handleJoin(httpd_req_t* r) {
  static Net n;
  readForm(r);
  bool okS = arg("ssid", n.ssid, sizeof(n.ssid)) && n.ssid[0];
  bool given = strstr(form, "pass=") != nullptr, okP = arg("pass", n.pass, sizeof(n.pass)) || !given;
  memset(form, 0, sizeof(form));                     // parol buferdə qalmasın
  if (!okS) return replyError(r, "400 Bad Request", "bad_ssid");
  if (!okP || (n.pass[0] && strlen(n.pass) < 8)) return replyError(r, "400 Bad Request", "bad_password");
  { Lock l; cand = n; candReady = true; wifiResult = "trying"; }
  outN = 0; put("{\"ok\":true,\"result\":\"trying\"}");
  return reply(r, "202 Accepted");
}

esp_err_t handleForget(httpd_req_t* r) {
  char name[33]; bool found = false;
  readForm(r);
  if (!arg("ssid", name, sizeof(name))) return replyError(r, "400 Bad Request", "bad_ssid");
  {
    Lock l;
    for (int i = 0; i < netN; i++) if (strcmp(nets[i].ssid, name) == 0) {
      for (int k = i; k + 1 < netN; k++) nets[k] = nets[k + 1];
      memset(&nets[--netN], 0, sizeof(Net));
      saveNets(); found = true; break;
    }
  }
  if (!found) return replyError(r, "404 Not Found", "not_found");
  outN = 0; put("{\"ok\":true}");
  return reply(r, "200 OK");
}

esp_err_t handleNotFound(httpd_req_t* r, httpd_err_code_t) {
  if (apOn && strncmp(r->uri, "/api/", 5) != 0) {     // hotspot: telefon səhifəni özü açsın
    httpd_resp_set_status(r, "302 Found");
    httpd_resp_set_hdr(r, "Location", "http://192.168.4.1/");
    return httpd_resp_send(r, nullptr, 0);
  }
  return replyError(r, "404 Not Found", "not_found");
}

void startServer() {
  httpd_config_t c = HTTPD_DEFAULT_CONFIG();
  c.max_uri_handlers = 16;
  c.max_open_sockets = 6;
  c.lru_purge_enable = true;          // yer dolanda ən köhnə bağlantı atılır, yenisi gözləmir
  c.recv_wait_timeout = 2;
  c.send_wait_timeout = 2;
  if (httpd_start(&server, &c) != ESP_OK) { server = nullptr; Serial.println("Server baslamadi, yeniden cehd edilecek"); return; }
  static const struct { const char* uri; esp_err_t (*f)(httpd_req_t*); uint8_t how; } U[] = {     // how: 1 = GET, 2 = POST
    {"/", handleRoot, 1}, {"/api/status", handleStatus, 1}, {"/api/dispense", handleDispense, 3}, {"/api/servo", handleServo, 3},
    {"/api/rgb", handleRGB, 3}, {"/api/led", handleLed, 3}, {"/api/wifi", handleWifi, 1}, {"/api/wifi", handleJoin, 2},
    {"/api/wifi/scan", handleScan, 3}, {"/api/wifi/forget", handleForget, 2}};
  for (auto& u : U) for (int m = 1; m <= 2; m++) if (u.how & m) {
    httpd_uri_t h = {};
    h.uri = u.uri; h.method = m == 1 ? HTTP_GET : HTTP_POST; h.handler = u.f;
    if (httpd_register_uri_handler(server, &h) != ESP_OK) Serial.printf("Qeydiyyat alinmadi: %s\n", u.uri);
  }
  httpd_register_err_handler(server, HTTPD_404_NOT_FOUND, handleNotFound);
}

// ---------------- WiFi ----------------
// Heç yerdə gözləmir: loop() hər dəfə wifiTick() çağırır, sensorlar və servo işləməyə davam edir.
// WiFi.* funksiyalarını yalnız loop() çağırır. Yenidən qoşulmanı da yalnız bu kod edir (setAutoReconnect(false)):
// iki tərəf eyni anda edəndə biri o birinin cəhdini kəsirdi.
enum WifiState { W_REST, W_TRY, W_ON };
WifiState wst = W_REST;
unsigned long wT0 = 0, onAt = 0, lostAt = 0;
int tryIdx = 0;
bool tryNew = false, everOn = false;
Net target;                        // indi qoşulduğu
Preferences prefs;
DNSServer dns;

void loadNets() {
  prefs.begin("wifi", true);
  size_t n = prefs.getBytesLength("nets");
  if (n > 0 && n <= sizeof(nets) && n % sizeof(Net) == 0) { prefs.getBytes("nets", nets, n); netN = n / sizeof(Net); }
  prefs.end();
  for (int i = 0; i < netN; i++) nets[i].ssid[32] = nets[i].pass[64] = 0;
  if (netN == 0 && WIFI_SSID[0]) {                  // ilk dəfə: secrets.h-dəki şəbəkə
    strlcpy(nets[0].ssid, WIFI_SSID, sizeof(nets[0].ssid));
    strlcpy(nets[0].pass, WIFI_PASS, sizeof(nets[0].pass));
    netN = 1;
  }
}

void saveNets() {                                   // Lock altında çağırılır
  prefs.begin("wifi", false);
  if (netN) prefs.putBytes("nets", nets, netN * sizeof(Net)); else prefs.remove("nets");
  prefs.end();
}

void remember() {                                   // target qoşuldu: birinci yerə, dəyişibsə yaddaşa
  Lock l;
  if (netN && memcmp(&nets[0], &target, sizeof(Net)) == 0) return;
  int at = 0;
  while (at < netN && strcmp(nets[at].ssid, target.ssid) != 0) at++;
  if (at == netN) { if (netN < NETS) netN++; else at = NETS - 1; }
  for (int i = at; i > 0; i--) nets[i] = nets[i - 1];
  nets[0] = target;
  saveNets();
}

void beginTry() {
  WiFi.disconnect();
  for (int i = 0; i < 50 && WiFi.status() == WL_CONNECTED; i++) delay(10);
  Serial.printf("WiFi-ya qosulur: %s\n", target.ssid);
  WiFi.begin(target.ssid, target.pass[0] ? target.pass : nullptr);
  wst = W_TRY; wT0 = millis();
}

bool trySaved(int i) {
  { Lock l; if (i >= netN) return false; target = nets[i]; }
  tryIdx = i; tryNew = false;
  beginTry();
  return true;
}

void openAp() {
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(apName, AP_PASS);
  dns.start(53, "*", WiFi.softAPIP());
  { Lock l; apOn = true; }
  Serial.printf("Hotspot acildi: %s  http://%s\n", apName, WiFi.softAPIP().toString().c_str());
}

void closeAp() {
  dns.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  { Lock l; apOn = false; }
  Serial.println("Hotspot baglandi");
}

void wifiConnected() {
  wst = W_ON; onAt = millis(); everOn = true;
  WiFi.setSleep(false);                             // enerjiyə qənaət rejimi cavabları gecikdirirdi
  remember();
  {
    Lock l;
    wifiOn = true;
    strlcpy(curSsid, target.ssid, sizeof(curSsid));
    strlcpy(curIp, WiFi.localIP().toString().c_str(), sizeof(curIp));
    curRssi = WiFi.RSSI();
    if (tryNew) wifiResult = "ok";
  }
  tryNew = false;
  MDNS.end();                                       // ad hər qoşulmada yenidən elan olunur
  if (MDNS.begin(HOST_NAME)) MDNS.addService("http", "tcp", 80);
  Serial.printf("WiFi: %s  IP: %s  http://%s.local\n", curSsid, curIp, HOST_NAME);
}

void scanTick() {
  if (scanning) {
    int n = WiFi.scanComplete();
    if (n == WIFI_SCAN_RUNNING) return;
    Lock l;
    seenN = 0;
    for (int i = 0; i < n && seenN < SEEN; i++) {     // ən güclüdən başlayır; eyni ad bir dəfə
      String name = WiFi.SSID(i);
      bool had = name.length() == 0;
      for (int k = 0; k < seenN; k++) had = had || name == seen[k].ssid;
      if (had) continue;
      strlcpy(seen[seenN].ssid, name.c_str(), sizeof(seen[0].ssid));
      seen[seenN].rssi = WiFi.RSSI(i);
      seen[seenN++].lock = WiFi.encryptionType(i) != WIFI_AUTH_OPEN;
    }
    WiFi.scanDelete();
    scanning = wantScan = false;
  } else if (wantScan && wst != W_TRY) {              // qoşularkən axtarış cəhdi pozar
    WiFi.scanDelete();
    bool ok = WiFi.scanNetworks(true) != WIFI_SCAN_FAILED;
    Lock l;
    scanning = ok;
    wantScan = ok;
  }
}

void wifiTick() {
  unsigned long now = millis();
  bool on = WiFi.status() == WL_CONNECTED;
  if (apOn) dns.processNextRequest();
  scanTick();
  if (scanning) return;

  bool fresh = false;
  { Lock l; if (candReady) { target = cand; memset(&cand, 0, sizeof(cand)); candReady = false; wifiOn = false; fresh = true; } }
  if (fresh) {
    if (wst == W_ON) lostAt = now;
    delay(300);                                       // cavab telefona çatsın
    tryNew = true;
    beginTry();
    return;
  }

  if (wst == W_TRY) {
    if (on && WiFi.localIP() != IPAddress(0, 0, 0, 0)) { wifiConnected(); return; }
    if (now - wT0 < (tryNew ? TRY_NEW_MS : TRY_MS)) return;
    Serial.printf("Alinmadi: %s\n", target.ssid);
    if (tryNew) { { Lock l; wifiResult = "failed"; } if (trySaved(0)) return; }
    else if (trySaved(tryIdx + 1)) return;
    WiFi.disconnect();
    tryNew = false;
    wst = W_REST; wT0 = now;
  } else if (wst == W_ON) {
    if (!on) {
      { Lock l; wifiOn = false; wifiDrops++; }
      Serial.println("WiFi itdi");
      lostAt = now;
      if (!trySaved(0)) { wst = W_REST; wT0 = now; }
    } else if (apOn && now - onAt > AP_CLOSE_MS) closeAp();
  } else {
    bool booting = !everOn && netN && now < AP_BOOT_MS;
    if (!apOn && !booting && (netN == 0 || !everOn || now - lostAt > AP_AFTER_MS)) { openAp(); wT0 = now; }
    unsigned long rest = booting ? REST_BOOT_MS : !apOn ? REST_MS : WiFi.softAPgetStationNum() > 0 ? AP_BUSY_MS : REST_AP_MS;
    if (netN && now - wT0 > rest) trySaved(0);
  }
}

// ---------------- Setup / Loop ----------------
void setup() {
  Serial.begin(115200);
  delay(300);
  mtx = xSemaphoreCreateMutex();

  exitIr.init();
  stackIr.init();

  PWM_ATTACH(LED_R, 0);
  PWM_ATTACH(LED_G, 1);
  PWM_ATTACH(LED_B, 2);
  setLed(0, 0, 0);

  ESP32PWM::allocateTimer(3);
  myServo.setPeriodHertz(50);
  myServo.attach(SERVO_PIN, 500, 2400);
  servoWrite(SERVO_REST);

  snprintf(apName, sizeof(apName), "KartVerici-%04X", (unsigned)((ESP.getEfuseMac() >> 32) & 0xFFFF));
  loadNets();
  prefs.begin("stat", false);
  boots = prefs.getUInt("boots", 0) + 1;
  prefs.putUInt("boots", boots);
  prefs.end();
  WiFi.onEvent([](arduino_event_id_t, arduino_event_info_t info) { if (wifiOn) wifiWhy = info.wifi_sta_disconnected.reason; },
               ARDUINO_EVENT_WIFI_STA_DISCONNECTED);     // status-da: WiFi axırıncı dəfə niyə itib (ESP-IDF wifi_err_reason_t)
  WiFi.persistent(false);                             // şəbəkələri özümüz saxlayırıq
  WiFi.setHostname(HOST_NAME);                        // WiFi.mode-dan əvvəl olmalıdır
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);
  if (USE_STATIC_IP && !WiFi.config(STATIC_IP, GATEWAY, SUBNET, DNS_SERVER)) Serial.println("Statik IP ayarlanmadi, DHCP istifade olunur.");
  trySaved(0);

  startServer();
  enableLoopWDT();                                    // loop() 5 saniyə dayansa, özü yenidən başlayır
}

void loop() {
  {
    Lock l;
    exitIr.update();
    stackIr.update();
    dispenseTick();
    exitTick();
    ledTick();
  }
  wifiTick();
  delay(2);                                           // o biri task-lara vaxt

  static unsigned long last = 0;
  if (millis() - last > 1000) {
    last = millis();
    if (!server) startServer();
    int q = wst == W_ON ? WiFi.RSSI() : 0;
    { Lock l; curRssi = q; }
    Serial.printf("Kartlar: %s | Cixis: %s | Vezyyet: %s | Son netice: %s | IP: %s | RAM: %u (min %u)\n",
                  stackIr.stable ? "var" : "BITIB",
                  exitState(),
                  state == ST_IDLE ? "idle" : "dispensing",
                  lastResult,
                  wifiOn ? curIp : "-",
                  (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap());
  }
}
