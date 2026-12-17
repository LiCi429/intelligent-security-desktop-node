#include <WiFi.h>
#include <WebServer.h>
#include <DHT.h>

// ---------- 引脚（按你的接线） ----------
#define DHTPIN      4     // 温湿度 DATA
#define DHTTYPE     DHT11 // DHT22 请改成 DHT22
#define FLAME_PIN   6     // 火焰 DO
#define LDR_PIN     5     // 光敏 DO
#define SMOKE_AO_PIN 8    // 烟雾 AO → GPIO8（ADC1_CH7，WiFi 可用）
#define BUZZER_PIN  7     // 蜂鸣器
#define SW_PIN      15    // 触发开关，另一端接 GND

// ---------- DO 有效电平 ----------
#define FLAME_ACTIVE_LOW  true
#define LDR_ACTIVE_LOW    true

// ---------- 蜂鸣器触发电平 ----------
// 多数 3 针模块：IN 给 LOW 才响 为 true
// 若你的模块是高电平触发，改成 false
#define BUZZER_ACTIVE_LOW true

// ---------- 烟雾阈值 ----------
// ADC 原始值范围 0~4095，越大表示烟雾越浓
// 先打开串口监视器看洁净空气时的读数，再把阈值设成比它大一些的值
#define SMOKE_THRESHOLD 1500

DHT dht(DHTPIN, DHTTYPE);
WebServer server(80);

const char* ssid = "vivo";
const char* pass = "123456ss";

float temp = 0, hum = 0;
bool flame = false, lightOn = false, sw = false, alarm_flag = false;
int smokeRaw = 0, smokePct = 0;
bool smoke = false;

bool isActive(int pin, bool activeLow) {
  int v = digitalRead(pin);
  return activeLow ? (v == LOW) : (v == HIGH);
}

// ---------- 内嵌网页 ----------
const char* PAGE = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<meta name="theme-color" content="#071522">
<title>ESP32-S3 智能安防监控中心</title>

<style>
:root {
  --bg: #071522;
  --panel: #0d2030;
  --panel2: #112b3e;
  --border: #244257;
  --text: #e5f4fc;
  --muted: #82a2b5;
  --cyan: #36d9e5;
  --green: #38e0a5;
  --red: #ff4965;
  --yellow: #ffc65c;
}

* {
  box-sizing: border-box;
}

body {
  margin: 0;
  min-height: 100vh;
  color: var(--text);
  background:
    radial-gradient(circle at 15% 0%, #12374b 0, transparent 35%),
    radial-gradient(circle at 95% 20%, #102c40 0, transparent 30%),
    var(--bg);
  font-family: "Microsoft YaHei", "Segoe UI", sans-serif;
}

.container {
  width: min(1450px, 94%);
  margin: auto;
  padding: 25px 0 45px;
}

/* 顶部 */

.header {
  display: flex;
  justify-content: space-between;
  align-items: center;
  flex-wrap: wrap;
  gap: 20px;
  padding: 22px 25px;
  border: 1px solid var(--border);
  border-radius: 18px;
  background: rgba(13, 32, 48, .88);
  box-shadow: 0 12px 40px rgba(0,0,0,.2);
}

.logo-area {
  display: flex;
  align-items: center;
  gap: 15px;
}

.logo {
  width: 52px;
  height: 52px;
  display: grid;
  place-items: center;
  border-radius: 15px;
  color: var(--cyan);
  font-size: 25px;
  font-weight: 900;
  background: rgba(54,217,229,.12);
  border: 1px solid rgba(54,217,229,.35);
}

.header h1 {
  margin: 0;
  font-size: 21px;
  letter-spacing: 1px;
}

.subtitle {
  margin-top: 7px;
  color: var(--muted);
  font-size: 11px;
  letter-spacing: 2px;
}

.header-right {
  display: flex;
  align-items: center;
  gap: 20px;
  flex-wrap: wrap;
}

.clock {
  color: #c4e5f2;
  font-size: 15px;
  font-weight: 600;
  font-variant-numeric: tabular-nums;
}

.online {
  display: flex;
  align-items: center;
  gap: 9px;
  padding: 10px 15px;
  color: var(--green);
  border: 1px solid rgba(56,224,165,.3);
  background: rgba(56,224,165,.08);
  border-radius: 30px;
  font-size: 12px;
}

.online-dot {
  width: 9px;
  height: 9px;
  border-radius: 50%;
  background: var(--green);
  box-shadow: 0 0 12px var(--green);
}

.online.offline {
  color: var(--red);
  border-color: rgba(255,73,101,.4);
  background: rgba(255,73,101,.08);
}

.online.offline .online-dot {
  background: var(--red);
  box-shadow: 0 0 12px var(--red);
}

/* 区域标题 */

.section-title {
  display: flex;
  align-items: center;
  gap: 12px;
  margin: 28px 0 15px;
  font-size: 16px;
  font-weight: 700;
}

.section-title::before {
  content: "";
  width: 4px;
  height: 20px;
  background: var(--cyan);
  border-radius: 5px;
  box-shadow: 0 0 12px var(--cyan);
}

.section-desc {
  margin-left: auto;
  color: var(--muted);
  font-size: 11px;
  font-weight: 400;
}

/* 环境数据 */

.environment-grid {
  display: grid;
  grid-template-columns: repeat(4, 1fr);
  gap: 15px;
}

.data-card {
  position: relative;
  overflow: hidden;
  padding: 21px;
  min-height: 155px;
  border: 1px solid var(--border);
  border-radius: 16px;
  background: linear-gradient(145deg, #10283a, #0b1c2a);
  transition: .25s;
}

.data-card:hover {
  transform: translateY(-3px);
  border-color: var(--cyan);
}

.card-top {
  display: flex;
  justify-content: space-between;
  align-items: center;
}

.card-name {
  color: var(--muted);
  font-size: 13px;
}

.card-symbol {
  display: grid;
  place-items: center;
  width: 35px;
  height: 35px;
  color: var(--cyan);
  background: rgba(54,217,229,.1);
  border-radius: 10px;
  font-weight: 800;
}

.card-value {
  margin-top: 19px;
  font-size: 31px;
  font-weight: 750;
  letter-spacing: -.5px;
  font-variant-numeric: tabular-nums;
}

.card-unit {
  margin-left: 5px;
  color: var(--muted);
  font-size: 13px;
  font-weight: 400;
}

.card-foot {
  margin-top: 8px;
  color: var(--muted);
  font-size: 11px;
}

.card-bar {
  height: 4px;
  margin-top: 15px;
  border-radius: 5px;
  background: #203b4d;
  overflow: hidden;
}

.card-bar-inner {
  width: 0;
  height: 100%;
  background: var(--cyan);
  border-radius: 5px;
  transition: width .3s;
}

/* 报警中心 */

.alarm-panel {
  position: relative;
  overflow: hidden;
  padding: 25px;
  border: 1px solid var(--border);
  border-radius: 18px;
  background: linear-gradient(135deg, #10293b, #0a1a28);
  transition: border-color .2s, background .2s;
}

.alarm-panel.active {
  border-color: var(--red);
  background:
    radial-gradient(circle at 90% 10%, rgba(255,73,101,.16), transparent 40%),
    #171e2d;
  animation: panelPulse 1.2s infinite alternate;
}

@keyframes panelPulse {
  from { box-shadow: 0 0 0 rgba(255,73,101,0); }
  to { box-shadow: 0 0 25px rgba(255,73,101,.16); }
}

.alarm-heading {
  display: flex;
  justify-content: space-between;
  align-items: center;
  flex-wrap: wrap;
  gap: 20px;
  margin-bottom: 22px;
}

.eyebrow {
  color: var(--cyan);
  font-size: 10px;
  letter-spacing: 3px;
}

.alarm-heading h2 {
  margin: 8px 0 5px;
  font-size: 23px;
}

.alarm-heading p {
  margin: 0;
  color: var(--muted);
  font-size: 11px;
  letter-spacing: 1px;
}

.alarm-indicator {
  display: flex;
  align-items: center;
  gap: 11px;
  padding: 13px 19px;
  color: var(--green);
  border: 1px solid rgba(56,224,165,.35);
  background: rgba(56,224,165,.08);
  border-radius: 12px;
  font-size: 14px;
  font-weight: 700;
}

.indicator-dot {
  width: 11px;
  height: 11px;
  border-radius: 50%;
  background: var(--green);
  box-shadow: 0 0 12px var(--green);
}

.alarm-indicator.active {
  color: var(--red);
  border-color: var(--red);
  background: rgba(255,73,101,.12);
  animation: alarmFlash .8s infinite alternate;
}

.alarm-indicator.active .indicator-dot {
  background: var(--red);
  box-shadow: 0 0 16px var(--red);
}

@keyframes alarmFlash {
  from { opacity: .75; }
  to { opacity: 1; }
}

/* 三大触发源 */

.trigger-grid {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  gap: 15px;
}

.trigger-item {
  display: flex;
  align-items: center;
  gap: 15px;
  padding: 19px;
  min-height: 90px;
  border: 1px solid #29475a;
  border-radius: 14px;
  background: #122a3c;
  transition: .2s;
}

.trigger-icon {
  display: grid;
  place-items: center;
  flex-shrink: 0;
  width: 45px;
  height: 45px;
  border-radius: 13px;
  color: var(--cyan);
  background: rgba(54,217,229,.12);
  font-size: 17px;
  font-weight: 900;
}

.trigger-info strong {
  display: block;
  font-size: 14px;
}

.trigger-info span {
  display: block;
  margin-top: 8px;
  color: var(--muted);
  font-size: 12px;
}

.trigger-item.active {
  border-color: var(--red);
  background: rgba(255,73,101,.12);
  box-shadow: 0 0 18px rgba(255,73,101,.1);
}

.trigger-item.active .trigger-icon {
  color: white;
  background: var(--red);
  box-shadow: 0 0 15px rgba(255,73,101,.3);
}

/* 报警信息底部 */

.alarm-footer {
  display: grid;
  grid-template-columns: 1fr 1fr 1fr;
  gap: 15px;
  margin-top: 20px;
  padding-top: 19px;
  border-top: 1px solid #29475a;
}

.footer-item {
  min-width: 0;
}

.footer-label {
  display: block;
  margin-bottom: 8px;
  color: var(--muted);
  font-size: 11px;
}

.footer-value {
  color: #e5f4fc;
  font-size: 14px;
  font-weight: 700;
  overflow-wrap: anywhere;
}

/* 设备状态 */

.device-grid {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  gap: 15px;
}

.device-card {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  padding: 19px;
  border: 1px solid var(--border);
  border-radius: 14px;
  background: var(--panel);
}

.device-name {
  font-size: 13px;
  font-weight: 600;
}

.device-desc {
  margin-top: 6px;
  color: var(--muted);
  font-size: 11px;
}

.state-pill {
  flex-shrink: 0;
  padding: 7px 11px;
  border-radius: 20px;
  color: var(--green);
  background: rgba(56,224,165,.1);
  border: 1px solid rgba(56,224,165,.25);
  font-size: 11px;
}

.state-pill.danger {
  color: var(--red);
  background: rgba(255,73,101,.1);
  border-color: rgba(255,73,101,.35);
}

/* 曲线 */

.chart-panel {
  padding: 20px;
  border: 1px solid var(--border);
  border-radius: 16px;
  background: var(--panel);
}

.chart-legend {
  display: flex;
  flex-wrap: wrap;
  gap: 20px;
  margin-bottom: 12px;
  color: var(--muted);
  font-size: 12px;
}

.legend-dot {
  display: inline-block;
  width: 9px;
  height: 9px;
  margin-right: 7px;
  border-radius: 50%;
  background: var(--cyan);
}

.legend-dot.humidity {
  background: #a78bfa;
}

canvas {
  width: 100%;
  height: 220px;
  display: block;
}

/* 页脚 */

.footer {
  margin-top: 28px;
  padding: 20px;
  text-align: center;
  color: #65879a;
  border-top: 1px solid #1c3547;
  font-size: 11px;
  letter-spacing: 1px;
}
.footer span {
  color: var(--cyan);
}

/* 响应式 */

@media(max-width: 950px) {
  .environment-grid {
    grid-template-columns: repeat(2, 1fr);
  }
}

@media(max-width: 650px) {
  .container {
    width: 94%;
    padding-top: 12px;
  }

  .header {
    padding: 17px;
  }

  .header h1 {
    font-size: 16px;
  }

  .header-right {
    width: 100%;
    justify-content: space-between;
  }

  .environment-grid {
    grid-template-columns: repeat(2, 1fr);
    gap: 9px;
  }

  .data-card {
    padding: 14px;
    min-height: 140px;
  }

  .card-value {
    font-size: 25px;
  }

  .trigger-grid,
  .device-grid {
    grid-template-columns: 1fr;
  }

  .alarm-panel {
    padding: 17px;
  }

  .alarm-heading h2 {
    font-size: 19px;
  }

  .alarm-footer {
    grid-template-columns: 1fr 1fr;
  }

  canvas {
    height: 180px;
  }
}
</style>
</head>

<body>

<div class="container">

  <!-- 顶部系统信息 -->

  <header class="header">
    <div class="logo-area">
      <div class="logo">S3</div>
      <div>
        <h1>智能安防环境监控系统</h1>
        <div class="subtitle">ESP32-S3 · INTELLIGENT SECURITY PLATFORM</div>
      </div>
    </div>

    <div class="header-right">
      <div class="clock" id="clock">--:--:--</div>
      <div class="online offline" id="connectionStatus">
        <span class="online-dot"></span>
        <span id="connectionText">正在连接</span>
      </div>
    </div>
  </header>

  <!-- 环境数据 -->

  <div class="section-title">
    环境实时数据
    <span class="section-desc">ENVIRONMENT MONITORING</span>
  </div>

  <section class="environment-grid">

    <div class="data-card">
      <div class="card-top">
        <span class="card-name">环境温度</span>
        <span class="card-symbol">T</span>
      </div>
      <div class="card-value">
        <span id="temperature">--</span>
        <span class="card-unit">°C</span>
      </div>
      <div class="card-foot">Temperature</div>
      <div class="card-bar">
        <div class="card-bar-inner" id="temperatureBar"></div>
      </div>
    </div>

    <div class="data-card">
      <div class="card-top">
        <span class="card-name">环境湿度</span>
        <span class="card-symbol">H</span>
      </div>
      <div class="card-value">
        <span id="humidity">--</span>
        <span class="card-unit">%</span>
      </div>
      <div class="card-foot">Humidity</div>
      <div class="card-bar">
        <div class="card-bar-inner" id="humidityBar"></div>
      </div>
    </div>

    <div class="data-card">
      <div class="card-top">
        <span class="card-name">光照状态</span>
        <span class="card-symbol">L</span>
      </div>
      <div class="card-value" id="light">--</div>
      <div class="card-foot">Light Sensor</div>
    </div>

    <div class="data-card">
      <div class="card-top">
        <span class="card-name">烟雾传感器</span>
        <span class="card-symbol">S</span>
      </div>
      <div class="card-value" id="smokeValue">--</div>
      <div class="card-foot">ADC Raw / Relative Level</div>
      <div class="card-bar">
        <div class="card-bar-inner" id="smokeBar"></div>
      </div>
    </div>

  </section>

  <!-- 实时报警中心 -->

  <div class="section-title">
    实时安防报警中心
    <span class="section-desc">REAL-TIME SECURITY CENTER</span>
  </div>

  <section class="alarm-panel" id="alarmPanel">

    <div class="alarm-heading">
      <div>
        <div class="eyebrow">SECURITY CONTROL CENTER</div>
        <h2>系统安全状态</h2>
        <p>ALL SENSOR TRIGGERS ARE MONITORED IN REAL TIME</p >
      </div>

      <div class="alarm-indicator" id="alarmIndicator">
        <span class="indicator-dot"></span>
        <span id="alarmText">系统正常</span>
      </div>
    </div>

    <div class="trigger-grid">

      <div class="trigger-item" id="triggerManual">
        <div class="trigger-icon">M</div>
        <div class="trigger-info">
          <strong>人工紧急开关</strong>
          <span id="manualText">未触发</span>
        </div>
      </div>

      <div class="trigger-item" id="triggerFire">
        <div class="trigger-icon">F</div>
        <div class="trigger-info">
          <strong>火焰检测</strong>
          <span id="fireText">环境正常</span>
        </div>
      </div>

      <div class="trigger-item" id="triggerSmoke">
        <div class="trigger-icon">S</div>
        <div class="trigger-info">
          <strong>烟雾检测</strong>
          <span id="smokeText">环境正常</span>
        </div>
      </div>

    </div>

    <div class="alarm-footer">

      <div class="footer-item">
        <span class="footer-label">蜂鸣器状态</span>
        <strong class="footer-value" id="buzzerText">待机</strong>
      </div>

      <div class="footer-item">
        <span class="footer-label">当前报警源</span>
        <strong class="footer-value" id="triggerSummary">无报警</strong>
      </div>

      <div class="footer-item">
        <span class="footer-label">系统运行状态</span>
        <strong class="footer-value" id="workStatus">等待数据</strong>
      </div>

    </div>

  </section>

  <!-- 设备状态 -->

  <div class="section-title">
    设备运行状态
    <span class="section-desc">DEVICE STATUS</span>
  </div>

  <section class="device-grid">

    <div class="device-card">
      <div>
        <div class="device-name">火焰检测模块</div>
        <div class="device-desc">GPIO 6 · Flame Sensor</div>
      </div>
      <span class="state-pill" id="fireState">正常</span>
    </div>

    <div class="device-card">
      <div>
        <div class="device-name">烟雾检测模块</div>
        <div class="device-desc">GPIO 8 · Smoke Sensor AO</div>
      </div>
      <span class="state-pill" id="smokeState">正常</span>
    </div>

    <div class="device-card">
      <div>
        <div class="device-name">人工紧急开关</div>
        <div class="device-desc">GPIO 15 · Manual Switch</div>
      </div>
      <span class="state-pill" id="switchState">待机</span>
    </div>

  </section>

  <!-- 温湿度历史曲线 -->

  <div class="section-title">
    环境变化趋势
    <span class="section-desc">LIVE DATA HISTORY</span>
  </div>

  <section class="chart-panel">
    <div class="chart-legend">
      <span><i class="legend-dot"></i>温度 °C</span>
      <span><i class="legend-dot humidity"></i>湿度 %</span>
      <span id="sampleCount">等待采样...</span>
    </div>

    <canvas id="trendChart"></canvas>
  </section>

  <footer class="footer">
    ESP32-S3 SMART SECURITY SYSTEM
    <br><br>
    <span>INTELLIGENT · REAL-TIME · SAFETY</span>
  </footer>

</div>

<script>

/* ===========================
   全局变量
=========================== */

const $ = id => document.getElementById(id);

let fetching = false;
let online = false;

const MAX_POINTS = 60;
const temperatureHistory = [];
const humidityHistory = [];

/* ===========================
   时钟
=========================== */

function updateClock() {
  const now = new Date();

  $("clock").textContent =
    now.toLocaleTimeString("zh-CN", {
      hour12: false
    });
}

setInterval(updateClock, 1000);
updateClock();

/* ===========================
   页面状态
=========================== */

function setConnection(isOnline) {
  online = isOnline;

  const box = $("connectionStatus");

  box.classList.toggle("offline", !isOnline);

  $("connectionText").textContent =
    isOnline ? "设备在线" : "连接异常";
}

function setPill(id, active, activeText, normalText) {
  const el = $(id);

  el.textContent = active ? activeText : normalText;

  el.classList.toggle("danger", active);
}

/* ===========================
   报警中心
=========================== */

function updateAlarmCenter(d) {

  // 人工开关：sw=true 表示触发
  const manual = Boolean(d.sw);

  // fire=true 表示检测到火焰
  const fire = Boolean(d.fire);

  // smokeOk=false 表示烟雾超出阈值
  const smoke = d.smokeOk === false;

  // 三个触发源任意一个成立，系统进入报警状态
  const alarm = manual || fire || smoke;

  $("triggerManual").classList.toggle("active", manual);
  $("triggerFire").classList.toggle("active", fire);
  $("triggerSmoke").classList.toggle("active", smoke);

  $("manualText").textContent =
    manual ? "人工紧急触发" : "未触发";

  $("fireText").textContent =
    fire ? "检测到火焰" : "环境正常";

  $("smokeText").textContent =
    smoke ? "检测到烟雾异常" : "环境正常";

  $("alarmPanel").classList.toggle("active", alarm);

  $("alarmIndicator").classList.toggle("active", alarm);

  $("alarmText").textContent =
    alarm ? "危险警告 · 请立即检查" : "系统正常";

  // 蜂鸣器显示实际后端状态
  $("buzzerText").textContent =
    d.buzzer ? "正在鸣响" : "待机";

  // 显示具体报警源
  const sources = [];

  if (manual) sources.push("人工开关");
  if (fire) sources.push("火焰");
  if (smoke) sources.push("烟雾");

  $("triggerSummary").textContent =
    sources.length ? sources.join(" / ") : "无报警";

  // 设备状态
  setPill("fireState", fire, "火焰报警", "正常");
  setPill("smokeState", smoke, "烟雾报警", "正常");
  setPill("switchState", manual, "人工触发", "待机");

  $("workStatus").textContent =
    d.work ? "系统运行中" : "系统待机";
}

/* ===========================
   环境数据更新
=========================== */

function updateEnvironment(d) {

  const t = Number(d.t);
  const h = Number(d.h);

  $("temperature").textContent =
    Number.isFinite(t) ? t.toFixed(1) : "--";

  $("humidity").textContent =
    Number.isFinite(h) ? h.toFixed(1) : "--";

  // 光照状态沿用 ESP32 返回值
  $("light").textContent =
    d.light === undefined ? "--" : String(d.light);

  // 烟雾字段原格式：raw (pct%)
  $("smokeValue").textContent =
    d.smoke === undefined ? "--" : String(d.smoke);

  // 进度条
  $("temperatureBar").style.width =
    Number.isFinite(t) ? Math.max(0, Math.min(100, t * 2)) + "%" : "0%";

  $("humidityBar").style.width =
    Number.isFinite(h) ? Math.max(0, Math.min(100, h)) + "%" : "0%";

  // 提取烟雾原始ADC值和百分比
  let smokeRaw = 0;
  let smokePercent = 0;

  if (typeof d.smoke === "string") {
    const match = d.smoke.match(/^\s*(\d+)\s*\(\s*([\d.]+)\s*%\s*\)/);

    if (match) {
      smokeRaw = Number(match[1]);
      smokePercent = Number(match[2]);
    } else {
      smokeRaw = Number(d.smoke);
      smokePercent = smokeRaw * 100 / 4095;
    }
  } else {
    smokeRaw = Number(d.smoke);
    smokePercent = smokeRaw * 100 / 4095;
  }

  if (!Number.isFinite(smokePercent)) {
    smokePercent = 0;
  }

  $("smokeBar").style.width =
    Math.max(0, Math.min(100, smokePercent)) + "%";

  // 保存有效温湿度样本
  if (Number.isFinite(t) && Number.isFinite(h)) {

    temperatureHistory.push(t);
    humidityHistory.push(h);

    if (temperatureHistory.length > MAX_POINTS) {
      temperatureHistory.shift();
      humidityHistory.shift();
    }

    $("sampleCount").textContent =
      "历史采样：" + temperatureHistory.length + " / " + MAX_POINTS;

    drawChart();
  }
}

/* ===========================
   数据总更新
=========================== */

function updatePage(d) {

  updateEnvironment(d);
  updateAlarmCenter(d);

}

/* ===========================
   温湿度曲线
=========================== */

function drawChart() {

  const canvas = $("trendChart");
  const ctx = canvas.getContext("2d");

  const width = canvas.clientWidth;
  const height = canvas.clientHeight;

  if (!width || !height) return;

  const ratio = window.devicePixelRatio || 1;

  canvas.width = width * ratio;
  canvas.height = height * ratio;

  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);

  const w = width;
  const h = height;

  const left = 38;
  const right = 12;
  const top = 15;
  const bottom = 25;

  const chartW = w - left - right;
  const chartH = h - top - bottom;

  ctx.clearRect(0, 0, w, h);

  // 背景网格
  ctx.strokeStyle = "rgba(130,162,181,.15)";
  ctx.lineWidth = 1;

  for (let i = 0; i <= 4; i++) {

    const y = top + chartH * i / 4;

    ctx.beginPath();
    ctx.moveTo(left, y);
    ctx.lineTo(w - right, y);
    ctx.stroke();
  }

  // 左侧刻度
  ctx.fillStyle = "#82a2b5";
  ctx.font = "10px Arial";
  ctx.textAlign = "right";

  for (let i = 0; i <= 4; i++) {
    const y = top + chartH * i / 4 + 3;
    ctx.fillText(String(100 - i * 25), left - 7, y);
  }

  // 数据绘制函数
  function drawLine(data, maxValue, color) {

    if (data.length < 2) return;

    ctx.beginPath();

    data.forEach((value, index) => {

      const x = left + chartW * index / (MAX_POINTS - 1);

      const normalized =
        Math.max(0, Math.min(1, value / maxValue));

      const y = top + chartH * (1 - normalized);

      if (index === 0) {
        ctx.moveTo(x, y);
      } else {
        ctx.lineTo(x, y);
      }

    });

    ctx.strokeStyle = color;
    ctx.lineWidth = 2.5;
    ctx.lineJoin = "round";
    ctx.lineCap = "round";
    ctx.stroke();

    // 最后一个数据点
    const last = data[data.length - 1];

    const x = left + chartW * (data.length - 1) / (MAX_POINTS - 1);

    const y = top + chartH *
      (1 - Math.max(0, Math.min(1, last / maxValue)));

    ctx.beginPath();
    ctx.arc(x, y, 4, 0, Math.PI * 2);
    ctx.fillStyle = color;
    ctx.fill();
  }

  drawLine(temperatureHistory, 50, "#36d9e5");
  drawLine(humidityHistory, 100, "#a78bfa");

  // 横轴说明
  ctx.fillStyle = "#82a2b5";
  ctx.textAlign = "left";
  ctx.fillText("较早", left, h - 5);

  ctx.textAlign = "right";
  ctx.fillText("最新", w - right, h - 5);
}

/* ===========================
   获取 ESP32 数据
=========================== */

async function fetchData() {

  if (fetching) return;

  fetching = true;

  try {

    const response = await fetch("/data?t=" + Date.now(), {
      method: "GET",
      cache: "no-store"
    });

    if (!response.ok) {
      throw new Error("HTTP " + response.status);
    }

    const data = await response.json();

    updatePage(data);

    setConnection(true);

  } catch (error) {

    console.error("数据获取失败：", error);

    setConnection(false);

  } finally {

    fetching = false;

  }
}

/* ===========================
   初始化
=========================== */

window.addEventListener("resize", drawChart);

// 页面打开立即获取一次
fetchData();

// 每250ms刷新一次
setInterval(fetchData, 250);

</script>

</body>
</html>
)rawliteral";

void setup() {
  Serial.begin(115200);
  dht.begin();
  pinMode(FLAME_PIN,  INPUT);
  pinMode(LDR_PIN,    INPUT);
  pinMode(SMOKE_AO_PIN, INPUT);   // AO 为模拟输入，无需 pinMode 也行，写上更清楚
  pinMode(SW_PIN,     INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, BUZZER_ACTIVE_LOW ? HIGH : LOW);

  WiFi.begin(ssid, pass);
  Serial.print("连接 WiFi");
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.println();
  Serial.println("IP: " + WiFi.localIP().toString());

  server.on("/", [](){ server.send(200, "text/html", PAGE); });
  server.on("/data", [](){
    String j = "{";
    j += R"("t":)"       + String(temp, 1) + ",";
    j += R"("h":)"       + String(hum, 0)  + ",";
    j += R"("light":")"  + String(lightOn ? "明亮" : "昏暗") + R"(",)";
    j += R"("fire":")"   + String(flame ? "检测到火源" : "安全") + R"(",)";
    j += R"("fireOk":)"  + String(!flame) + ",";
    j += R"("smoke":")"  + String(smokeRaw) + " (" + String(smokePct) + "%)" + R"(",)";
    j += R"("smokeOk":)" + String(!smoke) + ",";
    j += R"("work":")"   + String(alarm_flag ? "报警中" : "正常监测") + R"(",)";
    j += R"("sw":)"      + String(sw) + ",";
    j += R"("alarm":)"   + String(alarm_flag) + ",";
    j += R"("buzzer":)" + String(sw);
    j += "}";
    server.send(200, "application/json", j);
  });
  server.begin();
}

void loop() {
  server.handleClient();

  static unsigned long tFast = 0, tDht = 0;
  if (millis() - tFast >= 200) {
    tFast = millis();
    sw    = (digitalRead(SW_PIN) == LOW);
    flame = isActive(FLAME_PIN, FLAME_ACTIVE_LOW);
    lightOn = !isActive(LDR_PIN, LDR_ACTIVE_LOW);

    // 烟雾 AO：多次采样取平均，读数更稳定
    long sum = 0;
    for (int i = 0; i < 8; i++) { sum += analogRead(SMOKE_AO_PIN); delay(2); }
    smokeRaw = sum / 8;
    smokePct = smokeRaw * 100 / 4095;
    if (smokePct > 100) smokePct = 100;
    smoke = (smokeRaw >= SMOKE_THRESHOLD);

    alarm_flag = sw || flame || smoke;   // 工作状态反映所有异常

    // 蜂鸣器只由开关控制，按触发电平输出
    bool ring = sw;
    digitalWrite(BUZZER_PIN,
      BUZZER_ACTIVE_LOW ? (ring ? LOW : HIGH) : (ring ? HIGH : LOW));
  }

  if (millis() - tDht >= 2000) {
    tDht = millis();
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t) && !isnan(h)) { temp = t; hum = h; }
    Serial.printf("温湿度 %.1fC/%.0f%% 火焰%d 光%d 烟雾%d(%d%%) 开关%d 报警%d\n",
                  temp, hum, flame, lightOn, smokeRaw, smokePct, sw, alarm_flag);
  }
}
