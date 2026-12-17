#include <WiFi.h>
#include <WebServer.h>
#include <DHT.h>

// ---------- 引脚（按你的接线） ----------
#define DHTPIN      4     // 温湿度 DATA
#define DHTTYPE     DHT11 // DHT22 请改成 DHT22
#define FLAME_PIN   6     // 火焰 DO
#define LDR_PIN     5     // 光敏 DO
#define SMOKE_AO_PIN 8    // 烟雾 AO → GPIO8（ADC1_CH7，WiFi 可用）
#define VIB_PIN     15    // 震动传感器 DO → GPIO15
#define BUZZER_PIN  7     // 蜂鸣器

// ---------- DO 有效电平 ----------
#define FLAME_ACTIVE_LOW  true
#define LDR_ACTIVE_LOW    true
// SW-420 检测到震动时 DO 输出 LOW 为 true
// 若你的震动模块相反（震动时输出 HIGH），改成 false
#define VIB_ACTIVE_LOW    true

// ---------- 蜂鸣器触发电平 ----------
// 多数 3 针模块：IN 给 LOW 才响 为 true
// 若你的模块是高电平触发，改成 false
#define BUZZER_ACTIVE_LOW true

// ---------- 烟雾阈值 ----------
// ADC 原始值 0~4095，按串口监视器里的洁净空气读数来调
#define SMOKE_THRESHOLD 1500

DHT dht(DHTPIN, DHTTYPE);
WebServer server(80);

const char* ssid = "vivo";
const char* pass = "123456ss";

float temp = 0, hum = 0;
bool flame = false, lightOn = false, vib = false, alarm_flag = false;
int smokeRaw = 0, smokePct = 0;
bool smoke = false;

bool isActive(int pin, bool activeLow) {
  int v = digitalRead(pin);
  return activeLow ? (v == LOW) : (v == HIGH);
}

// ---------- 内嵌网页 ----------
const char* PAGE = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>智能安防监测</title><style>
body{font-family:system-ui;margin:22px;background:#f5f7fa;color:#222}
h1{font-size:20px}.cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(120px,1fr));gap:10px;margin:16px 0}
.card{background:#fff;border-radius:10px;padding:12px 6px;text-align:center;box-shadow:0 1px 4px #0001}
.card span{font-size:11px;color:#888}.card b{font-size:22px;display:block;margin-top:6px}
.blue{color:#3b82f6}.cyan{color:#06b6d4}.amber{color:#a855f7}
.ok{color:#16a34a}.bad{color:#dc2626}
.badge{padding:3px 10px;border-radius:20px;font-size:12px}
.g{background:#dcfce7;color:#16a34a}.r{background:#fee2e2;color:#dc2626}
canvas{background:#fff;border-radius:10px;width:100%;max-width:700px}
</style></head><body>
<h1>智能安防 · 环境监测 <span id="dot" class="badge g">● 在线</span></h1>
<div class="cards">
  <div class="card"><span>环境温度</span><b class="blue" id="t">--</b></div>
  <div class="card"><span>湿度</span><b class="cyan" id="h">--</b></div>
  <div class="card"><span>光照强度</span><b class="amber" id="l">--</b></div>
  <div class="card"><span>火源状态</span><b id="f">--</b></div>
  <div class="card"><span>烟雾浓度值</span><b id="s">--</b></div>
</div>
<canvas id="chart" width="700" height="220"></canvas>
<p>工作状态：<b id="w">--</b> ｜ 震动状态：<b id="vib">--</b> ｜ 蜂鸣器：<b id="bz">--</b></p>
<script>
const c=document.getElementById('chart'),x=c.getContext('2d');
let ht=[],hh=[];
function draw(){x.clearRect(0,0,700,220);x.strokeStyle='#eee';
  for(let i=0;i<5;i++){x.beginPath();x.moveTo(0,44*i);x.lineTo(700,44*i);x.stroke()}
  function line(a,col){if(a.length<2)return;x.beginPath();x.strokeStyle=col;x.lineWidth=2;
  a.forEach((v,i)=>{let px=i*(700/59),py=200-(v%50)*3.4;i?x.lineTo(px,py):x.moveTo(px,py)});x.stroke()}
  line(ht,'#3b82f6');line(hh,'#06b6d4')}
setInterval(()=>{fetch('/data').then(r=>r.json()).then(d=>{
  t.innerText=d.t+'℃';h.innerText=d.h+'%';l.innerText=d.light;
  f.innerText=d.fire;f.className=d.fireOk?'ok':'bad';
  s.innerText=d.smoke;s.className=d.smokeOk?'ok':'bad';
  w.innerText=d.work;w.className=d.alarm?'bad':'ok';
  vib.innerText=d.vib?'震动中':'静止';vib.className=d.vib?'bad':'ok';
  bz.innerText=d.buzzer?'鸣响':'关闭';bz.className=d.buzzer?'bad':'ok';
  dot.className='badge '+(d.alarm?'r':'g');
  ht.push(d.t);hh.push(d.h);if(ht.length>60){ht.shift();hh.shift()}draw();
})},2000);
</script></body></html>
)rawliteral";

void setup() {
  Serial.begin(115200);
  dht.begin();
  pinMode(FLAME_PIN,  INPUT);
  pinMode(LDR_PIN,    INPUT);
  pinMode(SMOKE_AO_PIN, INPUT);
  pinMode(VIB_PIN,    INPUT_PULLUP);   // 模块 DO 输出，内部上拉兜底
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
    j += R"("vib":)"     + String(vib) + ",";
    j += R"("alarm":)"   + String(alarm_flag) + ",";
    j += R"("buzzer":)" + String(vib);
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
    vib   = isActive(VIB_PIN, VIB_ACTIVE_LOW);   // 震动检测
    flame = isActive(FLAME_PIN, FLAME_ACTIVE_LOW);
    lightOn = !isActive(LDR_PIN, LDR_ACTIVE_LOW);

    // 烟雾 AO：多次采样取平均，读数更稳定
    long sum = 0;
    for (int i = 0; i < 8; i++) { sum += analogRead(SMOKE_AO_PIN); delay(2); }
    smokeRaw = sum / 8;
    smokePct = smokeRaw * 100 / 4095;
    if (smokePct > 100) smokePct = 100;
    smoke = (smokeRaw >= SMOKE_THRESHOLD);

    alarm_flag = vib || flame || smoke;   // 震动/火焰/烟雾都算异常

    // 震动时蜂鸣器报警，按触发电平输出
    bool ring = vib;
    digitalWrite(BUZZER_PIN,
      BUZZER_ACTIVE_LOW ? (ring ? LOW : HIGH) : (ring ? HIGH : LOW));
  }

  if (millis() - tDht >= 2000) {
    tDht = millis();
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t) && !isnan(h)) { temp = t; hum = h; }
    Serial.printf("温湿度 %.1fC/%.0f%% 火焰%d 光%d 烟雾%d(%d%%) 震动%d 报警%d\n",
                  temp, hum, flame, lightOn, smokeRaw, smokePct, vib, alarm_flag);
  }
}
