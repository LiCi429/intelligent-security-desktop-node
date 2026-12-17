#include <WiFi.h>
#include <WebServer.h>
#include <DHT.h>

// ----------引脚定义----------
#define DHTPIN      4
#define DHTTYPE     DHT11
#define FLAME_PIN   6
#define LDR_PIN     5
#define SMOKE_PIN   8   // 原来1，换成8，避免干扰串口下载
#define BUZZER_PIN  7
#define SW_PIN      15

#define ACTIVE_LOW  true   // 传感器低电平=检测到；开关按下拉低

DHT dht(DHTPIN, DHTTYPE);
WebServer server(80);

const char* ssid = "vivo";
const char* pass = "123456ss";

float temp = 0, hum = 0;
bool flame = false, lightOn = false, smoke = false, sw = false;
bool buzzerOn = false;   // 蜂鸣器状态：开关按下 或 火源/烟雾报警

bool isActive(int pin) {
  int v = digitalRead(pin);
  return ACTIVE_LOW ? (v == LOW) : (v == HIGH);
}

const char* PAGE = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>智能安防监测</title>
<style>
body{font-family:system-ui;margin:22px;background:#f5f7fa;color:#222}
h1{font-size:20px}
.card-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(120px,1fr));gap:10px;margin:16px 0}
.card{background:#fff;border-radius:10px;padding:12px;text-align:center;box-shadow:0 1px 4px #00000015}
.card small{color:#666}
.card b{font-size:22px}
.ok{color:#23a040}
.bad{color:#d63031}
.badge{padding:2px 8px;border-radius:99px;font-size:12px}
.g{background:#d4f8dd;color:#23a040}
.r{background:#ffe9e9;color:#d63031}
canvas{width:100%;max-width:700px;border-radius:10px;background:#fff;margin:10px 0}
p{margin:10px 0}
</style>
</head>
<body>
<h1>智能安防 · 环境监测 <span id="dot" class="badge g">● 在线</span></h1>
<div class="card-grid">
  <div class="card"><small>温度</small><br><b id="t">--</b></div>
  <div class="card"><small>湿度</small><br><b id="h">--</b></div>
  <div class="card"><small>光照</small><br><b id="l">--</b></div>
  <div class="card"><small>火源</small><br><b id="f">--</b></div>
  <div class="card"><small>烟雾</small><br><b id="s">--</b></div>
</div>
<canvas id="chart" width="700" height="220"></canvas>
<p>工作状态：<b id="w">--</b> ｜ 开关状态：<b id="sw">--</b> ｜ 蜂鸣器：<b id="bz">--</b></p>
<script>
const c = document.getElementById('chart');
const x = c.getContext('2d');
let ht = [], hh = [];
function draw(){
  x.clearRect(0,0,700,220);
  x.strokeStyle="#eee";
  for(let i=0;i<5;i++){
    x.beginPath();x.moveTo(0,i*44);x.lineTo(700,i*44);x.stroke();
  }
  function line(a,col){
    if(a.length<2) return;
    x.beginPath();x.strokeStyle=col;
    a.forEach((v,i)=>{
      let px = i*(700/59);
      let py = 200 - (v%50)*3.8;
      i===0 ? x.moveTo(px,py) : x.lineTo(px,py);
    });
    x.stroke();
  }
  line(ht,'#3b82f6');
  line(hh,'#06b6d4');
}
setInterval(async ()=>{
  const res = await fetch('/data');
  const d = await res.json();
  document.getElementById('t').innerText = d.t + '℃';
  document.getElementById('h').innerText = d.h + '%';
  document.getElementById('l').innerText = d.light;
  document.getElementById('f').innerText = d.fire;
  document.getElementById('f').className = d.fireOk ? 'ok' : 'bad';
  document.getElementById('s').innerText = d.smokeTxt;
  document.getElementById('s').className = d.smokeOk ? 'ok' : 'bad';
  document.getElementById('w').innerText = d.work;
  document.getElementById('w').className = d.alarm ? 'bad' : 'ok';
  document.getElementById('sw').innerText = d.sw ? "按下" : "松开";
  document.getElementById('bz').innerText = d.buzzer ? "鸣响" : "关闭";
  document.getElementById('bz').className = d.buzzer ? 'bad' : 'ok';
  document.getElementById('dot').className = 'badge ' + (d.alarm ? 'r' : 'g');
  ht.push(d.t); hh.push(d.h);
  if(ht.length>60){ht.shift();hh.shift();}
  draw();
}, 2000);
</script>
</body>
</html>
)rawliteral";

void handleRoot() {
  server.send(200, "text/html", PAGE);
}

void handleData() {
  bool alarm = flame || smoke;
  String workText = alarm ? "发现异常" : "正常监测";
  String fireText = flame ? "检测到火源" : "安全";
  String smokeText = smoke ? "检测到烟雾" : "正常";
  String lightText = lightOn ? "昏暗" : "明亮";

  String json = "{"
    "\"t\":" + String(temp,1) + ","
    "\"h\":" + String(hum,0) + ","
    "\"light\":\"" + lightText + "\","
    "\"fire\":\"" + fireText + "\","
    "\"fireOk\":" + String(!flame) + ","
    "\"smokeTxt\":\"" + smokeText + "\","
    "\"smokeOk\":" + String(!smoke) + ","
    "\"work\":\"" + workText + "\","
    "\"alarm\":" + String(alarm) + ","
    "\"sw\":" + String(sw) + ","
    "\"buzzer\":" + String(buzzerOn) +
  "}";
  server.send(200, "application/json", json);
}

void setup() {
  Serial.begin(115200);
  dht.begin();

  pinMode(FLAME_PIN, INPUT);
  pinMode(LDR_PIN, INPUT);
  pinMode(SMOKE_PIN, INPUT);
  pinMode(SW_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // ---- WiFi：带超时 + AP 兜底，避免无限等待看不到 IP ----
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, pass);
  Serial.print("Connecting WiFi");
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(500);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi connected, IP: " + WiFi.localIP().toString());
  } else {
    Serial.println("\nWiFi 连接失败，请检查热点是否开启、密码是否正确");
    WiFi.softAP("ESP32-S3-AP", "12345678");   // 兜底 AP
    Serial.println("已开启 AP：连接 ESP32-S3-AP 后访问 192.168.4.1");
    Serial.println("AP IP: " + WiFi.softAPIP().toString());
  }

  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.begin();
}

void loop() {
  server.handleClient();

  static unsigned long tFast = 0, tDht = 0;
  if (millis() - tFast >= 200) {
    tFast = millis();
    sw = isActive(SW_PIN);
    flame = isActive(FLAME_PIN);
    smoke = isActive(SMOKE_PIN);
    lightOn = isActive(LDR_PIN);

    // 蜂鸣器：开关按下 或 检测到火源/烟雾 时鸣响
    buzzerOn = sw || flame || smoke;
    digitalWrite(BUZZER_PIN, buzzerOn ? HIGH : LOW);
  }

  if (millis() - tDht >= 2000) {
    tDht = millis();
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t) && !isnan(h)) {
      temp = t;
      hum = h;
    }
    Serial.printf("T:%.1f H:%.0f | flame:%d smoke:%d sw:%d buzzer:%d\n",
      temp, hum, flame, smoke, sw, buzzerOn);
  }
}
