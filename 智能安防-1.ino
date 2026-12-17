#include <WiFi.h>
#include <WebServer.h>
#include <DHT.h>

// ---------- 引脚（按你的接线） ----------
#define DHTPIN      4     // 温湿度 DATA
#define DHTTYPE     DHT11 // DHT22 请改成 DHT22
#define FLAME_PIN   6     // 火焰 DO
#define LDR_PIN     5     // 光敏 DO
#define SMOKE_PIN   1     // 烟雾 DO（注意是 TX0）
#define BUZZER_PIN  7     // 蜂鸣器
#define SW_PIN      15    // 触发开关，另一端接 GND

// ---------- DO 有效电平 ----------
// 多数 LM393 模块：检测到目标时 DO 输出 LOW → true
// 如果你的模块相反（输出 HIGH），改成 false
#define ACTIVE_LOW  true

DHT dht(DHTPIN, DHTTYPE);
WebServer server(80);

const char* ssid = "vivo";
const char* pass = "123456ss";

float temp = 0, hum = 0;
bool flame = false, lightOn = false, smoke = false, sw = false, alarm_flag = false;

// 读取一个 DO 传感器是否为"触发"状态
bool isActive(int pin) {
  int v = digitalRead(pin);
  return ACTIVE_LOW ? (v == LOW) : (v == HIGH);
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
  <div class="card"><span>烟雾浓度</span><b id="s">--</b></div>
</div>
<canvas id="chart" width="700" height="220"></canvas>
<p>工作状态：<b id="w">--</b> ｜ 触发开关：<b id="sw">--</b> ｜ 蜂鸣器：<b id="bz">--</b></p>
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
  sw.innerText=d.sw?'已触发':'未触发';
  bz.innerText=d.alarm?'报警中':'待命';bz.className=d.alarm?'bad':'ok';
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
  pinMode(SMOKE_PIN,  INPUT);
  pinMode(SW_PIN,     INPUT_PULLUP);   // 按下接 GND → LOW
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);       // 若蜂鸣器低电平响，改成 HIGH

  WiFi.begin(ssid, pass);
  Serial.print("连接 WiFi");
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.println("\nIP: " + WiFi.localIP().toString());

  server.on("/", [](){ server.send(200, "text/html", PAGE); });
  server.on("/data", [](){
    String j = "{\"t\":"+String(temp,1)+",\"h\":"+String(hum,0)+
      ",\"light\":\""+String(lightOn?"明亮":"昏暗")+"\""+
      ",\"fire\":\""+String(flame?"检测到火源":"安全")+"\",\"fireOk\":"+String(!flame)+
      ",\"smoke\":\""+String(smoke?"烟雾超标":"正常")+"\",\"smokeOk\":"+String(!smoke)+
      ",\"work\":\""+String(alarm_flag?"报警中":"正常监测")+"\""+
      ",\"sw\":"+String(sw)+",\"alarm\":"+String(alarm_flag)+"}";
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
    flame = isActive(FLAME_PIN);
    lightOn = !isActive(LDR_PIN);
    smoke = isActive(SMOKE_PIN);

    alarm_flag = sw || flame || smoke;
    digitalWrite(BUZZER_PIN, alarm_flag ? HIGH : LOW);
  }

  if (millis() - tDht >= 2000) {
    tDht = millis();
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t) && !isnan(h)) { temp = t; hum = h; }
    Serial.printf("温湿度 %.1fC/%.0f%% 火焰%d 光%d 烟雾%d 开关%d 报警%d\n",
                  temp, hum, flame, lightOn, smoke, sw, alarm_flag);
  }
}
