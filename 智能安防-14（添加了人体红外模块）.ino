#include <WiFi.h>
#include <WebServer.h>
#include <DHT.h>

// ---------- 引脚（按你的接线） ----------
#define DHTPIN       4     // 温湿度 DATA
#define DHTTYPE      DHT11 // DHT22 请改成 DHT22
#define FLAME_PIN    6     // 火焰 DO
#define LDR_PIN      5     // 光敏 DO
#define SMOKE_AO_PIN 1     // 烟雾 AO → GPIO1（ADC1_CH0，WiFi 可用）
#define BUZZER_PIN   7     // 蜂鸣器1：由人工开关控制
#define BUZZER2_PIN  17    // 蜂鸣器2：火焰报警（烟雾不触发）
#define BUZZER3_PIN  18    // 蜂鸣器3：烟雾报警
#define SW_PIN       15    // 人工紧急开关，另一端接 GND
#define RAIN_AO_PIN  3     // 雨滴 AO → GPIO3（ADC1_CH2）
#define RAIN_DO_PIN  8     // 雨滴 DO → GPIO8（数字输入）
#define SOIL_AO_PIN  10    // ★土壤 AO → GPIO10（ADC1_CH9，WiFi 可用）
#define SOIL_DO_PIN  9     // ★土壤 DO → GPIO9（数字输入；注意不可再设为 OUTPUT）
#define MUTE_PIN     21    // ★新增：消音按键，另一端接 GND（内部上拉，按下为 LOW）
#define LED_PIN      11    // ★新增：状态呼吸灯，长脚(阳极)接 GPIO11，短脚(阴极)接 GND（高电平点亮）
// ⚠ 重要：若 LED 无内置限流电阻，务必串联 220Ω 左右电阻，否则可能烧坏 LED 或 GPIO 引脚！
#define PIR_PIN      14    // ★新增：人体红外传感器 S 脚 → GPIO14（VCC 接模块要求电压，GND 共地）

// ---------- DO 有效电平 ----------
#define FLAME_ACTIVE_LOW  true
#define LDR_ACTIVE_LOW    true

// ---------- 蜂鸣器触发电平 ----------
// 多数 3 针模块：IN 给 LOW 才响 为 true
// 若你的模块是高电平触发，改成 false
#define BUZZER_ACTIVE_LOW true

// ---------- 蜂鸣器类型 ----------
// true  = 无源蜂鸣器：用 tone() 输出 2kHz 方波，可【持续鸣响】（报警推荐）
// false = 有源蜂鸣器：给恒定有效电平即可响
#define BUZZER_PASSIVE true

// ---------- 烟雾 ppm 参数（★本次重点修正） ----------
// MQ 类传感器上电需要预热（数分钟），预热期间电阻持续漂移。
// 原代码只预热/标定 2 秒，基准采在"半冷"状态 → 之后读数长期高于基准 → 一直误报。
#define SMOKE_WARMUP_MS         60000L  // ★新增：预热 60 秒（可改 30000；设 0 则跳过预热）
#define SMOKE_AUTO_CALIBIL      true
#define SMOKE_CALIB_MS          3000L   // 预热结束后采集洁净空气基准的时长（原 2000 → 3000）
// 手动基准（SMOKE_AUTO_CALIBIL 为 false 时生效）：洁净空气的 ADC 读数
#define SMOKE_ADC_CLEAN         0
// 灵敏度：每 1 个 ADC 单位对应多少 ppm，放大 100 倍写整数
// 25 = 0.25 ppm/ADC；若读数变化不明显就调大（如 60），跳得太快就调小（如 10）
#define SMOKE_PPM_PER_ADC_X100  25
// 报警阈值（ppm）——新增蜂鸣器3（GPIO18）就是由这个值触发
#define SMOKE_PPM_THRESHOLD     50
// ★新增：滞回解除阈值（ppm）。低于此值才逐步解除报警，避免在 50ppm 附近反复跳变
#define SMOKE_PPM_CLEAR         35
// ★新增：连续确认次数（每 200ms 一次，5 次 ≈ 1 秒）。连续超标/恢复才改变报警状态，滤除瞬时尖峰
#define SMOKE_CONFIRM_TIMES     5

// ---------- 雨滴传感器参数（★新增） ----------
// 注意：常见雨滴检测板（YL-83/FC-37 类）AO 输出的是"表面导电/湿润程度"，
//       并非真正的降雨量（mm）。这里通过标定，把 ADC 变化线性映射成估算 mm。
//       要做成气象级精度需另行标定曲线，此值仅作相对参考。
// 雨滴模块 AO 电平方向：多数模块"水越多 AO 电压越低"（AO_LOW_ON_WET = true）
// 若你的模块相反（水越多 AO 越高），改成 false
#define RAIN_AO_LOW_ON_WET     true
// DO 有效电平：多数模块检测到雨时 DO 输出低电平（DO_ACTIVE_LOW = true）
#define RAIN_DO_ACTIVE_LOW     true
// AO 满量程标定：干燥时的 ADC 与"最大雨量"时的 ADC 差值对应 RAIN_MAX_MM
#define RAIN_DRY_ADC           4095   // 干燥（无水）时的 AO 读数（建议上电串口实测后填）
#define RAIN_WET_ADC           0      // 大量水时的 AO 读数（建议实测后填）
#define RAIN_MAX_MM            50.0   // 上述 ADC 区间对应的估算降雨量上限（mm）

// ---------- 土壤湿度传感器参数（★新增） ----------
// 常见土壤传感器（YL-69/FC-28 电阻式、或电容式 v1.2）测的是土壤导电性/介电常数，
// 反映的是"湿润程度"，并非气象/农学意义上的精确体积含水量。这里用两点标定
// 把 AO 电压线性映射成 0~100%（相对湿度），供相对参考。
// ★标定方法：串口观察 AO——把探头放干燥土/空气中记下读数填 SOIL_DRY_ADC，
//   插入湿透的土中记下读数填 SOIL_WET_ADC。两点谁大谁小都能自动兼容（极性无关）。
#define SOIL_DRY_ADC           4095   // 干燥状态 AO 读数（上电串口实测后填）
#define SOIL_WET_ADC           0      // 完全湿润状态 AO 读数（实测后填）
// DO 有效电平：LM393 比较器模块多在湿度超阈值时输出低电平
#define SOIL_DO_ACTIVE_LOW     true
// 湿度显示上限（%）
#define SOIL_PCT_MAX          100.0

// ---------- ESP32-S3 芯片自身温度 ----------
// 采样间隔：每 300ms 读一次，网页每 500ms 刷新，可看到实时变化
#define ESP_TEMP_SAMPLE_MS  300
// 网页高温提示阈值（℃）：仅改变文字颜色，不驱动任何外设
#define ESP_TEMP_WARN_C     65.0

// ---------- 状态呼吸灯参数（★新增） ----------
// 正常工作：LED 呼吸闪烁；系统故障：常亮（默认）或熄灭。
#define LED_FADE_MS         20      // 亮度每次变化的间隔（ms），越小越平滑
#define LED_BREATH_MS       3000    // 一次完整呼吸（暗→亮→暗）用时（ms）
#define LED_PWM_FREQ        1000    // PWM 频率（Hz）
#define LED_PWM_CH          0       // LEDC 通道 0（与蜂鸣器 tone 使用的通道不冲突）
// 故障时长亮(true) 还是熄灭(false)
#define LED_FAULT_SOLID     true

// ---------- 人体红外传感器参数（★新增） ----------
// HC-SR501 / HC-SR505 检测到人体时 S 脚输出高电平（ACTIVE_HIGH=true）
// 若你的模块相反（检测到人为低电平），改成 false
#define PIR_ACTIVE_HIGH     true
// 上电稳定时间（ms）：HC-SR501 约 30~60 秒，HC-SR505 约 5 秒。
// 预热期间显示"预热中"、视为无人，避免刚上电误触发。
#define PIR_WARMUP_MS       30000L

DHT dht(DHTPIN, DHTTYPE);
WebServer server(80);

const char* ssid = "vivo";
const char* pass = "123456ss";

float temp = 0, hum = 0;
float espTemp = 0;              // ESP32-S3 芯片内置温度（℃），实时变化
bool flame = false, lightOn = false, sw = false, alarm_flag = false;
int smokeRaw = 0, smokePct = 0, smokePpm = 0;
long smokeBase = 0;
bool smokeCalibrated = false;
unsigned long warmupStartMs = 0;   // ★新增：预热起始时间
unsigned long calibStartMs = 0;
long calibSum = 0;
int calibCnt = 0;
int smokeHiCnt = 0, smokeLoCnt = 0; // ★新增：消抖计数
bool smoke = false;             // 烟雾报警状态 → 驱动蜂鸣器3

// ★消音按键状态（★新增）
bool muted = false;             // true=已消音，三个蜂鸣器全部静音
bool muteBtnLast = HIGH;        // 按键上次电平，用于边沿检测
unsigned long tMuteDebounce = 0;// 按键消抖时间戳

// ★状态呼吸灯（★新增）
bool sysFault = false;          // 系统故障标志：true=故障（WiFi 断线），驱动 LED 常亮/熄灭
unsigned long tLedFade = 0;     // 呼吸灯亮度更新时间戳
int ledDuty = 0;                // 当前 PWM 占空比 0~255

// 雨滴传感器状态（★新增）
int rainRaw = 0;                // AO ADC 原始值
float rainMm = 0;               // 估算降雨量（mm）
bool rainDo = false;            // DO 是否检测到雨

// 土壤湿度传感器状态（★新增）
int soilRaw = 0;                // AO ADC 原始值
float soilPct = 0;              // 估算土壤湿度（%）
bool soilDo = false;            // DO 是否检测到湿度超阈值

// 人体红外传感器状态（★新增）
bool pirMotion = false;         // 是否检测到人体
unsigned long pirWarmupStartMs = 0;  // 预热起始时间

bool isActive(int pin, bool activeLow) {
  int v = digitalRead(pin);
  return activeLow ? (v == LOW) : (v == HIGH);
}

// JSON 布尔值输出（避免 String(bool) 输出 0/1 导致前端判断失效）
String jsonBool(bool b) { return b ? "true" : "false"; }

// ---------- ESP32-S3 芯片内置温度读取（多次采样取平均抑制抖动） ----------
float readEspTemperature() {
  const int N = 8;
  float sum = 0;
  for (int i = 0; i < N; i++) {
    sum += temperatureRead();   // 芯片内部温度传感器，单位 ℃
    delay(2);
  }
  return sum / N;
}

// ---------- ★新增：烟雾 ADC 中值滤波 ----------
// 连续采样 9 次排序取中值，能有效剔除人体感应/静电造成的瞬间尖峰。
// 原来的 8 次算术平均会把尖峰"摊"进结果，中值滤波对孤立尖峰免疫。
int readSmokeMedian() {
  const int N = 9;
  int buf[N];
  for (int i = 0; i < N; i++) {
    buf[i] = analogRead(SMOKE_AO_PIN);
    delay(2);
  }
  // 冒泡排序（小 → 大）
  for (int i = 0; i < N - 1; i++) {
    for (int j = 0; j < N - 1 - i; j++) {
      if (buf[j] > buf[j + 1]) {
        int t = buf[j]; buf[j] = buf[j + 1]; buf[j + 1] = t;
      }
    }
  }
  return buf[N / 2];   // 取中值
}

// ---------- ★新增：雨滴 AO 中值滤波 ----------
int readRainMedian() {
  const int N = 9;
  int buf[N];
  for (int i = 0; i < N; i++) {
    buf[i] = analogRead(RAIN_AO_PIN);
    delay(2);
  }
  for (int i = 0; i < N - 1; i++) {
    for (int j = 0; j < N - 1 - i; j++) {
      if (buf[j] > buf[j + 1]) {
        int t = buf[j]; buf[j] = buf[j + 1]; buf[j + 1] = t;
      }
    }
  }
  return buf[N / 2];
}

// ---------- ★新增：土壤 AO 中值滤波 ----------
int readSoilMedian() {
  const int N = 9;
  int buf[N];
  for (int i = 0; i < N; i++) {
    buf[i] = analogRead(SOIL_AO_PIN);
    delay(2);
  }
  for (int i = 0; i < N - 1; i++) {
    for (int j = 0; j < N - 1 - i; j++) {
      if (buf[j] > buf[j + 1]) {
        int t = buf[j]; buf[j] = buf[j + 1]; buf[j + 1] = t;
      }
    }
  }
  return buf[N / 2];
}

// ---------- 蜂鸣器统一驱动 ----------
// on = true 鸣响；on = false 停止
// 无源：tone() 方波持续响；有源：恒定有效电平
void setBuzzer(uint8_t pin, bool on) {
  if (on) {
#if BUZZER_PASSIVE
    tone(pin, 2000);            // 2kHz 方波，无源蜂鸣器持续发声
#else
    digitalWrite(pin, BUZZER_ACTIVE_LOW ? LOW : HIGH);
#endif
  } else {
#if BUZZER_PASSIVE
    noTone(pin);                // 停止方波
#endif
    // 停响后回到无效电平（低触发模块必须拉高，否则会一直响）
    digitalWrite(pin, BUZZER_ACTIVE_LOW ? HIGH : LOW);
  }
}

// ---------- 状态呼吸灯：底层 PWM 写入（兼容 ESP32 core 2.x / 3.x） ----------
void ledWrite(uint8_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(LED_PIN, duty);              // 3.x：直接按引脚写
#else
  ledcWrite(LED_PWM_CH, duty);           // 2.x：按通道写
#endif
}

// ---------- 状态呼吸灯：非阻塞更新 ----------
// 正常（WiFi 在线）：呼吸闪烁；故障（WiFi 断线）：常亮或熄灭。
// 故障判据集中在这里，若以后要加入"传感器失效"等条件，改这一处即可。
void updateStatusLed() {
  sysFault = (WiFi.status() != WL_CONNECTED);   // 系统健康 = WiFi 在线

  if (sysFault) {
    ledWrite(LED_FAULT_SOLID ? 255 : 0);        // 故障：常亮 / 熄灭
    return;
  }

  // 正常：基于时间的三角波（暗→亮→暗），全周期 LED_BREATH_MS
  if (millis() - tLedFade >= LED_FADE_MS) {
    tLedFade = millis();
    unsigned long half = LED_BREATH_MS / 2;
    unsigned long pos = millis() % LED_BREATH_MS;
    if (pos < half) ledDuty = (int)(pos * 255 / half);
    else            ledDuty = (int)((LED_BREATH_MS - pos) * 255 / half);
    ledWrite((uint8_t)ledDuty);
  }
}

// ---------- 内嵌网页 ----------

const char* PAGE = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>ESP32-S3 环境监测系统</title>

<style>
* {
  box-sizing: border-box;
  margin: 0;
  padding: 0;
}

body {
  font-family: "Microsoft YaHei", Arial, sans-serif;
  background: linear-gradient(135deg, #071b29, #102f42);
  color: #e5f4fa;
  min-height: 100vh;
  padding: 25px;
}

.container {
  max-width: 1100px;
  margin: auto;
}

.header {
  text-align: center;
  margin-bottom: 35px;
}

.header h1 {
  font-size: 27px;
  letter-spacing: 3px;
  color: #45d9e8;
  margin-bottom: 10px;
}

.header p {
  color: #8daebf;
  font-size: 13px;
}

.section-title {
  font-size: 19px;
  color: #c8e6f2;
  margin: 30px 0 17px;
  padding-left: 12px;
  border-left: 4px solid #32d4df;
}

.environment-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 20px;
}

.data-card {
  position: relative;
  min-height: 190px;
  padding: 28px 30px;
  border: 1px solid rgba(112, 190, 215, .23);
  border-radius: 24px;
  background: rgba(9, 31, 46, .72);
  box-shadow: 0 8px 25px rgba(0, 0, 0, .12);
}

.card-name {
  color: #91b8ca;
  font-size: 17px;
}

.card-icon {
  position: absolute;
  right: 25px;
  top: 25px;
  width: 52px;
  height: 52px;
  display: flex;
  align-items: center;
  justify-content: center;
  border-radius: 15px;
  background: rgba(34, 195, 208, .13);
  color: #36dce7;
  font-size: 23px;
  font-weight: bold;
}

.data-value {
  margin-top: 42px;
  font-size: 39px;
  font-weight: bold;
  color: #e8faff;
}

.data-unit {
  font-size: 18px;
  color: #91b8ca;
  margin-left: 8px;
  font-weight: normal;
}

.data-extra {
  margin-top: 15px;
  color: #91b8ca;
  font-size: 14px;
}

.progress {
  width: 100%;
  height: 6px;
  margin-top: 18px;
  background: #294454;
  border-radius: 10px;
  overflow: hidden;
}

.progress-inner {
  width: 0%;
  height: 100%;
  background: #36dce7;
  border-radius: 10px;
  transition: width .3s;
}

.alarm-panel {
  padding: 25px;
  border-radius: 22px;
  border: 1px solid rgba(112, 190, 215, .23);
  background: rgba(9, 31, 46, .72);
}

.alarm-top {
  display: flex;
  align-items: center;
  gap: 15px;
  margin-bottom: 22px;
}

.alarm-light {
  width: 15px;
  height: 15px;
  border-radius: 50%;
  background: #36d98a;
  box-shadow: 0 0 12px #36d98a;
}

.alarm-light.danger {
  background: #ff4d5c;
  box-shadow: 0 0 15px #ff4d5c;
}

.alarm-title {
  font-size: 21px;
  font-weight: bold;
}

.alarm-status {
  margin-left: auto;
  color: #36d98a;
  font-size: 15px;
}

.alarm-status.danger {
  color: #ff6570;
}

.trigger-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 12px;
}

.trigger-item {
  padding: 17px 10px;
  text-align: center;
  border-radius: 13px;
  background: rgba(39, 70, 88, .45);
  border: 1px solid rgba(112, 190, 215, .12);
  color: #91b8ca;
}

.trigger-item.active {
  background: rgba(255, 65, 80, .14);
  border-color: #ff5965;
  color: #ff6975;
}

.trigger-name {
  font-size: 15px;
  margin-bottom: 8px;
}

.trigger-state {
  font-size: 13px;
}

.danger-box {
  display: none;
  margin-top: 20px;
  padding: 16px;
  border-radius: 12px;
  background: rgba(255, 65, 80, .12);
  border: 1px solid rgba(255, 85, 95, .45);
}

.danger-box.show {
  display: block;
}

.danger-title {
  color: #ff6975;
  font-weight: bold;
  margin-bottom: 10px;
}

.danger-tags {
  display: flex;
  flex-wrap: wrap;
  gap: 9px;
}

.danger-tag {
  padding: 7px 12px;
  border-radius: 20px;
  background: rgba(255, 65, 80, .18);
  color: #ff9ba3;
  font-size: 13px;
}

.buzzer-info {
  margin-top: 20px;
  padding-top: 15px;
  border-top: 1px solid rgba(112, 190, 215, .15);
  color: #9abac9;
  font-size: 14px;
  line-height: 2;
}

.device-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 18px;
}

.device-card {
  padding: 22px;
  border-radius: 18px;
  background: rgba(9, 31, 46, .72);
  border: 1px solid rgba(112, 190, 215, .2);
}

.device-name {
  color: #a4c4d2;
  font-size: 15px;
  margin-bottom: 15px;
}

.device-status {
  font-size: 18px;
  color: #36d98a;
  font-weight: bold;
}

.device-status.danger {
  color: #ff6570;
}

.chart-card {
  padding: 22px;
  border-radius: 18px;
  background: rgba(9, 31, 46, .72);
  border: 1px solid rgba(112, 190, 215, .2);
}

canvas {
  width: 100%;
  height: 220px;
  display: block;
}

.footer {
  text-align: center;
  color: #66899a;
  font-size: 12px;
  margin-top: 35px;
  padding-bottom: 15px;
}

@media(max-width: 650px) {
  body {
    padding: 15px;
  }

  .environment-grid {
    grid-template-columns: 1fr;
  }

  .trigger-grid {
    grid-template-columns: 1fr;
  }

  .device-grid {
    grid-template-columns: 1fr;
  }

  .data-card {
    min-height: 170px;
  }
}
</style>
</head>

<body>
<div class="container">

  <header class="header">
    <h1>ENVIRONMENT MONITORING</h1>
    <p>ESP32-S3 智能安防环境监测系统</p>
  </header>

  <div class="section-title">环境实时数据</div>

  <section class="environment-grid">

    <div class="data-card">
      <div class="card-name">环境温度</div>
      <div class="card-icon">T</div>
      <div class="data-value">
        <span id="temperature">--</span>
        <span class="data-unit">℃</span>
      </div>
      <div class="data-extra">实时温度监测</div>
    </div>

    <div class="data-card">
      <div class="card-name">环境湿度</div>
      <div class="card-icon">H</div>
      <div class="data-value">
        <span id="humidity">--</span>
        <span class="data-unit">%</span>
      </div>
      <div class="data-extra">实时湿度监测</div>
    </div>

    <div class="data-card">
      <div class="card-name">光照状态</div>
      <div class="card-icon">L</div>
      <div class="data-value">
        <span id="light">--</span>
      </div>
      <div class="data-extra" id="lightText">等待传感器数据</div>
    </div>

    <div class="data-card">
      <div class="card-name">烟雾传感器 ADC 原始值</div>
      <div class="card-icon">S</div>

      <div class="data-value">
        <span id="smokeValue">--</span>
        <span class="data-unit">ADC</span>
      </div>

      <div class="data-extra" id="smokeExtra">
        等待烟雾传感器数据
      </div>

      <div class="progress">
        <div class="progress-inner" id="smokeProgress"></div>
      </div>
    </div>

    <div class="data-card">
      <div class="card-name">ESP32-S3 自身温度</div>
      <div class="card-icon">CPU</div>
      <div class="data-value">
        <span id="espTemp">--</span>
        <span class="data-unit">℃</span>
      </div>
      <div class="data-extra" id="espTempText">等待芯片温度数据</div>
      <div class="progress">
        <div class="progress-inner" id="espTempProgress"></div>
      </div>
    </div>

    <!-- ★新增：雨滴传感器 -->
    <div class="data-card">
      <div class="card-name">降雨量（估算）</div>
      <div class="card-icon">R</div>
      <div class="data-value">
        <span id="rainMm">--</span>
        <span class="data-unit">mm</span>
      </div>
      <div class="data-extra" id="rainExtra">等待雨滴传感器数据</div>
      <div class="progress">
        <div class="progress-inner" id="rainProgress"></div>
      </div>
    </div>

    <!-- ★新增：土壤湿度传感器 -->
    <div class="data-card">
      <div class="card-name">土壤湿度（估算）</div>
      <div class="card-icon">SO</div>
      <div class="data-value">
        <span id="soilPct">--</span>
        <span class="data-unit">%</span>
      </div>
      <div class="data-extra" id="soilExtra">等待土壤传感器数据</div>
      <div class="progress">
        <div class="progress-inner" id="soilProgress"></div>
      </div>
    </div>

    <!-- ★新增：人体红外传感器 -->
    <div class="data-card">
      <div class="card-name">人体感应（红外）</div>
      <div class="card-icon">P</div>
      <div class="data-value">
        <span id="pirState">--</span>
      </div>
      <div class="data-extra" id="pirExtra">等待人体传感器数据</div>
    </div>

  </section>

  <div class="section-title">实时安防报警中心</div>

  <section class="alarm-panel" id="alarmPanel">

    <div class="alarm-top">
      <div class="alarm-light" id="alarmLight"></div>
      <div class="alarm-title">系统安全状态</div>
      <div class="alarm-status" id="alarmStatus">系统正常</div>
    </div>

    <div class="trigger-grid">

      <div class="trigger-item" id="triggerManual">
        <div class="trigger-name">人工紧急开关</div>
        <div class="trigger-state" id="manualState">未触发</div>
      </div>

      <div class="trigger-item" id="triggerFire">
        <div class="trigger-name">火焰报警</div>
        <div class="trigger-state" id="fireState">未检测到火焰</div>
      </div>

      <div class="trigger-item" id="triggerSmoke">
        <div class="trigger-name">烟雾报警</div>
        <div class="trigger-state" id="smokeAlarmState">未触发</div>
      </div>

    </div>

    <div class="danger-box" id="dangerBox">
      <div class="danger-title">⚠ 检测到危险警告</div>
      <div class="danger-tags" id="dangerTags"></div>
    </div>

    <div class="buzzer-info">
      蜂鸣器1（人工开关 · GPIO7）：<strong id="buzzerText">等待数据</strong><br>
      蜂鸣器2（火焰报警 · GPIO17）：<strong id="buzzer2Text">等待数据</strong><br>
      蜂鸣器3（烟雾报警 · GPIO18）：<strong id="buzzer3Text">等待数据</strong><br>
      消音状态（按键 · GPIO21）：<strong id="muteText">等待数据</strong>
    </div>

  </section>

  <div class="section-title">设备运行状态</div>

  <section class="device-grid">

    <div class="device-card">
      <div class="device-name">火焰传感器 · GPIO 6</div>
      <div class="device-status" id="fireDevice">运行正常</div>
    </div>

    <div class="device-card">
      <div class="device-name">人工紧急开关 · GPIO 15</div>
      <div class="device-status" id="switchDevice">运行正常</div>
    </div>

    <div class="device-card">
      <div class="device-name">蜂鸣器1 · GPIO 7</div>
      <div class="device-status" id="buzzerDevice">等待数据</div>
    </div>

    <div class="device-card">
      <div class="device-name">ESP32-S3 芯片传感器</div>
      <div class="device-status" id="chipDevice">等待数据</div>
    </div>

    <!-- 新增：烟雾报警蜂鸣器 -->
    <div class="device-card">
      <div class="device-name">烟雾报警蜂鸣器 · GPIO 18</div>
      <div class="device-status" id="smokeBuzzerDevice">等待数据</div>
    </div>

    <!-- 新增：雨滴传感器 -->
    <div class="device-card">
      <div class="device-name">雨滴传感器 · AO 3 / DO 8</div>
      <div class="device-status" id="rainDevice">等待数据</div>
    </div>

    <!-- 修改：土壤湿度传感器 DO 已从 46 改到 9 -->
    <div class="device-card">
      <div class="device-name">土壤湿度传感器 · AO 10 / DO 9</div>
      <div class="device-status" id="soilDevice">等待数据</div>
    </div>

    <!-- ★新增：状态呼吸灯 -->
    <div class="device-card">
      <div class="device-name">状态呼吸灯 · GPIO 11</div>
      <div class="device-status" id="sysLedDevice">等待数据</div>
    </div>

    <!-- ★新增：人体红外传感器 -->
    <div class="device-card">
      <div class="device-name">人体红外传感器 · S 脚 GPIO 14</div>
      <div class="device-status" id="pirDevice">等待数据</div>
    </div>

  </section>

  <div class="section-title">环境变化趋势</div>

  <div class="chart-card">
    <canvas id="trendChart"></canvas>
  </div>

  <div class="footer">
    REAL-TIME SECURITY CENTER · ESP32-S3
    <br><br>
    <span id="connectionStatus">正在连接设备...</span>
  </div>

</div>

<script>
const $ = id => document.getElementById(id);

let fetching = false;
const MAX_POINTS = 40;
const ESP_TEMP_WARN = 65;          // 芯片温度高温提示阈值（℃）
let temperatureHistory = [];
let humidityHistory = [];
let espTempHistory = [];            // 芯片温度历史，用于实时曲线
let soilPctHistory = [];            // ★土壤湿度历史，用于实时曲线

// 统一转布尔：兼容 true/false、1/0、"true"/"false"
function toBool(v) {
  if (typeof v === "boolean") return v;
  if (typeof v === "number") return v !== 0;
  if (typeof v === "string") return v === "1" || v.toLowerCase() === "true";
  return false;
}

// 从后端 smoke 字段中提取 ADC 原始值。
// 兼容数字 20 和字符串 "20 (0%)" 两种格式。
function getSmokeRaw(value) {
  if (typeof value === "number") {
    return value;
  }

  if (typeof value === "string") {
    const match = value.match(/-?\d+(\.\d+)?/);
    if (match) return Number(match[0]);
  }

  return null;
}

// 获取烟雾报警状态
function getSmokeAlarm(d) {
  if (d.smokeOk !== undefined) {
    return !toBool(d.smokeOk);
  }
  return false;
}

// 获取火焰报警状态
function getFireAlarm(d) {
  if (d.fireOk !== undefined) {
    return !toBool(d.fireOk);
  }

  if (typeof d.fire === "boolean") {
    return d.fire;
  }

  return false;
}

// 更新环境数据显示
function updateEnvironment(d) {

  $("temperature").textContent =
    d.t == null ? "--" : Number(d.t).toFixed(1);

  $("humidity").textContent =
    d.h == null ? "--" : Number(d.h).toFixed(1);

  if (d.light !== undefined) {
    const bright = (d.light === true) || (d.light === "明亮");
    $("light").textContent = bright ? "明亮" : "较暗";
    $("lightText").textContent =
      bright ? "当前光照充足" : "当前光照较弱";
  }

  // 将 ADC 原始值显示在上方大数字位置
  const smokeRaw = getSmokeRaw(d.smoke);

  if (smokeRaw !== null && Number.isFinite(smokeRaw)) {
    $("smokeValue").textContent = Math.round(smokeRaw);

    const percent = Math.max(
      0,
      Math.min(100, smokeRaw / 4095 * 100)
    );

    $("smokeProgress").style.width = percent + "%";

    // ★本次新增：预热期间给出提示，说明为何暂不报警
    if (d.smokeWarm === true) {
      $("smokeExtra").textContent =
        "传感器预热中，暂不参与报警";
    } else {
      $("smokeExtra").textContent =
        "当前 ADC 原始值：" + Math.round(smokeRaw) +
        " · ADC 范围：0-4095";
    }
  } else {
    $("smokeValue").textContent = "--";
    $("smokeExtra").textContent = "等待烟雾传感器数据";
    $("smokeProgress").style.width = "0%";
  }

  // ★新增：雨滴传感器数据（估算 mm）
  if (d.rainMm !== undefined && Number.isFinite(Number(d.rainMm))) {
    const mm = Number(d.rainMm);
    const raining = toBool(d.rainDo);

    $("rainMm").textContent = mm.toFixed(1);

    const rainFull = (d.rainMax !== undefined && d.rainMax > 0) ? d.rainMax : 50;
    const rainPercent = Math.max(
      0,
      Math.min(100, mm / rainFull * 100)
    );
    $("rainProgress").style.width = rainPercent + "%";
    $("rainProgress").style.background = raining ? "#4aa8ff" : "#36dce7";

    $("rainExtra").textContent =
      (raining ? "检测到降雨" : "无降雨") +
      " · AO=" + (d.rainRaw !== undefined ? d.rainRaw : "--") +
      " · DO=" + (raining ? "有效" : "无效");
  } else {
    $("rainMm").textContent = "--";
    $("rainExtra").textContent = "等待雨滴传感器数据";
    $("rainProgress").style.width = "0%";
  }

  // ★新增：土壤湿度传感器数据（估算 %，实时显示）
  if (d.soilPct !== undefined && Number.isFinite(Number(d.soilPct))) {
    const pct = Number(d.soilPct);
    const wet = toBool(d.soilDo);

    $("soilPct").textContent = pct.toFixed(1);

    const p = Math.max(0, Math.min(100, pct));
    $("soilProgress").style.width = p + "%";
    $("soilProgress").style.background =
      pct >= 70 ? "#7ed957" : (pct >= 30 ? "#36dce7" : "#d9a441");

    $("soilExtra").textContent =
      (wet ? "湿度超阈值" : "湿度正常") +
      " · AO=" + (d.soilRaw !== undefined ? d.soilRaw : "--") +
      " · DO=" + (wet ? "有效" : "无效");

    soilPctHistory.push(pct);
    if (soilPctHistory.length > MAX_POINTS) {
      soilPctHistory.shift();
    }
  } else {
    $("soilPct").textContent = "--";
    $("soilExtra").textContent = "等待土壤传感器数据";
    $("soilProgress").style.width = "0%";
  }

  // ★新增：人体红外传感器数据（有人 / 无人）
  if (d.pir !== undefined) {
    const warming = toBool(d.pirWarm);
    const motion = toBool(d.pir);

    if (warming) {
      $("pirState").textContent = "预热中";
      $("pirState").style.color = "#d9a441";
      $("pirExtra").textContent = "传感器预热中，暂不判定（约30秒）";
    } else {
      $("pirState").textContent = motion ? "有人" : "无人";
      $("pirState").style.color = motion ? "#ff6975" : "#36d98a";
      $("pirExtra").textContent = motion ? "检测到人体活动" : "未检测到人体活动";
    }
  } else {
    $("pirState").textContent = "--";
    $("pirExtra").textContent = "等待人体传感器数据";
  }

  // ESP32-S3 芯片自身温度实时显示
  const chipTemp = Number(d.espTemp);

  if (d.espTemp !== undefined &&
      d.espTemp !== null &&
      Number.isFinite(chipTemp)) {

    $("espTemp").textContent = chipTemp.toFixed(1);

    const tooHot = chipTemp >= ESP_TEMP_WARN;

    $("espTempText").textContent = tooHot
      ? "温度过高，请注意散热"
      : "芯片温度正常";
    $("espTempText").style.color = tooHot ? "#ff6570" : "#91b8ca";

    const chipPercent = Math.max(
      0,
      Math.min(100, (chipTemp + 40) / 140 * 100)
    );
    $("espTempProgress").style.width = chipPercent + "%";
    $("espTempProgress").style.background =
      tooHot ? "#ff6570" : "#ff9b4d";

    $("chipDevice").textContent =
      tooHot ? "温度过高" : "温度正常";
    $("chipDevice").classList.toggle("danger", tooHot);

    espTempHistory.push(chipTemp);
    if (espTempHistory.length > MAX_POINTS) {
      espTempHistory.shift();
    }

  } else {
    $("espTemp").textContent = "--";
    $("espTempText").textContent = "等待芯片温度数据";
    $("espTempProgress").style.width = "0%";
    $("chipDevice").textContent = "等待数据";
  }

  // 更新温湿度历史数据
  if (d.t != null && Number.isFinite(Number(d.t))) {
    temperatureHistory.push(Number(d.t));
    if (temperatureHistory.length > MAX_POINTS) {
      temperatureHistory.shift();
    }
  }

  if (d.h != null && Number.isFinite(Number(d.h))) {
    humidityHistory.push(Number(d.h));
    if (humidityHistory.length > MAX_POINTS) {
      humidityHistory.shift();
    }
  }

  drawChart();
}

// 更新报警中心
function updateAlarmCenter(d) {

  const manual = toBool(d.sw);
  const fire = getFireAlarm(d);
  const smoke = getSmokeAlarm(d);

  const alarm = manual || fire || smoke;

  $("triggerManual").classList.toggle("active", manual);
  $("triggerFire").classList.toggle("active", fire);
  $("triggerSmoke").classList.toggle("active", smoke);

  $("manualState").textContent =
    manual ? "已触发紧急开关" : "未触发";

  $("fireState").textContent =
    fire ? "检测到火焰危险" : "未检测到火焰";

  $("smokeAlarmState").textContent =
    smoke ? "检测到烟雾危险" : "未触发";

  $("alarmLight").classList.toggle("danger", alarm);
  $("alarmStatus").classList.toggle("danger", alarm);

  $("alarmStatus").textContent =
    alarm ? "危险警告" : "系统正常";

  const dangerTags = [];

  if (manual) dangerTags.push("人工紧急触发");
  if (fire) dangerTags.push("火焰危险");
  if (smoke) dangerTags.push("烟雾危险");

  $("dangerBox").classList.toggle("show", alarm);

  $("dangerTags").innerHTML = dangerTags
    .map(item => '<span class="danger-tag">' + item + '</span>')
    .join("");

  // ★消音状态：静音时蜂鸣器实际不响，显示需结合 muted 判断
  const muted = toBool(d.muted);
  $("muteText").textContent = muted ? "已消音（蜂鸣器静音）" : "正常（未消音）";
  $("muteText").style.color = muted ? "#ff9b4d" : "#36d98a";

  // 实际鸣响 = 有报警条件 且 未消音
  const ring1 = toBool(d.buzzer)  && !muted;   // 蜂鸣器1：人工开关
  const ring2 = toBool(d.buzzer2) && !muted;   // 蜂鸣器2：火焰报警
  const ring3 = toBool(d.buzzer3) && !muted;   // 蜂鸣器3：烟雾报警

  $("buzzerText").textContent = ring1 ? "正在鸣响" : (muted && toBool(d.buzzer) ? "报警中·已消音" : "未鸣响");
  $("buzzerDevice").textContent = ring1 ? "正在鸣响" : "运行正常";
  $("buzzerDevice").classList.toggle("danger", ring1);

  $("buzzer2Text").textContent = ring2 ? "正在鸣响" : (muted && toBool(d.buzzer2) ? "报警中·已消音" : "未鸣响");

  $("buzzer3Text").textContent = ring3 ? "正在鸣响" : (muted && toBool(d.buzzer3) ? "报警中·已消音" : "未鸣响");
  $("smokeBuzzerDevice").textContent = ring3 ? "正在鸣响" : "运行正常";
  $("smokeBuzzerDevice").classList.toggle("danger", ring3);

  // 雨滴传感器状态展示（不参与安防报警联动）
  const raining = toBool(d.rainDo);
  $("rainDevice").textContent = raining ? "检测到降雨" : "运行正常";
  $("rainDevice").classList.toggle("danger", false);

  // 土壤湿度传感器状态展示（不参与安防报警联动），并实时显示湿度百分比
  const soilWet = toBool(d.soilDo);
  const soilPctVal = (d.soilPct !== undefined && Number.isFinite(Number(d.soilPct)))
    ? Number(d.soilPct).toFixed(1) + "%" : "--";
  $("soilDevice").textContent = soilPctVal + (soilWet ? " · 超阈值" : "");
  $("soilDevice").classList.toggle("danger", false);

  // ★新增：状态呼吸灯 / 系统健康状态
  const sysFault = toBool(d.sysFault);
  $("sysLedDevice").textContent = sysFault ? "系统故障（LED 常亮）" : "正常运行（LED 呼吸）";
  $("sysLedDevice").classList.toggle("danger", sysFault);

  // ★新增：人体红外传感器状态（不参与安防报警联动）
  if (d.pir !== undefined) {
    const pirWarm = toBool(d.pirWarm);
    const pirMotion = toBool(d.pir);
    $("pirDevice").textContent = pirWarm ? "预热中" : (pirMotion ? "检测到人体" : "运行正常");
    $("pirDevice").classList.toggle("danger", !pirWarm && pirMotion);
  }

  $("fireDevice").textContent =
    fire ? "检测到危险" : "运行正常";

  $("fireDevice").classList.toggle("danger", fire);

  $("switchDevice").textContent =
    manual ? "紧急开关已触发" : "运行正常";

  $("switchDevice").classList.toggle("danger", manual);
}

// 绘制温湿度 + 芯片温度趋势图
function drawChart() {

  const canvas = $("trendChart");
  const rect = canvas.getBoundingClientRect();

  if (rect.width <= 0) return;

  const ratio = window.devicePixelRatio || 1;

  canvas.width = rect.width * ratio;
  canvas.height = 220 * ratio;

  const ctx = canvas.getContext("2d");
  ctx.scale(ratio, ratio);

  const width = rect.width;
  const height = 220;

  ctx.clearRect(0, 0, width, height);

  const left = 35;
  const right = 15;
  const top = 20;
  const bottom = 30;

  const chartWidth = width - left - right;
  const chartHeight = height - top - bottom;

  ctx.strokeStyle = "rgba(130,180,200,0.18)";
  ctx.lineWidth = 1;

  for (let i = 0; i <= 4; i++) {
    const y = top + chartHeight * i / 4;

    ctx.beginPath();
    ctx.moveTo(left, y);
    ctx.lineTo(width - right, y);
    ctx.stroke();
  }

  function drawLine(data, min, max, color) {

    if (data.length < 2) return;

    ctx.beginPath();
    ctx.strokeStyle = color;
    ctx.lineWidth = 2.5;

    data.forEach((value, index) => {

      const x = left +
        chartWidth * index / (MAX_POINTS - 1);

      const y = top + chartHeight -
        ((value - min) / (max - min)) * chartHeight;

      if (index === 0) {
        ctx.moveTo(x, y);
      } else {
        ctx.lineTo(x, y);
      }
    });

    ctx.stroke();
  }

  drawLine(temperatureHistory, 0, 60, "#35dce8");
  drawLine(humidityHistory, 0, 100, "#65a8ff");
  drawLine(espTempHistory, 0, 100, "#ff9b4d");
  drawLine(soilPctHistory, 0, 100, "#7ed957");

  ctx.font = "12px Microsoft YaHei";
  ctx.fillStyle = "#35dce8";
  ctx.fillText("温度", left, 13);

  ctx.fillStyle = "#65a8ff";
  ctx.fillText("湿度", left + 55, 13);

  ctx.fillStyle = "#ff9b4d";
  ctx.fillText("CPU", left + 110, 13);

  ctx.fillStyle = "#7ed957";
  ctx.fillText("土壤", left + 160, 13);
}

// 获取 ESP32 数据
async function fetchData() {

  if (fetching) return;

  fetching = true;

  try {

    const response = await fetch("/data?t=" + Date.now(), {
      cache: "no-store"
    });

    if (!response.ok) {
      throw new Error("HTTP " + response.status);
    }

    const d = await response.json();

    updateEnvironment(d);
    updateAlarmCenter(d);

    $("connectionStatus").textContent =
      "设备连接正常 · 数据实时更新";

  } catch (error) {

    $("connectionStatus").textContent =
      "设备连接失败，请检查 ESP32 网络";

  } finally {

    fetching = false;
  }
}

window.addEventListener("resize", drawChart);

fetchData();
setInterval(fetchData, 500);

</script>
</body>
</html>
)rawliteral";


void setup() {
  Serial.begin(115200);
  dht.begin();
  pinMode(FLAME_PIN,  INPUT);
  pinMode(LDR_PIN,    INPUT);
  pinMode(SMOKE_AO_PIN, INPUT);
  pinMode(RAIN_AO_PIN,  INPUT);        // 雨滴 AO（GPIO3，ADC1_CH2）
  pinMode(RAIN_DO_PIN,  INPUT);        // 雨滴 DO（GPIO8，数字输入）
  pinMode(SOIL_AO_PIN,  INPUT);        // 土壤 AO（GPIO10，ADC1_CH9）
  pinMode(SOIL_DO_PIN,  INPUT);        // 土壤 DO（GPIO9，数字输入；不可再设为 OUTPUT）
  pinMode(PIR_PIN,      INPUT);        // ★人体红外 S 脚（GPIO14，数字输入）
  pinMode(SW_PIN,     INPUT_PULLUP);
  pinMode(MUTE_PIN,   INPUT_PULLUP);   // ★消音按键：内部上拉，按下接地为 LOW
  pinMode(BUZZER_PIN,  OUTPUT);
  pinMode(BUZZER2_PIN, OUTPUT);
  pinMode(BUZZER3_PIN, OUTPUT);        // 新增：烟雾报警蜂鸣器
  setBuzzer(BUZZER_PIN,  false);       // 上电先全部关闭
  setBuzzer(BUZZER2_PIN, false);
  setBuzzer(BUZZER3_PIN, false);

  // ★新增：状态呼吸灯 PWM 初始化（GPIO11）
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(LED_PIN, LED_PWM_FREQ, 8);
  ledcWrite(LED_PIN, 0);
#else
  ledcSetup(LED_PWM_CH, LED_PWM_FREQ, 8);
  ledcAttachPin(LED_PIN, LED_PWM_CH);
  ledcWrite(LED_PWM_CH, 0);
#endif

  warmupStartMs = millis();            // ★新增：记录预热起始时间
  pirWarmupStartMs = millis();         // ★新增：人体红外预热起始时间

  // ★把未使用的悬空引脚固定为低电平，减少人体感应耦合到芯片内部。
  // 重要：GPIO1(烟雾AO)、GPIO3(雨滴AO)、GPIO8(雨滴DO)、GPIO9(土壤DO)、GPIO10(土壤AO)
  //       都已被占用，切勿设为 OUTPUT（会与传感器对打短路），保持 INPUT。
  // ★已从本列表移除 9（土壤 DO）——否则会把传感器 DO 强制拉低，导致"永远湿度超阈值"误报。
  // ★已从本列表移除 11（状态呼吸灯 PWM）——否则会把 LED 强制拉低导致不亮。
  const int unusedPins[] = {12, 13};
  for (int p : unusedPins) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }

  WiFi.begin(ssid, pass);
  Serial.print("连接 WiFi");
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.println();
  Serial.println("IP: " + WiFi.localIP().toString());

  server.on("/", [](){ server.send(200, "text/html", PAGE); });
  server.on("/data", [](){
    String j = "{";
    j += R"("t":)"        + String(temp, 1) + ",";
    j += R"("h":)"        + String(hum, 0)  + ",";
    j += R"("light":")"   + String(lightOn ? "明亮" : "昏暗") + R"(",)";
    j += R"("fire":")"    + String(flame ? "检测到火源" : "安全") + R"(",)";
    j += R"("fireOk":)"   + jsonBool(!flame) + ",";
    j += R"("smokePpm":)" + String(smokePpm) + ",";
    j += R"("smoke":")"   + String(smokeRaw) + " (" + String(smokePct) + "%)" + R"(",)";
    j += R"("smokeOk":)"  + jsonBool(!smoke) + ",";
    j += R"("smokeWarm":)" + jsonBool(SMOKE_AUTO_CALIBIL && millis() - warmupStartMs < SMOKE_WARMUP_MS) + ",";  // ★新增
    j += R"("rainRaw":)"  + String(rainRaw) + ",";   // 雨滴 AO 原始值
    j += R"("rainMm":)"   + String(rainMm, 1) + ","; // 估算降雨量 mm
    j += R"("rainDo":)"   + jsonBool(rainDo) + ",";  // DO 是否检测到雨
    j += R"("rainMax":)"  + String(RAIN_MAX_MM, 1) + ","; // 满量程 mm
    j += R"("soilRaw":)"  + String(soilRaw) + ",";   // 土壤 AO 原始值
    j += R"("soilPct":)"  + String(soilPct, 1) + ","; // 估算土壤湿度 %
    j += R"("soilDo":)"   + jsonBool(soilDo) + ",";  // DO 湿度是否超阈值
    j += R"("work":")"    + String(alarm_flag ? "报警中" : "正常监测") + R"(",)";
    j += R"("sw":)"       + jsonBool(sw) + ",";
    j += R"("alarm":)"    + jsonBool(flame) + ",";
    j += R"("buzzer":)"   + jsonBool(sw) + ",";
    j += R"("buzzer2":)"  + jsonBool(flame) + ",";
    j += R"("buzzer3":)"  + jsonBool(smoke) + ",";    // 新增：烟雾蜂鸣器状态
    j += R"("muted":)"    + jsonBool(muted) + ",";   // ★新增：消音状态
    j += R"("sysFault":)" + jsonBool(sysFault) + ",";// ★新增：系统故障状态（WiFi 断线）
    j += R"("pir":)"      + jsonBool(pirMotion) + ","; // ★新增：人体红外是否检测到人
    // ★新增：PIR 预热中标志（前端显示"预热中"，避免误判无人）
    j += R"("pirWarm":)"  + jsonBool(millis() - pirWarmupStartMs < PIR_WARMUP_MS) + ",";
    j += R"("espTemp":)"  + String(espTemp, 1);
    j += "}";
    server.send(200, "application/json", j);
  });
  server.begin();
}

void loop() {
  server.handleClient();

  updateStatusLed();   // ★新增：状态呼吸灯（WiFi 在线呼吸 / 断线常亮）

  static unsigned long tFast = 0, tDht = 0, tEsp = 0;

  // ESP32-S3 芯片自身温度，每 ESP_TEMP_SAMPLE_MS 采样一次
  if (millis() - tEsp >= ESP_TEMP_SAMPLE_MS) {
    tEsp = millis();
    espTemp = readEspTemperature();
  }

  if (millis() - tFast >= 200) {
    tFast = millis();
    sw    = (digitalRead(SW_PIN) == LOW);
    flame = isActive(FLAME_PIN, FLAME_ACTIVE_LOW);
    lightOn = !isActive(LDR_PIN, LDR_ACTIVE_LOW);

    // ★人体红外：预热期视为无人，之后按有效电平读取
    if (millis() - pirWarmupStartMs < PIR_WARMUP_MS) {
      pirMotion = false;
    } else {
      bool s = (digitalRead(PIR_PIN) == HIGH);
      pirMotion = PIR_ACTIVE_HIGH ? s : !s;
    }

    // ★雨滴传感器：AO 中值滤波 + DO 读取
    rainRaw = readRainMedian();
    rainDo  = isActive(RAIN_DO_PIN, RAIN_DO_ACTIVE_LOW);

    // AO → 估算降雨量 mm：按干燥/大量水两个标定端点做线性映射
    // 先把 ADC 归一化成"湿润度" wet：0=干燥，1=大量水（兼容 AO 两种极性）
    float wet;
    if (RAIN_AO_LOW_ON_WET) {
      // 水越多 AO 越低：RAIN_DRY_ADC(高) → 0，RAIN_WET_ADC(低) → 1
      wet = (float)(RAIN_DRY_ADC - rainRaw) / (float)(RAIN_DRY_ADC - RAIN_WET_ADC);
    } else {
      // 水越多 AO 越高：RAIN_WET_ADC(高) → 1，RAIN_DRY_ADC(低) → 0
      wet = (float)(rainRaw - RAIN_DRY_ADC) / (float)(RAIN_WET_ADC - RAIN_DRY_ADC);
    }
    if (wet < 0) wet = 0;
    if (wet > 1) wet = 1;
    rainMm = wet * RAIN_MAX_MM;
    // DO 检测到雨但 AO 映射为 0 时，给一个最小可读值，避免显示 0 却报有雨
    if (rainDo && rainMm < 0.1) rainMm = 0.1;

    // ★土壤传感器：AO 中值滤波 + DO 读取（DO=GPIO9，AO=GPIO10）
    soilRaw = readSoilMedian();
    soilDo  = isActive(SOIL_DO_PIN, SOIL_DO_ACTIVE_LOW);
    // AO → 估算湿度百分比：两点标定线性映射，自动兼容 AO 极性（干/湿谁大谁小都行）
    // wet 归一化：0=干燥端点，1=湿润端点
    float soilWet;
    if (SOIL_WET_ADC != SOIL_DRY_ADC) {
      soilWet = (float)(soilRaw - SOIL_DRY_ADC) / (float)(SOIL_WET_ADC - SOIL_DRY_ADC);
    } else {
      soilWet = 0;
    }
    if (soilWet < 0) soilWet = 0;
    if (soilWet > 1) soilWet = 1;
    soilPct = soilWet * SOIL_PCT_MAX;
    // DO 报湿但 AO 映射接近 0 时给最小可读值，避免显示 0% 却报有湿
    if (soilDo && soilPct < 0.1) soilPct = 0.1;

    // 烟雾 AO：★改为中值滤波（9 次采样取中值），抑制人体感应尖峰
    smokeRaw = readSmokeMedian();
    smokePct = smokeRaw * 100 / 4095;
    if (smokePct > 100) smokePct = 100;

    // ppm 计算：★预热 + 自动标定零点
    if (SMOKE_AUTO_CALIBIL) {
      if (!smokeCalibrated) {
        // 预热未结束：不标定、不报警，避免把漂移中的读数当基准
        if (millis() - warmupStartMs >= SMOKE_WARMUP_MS) {
          if (calibCnt == 0) calibStartMs = millis();
          calibSum += smokeRaw;
          calibCnt++;
          if (millis() - calibStartMs >= SMOKE_CALIB_MS) {
            smokeBase = calibSum / calibCnt;
            smokeCalibrated = true;
            Serial.print("烟雾零点标定完成，基准 ADC = ");
            Serial.println(smokeBase);
          }
        }
        smokePpm = 0;   // 预热/标定期间 ppm 强制为 0
      } else {
        int diff = smokeRaw - (int)smokeBase;
        if (diff < 0) diff = 0;
        smokePpm = diff * SMOKE_PPM_PER_ADC_X100 / 100;
        if (smokePpm > 999) smokePpm = 999;
      }
    } else {
      int diff = smokeRaw - SMOKE_ADC_CLEAN;
      if (diff < 0) diff = 0;
      smokePpm = diff * SMOKE_PPM_PER_ADC_X100 / 100;
      if (smokePpm > 999) smokePpm = 999;
    }

    // ★新增：报警状态机 = 预热屏蔽 + 连续确认消抖 + 滞回
    bool inWarmup = SMOKE_AUTO_CALIBIL && (millis() - warmupStartMs < SMOKE_WARMUP_MS);
    if (inWarmup) {
      smoke = false;
      smokeHiCnt = 0;
      smokeLoCnt = 0;
    } else {
      if (smokePpm >= SMOKE_PPM_THRESHOLD) {
        smokeHiCnt++;
        smokeLoCnt = 0;
        if (smokeHiCnt >= SMOKE_CONFIRM_TIMES) smoke = true;
      } else if (smokePpm <= SMOKE_PPM_CLEAR) {
        smokeLoCnt++;
        smokeHiCnt = 0;
        if (smokeLoCnt >= SMOKE_CONFIRM_TIMES) smoke = false;
      } else {
        // 35~50ppm 滞回区：保持原状态，计数归零
        smokeHiCnt = 0;
        smokeLoCnt = 0;
      }
    }

    alarm_flag = sw || flame || smoke;

    // ★消音按键：边沿检测 + 消抖。按下瞬间（LOW）切换静音状态。
    bool muteBtn = (digitalRead(MUTE_PIN) == LOW);
    if (muteBtn != muteBtnLast && (millis() - tMuteDebounce >= 50)) {
      tMuteDebounce = millis();
      if (muteBtn && !muteBtnLast) {       // 下降沿：按键刚被按下
        muted = !muted;                     // 切换静音（再按一次可恢复）
        Serial.println(muted ? "已消音：三个蜂鸣器静音" : "已恢复：蜂鸣器重新启用");
      }
      muteBtnLast = muteBtn;
    }

    // ★报警全部解除后自动复位静音，保证下一次报警能正常响
    if (!sw && !flame && !smoke && muted) {
      muted = false;
      Serial.println("报警已解除，自动恢复蜂鸣器");
    }

    // 蜂鸣器1（GPIO7）：人工开关触发，受消音控制
    setBuzzer(BUZZER_PIN, sw && !muted);

    // 蜂鸣器2（GPIO17）：火焰报警，受消音控制
    setBuzzer(BUZZER2_PIN, flame && !muted);

    // 蜂鸣器3（GPIO18）：烟雾报警，受消音控制
    setBuzzer(BUZZER3_PIN, smoke && !muted);
  }

  // ★温湿度读取：采用第六版写法（已验证读数正确）
  if (millis() - tDht >= 2000) {
    tDht = millis();
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t) && !isnan(h)) { temp = t; hum = h; }
    Serial.printf("温湿度 %.1fC/%.0f%% 火焰%d 光%d 烟雾ADC%d(基准%ld) %dppm%s 开关%d 火焰报警%d 烟雾报警%d | 雨滴AO%d DO%d %.1fmm | 土壤AO%d DO%d %.1f%% | 芯片温度%.1fC\n",
                  temp, hum, flame, lightOn, smokeRaw, smokeBase, smokePpm,
                  (SMOKE_AUTO_CALIBIL && millis() - warmupStartMs < SMOKE_WARMUP_MS) ? "[预热中]" : "",
                  sw, flame, smoke, rainRaw, rainDo, rainMm, soilRaw, soilDo, soilPct, espTemp);
  }
}