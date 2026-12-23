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
#define SMOKE_WARMUP_MS        60000L  // ★新增：预热 60 秒（可改 30000；设 0 则跳过预热）
#define SMOKE_AUTO_CALIBIL     true
#define SMOKE_CALIB_MS         3000L   // 预热结束后采集洁净空气基准的时长（原 2000 → 3000）
// 手动基准（SMOKE_AUTO_CALIBIL 为 false 时生效）：洁净空气的 ADC 读数
#define SMOKE_ADC_CLEAN        0
// 灵敏度：每 1 个 ADC 单位对应多少 ppm，放大 100 倍写整数
// 25 = 0.25 ppm/ADC；若读数变化不明显就调大（如 60），跳得太快就调小（如 10）
#define SMOKE_PPM_PER_ADC_X100 25
// 报警阈值（ppm）——新增蜂鸣器3（GPIO18）就是由这个值触发
#define SMOKE_PPM_THRESHOLD    50
// ★新增：滞回解除阈值（ppm）。低于此值才逐步解除报警，避免在 50ppm 附近反复跳变
#define SMOKE_PPM_CLEAR        35
// ★新增：连续确认次数（每 200ms 一次，5 次 ≈ 1 秒）。连续超标/恢复才改变报警状态，滤除瞬时尖峰
#define SMOKE_CONFIRM_TIMES    5

// ---------- 雨滴传感器参数（★新增） ----------
// 注意：常见雨滴检测板（YL-83/FC-37 类）AO 输出的是"表面导电/湿润程度"，
//       并非真正的降雨量（mm）。这里通过标定，把 ADC 变化线性映射成估算 mm。
//       要做成气象级精度需另行标定曲线，此值仅作相对参考。
// 雨滴模块 AO 电平方向：多数模块"水越多 AO 电压越低"（AO_LOW_ON_WET = true）
// 若你的模块相反（水越多 AO 越高），改成 false
#define RAIN_AO_LOW_ON_WET    true
// DO 有效电平：多数模块检测到雨时 DO 输出低电平（DO_ACTIVE_LOW = true）
#define RAIN_DO_ACTIVE_LOW    true
// AO 满量程标定：干燥时的 ADC 与"最大雨量"时的 ADC 差值对应 RAIN_MAX_MM
#define RAIN_DRY_ADC          4095   // 干燥（无水）时的 AO 读数（建议上电串口实测后填）
#define RAIN_WET_ADC          0      // 大量水时的 AO 读数（建议实测后填）
#define RAIN_MAX_MM           50.0   // 上述 ADC 区间对应的估算降雨量上限（mm）

// ---------- 土壤湿度传感器参数（★新增） ----------
// 常见土壤传感器（YL-69/FC-28 电阻式、或电容式 v1.2）测的是土壤导电性/介电常数，
// 反映的是"湿润程度"，并非气象/农学意义上的精确体积含水量。这里用两点标定
// 把 AO 电压线性映射成 0~100%（相对湿度），供相对参考。
// ★标定方法：串口观察 AO——把探头放干燥土/空气中记下读数填 SOIL_DRY_ADC，
//   插入湿透的土中记下读数填 SOIL_WET_ADC。两点谁大谁小都能自动兼容（极性无关）。
#define SOIL_DRY_ADC          4095   // 干燥状态 AO 读数（上电串口实测后填）
#define SOIL_WET_ADC          0      // 完全湿润状态 AO 读数（实测后填）
// DO 有效电平：LM393 比较器模块多在湿度超阈值时输出低电平
#define SOIL_DO_ACTIVE_LOW    true
// 湿度显示上限（%）
#define SOIL_PCT_MAX          100.0

// ---------- ESP32-S3 芯片自身温度 ----------
// 采样间隔：每 300ms 读一次，网页每 500ms 刷新，可看到实时变化
#define ESP_TEMP_SAMPLE_MS  300
// 网页高温提示阈值（℃）：仅改变文字颜色，不驱动任何外设
#define ESP_TEMP_WARN_C     65.0

// ---------- 状态呼吸灯参数（★新增） ----------
// 正常工作：LED 呼吸闪烁；系统故障：常亮（默认）或熄灭。
#define LED_FADE_MS     20      // 亮度每次变化的间隔（ms），越小越平滑
#define LED_BREATH_MS   3000    // 一次完整呼吸（暗→亮→暗）用时（ms）
#define LED_PWM_FREQ    1000    // PWM 频率（Hz）
#define LED_PWM_CH      0       // LEDC 通道 0（与蜂鸣器 tone 使用的通道不冲突）
// 故障时长亮(true) 还是熄灭(false)
#define LED_FAULT_SOLID true

// ---------- 人体红外传感器参数（★新增） ----------
// HC-SR501 / HC-SR505 检测到人体时 S 脚输出高电平（ACTIVE_HIGH=true）
// 若你的模块相反（检测到人为低电平），改成 false
#define PIR_ACTIVE_HIGH    true
// 上电稳定时间（ms）：HC-SR501 约 30~60 秒，HC-SR505 约 5 秒。
// 预热期间显示"预热中"、视为无人，避免刚上电误触发。
#define PIR_WARMUP_MS      30000L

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
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="theme-color" content="#04152f">
<title>ESP32-S3 环境监测指挥中心</title>
<style>
:root{--bg:#04132b;--panel:#071f43;--cyan:#16dfff;--blue:#168cff;--green:#19e5a1;--yellow:#ffc247;--red:#ff4f79;--text:#e8f8ff;--muted:#91bad7;--edge:rgba(27,190,255,.72)}
*{box-sizing:border-box}html,body{margin:0;min-height:100%;font-family:"Microsoft YaHei","PingFang SC",Arial,sans-serif;color:var(--text);background:#031329}
body{background:radial-gradient(ellipse at 50% 0%,#0a3560 0,#061c3b 42%,#020e20 100%);overflow-x:hidden}
body:before{content:"";position:fixed;inset:0;pointer-events:none;opacity:.23;background-image:linear-gradient(rgba(26,151,225,.15) 1px,transparent 1px),linear-gradient(90deg,rgba(26,151,225,.15) 1px,transparent 1px);background-size:34px 34px;mask-image:linear-gradient(#000,transparent 95%)}
.shell{position:relative;z-index:1;min-height:100vh;padding-left:100px}
.sidebar{position:fixed;z-index:5;left:0;top:0;bottom:0;width:100px;background:linear-gradient(180deg,rgba(4,26,55,.98),rgba(2,15,34,.98));border-right:1px solid #0878b966;display:flex;flex-direction:column;align-items:center;padding:96px 9px 18px;gap:13px}
.nav{width:80px;min-height:81px;border:1px solid transparent;border-radius:13px;color:#a8c8e4;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:7px;font-size:12px;text-decoration:none;transition:.2s}
.nav .ico{font-size:27px;line-height:1;text-shadow:0 0 13px #19cfff}.nav.active,.nav:hover{color:#fff;background:linear-gradient(145deg,#0a67a9aa,#083c79aa);border-color:#18caff77;box-shadow:0 0 20px #00aaff35,inset 0 0 18px #00aaff20}
.topbar{height:78px;margin-left:-100px;padding:0 24px 0 22px;display:grid;grid-template-columns:260px 1fr 330px;align-items:center;gap:12px;background:linear-gradient(90deg,rgba(2,15,34,.98),rgba(5,32,67,.94),rgba(2,15,34,.98));border-bottom:1px solid #0788c477;box-shadow:0 8px 28px #00112688;position:relative}
.topbar:after{content:"";position:absolute;bottom:-1px;left:28%;right:28%;height:2px;background:linear-gradient(90deg,transparent,var(--cyan),transparent);box-shadow:0 0 18px var(--cyan)}
.brand{display:flex;align-items:center;gap:12px}.brand-logo{width:47px;height:47px;border:2px solid #16cfff;border-radius:12px;display:grid;place-items:center;color:#42eaff;font-size:27px;text-shadow:0 0 15px #00cfff;box-shadow:0 0 18px #00cfff55,inset 0 0 14px #00cfff33}
.brand b{font-size:19px;letter-spacing:1px}.brand small{display:block;color:#91b8d5;font-size:10px;margin-top:4px;white-space:nowrap}
.heading{text-align:center}.heading h1{font-size:clamp(20px,2.2vw,32px);font-style:italic;letter-spacing:2px;margin:0;color:#e4fbff;text-shadow:0 0 9px #20cfff,0 0 22px #008cff;font-weight:900}.heading div{font-size:13px;color:#9dddf6;letter-spacing:4px;margin-top:5px}
.top-right{display:flex;justify-content:flex-end;align-items:center;gap:12px}.sys-pill,.clock{border:1px solid #087ebc66;background:#06234a;border-radius:22px;padding:9px 14px;font-size:12px;white-space:nowrap}.sys-pill{color:var(--green)}.sys-pill i{display:inline-block;width:8px;height:8px;border-radius:50%;background:var(--green);box-shadow:0 0 12px var(--green);margin-right:7px}.clock{color:#d6efff}
main{padding:18px 22px 24px;max-width:2200px;margin:auto}
.top-metrics{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:16px}
.metric{height:166px;position:relative;overflow:hidden;border:1px solid #11bfffa8;border-radius:20px;padding:18px 20px;background:linear-gradient(135deg,rgba(6,41,83,.97),rgba(4,24,54,.97));box-shadow:0 0 14px #00bfff22,inset 0 0 25px #007dff1c;clip-path:polygon(0 15px,15px 0,calc(100% - 18px) 0,100% 18px,100% 100%,0 100%)}
.metric:before{content:"";position:absolute;inset:0;background:linear-gradient(115deg,transparent 25%,#1cdfff12 50%,transparent 70%);transform:translateX(-100%);animation:shine 7s infinite}
@keyframes shine{55%,100%{transform:translateX(100%)}}
.metric:after{content:"";position:absolute;left:20px;right:20px;bottom:0;height:2px;background:linear-gradient(90deg,transparent,var(--cyan),transparent);box-shadow:0 0 12px var(--cyan)}
.metric-row{display:flex;align-items:center;gap:15px;position:relative;z-index:1}.metric-icon{width:62px;height:76px;display:grid;place-items:center;font-size:44px;color:#31e7ff;text-shadow:0 0 17px #00dfff;flex:none}.metric:nth-child(3) .metric-icon{color:#ffc247;text-shadow:0 0 18px #ffb323}.metric:nth-child(4) .metric-icon{color:#22dfff}
.metric-label{font-size:14px;color:#c4e6fa;margin-bottom:15px}.metric-value{font-size:32px;font-weight:900;text-shadow:0 0 13px #42cfff55;white-space:nowrap}.unit{font-size:13px;color:#a9d2eb;margin-left:5px}.metric-note{position:absolute;left:31px;bottom:24px;color:#9bc6df;font-size:12px;z-index:2}.metric-note:before{content:"";display:inline-block;width:8px;height:8px;border-radius:50%;background:var(--green);box-shadow:0 0 9px var(--green);margin-right:9px}.spark{position:absolute;right:12px;bottom:12px;width:48%;height:56px;opacity:.8}.spark path{fill:none;stroke:#14dfff;stroke-width:2.2;filter:drop-shadow(0 0 5px #00dfff)}.metric:nth-child(2) .spark path{stroke:#168fff}.metric:nth-child(3) .spark path{stroke:#987aff}.metric:nth-child(4) .spark path{stroke:#16e7ff}
.smoke-card .smoke-art{position:absolute;right:8px;top:12px;font-size:61px;opacity:.27;filter:drop-shadow(0 0 13px #69dcff);animation:smoke 3s ease-in-out infinite}@keyframes smoke{50%{transform:translateY(-8px);opacity:.42}}
.smoke-bar{position:absolute;left:27px;right:27px;bottom:15px;height:8px;background:#173c62;border-radius:9px;overflow:hidden}.smoke-bar i{display:block;height:100%;width:40%;border-radius:9px;background:linear-gradient(90deg,#00baff,#20f5ff);box-shadow:0 0 12px #00dfff}
.section-grid{display:grid;grid-template-columns:1.06fr 1fr;gap:16px;margin-top:17px}
.panel{min-width:0;border:1px solid #0db9f4a8;border-radius:20px;background:linear-gradient(145deg,rgba(5,31,67,.97),rgba(3,22,49,.97));box-shadow:0 0 17px #00aaff22,inset 0 0 22px #007dff12;position:relative;overflow:hidden}
.panel:before{content:"";position:absolute;inset:0;pointer-events:none;border-radius:20px;background:linear-gradient(130deg,#22dfff10,transparent 35%,transparent 75%,#158cff0c)}
.panel-head{height:51px;padding:0 21px;display:flex;align-items:center;border-bottom:1px solid #0b7bb755;color:#9ceaff;font-size:17px;font-weight:800;gap:9px}.panel-head .head-icon{font-size:20px;color:#24dfff;text-shadow:0 0 12px #00dfff}.panel-head .status{margin-left:auto;font-size:11px;border-radius:15px;padding:6px 12px;background:#0a694c;color:#4dffc0;box-shadow:0 0 12px #00e99b33}
.security-content{padding:19px 18px 18px;display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:10px;min-height:236px;align-items:center}
.security-unit{text-align:center;min-width:0}.ring{width:105px;height:105px;margin:0 auto 12px;border-radius:50%;display:grid;place-items:center;position:relative;border:4px solid #0b548a;border-top-color:#21dfff;border-bottom-color:#138bce;box-shadow:0 0 15px #00bfff55,inset 0 0 18px #00bfff22;animation:rotateRing 10s linear infinite}
.ring:before{content:"";position:absolute;inset:7px;border:1px dashed #19bfff99;border-radius:50%}.ring:after{content:"";position:absolute;left:50%;top:-7px;width:5px;height:5px;background:#a8f7ff;border-radius:50%;box-shadow:0 0 10px #00eaff}
@keyframes rotateRing{to{transform:rotate(360deg)}}.ring-icon{font-size:37px;color:#29e7ff;text-shadow:0 0 18px #00dfff;animation:counter 10s linear infinite}@keyframes counter{to{transform:rotate(-360deg)}}
.security-unit.active .ring{border-color:#a42c52;border-top-color:#ff5278;box-shadow:0 0 20px #ff315b77,inset 0 0 18px #ff315b33}.security-unit.active .ring-icon{color:#ff6589;text-shadow:0 0 18px #ff315b}
.sec-name{font-size:14px;font-weight:800;color:#e5f7ff}.sec-state{font-size:11px;color:#91c5df;margin-top:6px}.platform{width:112px;height:10px;margin:9px auto 0;border-radius:50%;background:radial-gradient(ellipse,#0bbcff88,#063b6a33 68%,transparent 72%);box-shadow:0 5px 10px #00aaff33}
.security-bottom{height:4px;margin:0 24px 14px;background:linear-gradient(90deg,transparent,#0d8bc8,#20dfff,#0d8bc8,transparent);box-shadow:0 0 12px #00cfff}
.devices-panel .device-grid{padding:13px;display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:10px}
.device{min-height:75px;padding:9px 9px;border:1px solid #168dbb88;border-radius:14px;background:linear-gradient(135deg,#0b4262aa,#082647dd);display:flex;align-items:center;gap:9px;box-shadow:inset 0 0 12px #00cfff0b;transition:.2s}
.device:hover{border-color:#22e4ff;box-shadow:0 0 13px #00cfff33}.device-icon{width:39px;height:39px;flex:none;border-radius:11px;background:#06dca51c;color:#28e9bd;display:grid;place-items:center;font-size:22px;text-shadow:0 0 10px currentColor}.device:nth-child(6) .device-icon{color:#ffc04c;background:#ffc04c1b}.device-text{min-width:0}.device-name{font-size:11px;color:#d4edfc;line-height:1.45}.device-pin{font-size:10px;color:#a1c5db}.device-state{font-size:11px;color:#35f2ad;font-weight:800;margin-top:3px;white-space:nowrap}.device-state.warn{color:#ffc14e}.device-state.bad{color:#ff6d89}
.bottom-grid{display:grid;grid-template-columns:1.8fr 1fr;gap:16px;margin-top:16px}
.chart-panel{min-height:270px}.chart-tools{margin-left:auto;display:flex;align-items:center;gap:8px}.chart-tab{border:1px solid #1a75a5;background:#08264b;color:#bddff3;border-radius:16px;padding:5px 13px;font-size:11px;cursor:pointer}.chart-tab.active{background:linear-gradient(90deg,#05aee6,#14d9ee);color:#00203a;border-color:#35eaff;box-shadow:0 0 12px #00dfff66}.chart-select{border:1px solid #1877a6;background:#08284f;color:#d5efff;border-radius:9px;padding:7px 10px;font-size:11px}
#trend{width:100%;height:218px;display:block}
.overview-content{min-height:218px;padding:10px 14px;display:grid;grid-template-columns:1.25fr .8fr;align-items:center;gap:8px}
.globe-wrap{height:200px;position:relative;display:grid;place-items:center;overflow:hidden}.globe{width:min(185px,90%);aspect-ratio:1;border-radius:50%;position:relative;overflow:hidden;background:radial-gradient(circle at 35% 28%,#7defff 0,#1289d5 18%,#07508f 48%,#031d4b 72%);box-shadow:0 0 17px #00bfff,0 0 43px #007bff77,inset -20px -10px 30px #00102e}
.globe:before{content:"";position:absolute;inset:-5%;border-radius:50%;background:repeating-linear-gradient(0deg,transparent 0 19px,#52dfff66 20px,#52dfff66 21px,transparent 22px),repeating-linear-gradient(90deg,transparent 0 25px,#52dfff55 26px,#52dfff55 27px,transparent 28px);transform:rotate(-18deg);opacity:.75}
.globe:after{content:"";position:absolute;inset:0;border-radius:50%;background:radial-gradient(ellipse at 28% 28%,#a6f8ff99,transparent 30%),linear-gradient(110deg,transparent 40%,#9ceaff22 55%,transparent 70%)}
.continent{position:absolute;z-index:1;inset:15% 13%;opacity:.8;background:#4cd5e4;clip-path:polygon(15% 8%,35% 0,45% 15%,63% 11%,75% 28%,67% 39%,82% 48%,67% 58%,61% 77%,47% 83%,38% 67%,24% 62%,18% 43%,5% 35%);filter:drop-shadow(0 0 6px #6af4ff);transform:rotate(-15deg)}
.orbit{position:absolute;width:115%;height:45%;border:2px solid #24dfff99;border-radius:50%;transform:rotate(-18deg);box-shadow:0 0 10px #00cfff55}.orbit.two{width:125%;height:55%;transform:rotate(22deg);border-color:#148dff88}
.orbit-dot{position:absolute;z-index:3;width:8px;height:8px;border-radius:50%;background:#b8fbff;box-shadow:0 0 13px #00eaff;animation:orbit 8s linear infinite}@keyframes orbit{to{transform:rotate(360deg) translateX(100px) rotate(-360deg)}}
.overview-list{display:flex;flex-direction:column;gap:13px}.overview-item{display:flex;align-items:center;gap:10px}.overview-icon{width:32px;height:32px;display:grid;place-items:center;border-radius:9px;background:#0879a833;color:#39e8ff;font-size:19px}.overview-label{font-size:11px;color:#a7c9df}.overview-value{font-size:16px;font-weight:800;color:#f0fbff;margin-top:2px}
.footer{text-align:center;color:#638ca9;font-size:10px;padding:16px 0 3px;letter-spacing:1px}
@media(max-width:1250px){.top-metrics{grid-template-columns:repeat(2,minmax(0,1fr))}.section-grid{grid-template-columns:1fr}.bottom-grid{grid-template-columns:1fr}.topbar{grid-template-columns:200px 1fr 260px}.metric{height:155px}}
@media(max-width:700px){.shell{padding-left:0;padding-bottom:65px}.sidebar{top:auto;right:0;bottom:0;width:100%;height:62px;padding:4px 6px;flex-direction:row;justify-content:space-around;gap:2px;border-right:0;border-top:1px solid #0878b966}.nav{width:auto;min-width:55px;min-height:52px;gap:3px;font-size:10px}.nav .ico{font-size:20px}.topbar{height:auto;min-height:78px;margin-left:0;padding:9px 12px;grid-template-columns:1fr auto;gap:6px}.brand{grid-column:1;grid-row:1}.brand-logo{width:37px;height:37px;font-size:21px}.brand b{font-size:15px}.brand small{font-size:8px}.heading{grid-column:1/-1;grid-row:2}.heading h1{font-size:17px}.heading div{font-size:10px}.top-right{grid-column:2;grid-row:1;flex-direction:column;gap:4px}.sys-pill,.clock{font-size:9px;padding:5px 8px}main{padding:12px 10px}.top-metrics{gap:9px}.metric{height:143px;padding:12px}.metric-icon{width:42px;font-size:32px}.metric-label{font-size:11px;margin-bottom:10px}.metric-value{font-size:24px}.metric-note{left:14px;bottom:19px;font-size:10px}.smoke-bar{left:14px;right:14px;bottom:10px}.section-grid{gap:10px;margin-top:10px}.panel-head{height:44px;padding:0 12px;font-size:14px}.security-content{padding:15px 5px;gap:3px;min-height:190px}.ring{width:75px;height:75px}.ring-icon{font-size:27px}.sec-name{font-size:11px}.sec-state{font-size:9px}.devices-panel .device-grid{padding:8px;gap:6px}.device{padding:7px 5px;min-height:72px;gap:6px}.device-icon{width:28px;height:28px;font-size:16px}.device-name{font-size:9px}.device-pin{font-size:8px}.device-state{font-size:9px}.bottom-grid{gap:10px;margin-top:10px}.chart-tools{gap:4px}.chart-tab{padding:4px 7px;font-size:9px}.chart-select{padding:5px;font-size:9px}.chart-panel{min-height:235px}#trend{height:190px}.overview-content{grid-template-columns:1fr 1fr;padding:6px}.globe-wrap{height:160px}.overview-list{gap:8px}.overview-icon{width:26px;height:26px;font-size:15px}.overview-label{font-size:9px}.overview-value{font-size:13px}}
</style>
</head>
<body>
<div class="shell">
<aside class="sidebar">
 <a class="nav active" href="#home"><span class="ico">⌂</span>首页</a>
 <a class="nav" href="#monitor"><span class="ico">◈</span>实时监测</a>
 <a class="nav" href="#devices"><span class="ico">⚙</span>系统设置</a>
 <a class="nav" href="#history"><span class="ico">▧</span>历史数据</a>
 <a class="nav" href="#overview"><span class="ico">▣</span>设备信息</a>
</aside>
<header class="topbar" id="home">
 <div class="brand"><div class="brand-logo">▣</div><div><b>ESP32-S3</b><small>Smart Environmental Monitor</small></div></div>
 <div class="heading"><h1>ENVIRONMENT MONITORING</h1><div>▰▰　智能环境监测系统　▰▰</div></div>
 <div class="top-right"><div class="sys-pill" id="sysPill"><i></i>系统运行正常</div><div class="clock" id="clock">◷ --</div></div>
</header>
<main>
<section class="top-metrics" id="monitor">
 <article class="metric"><div class="metric-row"><div class="metric-icon">♨</div><div><div class="metric-label">环境温度</div><div class="metric-value"><span id="temperature">--</span><span class="unit">℃</span></div></div></div><div class="metric-note" id="tempNote">实时监测中</div><svg class="spark" viewBox="0 0 180 60"><path d="M0 48 C25 48 25 42 45 45 S70 25 88 35 S115 20 132 27 S160 8 180 12"/></svg></article>
 <article class="metric"><div class="metric-row"><div class="metric-icon">♦</div><div><div class="metric-label">环境湿度</div><div class="metric-value"><span id="humidity">--</span><span class="unit">%</span></div></div></div><div class="metric-note">实时湿度监测中</div><svg class="spark" viewBox="0 0 180 60"><path d="M0 49 C22 44 28 48 44 40 S67 47 83 32 S105 42 126 22 S154 34 180 8"/></svg></article>
 <article class="metric"><div class="metric-row"><div class="metric-icon">☼</div><div><div class="metric-label">光照状态</div><div class="metric-value" id="light">--</div></div></div><div class="metric-note" id="lightNote">光照传感器监测</div><svg class="spark" viewBox="0 0 180 60"><path d="M0 49 C20 44 29 51 45 40 S70 47 88 34 S112 43 132 26 S160 28 180 8"/></svg></article>
 <article class="metric smoke-card"><div class="smoke-art">♨</div><div class="metric-row"><div class="metric-icon">▣</div><div><div class="metric-label">烟雾传感器 ADC</div><div class="metric-value"><span id="smokeValue">--</span><span class="unit">ADC</span></div></div></div><div class="metric-note" id="smokeNote">传感器预热中...</div><div class="smoke-bar"><i id="smokeBar"></i></div></article>
</section>

<section class="section-grid">
 <article class="panel">
  <div class="panel-head"><span class="head-icon">⬟</span>系统安全状态<span class="status" id="securityStatus">● 系统正常</span></div>
  <div class="security-content">
   <div class="security-unit" id="manualUnit"><div class="ring"><span class="ring-icon">✓</span></div><div class="sec-name">人工紧急开关</div><div class="sec-state" id="manualState">未触发</div><div class="platform"></div></div>
   <div class="security-unit" id="fireUnit"><div class="ring"><span class="ring-icon">♨</span></div><div class="sec-name">火焰报警</div><div class="sec-state" id="fireState">未检测到火焰</div><div class="platform"></div></div>
   <div class="security-unit" id="smokeUnit"><div class="ring"><span class="ring-icon">♟</span></div><div class="sec-name">烟雾报警</div><div class="sec-state" id="smokeAlarmState">未检测到烟雾</div><div class="platform"></div></div>
  </div>
  <div class="security-bottom"></div>
  <div style="padding:0 18px 13px;font-size:11px;color:#8fbad4;line-height:1.9">
   蜂鸣器1 GPIO7：<b id="buzzer1" style="color:#39edb0">未鸣响</b>　蜂鸣器2 GPIO17：<b id="buzzer2" style="color:#39edb0">未鸣响</b><br>
   蜂鸣器3 GPIO18：<b id="buzzer3" style="color:#39edb0">未鸣响</b>　消音状态 GPIO21：<b id="muted" style="color:#39edb0">正常（未消音）</b>
  </div>
 </article>
 <article class="panel devices-panel" id="devices">
  <div class="panel-head"><span class="head-icon">⚙</span>设备运行状态</div>
  <div class="device-grid">
   <div class="device"><div class="device-icon">♨</div><div class="device-text"><div class="device-name">火焰传感器</div><div class="device-pin">GPIO 6</div><div class="device-state" id="devFire">运行正常</div></div></div>
   <div class="device"><div class="device-icon">◉</div><div class="device-text"><div class="device-name">人工紧急开关</div><div class="device-pin">GPIO 15</div><div class="device-state" id="devSwitch">运行正常</div></div></div>
   <div class="device"><div class="device-icon">◖</div><div class="device-text"><div class="device-name">蜂鸣器</div><div class="device-pin">GPIO 7</div><div class="device-state" id="devBuzzer">运行正常</div></div></div>
   <div class="device"><div class="device-icon">♨</div><div class="device-text"><div class="device-name">ESP32-S3 芯片传感器</div><div class="device-pin">内部温度</div><div class="device-state" id="devCpu">温度正常</div></div></div>
   <div class="device"><div class="device-icon">◖</div><div class="device-text"><div class="device-name">烟雾报警蜂鸣器</div><div class="device-pin">GPIO 18</div><div class="device-state" id="devSmokeBuzzer">运行正常</div></div></div>
   <div class="device"><div class="device-icon">☁</div><div class="device-text"><div class="device-name">雨滴传感器</div><div class="device-pin">AO 3 / DO 8</div><div class="device-state" id="devRain">等待数据</div></div></div>
   <div class="device"><div class="device-icon">♧</div><div class="device-text"><div class="device-name">土壤湿度传感器</div><div class="device-pin">AO 10 / DO 9</div><div class="device-state" id="devSoil">等待数据</div></div></div>
   <div class="device"><div class="device-icon">♧</div><div class="device-text"><div class="device-name">状态呼吸灯</div><div class="device-pin">GPIO 11</div><div class="device-state">正常运行（LED 呼吸）</div></div></div>
   <div class="device"><div class="device-icon">♙</div><div class="device-text"><div class="device-name">人体红外传感器</div><div class="device-pin">S 脚 GPIO 14</div><div class="device-state" id="devPir">运行正常</div></div></div>
  </div>
 </article>
</section>

<section class="bottom-grid">
 <article class="panel chart-panel" id="history">
  <div class="panel-head"><span class="head-icon">⌁</span>环境变化趋势
   <div class="chart-tools"><button class="chart-tab active" data-series="temp">温度</button><button class="chart-tab" data-series="hum">湿度</button><button class="chart-tab" data-series="cpu">CPU</button><button class="chart-tab" data-series="soil">土壤</button></div>
   <select class="chart-select" id="rangeSelect"><option value="20">近 1 小时</option><option value="40">近 2 小时</option><option value="60">近 6 小时</option></select>
  </div>
  <canvas id="trend"></canvas>
 </article>
 <article class="panel" id="overview">
  <div class="panel-head"><span class="head-icon">◉</span>环境概览</div>
  <div class="overview-content">
   <div class="globe-wrap"><div class="orbit"></div><div class="orbit two"></div><div class="globe"><div class="continent"></div></div><div class="orbit-dot"></div></div>
   <div class="overview-list">
    <div class="overview-item"><div class="overview-icon">♨</div><div><div class="overview-label">芯片温度</div><div class="overview-value"><span id="cpuTemp">--</span> ℃</div></div></div>
    <div class="overview-item"><div class="overview-icon">♦</div><div><div class="overview-label">降雨量</div><div class="overview-value"><span id="rainMm">--</span> mm</div></div></div>
    <div class="overview-item"><div class="overview-icon">♧</div><div><div class="overview-label">土壤湿度</div><div class="overview-value"><span id="soilPct">--</span> %</div></div></div>
    <div class="overview-item"><div class="overview-icon">▣</div><div><div class="overview-label">烟雾浓度</div><div class="overview-value"><span id="smokePpm">--</span> ppm</div></div></div>
    <div class="overview-item"><div class="overview-icon">♙</div><div><div class="overview-label">人体感应</div><div class="overview-value" id="pirState">--</div></div></div>
   </div>
  </div>
 </article>
</section>
<div class="footer">ESP32-S3 SMART ENVIRONMENT MONITORING SYSTEM　|　REAL-TIME SENSOR DATA</div>
</main>
</div>
<script>
const $=id=>document.getElementById(id);
const historyData={temp:[],hum:[],cpu:[],soil:[]};let currentSeries="temp";
function setText(id,v){const e=$(id);if(e)e.textContent=v}
function stateClass(id,kind){const e=$(id);if(!e)return;e.className="device-state"+(kind?" "+kind:"")}
function setUnit(id,active){const e=$(id);if(e)e.classList.toggle("active",!!active)}
function updateUI(d){
 setText("temperature",Number(d.t).toFixed(1));setText("humidity",Number(d.h).toFixed(1));
 setText("light",d.light||"--");setText("lightNote",d.light==="昏暗"?"去前光照较弱":"光照充足");
 const raw=Number(String(d.smoke||"0").split(" ")[0]);setText("smokeValue",raw);setText("smokePpm",d.smokePpm);
 $("smokeBar").style.width=Math.max(2,Math.min(100,raw/4095*100))+"%";
 setText("smokeNote",d.smokeWarm?"传感器预热中...":(d.smokeOk?"传感器状态正常":"检测到烟雾"));
 setText("cpuTemp",Number(d.espTemp).toFixed(1));setText("soilPct",Number(d.soilPct).toFixed(1));setText("rainMm",Number(d.rainMm).toFixed(1));
 setText("pirState",d.pirWarm?"预热中":(d.pir?"检测到人体":"未检测到人体"));
 const danger=!!d.sw||!!d.alarm||!d.smokeOk;
 setText("securityStatus",danger?"⚠ 检测到报警":"● 系统正常");
 $("securityStatus").style.background=danger?"#78233f":"#0a694c";$("securityStatus").style.color=danger?"#ff9bb1":"#4dffc0";
 $("sysPill").innerHTML=d.sysFault?'<i style="background:#ff5278"></i>系统异常':'<i></i>系统运行正常';
 setUnit("manualUnit",d.sw);setUnit("fireUnit",d.alarm);setUnit("smokeUnit",!d.smokeOk);
 setText("manualState",d.sw?"紧急开关已触发":"未触发");setText("fireState",d.alarm?"检测到火焰":"未检测到火焰");setText("smokeAlarmState",d.smokeOk?"未检测到烟雾":"检测到烟雾");
 setText("buzzer1",d.buzzer?"鸣响":"未鸣响");setText("buzzer2",d.buzzer2?"鸣响":"未鸣响");setText("buzzer3",d.buzzer3?"鸣响":"未鸣响");setText("muted",d.muted?"已消音":"正常（未消音）");
 setText("devFire",d.fireOk?"运行正常":"检测到火焰");stateClass("devFire",d.fireOk?"":"bad");
 setText("devSwitch",d.sw?"紧急开关触发":"运行正常");stateClass("devSwitch",d.sw?"bad":"");
 setText("devBuzzer",d.buzzer?"正在鸣响":"运行正常");setText("devSmokeBuzzer",d.buzzer3?"正在鸣响":"运行正常");
 setText("devCpu",Number(d.espTemp)>60?"温度偏高":"温度正常");stateClass("devCpu",Number(d.espTemp)>60?"warn":"");
 setText("devRain",d.rainDo?"检测到降雨":"未检测到降雨");stateClass("devRain",d.rainDo?"warn":"");
 setText("devSoil",Number(d.soilPct).toFixed(1)+"%"+(d.soilDo?" · 超阈值":""));stateClass("devSoil",d.soilDo?"warn":"");
 setText("devPir",d.pirWarm?"预热中":(d.pir?"检测到人体":"运行正常"));stateClass("devPir",d.pir?"warn":"");
 const now={temp:Number(d.t),hum:Number(d.h),cpu:Number(d.espTemp),soil:Number(d.soilPct)};
 Object.keys(now).forEach(k=>{if(Number.isFinite(now[k])){historyData[k].push(now[k]);if(historyData[k].length>60)historyData[k].shift()}});
 drawChart();
}
async function poll(){try{const r=await fetch("/data",{cache:"no-store"});if(!r.ok)throw Error(r.status);const d=await r.json();updateUI(d);}catch(e){}}
function drawChart(){
 const c=$("trend"),ctx=c.getContext("2d"),rect=c.getBoundingClientRect(),w=Math.max(300,rect.width),h=Math.max(180,rect.height),ratio=window.devicePixelRatio||1;
 c.width=w*ratio;c.height=h*ratio;ctx.setTransform(ratio,0,0,ratio,0,0);ctx.clearRect(0,0,w,h);
 const pad={l:42,r:16,t:15,b:28},pw=w-pad.l-pad.r,ph=h-pad.t-pad.b;
 ctx.font="11px Arial";ctx.strokeStyle="rgba(80,160,210,.18)";ctx.fillStyle="#9bbbd2";ctx.lineWidth=1;
 for(let i=0;i<=4;i++){let y=pad.t+ph*i/4;ctx.beginPath();ctx.moveTo(pad.l,y);ctx.lineTo(w-pad.r,y);ctx.stroke();ctx.fillText(String(Math.round((4-i)*25))+(currentSeries==="temp"||currentSeries==="cpu"?"℃":"%"),5,y+4)}
 const arr=historyData[currentSeries];if(arr.length<2)return;
 const max=currentSeries==="temp"?50:currentSeries==="cpu"?100:100,min=0;
 const pts=arr.map((v,i)=>({x:pad.l+i/(Math.max(1,arr.length-1))*pw,y:pad.t+ph-(Math.max(min,Math.min(max,v))-min)/(max-min)*ph}));
 const grad=ctx.createLinearGradient(0,pad.t,0,h-pad.b);grad.addColorStop(0,"rgba(0,220,255,.28)");grad.addColorStop(1,"rgba(0,130,255,0)");
 ctx.beginPath();pts.forEach((p,i)=>i?ctx.lineTo(p.x,p.y):ctx.moveTo(p.x,p.y));ctx.lineTo(pts[pts.length-1].x,h-pad.b);ctx.lineTo(pts[0].x,h-pad.b);ctx.closePath();ctx.fillStyle=grad;ctx.fill();
 ctx.beginPath();pts.forEach((p,i)=>i?ctx.lineTo(p.x,p.y):ctx.moveTo(p.x,p.y));ctx.strokeStyle=currentSeries==="cpu"?"#ffad56":currentSeries==="soil"?"#78e66b":currentSeries==="hum"?"#319dff":"#20e5ff";ctx.lineWidth=2.7;ctx.shadowColor=ctx.strokeStyle;ctx.shadowBlur=9;ctx.stroke();ctx.shadowBlur=0;
 const p=pts[pts.length-1];ctx.beginPath();ctx.arc(p.x,p.y,4,0,Math.PI*2);ctx.fillStyle="#bafaff";ctx.fill();ctx.strokeStyle="#12dfff";ctx.lineWidth=2;ctx.stroke();
}
document.querySelectorAll(".chart-tab").forEach(b=>b.addEventListener("click",()=>{document.querySelectorAll(".chart-tab").forEach(x=>x.classList.remove("active"));b.classList.add("active");currentSeries=b.dataset.series;drawChart()}));
$("rangeSelect").addEventListener("change",e=>{const n=Number(e.target.value);Object.keys(historyData).forEach(k=>historyData[k]=historyData[k].slice(-n));drawChart()});
document.querySelectorAll(".nav").forEach(a=>a.addEventListener("click",()=>{document.querySelectorAll(".nav").forEach(x=>x.classList.remove("active"));a.classList.add("active")}));
function clock(){setText("clock","◷ "+new Date().toLocaleString("zh-CN",{hour12:false}))}
window.addEventListener("resize",drawChart);clock();setInterval(clock,1000);poll();setInterval(poll,1000);
</script>
</body></html>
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
    sw     = (digitalRead(SW_PIN) == LOW);
    flame  = isActive(FLAME_PIN, FLAME_ACTIVE_LOW);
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
    setBuzzer(BUZZER_PIN,  sw && !muted);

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