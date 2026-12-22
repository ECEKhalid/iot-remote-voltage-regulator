/*
  IoT-Based Remote Voltage Regulator
  ESP32 + Telegram bot + 4-digit 7-segment display (3641BS, common anode)

  Hardware (final values):
    D25 (GPIO25) -> R1 1k -> Base of NPN (2N2222 / BC547)
    C1 470uF (+ to Base, - to GND)
    Collector -> VIN (5V), Emitter = OUT (Vout)
    R2 10k bleeder  : OUT -> GND
    R3 10k + R4 10k : OUT -> M -> GND   (divider /2)
    R5 1k           : M -> D34 (ADC1)
    3641BS display  : segments a,b,c,d,e,f,g,dp -> D13,D14,D27,D33,D32,D23,D19,D18
                      digit 1,2,3 anodes -> 220 ohm -> D16,D17,D21   (digit 4 unused)
    Relay (optional): IN -> D26

  Libraries (Library Manager):
    - UniversalTelegramBot (Brian Lough)
    - ArduinoJson  (version 6.x, e.g. 6.21.5)
  Board: ESP32 Dev Module (esp32 core by Espressif)
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <UniversalTelegramBot.h>
#include <ArduinoJson.h>

// ======================= USER SETTINGS =======================
// Wi-Fi name/password, bot token and chat ID live in secrets.h, which is not
// committed. Copy secrets.example.h to secrets.h and fill in your own values.
#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "secrets.h not found: copy secrets.example.h to secrets.h and fill in your values"
#endif

const char* WIFI_SSID = SECRET_WIFI_SSID;       // 2.4 GHz network only
const char* WIFI_PASS = SECRET_WIFI_PASS;
const char* BOT_TOKEN = SECRET_BOT_TOKEN;
String      CHAT_ID   = SECRET_CHAT_ID;         // leave empty at first: the bot replies with your chat ID

#define USE_RELAY          0      // set to 1 if a relay module is connected to D26
#define RELAY_ACTIVE_HIGH  0      // most relay modules are active LOW

// ======================= PINS =======================
const int PWM_PIN   = 25;
const int ADC_PIN   = 34;
const int RELAY_PIN = 26;

// ======================= CIRCUIT / CONTROL CONSTANTS =======================
const uint32_t PWM_FREQ = 5000;       // Hz
const uint8_t  PWM_BITS = 12;
const uint32_t PWM_MAX  = (1u << PWM_BITS) - 1;   // 4095

const float VDD       = 3.3f;     // ESP32 PWM high level
const float VBE_EST   = 0.65f;    // estimated base-emitter drop (feed-forward only)
const float VSET_MAX  = 2.4f;     // maximum allowed set voltage
const float DIV_RATIO = 2.0f;     // (R3+R4)/R4
const float DUTY_MAX  = 0.95f;    // safety limit (about 2.5 V at the output)

const float    KI              = 0.015f;  // integral gain (low = calm and stable)
const uint32_t CTRL_PERIOD_MS  = 250;
const uint32_t HOLD_MS         = 2500;    // integrator paused after a set-point change (about 5 tau)
const float    LOCK_IN         = 0.012f;  // volts: inside this error the output is frozen (rock steady)
const float    LOCK_OUT        = 0.025f;  // volts: correction resumes only if the error grows beyond this
const float    VOUT_FILTER     = 0.15f;   // smoothing of the measured voltage (0..1, lower = smoother)

const float    ALERT_ABS     = 0.05f;     // volts
const float    ALERT_REL     = 0.05f;     // 5 %
const uint32_t SETTLE_MS     = 6000;      // no alerts for this long after a change
const uint32_t ALERT_HOLD_MS = 5000;      // error must persist this long before alerting
const uint32_t BOT_POLL_MS   = 1500;

// ======================= SHARED STATE =======================
volatile bool     g_enabled  = false;
volatile float    g_vset     = 0.0f;
volatile float    g_vout     = 0.0f;
volatile float    g_duty     = 0.0f;
volatile float    g_cal      = 1.0f;      // ADC calibration factor (compare with multimeter)
volatile bool     g_resetFF  = false;
volatile uint32_t g_lastChange = 0;
volatile bool     g_load     = false;

// ======================= OBJECTS =======================
WiFiClientSecure secured;
UniversalTelegramBot bot(BOT_TOKEN, secured);

uint32_t lastPoll = 0;
uint32_t badSince = 0;
bool     alertSent = false;

// ======================= PWM =======================
void pwmSetup() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PWM_PIN, PWM_FREQ, PWM_BITS);
  ledcWrite(PWM_PIN, 0);
#else
  ledcSetup(0, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PWM_PIN, 0);
  ledcWrite(0, 0);
#endif
}

void pwmWrite(uint32_t value) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PWM_PIN, value);
#else
  ledcWrite(0, value);
#endif
}

// ======================= MEASUREMENT =======================
float readVout() {
  uint32_t sum = 0;
  const int N = 64;
  for (int i = 0; i < N; i++) {
    sum += analogReadMilliVolts(ADC_PIN);
    delayMicroseconds(200);
  }
  float pinV = (sum / (float)N) / 1000.0f;
  return pinV * DIV_RATIO * g_cal;
}

float errorPercent(float vs, float v) {
  if (vs < 0.05f) return 0.0f;
  return (v - vs) / vs * 100.0f;
}

float feedForward(float vs) {
  return (vs + VBE_EST) / VDD;
}

// ======================= 7-SEGMENT DISPLAY (3641BS, common anode) =======================
// Segment pins are cathodes (LOW = on). Digit pins are anodes (HIGH = selected),
// each digit pin goes through a 220 ohm resistor. Only digits 1-3 are used.
const int SEG_PINS[8] = {13, 14, 27, 33, 32, 23, 19, 18};   // a b c d e f g dp
const int DIG_PINS[3] = {16, 17, 21};                        // digit 1, 2, 3
const uint8_t DIGIT_PATTERN[10] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};  // 1 = segment on
const uint8_t PAT_O  = 0x3F;
const uint8_t PAT_F  = 0x71;
const uint8_t PAT_DP = 0x80;

volatile uint8_t g_disp[3] = {0, 0, 0};

void displayTask(void* param) {
  (void)param;
  for (;;) {
    for (int d = 0; d < 3; d++) {
      for (int k = 0; k < 3; k++) digitalWrite(DIG_PINS[k], LOW);      // all digits off
      uint8_t p = g_disp[d];
      for (int sg = 0; sg < 8; sg++) digitalWrite(SEG_PINS[sg], ((p >> sg) & 1) ? LOW : HIGH);
      digitalWrite(DIG_PINS[d], HIGH);                                  // select this digit
      vTaskDelay(pdMS_TO_TICKS(2));
    }
  }
}

void segInit() {
  for (int sg = 0; sg < 8; sg++) { digitalWrite(SEG_PINS[sg], HIGH); pinMode(SEG_PINS[sg], OUTPUT); }
  for (int k = 0; k < 3; k++)    { digitalWrite(DIG_PINS[k], LOW);   pinMode(DIG_PINS[k], OUTPUT); }
  g_disp[0] = PAT_O; g_disp[1] = PAT_F; g_disp[2] = PAT_F;
  xTaskCreatePinnedToCore(displayTask, "disp", 2048, nullptr, 3, nullptr, 1);
}

// Shows the measured output voltage as d.dd, or OFF when the output is disabled.
void showValue(float v, bool on) {
  if (!on) {
    g_disp[0] = PAT_O; g_disp[1] = PAT_F; g_disp[2] = PAT_F;
    return;
  }
  int cs = (int)(v * 100.0f + 0.5f);
  if (cs < 0) cs = 0;
  if (cs > 999) cs = 999;
  static int shown = -100;
  if (abs(cs - shown) > 1) shown = cs;      // ignore 0.01 V jitter on the display
  cs = shown;
  g_disp[0] = (uint8_t)(DIGIT_PATTERN[cs / 100] | PAT_DP);
  g_disp[1] = DIGIT_PATTERN[(cs / 10) % 10];
  g_disp[2] = DIGIT_PATTERN[cs % 10];
}

// ======================= RELAY (optional) =======================
void setLoad(bool on) {
#if USE_RELAY
  digitalWrite(RELAY_PIN, (on == (bool)RELAY_ACTIVE_HIGH) ? HIGH : LOW);
#endif
  g_load = on;
}

// ======================= CONTROL TASK =======================
void controlTask(void* param) {
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t tick = 0;
  bool locked = false;
  for (;;) {
    float raw = readVout();
    static float vf = -1.0f;
    if (vf < 0.0f) vf = raw; else vf += VOUT_FILTER * (raw - vf);
    float v  = vf;
    g_vout   = v;
    float vs = g_vset;
    bool  on = g_enabled && (vs > 0.02f);
    float d  = g_duty;

    if (!on) {
      d = 0.0f;
    } else {
      if (g_resetFF) {
        d = feedForward(vs);
        g_resetFF = false;
        locked = false;
      } else if (millis() - g_lastChange > HOLD_MS) {
        float err = vs - v;
        float ae  = fabsf(err);
        if (ae < LOCK_IN) locked = true;
        else if (ae > LOCK_OUT) locked = false;
        if (!locked) d += KI * err;
      }
    }
    d = constrain(d, 0.0f, DUTY_MAX);
    g_duty = d;
    pwmWrite((uint32_t)(d * PWM_MAX + 0.5f));

    showValue(v, on);
    if (tick % 4 == 0) {
      Serial.printf("Set=%.3f V  Out=%.3f V  Duty=%.1f %%  %s\n",
                    vs, v, d * 100.0f, on ? "ON" : "OFF");
    }
    tick++;
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(CTRL_PERIOD_MS));
  }
}

// ======================= TELEGRAM =======================
const char* HELP_TEXT =
  "الأوامر المتاحة:\n"
  "/on  تشغيل الخرج\n"
  "/off  إيقاف الخرج\n"
  "/set 2.0  تحديد الجهد المطلوب (من 0 إلى 2.4 فولت)\n"
  "/read  قراءة الجهد الفعلي\n"
  "/status  حالة الدائرة ونسبة الخطأ\n"
  "/cal 1.00  معامل معايرة القياس (مقارنة بالملتيميتر)\n"
#if USE_RELAY
  "/load on  أو  /load off  توصيل الحمل أو فصله\n"
#endif
  ;

String buildStatus() {
  float vs = g_vset, v = g_vout, d = g_duty;
  bool on = g_enabled && vs > 0.02f;
  String s;
  s += on ? "الحالة: يعمل\n" : "الحالة: متوقف\n";
  s += "الجهد المطلوب: " + String(vs, 2) + " V\n";
  s += "الجهد الفعلي: " + String(v, 2) + " V\n";
  s += "نسبة الخطأ: " + String(errorPercent(vs, v), 1) + " %\n";
  s += "نسبة PWM: " + String(d * 100.0f, 1) + " %";
#if USE_RELAY
  s += g_load ? "\nالحمل: موصول" : "\nالحمل: مفصول";
#endif
  return s;
}

bool parseFloatArg(const String& arg, float& out) {
  if (arg.length() == 0) return false;
  String a = arg;
  a.replace(',', '.');
  char* endp = nullptr;
  float v = strtof(a.c_str(), &endp);
  if (endp == a.c_str()) return false;
  if (*endp != '\0' && *endp != 'V' && *endp != 'v') return false;
  out = v;
  return true;
}

void handleMessages(int count) {
  for (int i = 0; i < count; i++) {
    String chat = String(bot.messages[i].chat_id);
    String text = bot.messages[i].text;
    text.trim();

    if (CHAT_ID.length() == 0 || chat != CHAT_ID) {
      bot.sendMessage(chat, "غير مصرح. رقم المحادثة: " + chat +
                            "\nضعه في CHAT_ID داخل الكود ثم أعد الرفع.", "");
      continue;
    }

    String cmd = text, arg = "";
    int sp = text.indexOf(' ');
    if (sp > 0) {
      cmd = text.substring(0, sp);
      arg = text.substring(sp + 1);
      arg.trim();
    }
    int at = cmd.indexOf('@');
    if (at > 0) cmd = cmd.substring(0, at);
    cmd.toLowerCase();

    if (cmd == "/start" || cmd == "/help") {
      bot.sendMessage(chat, HELP_TEXT, "");

    } else if (cmd == "/on") {
      g_enabled = true;
      g_resetFF = true;
      g_lastChange = millis();
      alertSent = false; badSince = 0;
      if (g_vset < 0.02f) bot.sendMessage(chat, "تم التشغيل، لكن الجهد المطلوب صفر. حدده بالأمر /set 2.0", "");
      else bot.sendMessage(chat, "تم تشغيل الخرج على " + String((float)g_vset, 2) + " V", "");

    } else if (cmd == "/off") {
      g_enabled = false;
      g_lastChange = millis();
      alertSent = false; badSince = 0;
      bot.sendMessage(chat, "تم إيقاف الخرج", "");

    } else if (cmd == "/set") {
      float v;
      if (!parseFloatArg(arg, v)) {
        bot.sendMessage(chat, "اكتب القيمة بعد الأمر، مثال: /set 2.0", "");
      } else if (v < 0.0f || v > VSET_MAX) {
        bot.sendMessage(chat, "القيمة خارج المدى. المسموح من 0 إلى " + String(VSET_MAX, 1) + " V", "");
      } else {
        g_vset = v;
        g_resetFF = true;
        g_lastChange = millis();
        alertSent = false; badSince = 0;
        String m = "تم ضبط الجهد المطلوب على " + String(v, 2) + " V";
        if (!g_enabled) m += "\nالخرج متوقف، أرسل /on للتشغيل";
        bot.sendMessage(chat, m, "");
      }

    } else if (cmd == "/read") {
      bot.sendMessage(chat, "الجهد الفعلي: " + String((float)g_vout, 2) + " V", "");

    } else if (cmd == "/status") {
      bot.sendMessage(chat, buildStatus(), "");

    } else if (cmd == "/cal") {
      float c;
      if (!parseFloatArg(arg, c)) {
        bot.sendMessage(chat, "معامل المعايرة الحالي: " + String((float)g_cal, 3) +
                              "\nلتغييره: /cal 1.02", "");
      } else if (c < 0.8f || c > 1.2f) {
        bot.sendMessage(chat, "القيمة لازم تكون بين 0.8 و 1.2", "");
      } else {
        g_cal = c;
        bot.sendMessage(chat, "تم ضبط معامل المعايرة على " + String(c, 3) +
                              "\n(للتثبيت، ضع القيمة في الكود عند g_cal)", "");
      }

#if USE_RELAY
    } else if (cmd == "/load") {
      arg.toLowerCase();
      if (arg == "on")       { setLoad(true);  bot.sendMessage(chat, "تم توصيل الحمل", ""); }
      else if (arg == "off") { setLoad(false); bot.sendMessage(chat, "تم فصل الحمل", ""); }
      else bot.sendMessage(chat, "استخدم: /load on أو /load off", "");
#endif

    } else {
      bot.sendMessage(chat, "أمر غير معروف. أرسل /help", "");
    }
  }
}

// ======================= ALERTS =======================
void checkAlert() {
  float vs = g_vset, v = g_vout;
  uint32_t now = millis();
  bool active = g_enabled && vs > 0.02f && (now - g_lastChange > SETTLE_MS);
  float tol = fmaxf(ALERT_ABS, ALERT_REL * vs);
  bool bad = active && fabsf(v - vs) > tol;

  if (bad) {
    if (badSince == 0) {
      badSince = now;
    } else if (!alertSent && (now - badSince > ALERT_HOLD_MS) && CHAT_ID.length() > 0) {
      String m = "تنبيه: الجهد الفعلي يختلف عن المطلوب\n";
      m += "المطلوب: " + String(vs, 2) + " V\n";
      m += "الفعلي: " + String(v, 2) + " V\n";
      m += "نسبة الخطأ: " + String(errorPercent(vs, v), 1) + " %";
      if (bot.sendMessage(CHAT_ID, m, "")) alertSent = true;
    }
  } else {
    badSince = 0;
    if (alertSent && CHAT_ID.length() > 0) {
      if (bot.sendMessage(CHAT_ID, "الجهد رجع للقيمة المطلوبة: " + String(v, 2) + " V", "")) alertSent = false;
    }
  }
}

// ======================= WIFI =======================
void wifiBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
}

void wifiWait(uint32_t timeoutMs) {
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < timeoutMs) delay(250);
}

// ======================= SETUP / LOOP =======================
void setup() {
  Serial.begin(115200);
  delay(200);

#if USE_RELAY
  digitalWrite(RELAY_PIN, (RELAY_ACTIVE_HIGH ? LOW : HIGH));   // relay off at boot
  pinMode(RELAY_PIN, OUTPUT);
#endif

  pwmSetup();                                   // output starts at 0 %
  analogSetPinAttenuation(ADC_PIN, ADC_11db);
  segInit();

  wifiBegin();
  wifiWait(20000);
  secured.setInsecure();                        // simple TLS for a class project

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi OK, IP: ");
    Serial.println(WiFi.localIP());
    if (CHAT_ID.length() > 0) bot.sendMessage(CHAT_ID, "النظام شغّال. أرسل /help للأوامر", "");
  } else {
    Serial.println("WiFi failed, running locally (will keep retrying)");
  }

  xTaskCreatePinnedToCore(controlTask, "ctrl", 6144, nullptr, 2, nullptr, 1);
}

void loop() {
  static uint32_t lastTry = 0;
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - lastTry > 10000) {
      lastTry = millis();
      WiFi.disconnect();
      wifiBegin();
    }
    delay(200);
    return;
  }

  if (millis() - lastPoll > BOT_POLL_MS) {
    lastPoll = millis();
    int n = bot.getUpdates(bot.last_message_received + 1);
    while (n) {
      handleMessages(n);
      n = bot.getUpdates(bot.last_message_received + 1);
    }
  }

  checkAlert();
  delay(10);
}
