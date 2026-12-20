// ============================================================================
// Lövhə: LCDWIKI ES3C28P (ESP32-S3-WROOM-1 N16R8, ILI9341V 240x320, FT6336G toxunma,
//        ES8311 audio, RGB LED = GPIO 42, arxa işıq = GPIO 45)
// Arduino IDE ayarları:
//   Board: ESP32S3 Dev Module | CPU: 240MHz | Flash: 16MB (QIO 80MHz)
//   PSRAM: "OPI PSRAM" | Partition: OTA dəstəkləyən (məs. 16M Flash 2x6.5MB APP)
// ============================================================================
// Qeyd: FS və WebServer, TFT_eSPI-dən ƏVVƏL daxil edilməlidir. TFT_eSPI FS.h-ı
// FS_NO_GLOBALS ilə çağırır və "FS" adı qlobal olmur -> WebServer xəta verir.
#include <WiFi.h>
#include <FS.h>
#include <WebServer.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <ESPmDNS.h>

#include <TFT_eSPI.h>
#include <lvgl.h>
#include <Wire.h>
#include <Preferences.h>
#include <atomic>
#include <math.h>

#include "AudioTools.h"
#include "AudioTools/AudioLibs/AudioBoardStream.h"
#include "AudioTools/AudioCodecs/CodecMP3Helix.h"
#include "AudioTools/Communication/AudioHttp.h"

// ===================== WiFi və Radio =====================
const char *ssid = "C6_Cracker";
const char *password = "totu7751055";
const char *radioUrl = "http://37.247.98.8/stream/166/;stream.mp3";

// ===================== Ayarlar =====================
#define LANDSCAPE_ROT 1        // 1 və ya 3: üfüqi rejimdə görüntü tərs görünürsə dəyiş
#define DEFAULT_VOLUME 0.29f   // açılışdakı səs (29%)

// --- Səs (proqram təminatı ilə, hər nümunə üçün hamar) ---
// Codec sabit qalır: hoparlorun təmiz maksimumu (57%-dən yuxarıda cızırtı/partlama olurdu).
// Slayder 0..100% artıq bu təmiz həddin içində proqram vasitəsilə işləyir.
#define CODEC_VOL 0.57f        // hoparlorun təmiz maksimumu (cızırtı olursa 0.50, boşluq varsa 0.60)
#define VOL_CURVE 2.0f         // səs əyrisi: 1.5 = daha güclü, 2.5 = aşağı səviyyələrdə daha incə
#define LIMIT_KNEE 0.80f       // yumşaq limiter başlanğıcı (tam şkalanın payı)
#define LIMIT_CEIL 0.97f       // limiterin ən yüksək həddi (klipinq/partlamanın qarşısı)

// --- PSRAM bufer (şəbəkə kəsilmələrinə qarşı) ---
#define RING_BYTES (1024 * 1024)     // PSRAM-da MP3 buferi (128 kbps-də ~1 dəq)
#define PREBUFFER_BYTES (48 * 1024) // oxumağa başlamazdan əvvəl yığılan miqdar

// --- Ekran ---
#define USE_TFT_DMA 0          // 1 = DMA ilə ötürmə (sınaq). Ekran pozularsa 0 et
#define BL_PIN 45              // arxa işıq pini (ES3C28P)
#define BL_NORMAL 255          // normal parlaqlıq (0..255)
#define BL_DIM 35              // toxunma olmadıqda azaldılmış parlaqlıq
#define BL_DIM_AFTER_MS 45000  // bu müddətdən sonra ekran qaralır (0 = söndürülüb)

// --- Daxili RGB LED (WS2812) ---
#define RGB_LED_ENABLE 1       // 0 = LED söndürülüb
#define RGB_LED_PIN 42         // ES3C28P: RGB LED GPIO 42-dədir (WS2812 tipli)
#define RGB_LED_BRIGHT 0.35f   // maksimum parlaqlıq (0..1)

// --- OTA (uzaqdan yeniləmə) ---
#define OTA_HOSTNAME "radio-s3"
#define OTA_PASSWORD "radio1234"   // MÜTLƏQ dəyiş! (həm Arduino IDE, həm brauzer üçün)

// LVGL versiyaları arasındakı ad fərqi (9.3-dən əvvəl / sonra)
#if (LVGL_VERSION_MAJOR > 9) || (LVGL_VERSION_MAJOR == 9 && LVGL_VERSION_MINOR >= 3)
#define LBL_SCROLL LV_LABEL_LONG_MODE_SCROLL_CIRCULAR
#else
#define LBL_SCROLL LV_LABEL_LONG_SCROLL_CIRCULAR
#endif

// ===================== Ekran =====================
TFT_eSPI tft = TFT_eSPI();
#define LV_BUF_PIXELS (320 * 40)
alignas(64) static uint8_t buf1[LV_BUF_PIXELS * 2];
#if USE_TFT_DMA
alignas(64) static uint8_t buf2[LV_BUF_PIXELS * 2];
#endif
static lv_display_t *g_disp = nullptr;

static bool is_landscape = false;
static bool show_qr = true;
static volatile bool orient_pending = false;

// ---- Arxa işıq (PWM): toxunma olmadıqda hamar qaralır, toxunanda dərhal açılır ----
static uint32_t g_last_activity = 0;
static int g_bl_cur = 0;
static volatile bool g_screen_off = false;  // düymə ilə söndürülüb (toxunuşla oyanır)

static void backlight_init() {
  ledcAttach(BL_PIN, 5000, 8);
  ledcWrite(BL_PIN, BL_NORMAL);
  g_bl_cur = BL_NORMAL;
  g_last_activity = millis();
}

static void backlight_set_full() {
  g_screen_off = false;
  g_last_activity = millis();
  g_bl_cur = BL_NORMAL;
  ledcWrite(BL_PIN, BL_NORMAL);
}

static void backlight_tick() {
  int target;
  if (g_screen_off) target = 0;
  else target = (BL_DIM_AFTER_MS && millis() - g_last_activity > BL_DIM_AFTER_MS) ? BL_DIM : BL_NORMAL;
  if (g_bl_cur == target) return;
  if (g_bl_cur < target) g_bl_cur = min(target, g_bl_cur + 40);                 // oyanış: sürətli
  else g_bl_cur = max(target, g_bl_cur - (target == 0 ? 8 : 1));                // söndürmə: orta, qaralma: yavaş
  ledcWrite(BL_PIN, g_bl_cur);
}

// ===================== Toxunma (Touch) =====================
#define TOUCH_SDA 16
#define TOUCH_SCL 15
#define TOUCH_RST 18
#define TOUCH_INT 17
#define FT6336_ADDR 0x38

// Xam toxunuş -> ekran: afin çevirmə (fırlanma, tərs çevirmə və miqyası əhatə edir)
struct Affine {
  float ax, bx, cx;  // x_ekran = ax*rx + bx*ry + cx
  float ay, by, cy;  // y_ekran = ay*rx + by*ry + cy
};
static Affine cal = { 1, 0, 0, 0, 1, 0 };
Preferences prefs;
static volatile bool g_lift = false;

bool touch_read_reg(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(FT6336_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)FT6336_ADDR, (int)len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

bool touch_begin_after_audio() {
  pinMode(TOUCH_RST, OUTPUT);
  digitalWrite(TOUCH_RST, LOW);
  delay(10);
  digitalWrite(TOUCH_RST, HIGH);
  delay(200);
  pinMode(TOUCH_INT, INPUT_PULLUP);
  Wire.begin(TOUCH_SDA, TOUCH_SCL);
  Wire.setClock(400000);
  Wire.beginTransmission(FT6336_ADDR);
  uint8_t err = Wire.endTransmission();
  Serial.printf("Toxunma I2C: %s\n", err == 0 ? "OK" : "XETA");
  return err == 0;
}

// Tək I2C oxuması: [0]=status, [1..2]=X, [3..4]=Y
bool touch_get_raw(uint16_t *rx, uint16_t *ry) {
  uint8_t d[5];
  g_lift = false;
  if (!touch_read_reg(0x02, d, 5)) return false;
  if ((d[0] & 0x0F) == 0) return false;
  if ((d[1] >> 6) == 1) {  // "barmaq qalxdı" hadisəsi
    g_lift = true;
    return false;
  }
  *rx = ((d[1] & 0x0F) << 8) | d[2];
  *ry = ((d[3] & 0x0F) << 8) | d[4];
  return true;
}

bool touch_get_point(int *x, int *y) {
  uint16_t rx, ry;
  if (!touch_get_raw(&rx, &ry)) return false;
  float sx = cal.ax * rx + cal.bx * ry + cal.cx;
  float sy = cal.ay * rx + cal.by * ry + cal.cy;
  *x = constrain((int)lroundf(sx), 0, (int)tft.width() - 1);
  *y = constrain((int)lroundf(sy), 0, (int)tft.height() - 1);
  return true;
}

// LVGL oxuma callback-i: qısa kəsilmələri tolerasiya edir, yüngül hamarlaşdırma edir
void touch_read_cb(lv_indev_t *indev, lv_indev_data_t *data) {
  static float fx = 0, fy = 0;
  static bool was_pressed = false;
  static uint32_t last_touch_ms = 0;

  int x, y;
  uint32_t now = millis();
  if (touch_get_point(&x, &y)) {
    if (!was_pressed) {
      fx = x;
      fy = y;
    } else {
      fx = fx * 0.4f + x * 0.6f;
      fy = fy * 0.4f + y * 0.6f;
    }
    was_pressed = true;
    last_touch_ms = now;
    g_last_activity = now;
  } else if (g_lift) {
    was_pressed = false;  // barmaq qalxdı: dərhal burax
  }

  bool pressed = was_pressed && (now - last_touch_ms < 60);
  if (!pressed) was_pressed = false;

  // Ekran söndürülübsə: ilk toxunuş ekranı oyadır və klik kimi sayılmır
  static bool swallow = false;
  if (pressed && g_screen_off) {
    backlight_set_full();
    swallow = true;
  }
  if (!pressed) swallow = false;
  if (swallow) pressed = false;

  data->state = pressed ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
  data->point.x = (int32_t)fx;
  data->point.y = (int32_t)fy;
}

// ---- Kalibrləmənin yadda saxlanması (hər istiqamət üçün ayrıca) ----
static const char *cal_key() {
  return is_landscape ? "c1" : "c0";
}

static bool load_calibration() {
  prefs.begin("tcal2", true);
  bool ok = (prefs.getBytesLength(cal_key()) == sizeof(Affine));
  if (ok) prefs.getBytes(cal_key(), &cal, sizeof(Affine));
  prefs.end();
  if (ok) Serial.printf("Kalibrləmə yükləndi (%s)\n", is_landscape ? "üfüqi" : "şaquli");
  return ok;
}

static void save_calibration() {
  prefs.begin("tcal2", false);
  prefs.putBytes(cal_key(), &cal, sizeof(Affine));
  prefs.end();
}

static void load_ui_prefs() {
  prefs.begin("ui", true);
  is_landscape = prefs.getBool("land", false);
  show_qr = prefs.getBool("qr", true);
  prefs.end();
}

static void save_ui_prefs() {
  prefs.begin("ui", false);
  prefs.putBool("land", is_landscape);
  prefs.putBool("qr", show_qr);
  prefs.end();
}

// ---- Kalibrləmə: 4 nöqtə, ən kiçik kvadratlar üsulu ilə afin uyğunlaşdırma ----
static double det3(double m[3][3]) {
  return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
         - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
         + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

// t = a*r0 + b*r1 + c  (4 nöqtə)
static bool fit_axis(const float r[4][2], const float t[4], float out[3]) {
  double Srr = 0, Srs = 0, Sr = 0, Sss = 0, Ss = 0, Srt = 0, Sst = 0, St = 0;
  for (int i = 0; i < 4; i++) {
    double a = r[i][0], b = r[i][1], v = t[i];
    Srr += a * a; Srs += a * b; Sr += a;
    Sss += b * b; Ss += b;
    Srt += a * v; Sst += b * v; St += v;
  }
  double M[3][3] = { { Srr, Srs, Sr }, { Srs, Sss, Ss }, { Sr, Ss, 4.0 } };
  double V[3] = { Srt, Sst, St };
  double D = det3(M);
  if (fabs(D) < 1e-3) return false;
  for (int k = 0; k < 3; k++) {
    double Mk[3][3];
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) Mk[i][j] = (j == k) ? V[i] : M[i][j];
    out[k] = (float)(det3(Mk) / D);
  }
  return true;
}

// Qeyd: ekrandakı yazılar yalnız ASCII ola bilər (TFT_eSPI şrifti)
static bool run_calibration() {
  const int W = tft.width(), H = tft.height();
  const int m = 24;  // hədəflərin kənardan məsafəsi
  const float tx[4] = { (float)m, (float)(W - 1 - m), (float)m, (float)(W - 1 - m) };
  const float ty[4] = { (float)m, (float)m, (float)(H - 1 - m), (float)(H - 1 - m) };
  float raw[4][2];

  tft.fillScreen(TFT_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawString("TOXUNMA KALIBRLEME", W / 2, H / 2 - 14, 2);
  tft.drawString(is_landscape ? "(Ufuqi rejim)" : "(Saquli rejim)", W / 2, H / 2 + 6, 2);
  tft.drawString("Hedeflere ardicil toxun", W / 2, H / 2 + 26, 2);
  delay(1800);

  for (int i = 0; i < 4; i++) {
    int x = (int)tx[i], y = (int)ty[i];
    bool got = false;
    while (!got) {
      tft.fillScreen(TFT_BLACK);
      tft.drawFastHLine(x - 16, y, 33, TFT_WHITE);
      tft.drawFastVLine(x, y - 16, 33, TFT_WHITE);
      tft.drawCircle(x, y, 10, TFT_RED);
      tft.fillCircle(x, y, 3, TFT_RED);
      tft.setTextColor(TFT_CYAN, TFT_BLACK);
      char msg[24];
      snprintf(msg, sizeof(msg), "Nuqte %d / 4", i + 1);
      tft.drawString(msg, W / 2, H / 2, 2);

      uint16_t rx, ry;
      while (touch_get_raw(&rx, &ry)) delay(10);   // əvvəlki toxunuş bitsin
      while (!touch_get_raw(&rx, &ry)) delay(10);  // yeni toxunuş
      delay(120);                                  // oturmasını gözlə

      uint32_t sx = 0, sy = 0;
      int n = 0;
      uint32_t t0 = millis();
      while (millis() - t0 < 250) {
        if (touch_get_raw(&rx, &ry)) { sx += rx; sy += ry; n++; }
        delay(8);
      }
      if (n >= 5) {
        raw[i][0] = (float)sx / n;
        raw[i][1] = (float)sy / n;
        got = true;
        tft.fillCircle(x, y, 10, TFT_GREEN);
        delay(250);
        while (touch_get_raw(&rx, &ry)) delay(10);
        delay(150);
      }
    }
  }

  float ox[3], oy[3];
  bool ok = fit_axis(raw, tx, ox) && fit_axis(raw, ty, oy);
  float maxerr = 0;
  if (ok) {
    for (int i = 0; i < 4; i++) {
      float ex = ox[0] * raw[i][0] + ox[1] * raw[i][1] + ox[2] - tx[i];
      float ey = oy[0] * raw[i][0] + oy[1] * raw[i][1] + oy[2] - ty[i];
      maxerr = max(maxerr, sqrtf(ex * ex + ey * ey));
    }
    Serial.printf("Kalibrləmə xətası: %.1f px\n", maxerr);
    if (maxerr > 14.0f) ok = false;
  }

  tft.fillScreen(TFT_BLACK);
  if (!ok) {
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.drawString("Kalibrleme ugursuz", W / 2, H / 2 - 8, 2);
    tft.drawString("Yeniden cehd olunacaq", W / 2, H / 2 + 14, 2);
    delay(1500);
    return false;
  }

  cal = { ox[0], ox[1], ox[2], oy[0], oy[1], oy[2] };
  save_calibration();
  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  tft.drawString("Kalibrleme ugurlu", W / 2, H / 2, 2);
  delay(700);
  return true;
}

// ===================== Spektr analizi (FFT) =====================
#define FFT_N 1024
#define NUM_BANDS 24

class SpectrumAnalyzer {
public:
  float level[NUM_BANDS];

  void begin(uint32_t sr = 44100) {
    for (int i = 0; i < FFT_N; i++) {
      win[i] = 0.5f * (1.0f - cosf(2.0f * PI * i / (FFT_N - 1)));  // Hann pəncərəsi
      int r = 0;
      for (int b = 0, v = i; b < 10; b++, v >>= 1) r = (r << 1) | (v & 1);
      rev[i] = r;
    }
    for (int k = 0; k < FFT_N / 2; k++) {
      twc[k] = cosf(2.0f * PI * k / FFT_N);
      tws[k] = sinf(2.0f * PI * k / FFT_N);
    }
    memset(level, 0, sizeof(level));
    setSampleRate(sr);
  }

  void setSampleRate(uint32_t sr) {
    if (sr < 8000) sr = 44100;
    sample_rate = sr;
    const float fmin = 50.0f;
    float fmax = min(16000.0f, sr * 0.45f);
    float ratio = fmax / fmin;
    for (int i = 0; i <= NUM_BANDS; i++) {
      float f = fmin * powf(ratio, (float)i / NUM_BANDS);
      edge[i] = f * FFT_N / sr;
    }
  }

  void setChannels(uint8_t c) { channels = c ? c : 2; }

  void feed(const int16_t *s, size_t frames) {
    for (size_t i = 0; i < frames; i++) {
      float m = (channels >= 2) ? (s[2 * i] + s[2 * i + 1]) * 0.5f : (float)s[i];
      re[fill] = (m / 32768.0f) * win[fill];
      im[fill] = 0.0f;
      if (++fill >= FFT_N) {
        process();
        fill = 0;
      }
    }
  }

  void take(float *out) {
    memcpy(out, level, sizeof(level));
    memset(level, 0, sizeof(level));
  }

private:
  float re[FFT_N], im[FFT_N], win[FFT_N];
  float twc[FFT_N / 2], tws[FFT_N / 2];
  uint16_t rev[FFT_N];
  float edge[NUM_BANDS + 1];
  uint16_t fill = 0;
  uint32_t sample_rate = 44100;
  uint8_t channels = 2;

  void process() {
    for (int i = 0; i < FFT_N; i++) {
      int j = rev[i];
      if (j > i) {
        float t = re[i]; re[i] = re[j]; re[j] = t;
        t = im[i]; im[i] = im[j]; im[j] = t;
      }
    }
    for (int size = 2; size <= FFT_N; size <<= 1) {
      int half = size >> 1, step = FFT_N / size;
      for (int i = 0; i < FFT_N; i += size) {
        for (int j = 0, k = 0; j < half; j++, k += step) {
          float wr = twc[k], wi = -tws[k];
          int a = i + j, b = a + half;
          float tr = wr * re[b] - wi * im[b];
          float ti = wr * im[b] + wi * re[b];
          re[b] = re[a] - tr; im[b] = im[a] - ti;
          re[a] += tr;        im[a] += ti;
        }
      }
    }

    for (int b = 0; b < NUM_BANDS; b++) {
      int lo = max(1, (int)floorf(edge[b] + 0.5f));
      int hi = max(lo, (int)floorf(edge[b + 1] + 0.5f) - 1);
      if (hi > FFT_N / 2 - 1) hi = FFT_N / 2 - 1;
      float m2 = 0;
      for (int k = lo; k <= hi; k++) {
        float p = re[k] * re[k] + im[k] * im[k];
        if (p > m2) m2 = p;
      }
      float amp = sqrtf(m2) * 4.0f / FFT_N;
      float db = 20.0f * log10f(amp + 1e-6f);
      float fc = sqrtf(edge[b] * edge[b + 1]) * sample_rate / FFT_N;
      db += 3.0f * log2f(fc / 1000.0f);  // yüksək tezliklər üçün yüngül kompensasiya
      float v = (db + 72.0f) / 58.0f;
      v = constrain(v, 0.0f, 1.0f);
      if (v > level[b]) level[b] = v;
    }
  }
};

// ===================== ICY metadata (mahnı adı) =====================
static char meta_title[128] = "";
static char meta_name[64] = "";
static volatile bool title_dirty = false;
static volatile bool name_dirty = false;
static portMUX_TYPE meta_mux = portMUX_INITIALIZER_UNLOCKED;

// Montserrat şriftində ə, ş, ğ, ı kimi hərflər yoxdur -> ASCII-yə çevir
static char fold_cp(uint32_t cp) {
  switch (cp) {
    case 0xC7: return 'C';  case 0xE7: return 'c';
    case 0xD6: return 'O';  case 0xF6: return 'o';
    case 0xDC: return 'U';  case 0xFC: return 'u';
    case 0x11E: return 'G'; case 0x11F: return 'g';
    case 0x130: return 'I'; case 0x131: return 'i';
    case 0x15E: return 'S'; case 0x15F: return 's';
    case 0x18F: return 'E'; case 0x259: return 'e';
    case 0xA0: return ' ';
    case 0x2013: case 0x2014: return '-';
    case 0x2018: case 0x2019: return '\'';
    case 0x201C: case 0x201D: return '"';
  }
  if (cp >= 0xC0 && cp <= 0xC5) return 'A';
  if (cp >= 0xE0 && cp <= 0xE5) return 'a';
  if (cp >= 0xC8 && cp <= 0xCB) return 'E';
  if (cp >= 0xE8 && cp <= 0xEB) return 'e';
  if (cp >= 0xCC && cp <= 0xCF) return 'I';
  if (cp >= 0xEC && cp <= 0xEF) return 'i';
  return 0;
}

static void ascii_fold(const char *in, int len, char *out, size_t outsz) {
  size_t o = 0;
  for (int i = 0; i < len && in[i] && o + 1 < outsz; i++) {
    uint8_t c = (uint8_t)in[i];
    uint32_t cp;
    if (c < 0x80) { out[o++] = c; continue; }
    if (c >= 0xC2 && c <= 0xDF && i + 1 < len && (((uint8_t)in[i + 1]) & 0xC0) == 0x80) {
      cp = ((c & 0x1F) << 6) | ((uint8_t)in[i + 1] & 0x3F);
      i += 1;
    } else if (c >= 0xE0 && c <= 0xEF && i + 2 < len && (((uint8_t)in[i + 1]) & 0xC0) == 0x80 && (((uint8_t)in[i + 2]) & 0xC0) == 0x80) {
      cp = ((c & 0x0F) << 12) | (((uint8_t)in[i + 1] & 0x3F) << 6) | ((uint8_t)in[i + 2] & 0x3F);
      i += 2;
    } else {  // Windows-1254 tək bayt
      switch (c) {
        case 0xD0: cp = 0x11E; break;
        case 0xF0: cp = 0x11F; break;
        case 0xDD: cp = 0x130; break;
        case 0xFD: cp = 0x131; break;
        case 0xDE: cp = 0x15E; break;
        case 0xFE: cp = 0x15F; break;
        default: cp = c;
      }
    }
    char r = fold_cp(cp);
    if (r) out[o++] = r;
  }
  out[o] = 0;
}

// Şəbəkə tapşırığından çağırılır -> kritik bölmə ilə qorunur
static void icy_cb(MetaDataType info, const char *str, int len) {
  if (!str || len <= 0) return;
  char tmp[128];
  ascii_fold(str, len, tmp, sizeof(tmp));
  if (info == MetaDataType::Title) {
    portENTER_CRITICAL(&meta_mux);
    strlcpy(meta_title, tmp, sizeof(meta_title));
    title_dirty = true;
    portEXIT_CRITICAL(&meta_mux);
  } else if (info == MetaDataType::Name) {
    portENTER_CRITICAL(&meta_mux);
    strlcpy(meta_name, tmp, sizeof(meta_name));
    name_dirty = true;
    portEXIT_CRITICAL(&meta_mux);
  }
}

// ===================== PSRAM dairəvi bufer =====================
// Bir yazan (şəbəkə tapşırığı) + bir oxuyan (dekoder tapşırığı): kilidsiz təhlükəsizdir
class PsramRing : public AudioStream {
public:
  bool begin(size_t want) {
    for (size_t s = want; s >= 32 * 1024; s /= 2) {
      buf_ = (uint8_t *)heap_caps_malloc(s, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
      if (buf_) {
        size_ = s;
        in_psram_ = true;
        return true;
      }
    }
    // PSRAM yoxdursa daxili RAM-dan kiçik bufer
    buf_ = (uint8_t *)malloc(24 * 1024);
    if (buf_) size_ = 24 * 1024;
    in_psram_ = false;
    return buf_ != nullptr;
  }
  size_t capacity() const { return size_; }
  bool inPsram() const { return in_psram_; }

  size_t used() const { return head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_acquire); }
  size_t freeSpace() const { return size_ - used(); }

  size_t write(const uint8_t *d, size_t len) override {
    if (!buf_ || !d) return 0;
    size_t n = min(len, freeSpace());
    if (!n) return 0;
    size_t h = head_.load(std::memory_order_relaxed) % size_;
    size_t first = min(n, size_ - h);
    memcpy(buf_ + h, d, first);
    if (n > first) memcpy(buf_, d + first, n - first);
    head_.fetch_add((uint32_t)n, std::memory_order_release);
    return n;
  }
  size_t readBytes(uint8_t *out, size_t len) override {
    if (!buf_ || !out) return 0;
    size_t n = min(len, used());
    if (!n) return 0;
    size_t t = tail_.load(std::memory_order_relaxed) % size_;
    size_t first = min(n, size_ - t);
    memcpy(out, buf_ + t, first);
    if (n > first) memcpy(out + first, buf_, n - first);
    tail_.fetch_add((uint32_t)n, std::memory_order_release);
    return n;
  }
  int available() override { return (int)used(); }
  int availableForWrite() { return (int)freeSpace(); }

private:
  uint8_t *buf_ = nullptr;
  size_t size_ = 0;
  bool in_psram_ = false;
  std::atomic<uint32_t> head_{ 0 };
  std::atomic<uint32_t> tail_{ 0 };
};

// ===================== Audio =====================
AudioBoardStream out(ESP32S3HosyondDisplay);
ICYStream url(ssid, password);
MP3DecoderHelix mp3;
SpectrumAnalyzer analyzer;
PsramRing ring;
static volatile uint32_t rx_bytes = 0;
static volatile bool g_buffering = true;
static size_t g_prebuffer = PREBUFFER_BYTES;

// UI-nin təyin etdiyi hədəf gücləndirmə (0..1); audio axını ona hamar yaxınlaşır
static volatile float g_target_gain = 0.0f;

// Dekoderdən çıxan PCM: spektr analizi + hamar proqram səsi (hər nümunə üçün)
class ProcessStream : public AudioStream {
public:
  AudioStream *p_out = nullptr;

  void setAudioInfo(AudioInfo info) override {
    AudioStream::setAudioInfo(info);
    analyzer.setSampleRate(info.sample_rate);
    analyzer.setChannels(info.channels);
    float sr = info.sample_rate >= 8000 ? (float)info.sample_rate : 44100.0f;
    a_up_ = 1.0f - expf(-1.0f / (0.12f * sr));  // artış: ~120 ms (qəfil güclənmə olmasın)
    a_dn_ = 1.0f - expf(-1.0f / (0.03f * sr));  // azalma: ~30 ms
  }

  size_t write(const uint8_t *data, size_t len) override {
    if (!data || len < 2 || !p_out) return len;
    uint8_t ch = audioInfo().channels ? audioInfo().channels : 2;
    if (ch > 2) ch = 2;
    const int16_t *s = (const int16_t *)data;
    size_t samples = len / 2;
    analyzer.feed(s, samples / ch);  // spektr səsdən əvvəlki (tam) siqnaldan hesablanır

    float g = gain_;
    const float tg = g_target_gain;
    size_t done = 0, total = 0;
    while (done < samples) {
      size_t n = min(samples - done, (size_t)512);
      if (ch == 2) n &= ~(size_t)1;
      if (n == 0) n = samples - done;
      for (size_t i = 0; i < n; i += ch) {
        g += (tg - g) * (tg > g ? a_up_ : a_dn_);
        if (tg == 0.0f && g < 1e-5f) g = 0.0f;
        for (uint8_t c = 0; c < ch && i + c < n; c++) {
          tmp_[i + c] = shape(s[done + i + c] * g, g);
        }
      }
      size_t w = p_out->write((const uint8_t *)tmp_, n * 2);
      total += w;
      done += n;
      if (w < n * 2) break;
    }
    gain_ = g;
    return (done >= samples) ? len : total;
  }
  size_t readBytes(uint8_t *, size_t) override { return 0; }
  int available() override { return 0; }

private:
  // Yumşaq limiter (klipinq/partlama olmasın) + TPDF dither (aşağı səviyyədə kvantlama cızıltısı olmasın)
  inline int16_t shape(float v, float g) {
    if (g <= 0.0f) return 0;  // susdurulmuş: tam sıfır
    const float T = LIMIT_KNEE * 32767.0f, C = LIMIT_CEIL * 32767.0f;
    float a = fabsf(v);
    if (a > T) {
      float u = (a - T) / (C - T);
      a = T + (C - T) * (u / (1.0f + u));
      v = (v < 0) ? -a : a;
    }
    rng_ ^= rng_ << 13; rng_ ^= rng_ >> 17; rng_ ^= rng_ << 5;
    float d = (float)(rng_ & 0xFFFF) * (1.0f / 65536.0f) - (float)(rng_ >> 16) * (1.0f / 65536.0f);
    int32_t q = (int32_t)floorf(v + d + 0.5f);
    return (int16_t)constrain(q, -32768, 32767);
  }

  uint32_t rng_ = 2463534242u;
  float gain_ = 0.0f;  // sıfırdan başlayır -> açılışda yumşaq qalxır
  float a_up_ = 0.0015f, a_dn_ = 0.0007f;
  int16_t tmp_[512];
};

ProcessStream spectrumStream;
EncodedAudioStream decoder(&spectrumStream, &mp3);
StreamCopy netCopy(ring, url);      // internet -> PSRAM bufer
StreamCopy decCopy(decoder, ring); // PSRAM bufer -> dekoder -> səs

// Şəbəkə tapşırığı: radionu oxuyub PSRAM buferinə yazır
static void net_task(void *arg) {
  uint32_t lastData = millis();
  for (;;) {
    size_t n = 0;
    if (ring.freeSpace() > 2048) n = netCopy.copy();
    else lastData = millis();  // bufer doludur, bu normaldır

    if (n > 0) {
      lastData = millis();
      rx_bytes = rx_bytes + (uint32_t)n;
      taskYIELD();
    } else {
      vTaskDelay(2);
    }

    // Yayım 8 san gəlməsə yenidən qoşul (bufer bu müddətdə səsi davam etdirir)
    if (millis() - lastData > 8000) {
      Serial.println("Yayım kəsildi, yenidən qoşulur...");
      url.end();
      url.begin(radioUrl, "audio/mp3");
      lastData = millis();
    }
  }
}

// Dekoder tapşırığı: buferdən oxuyub MP3-ü açır və səs çıxışına verir
static void decode_task(void *arg) {
  for (;;) {
    if (g_buffering) {
      if (ring.used() >= g_prebuffer) g_buffering = false;
      else {
        vTaskDelay(pdMS_TO_TICKS(20));
        continue;
      }
    }
    size_t n = decCopy.copy();
    if (n > 0) {
      taskYIELD();
    } else {
      if (ring.used() == 0) g_buffering = true;  // bufer boşaldı: yenidən doldur
      vTaskDelay(1);
    }
  }
}

// ===================== OTA (uzaqdan yeniləmə) =====================
// 1) Arduino IDE: Tools > Port > "radio-s3 at <IP>" (şəbəkə portu), Upload
// 2) Brauzer: http://radio-s3.local  (və ya cihazın IP-si), istifadəçi: admin
static TaskHandle_t h_net = nullptr, h_dec = nullptr;
static WebServer webServer(80);
static int g_ota_last_pct = -1;

static void ota_ui_begin(const char *title) {
  g_target_gain = 0.0f;  // yeniləmə zamanı səsi kəs
  backlight_set_full();
  if (h_dec) vTaskSuspend(h_dec);
  if (h_net) vTaskSuspend(h_net);
#if USE_TFT_DMA
  tft.dmaWait();
#endif
  g_ota_last_pct = -1;
  const int W = tft.width(), H = tft.height();
  tft.fillScreen(TFT_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawString(title, W / 2, H / 2 - 34, 2);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.drawString("Cihazi sondurmeyin", W / 2, H / 2 - 12, 2);
  tft.drawRoundRect(20, H / 2 + 10, W - 40, 16, 4, TFT_DARKGREY);
}

static void ota_ui_progress(uint32_t cur, uint32_t total) {
  int pct = total ? (int)((uint64_t)cur * 100 / total) : 0;
  pct = constrain(pct, 0, 100);
  if (pct == g_ota_last_pct) return;
  g_ota_last_pct = pct;
  const int W = tft.width(), H = tft.height();
  int bw = W - 44;
  tft.fillRoundRect(22, H / 2 + 12, bw * pct / 100, 12, 3, TFT_CYAN);
  char b[16];
  snprintf(b, sizeof(b), "%d%%", pct);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawString(b, W / 2, H / 2 + 44, 2);
}

static String ota_page() {
  String s = F("<!DOCTYPE html><html><head><meta charset='utf-8'>"
               "<meta name='viewport' content='width=device-width,initial-scale=1'>"
               "<title>Radio OTA</title><style>"
               "body{font-family:sans-serif;background:#0b0e13;color:#e6eaf0;max-width:460px;margin:30px auto;padding:0 16px}"
               "h2{color:#00e5a0}.c{background:#171c27;border:1px solid #262e3d;border-radius:12px;padding:16px;margin:14px 0}"
               "input[type=file]{width:100%;margin:10px 0;color:#e6eaf0}"
               "button{background:#00e5a0;border:0;border-radius:8px;padding:10px 18px;font-weight:700;cursor:pointer}"
               "small{color:#8a94a6}</style></head><body><h2>Internet Radio</h2><div class='c'>");
  s += "Quruluş: ";
  s += __DATE__ " " __TIME__;
  s += "<br>IP: " + WiFi.localIP().toString();
  s += "<br>WiFi: " + String(WiFi.RSSI()) + " dBm";
  s += "<br>Boş RAM: " + String(ESP.getFreeHeap() / 1024) + " KB";
  s += "<br>Boş PSRAM: " + String(ESP.getFreePsram() / 1024) + " KB";
  s += "<br>Bufer: " + String(ring.used() / 1024) + " KB";
  s += "<br>İş müddəti: " + String(millis() / 1000) + " san";
  s += F("</div><div class='c'><b>Yeni proqram yüklə (.bin)</b><br>"
         "<form method='POST' action='/update' enctype='multipart/form-data'>"
         "<input type='file' name='update' accept='.bin' required>"
         "<button type='submit'>Yüklə</button></form>"
         "<small>Arduino IDE: Sketch > Export Compiled Binary, sonra .ino.bin faylını seç. "
         "Yükləmə zamanı cihaz yenidən başlayır.</small></div></body></html>");
  return s;
}

static void ota_begin() {
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([]() { ota_ui_begin("OTA YENILENME"); });
  ArduinoOTA.onProgress([](unsigned int p, unsigned int t) { ota_ui_progress(p, t); });
  ArduinoOTA.onEnd([]() {
    tft.fillScreen(TFT_BLACK);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.drawString("Yenilenme bitdi", tft.width() / 2, tft.height() / 2, 2);
  });
  ArduinoOTA.onError([](ota_error_t e) {
    tft.fillScreen(TFT_BLACK);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.drawString("OTA XETASI", tft.width() / 2, tft.height() / 2, 2);
    delay(1500);
    ESP.restart();
  });
  ArduinoOTA.begin();

  // Brauzerlə yeniləmə səhifəsi
  webServer.on("/", HTTP_GET, []() {
    if (!webServer.authenticate("admin", OTA_PASSWORD)) return webServer.requestAuthentication();
    webServer.send(200, "text/html", ota_page());
  });
  webServer.on("/update", HTTP_POST, []() {
    if (!webServer.authenticate("admin", OTA_PASSWORD)) return webServer.requestAuthentication();
    bool ok = !Update.hasError();
    webServer.sendHeader("Connection", "close");
    webServer.send(200, "text/plain; charset=utf-8", ok ? "OK - cihaz yenidən başlayır..." : "XƏTA - yeniləmə alınmadı");
    delay(500);
    ESP.restart();
  }, []() {
    if (!webServer.authenticate("admin", OTA_PASSWORD)) return;
    HTTPUpload &up = webServer.upload();
    if (up.status == UPLOAD_FILE_START) {
      ota_ui_begin("WEB YENILENME");
      if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
    } else if (up.status == UPLOAD_FILE_WRITE) {
      if (Update.write(up.buf, up.currentSize) != up.currentSize) Update.printError(Serial);
      ota_ui_progress(up.totalSize, webServer.clientContentLength());
    } else if (up.status == UPLOAD_FILE_END) {
      if (!Update.end(true)) Update.printError(Serial);
    }
  });
  webServer.begin();
  MDNS.addService("http", "tcp", 80);
  Serial.printf("OTA hazırdır: %s.local  /  %s\n", OTA_HOSTNAME, WiFi.localIP().toString().c_str());
}

// ===================== UI obyektləri =====================
static lv_obj_t *title_lbl, *rot_btn, *qr_btn, *qr_btn_lbl, *bl_btn;
static lv_obj_t *card, *qr_wrap, *info_cont;
static lv_obj_t *cap_lbl, *buf_lbl, *song_lbl, *station_lbl, *divider, *speed_lbl, *wifi_lbl;
static lv_obj_t *spec_obj;
static lv_obj_t *vol_card, *vol_label, *mute_btn, *mute_icon, *slider;

// ===================== Səs idarəsi =====================
// Səs artıq codec-in I2C registri ilə yox, audio axınında hər nümunə üçün hamar
// şəkildə tənzimlənir. Beləliklə aşağı səviyyələrdə "pillə/kəsmə" olmur.
static float current_vol = DEFAULT_VOLUME;
static bool is_muted = false;

static void update_target_gain() {
  g_target_gain = is_muted ? 0.0f : powf(constrain(current_vol, 0.0f, 1.0f), VOL_CURVE);
}

// ===================== Spektr çəkilişi =====================
#define MAX_SEG 24
#define SEG_H 4
#define SEG_GAP 1
#define SPEC_PAD 4

static int spec_w = 228, spec_h = 87, bar_w = 7, bar_gap = 2, seg_n = 16;
static float bar_val[NUM_BANDS];
static float bar_peak[NUM_BANDS];
static uint8_t bar_hold[NUM_BANDS];
static lv_color_t seg_color[MAX_SEG];
static lv_color_t seg_off;

static void build_palette(int n) {
  lv_color_t c_low = lv_color_hex(0x00E5A0);
  lv_color_t c_mid = lv_color_hex(0xFFD600);
  lv_color_t c_hi = lv_color_hex(0xFF3D3D);
  for (int i = 0; i < n && i < MAX_SEG; i++) {
    float t = (float)i / (n - 1);
    if (t < 0.65f) seg_color[i] = lv_color_mix(c_mid, c_low, (uint8_t)(255 * t / 0.65f));
    else seg_color[i] = lv_color_mix(c_hi, c_mid, (uint8_t)(255 * (t - 0.65f) / 0.35f));
  }
  seg_off = lv_color_hex(0x151A22);
}

// Hər çubuq üçün: 1 arxa fon sütunu + yanan seqmentlər (əvvəlkindən ~2 dəfə az çəkiliş)
static void spec_draw_cb(lv_event_t *e) {
  lv_layer_t *layer = lv_event_get_layer(e);
  lv_obj_t *obj = (lv_obj_t *)lv_event_get_target(e);
  lv_area_t c;
  lv_obj_get_coords(obj, &c);

  const int total_w = NUM_BANDS * bar_w + (NUM_BANDS - 1) * bar_gap;
  const int x0 = c.x1 + (spec_w - total_w) / 2;
  const int bottom = c.y2 - SPEC_PAD;
  const int col_h = seg_n * (SEG_H + SEG_GAP) - SEG_GAP;

  lv_draw_rect_dsc_t d;
  lv_draw_rect_dsc_init(&d);
  d.bg_opa = LV_OPA_COVER;
  d.radius = 1;

  for (int b = 0; b < NUM_BANDS; b++) {
    int lit = (int)(bar_val[b] * seg_n + 0.5f);
    int pk = (int)(bar_peak[b] * seg_n + 0.5f) - 1;
    if (pk >= seg_n) pk = seg_n - 1;
    int bx = x0 + b * (bar_w + bar_gap);

    lv_area_t a;
    a.x1 = bx;
    a.x2 = bx + bar_w - 1;
    a.y2 = bottom;
    a.y1 = bottom - col_h + 1;
    d.bg_color = seg_off;
    lv_draw_rect(layer, &d, &a);

    for (int s = 0; s < lit; s++) {
      a.y2 = bottom - s * (SEG_H + SEG_GAP);
      a.y1 = a.y2 - SEG_H + 1;
      d.bg_color = seg_color[s];
      lv_draw_rect(layer, &d, &a);
    }
    if (pk >= lit && pk >= 0) {  // zirvə xətti
      a.y2 = bottom - pk * (SEG_H + SEG_GAP);
      a.y1 = a.y2 - SEG_H + 1;
      d.bg_color = lv_color_white();
      lv_draw_rect(layer, &d, &a);
    }
  }
}

// ===================== RGB LED (musiqiyə görə hamar rəng) =====================
#if RGB_LED_ENABLE
static void hsv2rgb(float h, float s, float v, uint8_t &r, uint8_t &g, uint8_t &b) {
  float c = v * s;
  float hp = h / 60.0f;
  float x = c * (1.0f - fabsf(fmodf(hp, 2.0f) - 1.0f));
  float r1 = 0, g1 = 0, b1 = 0;
  if (hp < 1) { r1 = c; g1 = x; }
  else if (hp < 2) { r1 = x; g1 = c; }
  else if (hp < 3) { g1 = c; b1 = x; }
  else if (hp < 4) { g1 = x; b1 = c; }
  else if (hp < 5) { r1 = x; b1 = c; }
  else { r1 = c; b1 = x; }
  float m = v - c;
  r = (uint8_t)constrain((int)((r1 + m) * 255.0f), 0, 255);
  g = (uint8_t)constrain((int)((g1 + m) * 255.0f), 0, 255);
  b = (uint8_t)constrain((int)((b1 + m) * 255.0f), 0, 255);
}

// Rəng: səsin "ağırlıq mərkəzi" (bas = qırmızı, orta = yaşıl/mavi, yüksək = bənövşəyi)
// Parlaqlıq: ümumi enerji + bas vuruşunda qısa parıltı. Hamısı hamarlaşdırılıb.
static void led_update() {
  static float hue = 200.0f, val = 0.0f, bass_avg = 0.0f, flash = 0.0f;
  static uint8_t cooldown = 0;
  static uint8_t lr = 255, lg = 255, lb = 255;

  float bass = 0, mid = 0, treb = 0;
  for (int i = 0; i < 6; i++) bass += bar_val[i];
  for (int i = 6; i < 15; i++) mid += bar_val[i];
  for (int i = 15; i < NUM_BANDS; i++) treb += bar_val[i];
  bass /= 6.0f; mid /= 9.0f; treb /= 9.0f;
  float energy = bass * 0.5f + mid * 0.35f + treb * 0.15f;

  float sum = 0, wsum = 0;
  for (int i = 0; i < NUM_BANDS; i++) {
    sum += bar_val[i];
    wsum += bar_val[i] * i;
  }
  if (sum > 0.15f) {
    float cen = wsum / sum / (NUM_BANDS - 1);
    float ht = constrain((cen - 0.10f) / 0.45f, 0.0f, 1.0f) * 280.0f;
    hue += (ht - hue) * 0.10f;
  } else {
    hue += 0.3f;  // sakitlikdə rəng yavaş-yavaş dəyişir
    if (hue >= 360.0f) hue -= 360.0f;
  }

  bass_avg += (bass - bass_avg) * 0.04f;
  if (cooldown) cooldown--;
  if (bass > bass_avg * 1.25f + 0.10f && !cooldown) {  // bas vuruşu
    flash = 1.0f;
    cooldown = 6;
  }
  flash *= 0.88f;

  float tv = constrain(0.05f + energy * 1.2f + flash * 0.45f, 0.0f, 1.0f);
  if (is_muted) tv *= 0.2f;
  val += (tv - val) * (tv > val ? 0.45f : 0.12f);  // sürətli artış, yumşaq sönmə

  float v = val * val * RGB_LED_BRIGHT;  // gamma
  float sat = 1.0f - 0.3f * flash;
  uint8_t r, g, b;
  hsv2rgb(hue, sat, v, r, g, b);
  if (abs((int)r - lr) + abs((int)g - lg) + abs((int)b - lb) >= 3) {
    neopixelWrite(RGB_LED_PIN, r, g, b);
    lr = r; lg = g; lb = b;
  }
}

// Açılışda LED testi
static void led_boot_test() {
  const uint8_t c[3][3] = { { 60, 0, 0 }, { 0, 60, 0 }, { 0, 0, 60 } };
  for (int i = 0; i < 3; i++) {
    neopixelWrite(RGB_LED_PIN, c[i][0], c[i][1], c[i][2]);
    delay(160);
  }
  neopixelWrite(RGB_LED_PIN, 0, 0, 0);
}
#endif

static void spec_timer_cb(lv_timer_t *t) {
  float in[NUM_BANDS];
  analyzer.take(in);
  for (int b = 0; b < NUM_BANDS; b++) {
    if (in[b] > bar_val[b]) bar_val[b] += (in[b] - bar_val[b]) * 0.7f;
    else bar_val[b] = max(in[b], bar_val[b] - 0.07f);

    if (bar_val[b] >= bar_peak[b]) {
      bar_peak[b] = bar_val[b];
      bar_hold[b] = 10;
    } else if (bar_hold[b] > 0) {
      bar_hold[b]--;
    } else {
      bar_peak[b] = max(bar_val[b], bar_peak[b] - 0.03f);
    }
  }
  lv_obj_invalidate(spec_obj);
#if RGB_LED_ENABLE
  led_update();
#endif
}

// ===================== Məlumat panelinin yenilənməsi =====================
static void info_timer_cb(lv_timer_t *t) {
  static uint32_t last_b = 0, last_t = 0;
  static float ema = 0;
  static bool shown_default = false;

  uint32_t now = millis();
  uint32_t rb = rx_bytes;
  if (last_t != 0) {
    float dt = (now - last_t) / 1000.0f;
    if (dt > 0) {
      float r = (rb - last_b) / dt / 1024.0f;
      ema = ema * 0.5f + r * 0.5f;
    }
  }
  last_b = rb;
  last_t = now;

  char b[40];
  snprintf(b, sizeof(b), LV_SYMBOL_DOWNLOAD " %.1f KB/s", ema);
  lv_label_set_text(speed_lbl, b);

  // Bufer vəziyyəti
  if (g_buffering) {
    lv_label_set_text(buf_lbl, "BUF...");
    lv_obj_set_style_text_color(buf_lbl, lv_color_hex(0xFFD600), 0);
  } else {
    snprintf(b, sizeof(b), "%u KB", (unsigned)(ring.used() / 1024));
    lv_label_set_text(buf_lbl, b);
    lv_obj_set_style_text_color(buf_lbl, lv_color_hex(0x8A94A6), 0);
  }

  if (WiFi.status() == WL_CONNECTED) {
    int rssi = WiFi.RSSI();
    snprintf(b, sizeof(b), LV_SYMBOL_WIFI " %d dBm", rssi);
    lv_label_set_text(wifi_lbl, b);
    uint32_t col = rssi > -60 ? 0x00E5A0 : (rssi > -75 ? 0xFFD600 : 0xFF5252);
    lv_obj_set_style_text_color(wifi_lbl, lv_color_hex(col), 0);
  } else {
    lv_label_set_text(wifi_lbl, LV_SYMBOL_WIFI " Yoxdur");
    lv_obj_set_style_text_color(wifi_lbl, lv_color_hex(0xFF5252), 0);
  }

  char tmp[128];
  bool got_title = false, got_name = false;
  portENTER_CRITICAL(&meta_mux);
  if (title_dirty) {
    strlcpy(tmp, meta_title, sizeof(tmp));
    title_dirty = false;
    got_title = true;
  }
  portEXIT_CRITICAL(&meta_mux);
  if (got_title) {
    lv_label_set_text(song_lbl, tmp);
    shown_default = true;
  } else if (!shown_default && rb > 20000) {
    lv_label_set_text(song_lbl, "Canli yayim");
    shown_default = true;
  }

  portENTER_CRITICAL(&meta_mux);
  if (name_dirty) {
    strlcpy(tmp, meta_name, sizeof(tmp));
    name_dirty = false;
    got_name = true;
  }
  portEXIT_CRITICAL(&meta_mux);
  if (got_name) lv_label_set_text(station_lbl, tmp);
}

// ===================== Callback-lər =====================
static uint32_t my_tick_cb(void) { return millis(); }

void my_disp_flush(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map) {
  uint32_t w = area->x2 - area->x1 + 1;
  uint32_t h = area->y2 - area->y1 + 1;
#if USE_TFT_DMA
  tft.dmaWait();                          // əvvəlki ötürmə bitsin
  lv_draw_sw_rgb565_swap(px_map, w * h);  // TFT üçün bayt sırası
  tft.startWrite();
  tft.setAddrWindow(area->x1, area->y1, w, h);
  tft.pushPixelsDMA((uint16_t *)px_map, w * h);
  tft.endWrite();
#else
  tft.startWrite();
  tft.setAddrWindow(area->x1, area->y1, w, h);
  tft.pushColors((uint16_t *)px_map, w * h, true);
  tft.endWrite();
#endif
  lv_display_flush_ready(disp);
}

static void set_mute_visual(bool muted) {
  if (muted) {
    lv_obj_set_style_bg_color(mute_btn, lv_color_hex(0xFF5252), 0);
    lv_obj_set_style_bg_grad_color(mute_btn, lv_color_hex(0xB71C1C), 0);
    lv_obj_set_style_border_color(mute_btn, lv_color_hex(0xFF8A80), 0);
    lv_obj_set_style_shadow_width(mute_btn, 14, 0);
    lv_obj_set_style_shadow_color(mute_btn, lv_color_hex(0xFF3D3D), 0);
    lv_obj_set_style_shadow_opa(mute_btn, LV_OPA_60, 0);
    lv_label_set_text(mute_icon, LV_SYMBOL_MUTE);
    lv_obj_set_style_text_color(mute_icon, lv_color_white(), 0);
    lv_label_set_text(vol_label, "SESSIZ");
    lv_obj_set_style_text_color(vol_label, lv_color_hex(0xFF5252), 0);
  } else {
    lv_obj_set_style_bg_color(mute_btn, lv_color_hex(0x2B3242), 0);
    lv_obj_set_style_bg_grad_color(mute_btn, lv_color_hex(0x161A23), 0);
    lv_obj_set_style_border_color(mute_btn, lv_color_hex(0x3A4559), 0);
    lv_obj_set_style_shadow_width(mute_btn, 0, 0);
    lv_label_set_text(mute_icon, LV_SYMBOL_VOLUME_MAX);
    lv_obj_set_style_text_color(mute_icon, lv_color_hex(0x00E5A0), 0);
    lv_obj_set_style_text_color(vol_label, lv_color_hex(0x00E5A0), 0);
  }
}

// Yalnız hədəfi və yazını yeniləyir; səsin hamar keçidini audio axını edir
static void apply_volume(float v) {
  current_vol = constrain(v, 0.0f, 1.0f);
  update_target_gain();
  if (!is_muted) {
    char b[12];
    snprintf(b, sizeof(b), "%d%%", (int)(current_vol * 100 + 0.5f));
    lv_label_set_text(vol_label, b);
  }
}

static void slider_cb(lv_event_t *e) {
  lv_obj_t *s = (lv_obj_t *)lv_event_get_target(e);
  if (is_muted) {
    is_muted = false;
    set_mute_visual(false);
  }
  apply_volume(lv_slider_get_value(s) / 100.0f);
}

static void mute_cb(lv_event_t *e) {
  is_muted = !is_muted;
  set_mute_visual(is_muted);
  update_target_gain();
  if (!is_muted) apply_volume(current_vol);
}

static void apply_qr_state() {
  if (show_qr) {
    lv_obj_remove_flag(qr_wrap, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(info_cont, LV_OBJ_FLAG_HIDDEN);
    lv_obj_set_style_border_color(qr_btn, lv_color_hex(0x00E5A0), 0);
    lv_obj_set_style_text_color(qr_btn_lbl, lv_color_hex(0x00E5A0), 0);
  } else {
    lv_obj_add_flag(qr_wrap, LV_OBJ_FLAG_HIDDEN);
    lv_obj_remove_flag(info_cont, LV_OBJ_FLAG_HIDDEN);
    lv_obj_set_style_border_color(qr_btn, lv_color_hex(0x343E50), 0);
    lv_obj_set_style_text_color(qr_btn_lbl, lv_color_hex(0x8A94A6), 0);
  }
}

static void qr_btn_cb(lv_event_t *e) {
  show_qr = !show_qr;
  apply_qr_state();
  save_ui_prefs();
}

static void bl_btn_cb(lv_event_t *e) {
  g_screen_off = true;  // arxa işıq hamar söndürülür; ekrana toxunsan yenidən açılır
}

static void rot_btn_cb(lv_event_t *e) {
  orient_pending = true;  // loop() daxilində, LVGL-dən kənarda tətbiq olunur
}

// ===================== Yerləşmə =====================
static void layout_ui() {
  int cx, cy, cw, ch, sx, sy, sw, sh, vx, vy, vw, vh;
  if (!is_landscape) {
    cx = 6;   cy = 38;  cw = 228; ch = 102;
    sx = 6;   sy = 146; sw = 228; sh = 87;
    vx = 6;   vy = 246; vw = 228; vh = 64;
    bar_w = 7; bar_gap = 2; seg_n = 16;
  } else {
    cx = 6;   cy = 36;  cw = 150; ch = 107;
    sx = 164; sy = 36;  sw = 150; sh = 107;
    vx = 6;   vy = 152; vw = 308; vh = 78;
    bar_w = 4; bar_gap = 2; seg_n = 20;
  }
  spec_w = sw;
  spec_h = sh;
  build_palette(seg_n);

  // Başlıq
  lv_obj_align(rot_btn, LV_ALIGN_TOP_LEFT, 6, 2);
  lv_obj_align(bl_btn, LV_ALIGN_TOP_RIGHT, -6, 2);
  lv_obj_align(qr_btn, LV_ALIGN_TOP_RIGHT, -42, 2);
  lv_label_set_text(title_lbl, is_landscape ? "Internet Radio" : "Radio");  // dikeydə 3 düymə üçün yer qalsın
  lv_obj_align(title_lbl, LV_ALIGN_TOP_MID, is_landscape ? 0 : -14, 8);

  // QR / Məlumat kartı
  lv_obj_set_size(card, cw, ch);
  lv_obj_set_pos(card, cx, cy);
  lv_obj_align(qr_wrap, LV_ALIGN_CENTER, 0, 0);

  lv_obj_set_size(info_cont, cw, ch);
  lv_obj_set_pos(info_cont, 0, 0);
  int iw = cw - 20;
  lv_label_set_text(cap_lbl, is_landscape ? LV_SYMBOL_AUDIO " OYNAYIR" : LV_SYMBOL_AUDIO "  INDI OYNAYIR");
  lv_obj_set_pos(cap_lbl, 10, 8);
  // Bufer yazısı: dikeydə yuxarı sağda, üfüqidə WiFi sətrinin sağında (üst-üstə düşməsin)
  if (!is_landscape) lv_obj_align(buf_lbl, LV_ALIGN_TOP_RIGHT, -10, 8);
  else lv_obj_align(buf_lbl, LV_ALIGN_TOP_RIGHT, -10, 88);
  lv_obj_set_width(song_lbl, iw);
  lv_obj_set_pos(song_lbl, 10, 24);
  lv_obj_set_width(station_lbl, iw);
  lv_obj_set_pos(station_lbl, 10, 46);
  lv_obj_set_size(divider, iw, 1);
  lv_obj_set_pos(divider, 10, 66);
  lv_obj_set_pos(speed_lbl, 10, 72);
  if (!is_landscape) lv_obj_align(wifi_lbl, LV_ALIGN_TOP_RIGHT, -10, 72);
  else lv_obj_align(wifi_lbl, LV_ALIGN_TOP_LEFT, 10, 88);

  // Spektr
  lv_obj_set_size(spec_obj, sw, sh);
  lv_obj_set_pos(spec_obj, sx, sy);

  // Səs kartı
  lv_obj_set_size(vol_card, vw, vh);
  lv_obj_set_pos(vol_card, vx, vy);
  lv_obj_align(mute_btn, LV_ALIGN_LEFT_MID, 10, 0);
  lv_obj_align(vol_label, LV_ALIGN_RIGHT_MID, -6, 0);
  lv_obj_set_width(slider, vw - 136);
  lv_obj_align(slider, LV_ALIGN_CENTER, 0, 0);
}

static void apply_orientation() {
#if USE_TFT_DMA
  tft.dmaWait();
#endif
  tft.setRotation(is_landscape ? LANDSCAPE_ROT : 0);
  if (!load_calibration()) {  // bu istiqamət üçün kalibrləmə yoxdursa avtomatik et
    while (!run_calibration()) {}
  }
  tft.fillScreen(TFT_BLACK);
  lv_display_set_resolution(g_disp, is_landscape ? 320 : 240, is_landscape ? 240 : 320);
  layout_ui();
  lv_obj_invalidate(lv_screen_active());
}

// ===================== UI qurulması =====================
static void style_card(lv_obj_t *o, uint32_t c1, uint32_t c2) {
  lv_obj_remove_style_all(o);
  lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
  lv_obj_set_style_bg_color(o, lv_color_hex(c1), 0);
  lv_obj_set_style_bg_grad_color(o, lv_color_hex(c2), 0);
  lv_obj_set_style_bg_grad_dir(o, LV_GRAD_DIR_VER, 0);
  lv_obj_set_style_radius(o, 12, 0);
  lv_obj_set_style_border_width(o, 1, 0);
  lv_obj_set_style_border_color(o, lv_color_hex(0x262E3D), 0);
  lv_obj_remove_flag(o, LV_OBJ_FLAG_SCROLLABLE);
}

static lv_obj_t *make_icon_btn(lv_obj_t *parent, const char *txt, const lv_font_t *font,
                               lv_event_cb_t cb, lv_obj_t **lbl_out) {
  lv_obj_t *b = lv_button_create(parent);
  lv_obj_set_size(b, 30, 30);
  lv_obj_set_ext_click_area(b, 8);
  lv_obj_set_style_radius(b, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_style_bg_color(b, lv_color_hex(0x232A38), 0);
  lv_obj_set_style_bg_grad_color(b, lv_color_hex(0x12161E), 0);
  lv_obj_set_style_bg_grad_dir(b, LV_GRAD_DIR_VER, 0);
  lv_obj_set_style_border_width(b, 1, 0);
  lv_obj_set_style_border_color(b, lv_color_hex(0x343E50), 0);
  lv_obj_set_style_shadow_width(b, 0, 0);
  lv_obj_set_style_bg_color(b, lv_color_hex(0x00E5A0), LV_STATE_PRESSED);
  lv_obj_set_style_bg_grad_color(b, lv_color_hex(0x00B4FF), LV_STATE_PRESSED);
  lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
  lv_obj_t *l = lv_label_create(b);
  lv_label_set_text(l, txt);
  lv_obj_set_style_text_font(l, font, 0);
  lv_obj_set_style_text_color(l, lv_color_hex(0x8A94A6), 0);
  lv_obj_center(l);
  if (lbl_out) *lbl_out = l;
  return b;
}

static lv_obj_t *make_label(lv_obj_t *parent, const char *txt, const lv_font_t *font, uint32_t color) {
  lv_obj_t *l = lv_label_create(parent);
  lv_label_set_text(l, txt);
  lv_obj_set_style_text_font(l, font, 0);
  lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
  return l;
}

// Uzun mətn üçün axan yazı (marquee)
static lv_obj_t *make_marquee(lv_obj_t *parent, const char *txt, const lv_font_t *font, uint32_t color) {
  lv_obj_t *l = make_label(parent, txt, font, color);
  lv_label_set_long_mode(l, LBL_SCROLL);
  lv_obj_set_width(l, 100);
  return l;
}

void build_ui() {
  lv_obj_t *scr = lv_screen_active();
  lv_obj_set_style_bg_color(scr, lv_color_hex(0x05070A), 0);
  lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

  // --- Başlıq ---
  title_lbl = make_label(scr, "Internet Radio", &lv_font_montserrat_16, 0xFFFFFF);
  rot_btn = make_icon_btn(scr, LV_SYMBOL_REFRESH, &lv_font_montserrat_16, rot_btn_cb, NULL);
  qr_btn = make_icon_btn(scr, "QR", &lv_font_montserrat_12, qr_btn_cb, &qr_btn_lbl);
  bl_btn = make_icon_btn(scr, LV_SYMBOL_POWER, &lv_font_montserrat_16, bl_btn_cb, NULL);

  // --- QR / Məlumat kartı ---
  card = lv_obj_create(scr);
  style_card(card, 0x171C27, 0x0D1016);

  qr_wrap = lv_obj_create(card);
  lv_obj_remove_style_all(qr_wrap);
  lv_obj_set_size(qr_wrap, 96, 96);
  lv_obj_set_style_bg_opa(qr_wrap, LV_OPA_COVER, 0);
  lv_obj_set_style_bg_color(qr_wrap, lv_color_white(), 0);
  lv_obj_set_style_radius(qr_wrap, 8, 0);
  lv_obj_set_style_pad_all(qr_wrap, 6, 0);
  lv_obj_remove_flag(qr_wrap, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_t *qr = lv_qrcode_create(qr_wrap);
  lv_qrcode_set_size(qr, 84);
  lv_qrcode_set_dark_color(qr, lv_color_black());
  lv_qrcode_set_light_color(qr, lv_color_white());
  lv_qrcode_update(qr, radioUrl, strlen(radioUrl));
  lv_obj_center(qr);

  info_cont = lv_obj_create(card);
  lv_obj_remove_style_all(info_cont);
  lv_obj_remove_flag(info_cont, LV_OBJ_FLAG_SCROLLABLE);
  cap_lbl = make_label(info_cont, LV_SYMBOL_AUDIO "  INDI OYNAYIR", &lv_font_montserrat_12, 0x00E5A0);
  buf_lbl = make_label(info_cont, "BUF...", &lv_font_montserrat_12, 0x8A94A6);
  song_lbl = make_marquee(info_cont, "Qosulur...", &lv_font_montserrat_16, 0xFFFFFF);
  station_lbl = make_marquee(info_cont, "Canli radio yayimi", &lv_font_montserrat_12, 0x8A94A6);
  divider = lv_obj_create(info_cont);
  lv_obj_remove_style_all(divider);
  lv_obj_set_style_bg_opa(divider, LV_OPA_COVER, 0);
  lv_obj_set_style_bg_color(divider, lv_color_hex(0x262E3D), 0);
  speed_lbl = make_label(info_cont, LV_SYMBOL_DOWNLOAD " 0.0 KB/s", &lv_font_montserrat_12, 0xE6EAF0);
  wifi_lbl = make_label(info_cont, LV_SYMBOL_WIFI " --", &lv_font_montserrat_12, 0x00E5A0);

  // --- Spektr ---
  spec_obj = lv_obj_create(scr);
  style_card(spec_obj, 0x0C0F14, 0x080A0E);
  lv_obj_remove_flag(spec_obj, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_add_event_cb(spec_obj, spec_draw_cb, LV_EVENT_DRAW_MAIN, NULL);

  // --- Səs kartı ---
  vol_card = lv_obj_create(scr);
  style_card(vol_card, 0x171C27, 0x0D1016);

  mute_btn = lv_button_create(vol_card);
  lv_obj_set_size(mute_btn, 44, 44);
  lv_obj_set_style_radius(mute_btn, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_style_bg_opa(mute_btn, LV_OPA_COVER, 0);
  lv_obj_set_style_bg_grad_dir(mute_btn, LV_GRAD_DIR_VER, 0);
  lv_obj_set_style_border_width(mute_btn, 1, 0);
  lv_obj_set_style_bg_opa(mute_btn, LV_OPA_80, LV_STATE_PRESSED);
  lv_obj_set_ext_click_area(mute_btn, 8);
  lv_obj_add_event_cb(mute_btn, mute_cb, LV_EVENT_CLICKED, NULL);
  mute_icon = lv_label_create(mute_btn);
  lv_obj_set_style_text_font(mute_icon, &lv_font_montserrat_16, 0);
  lv_obj_center(mute_icon);

  vol_label = make_label(vol_card, "29%", &lv_font_montserrat_12, 0x00E5A0);
  lv_obj_set_width(vol_label, 52);
  lv_obj_set_style_text_align(vol_label, LV_TEXT_ALIGN_CENTER, 0);

  slider = lv_slider_create(vol_card);
  lv_obj_set_height(slider, 10);
  lv_slider_set_range(slider, 0, 100);
  lv_slider_set_value(slider, (int)(DEFAULT_VOLUME * 100 + 0.5f), LV_ANIM_OFF);
  // iz
  lv_obj_set_style_bg_color(slider, lv_color_hex(0x10141B), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(slider, LV_OPA_COVER, LV_PART_MAIN);
  lv_obj_set_style_radius(slider, 5, LV_PART_MAIN);
  lv_obj_set_style_border_width(slider, 1, LV_PART_MAIN);
  lv_obj_set_style_border_color(slider, lv_color_hex(0x2A3240), LV_PART_MAIN);
  // doldurma (qradiyent)
  lv_obj_set_style_bg_color(slider, lv_color_hex(0x00E5A0), LV_PART_INDICATOR);
  lv_obj_set_style_bg_grad_color(slider, lv_color_hex(0x00B4FF), LV_PART_INDICATOR);
  lv_obj_set_style_bg_grad_dir(slider, LV_GRAD_DIR_HOR, LV_PART_INDICATOR);
  lv_obj_set_style_radius(slider, 5, LV_PART_INDICATOR);
  // düymə (knob): ağır kölgə əvəzinə yüngül kontur
  lv_obj_set_style_bg_color(slider, lv_color_white(), LV_PART_KNOB);
  lv_obj_set_style_radius(slider, LV_RADIUS_CIRCLE, LV_PART_KNOB);
  lv_obj_set_style_pad_all(slider, 6, LV_PART_KNOB);
  lv_obj_set_style_border_width(slider, 3, LV_PART_KNOB);
  lv_obj_set_style_border_color(slider, lv_color_hex(0x00E5A0), LV_PART_KNOB);
  lv_obj_set_style_shadow_width(slider, 0, LV_PART_KNOB);
  lv_obj_set_style_outline_width(slider, 4, LV_PART_KNOB);
  lv_obj_set_style_outline_color(slider, lv_color_hex(0x00E5A0), LV_PART_KNOB);
  lv_obj_set_style_outline_opa(slider, LV_OPA_30, LV_PART_KNOB);
  lv_obj_set_style_outline_width(slider, 7, LV_PART_KNOB | LV_STATE_PRESSED);
  lv_obj_set_ext_click_area(slider, 16);  // nazik slayderə asan toxunma
  lv_obj_add_event_cb(slider, slider_cb, LV_EVENT_VALUE_CHANGED, NULL);

  set_mute_visual(false);
  apply_volume(current_vol);
  apply_qr_state();
  layout_ui();

  lv_timer_create(spec_timer_cb, 33, NULL);    // ~30 FPS spektr + LED
  lv_timer_create(info_timer_cb, 1000, NULL);  // məlumat paneli
}

// ===================== Setup / Loop =====================
void setup() {
  Serial.begin(115200);
  delay(200);
  setCpuFrequencyMhz(240);
  AudioToolsLogger.begin(Serial, AudioToolsLogLevel::Warning);

  tft.begin();
  tft.setRotation(0);
  tft.invertDisplay(true);
  tft.fillScreen(TFT_BLACK);
#if USE_TFT_DMA
  tft.initDMA();
#endif
  backlight_init();
#if RGB_LED_ENABLE
  led_boot_test();  // LED işləyirmi? qırmızı -> yaşıl -> mavi yanıb-sönür
#endif

  load_ui_prefs();
  update_target_gain();

  // PSRAM bufer
  Serial.printf("PSRAM: %s, boş: %u KB\n", psramFound() ? "var" : "YOXDUR", (unsigned)(ESP.getFreePsram() / 1024));
  if (!ring.begin(RING_BYTES)) {
    Serial.println("Bufer ayrıla bilmədi!");
    while (true) delay(1000);
  }
  g_prebuffer = min((size_t)PREBUFFER_BYTES, ring.capacity() / 2);
  Serial.printf("Bufer: %u KB (%s), ilkin doldurma: %u KB\n",
                (unsigned)(ring.capacity() / 1024), ring.inPsram() ? "PSRAM" : "daxili RAM",
                (unsigned)(g_prebuffer / 1024));

  auto config = out.defaultConfig(TX_MODE);
  if (!out.begin(config)) {
    Serial.println("AudioBoard xətası!");
    while (true) delay(1000);
  }
  analyzer.begin(config.sample_rate);
  analyzer.setChannels(config.channels);
  spectrumStream.p_out = &out;
  out.setVolume(CODEC_VOL);  // codec sabit qalır, səs proqram vasitəsilə idarə olunur
  decoder.begin();

  touch_begin_after_audio();
  tft.setRotation(is_landscape ? LANDSCAPE_ROT : 0);
  pinMode(0, INPUT_PULLUP);  // açılışda BOOT basılıdırsa = məcburi kalibrləmə
  bool force_cal = (digitalRead(0) == LOW);
  if (force_cal || !load_calibration()) {
    while (!run_calibration()) {}
  }

  url.setMetadataCallback(icy_cb);
  if (!url.begin(radioUrl, "audio/mp3")) {
    Serial.println("Radio açıla bilmədi!");
    while (true) delay(1000);
  }
  WiFi.setSleep(false);  // WiFi güc qənaətini söndür: daha sabit və sürətli axın
  WiFi.setAutoReconnect(true);
  ota_begin();

  tft.setRotation(is_landscape ? LANDSCAPE_ROT : 0);
  tft.fillScreen(TFT_BLACK);

  lv_init();
  lv_tick_set_cb(my_tick_cb);

  g_disp = lv_display_create(is_landscape ? 320 : 240, is_landscape ? 240 : 320);
  lv_display_set_flush_cb(g_disp, my_disp_flush);
#if USE_TFT_DMA
  lv_display_set_buffers(g_disp, buf1, buf2, sizeof(buf1), LV_DISPLAY_RENDER_MODE_PARTIAL);
#else
  lv_display_set_buffers(g_disp, buf1, NULL, sizeof(buf1), LV_DISPLAY_RENDER_MODE_PARTIAL);
#endif

  lv_indev_t *indev = lv_indev_create();
  lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
  lv_indev_set_read_cb(indev, touch_read_cb);
  lv_timer_set_period(lv_indev_get_read_timer(indev), 10);  // 10 ms: daha həssas
  lv_indev_set_scroll_limit(indev, 20);                      // yüngül sürüşmələr klikləməni pozmasın

  build_ui();

  // Audio tapşırıqları core 0-da, UI core 1-də (loop) işləyir
  BaseType_t r1 = xTaskCreatePinnedToCore(decode_task, "decode", 16384, NULL, 4, &h_dec, 0);
  BaseType_t r2 = xTaskCreatePinnedToCore(net_task, "net", 8192, NULL, 3, &h_net, 0);
  if (r1 != pdPASS || r2 != pdPASS) {
    Serial.printf("Tapşırıq yaradıla bilmədi! (decode=%d, net=%d) Boş RAM: %u KB\n",
                  (int)r1, (int)r2, (unsigned)(ESP.getFreeHeap() / 1024));
  }

  Serial.println("İşləyir...");
}

void loop() {
  backlight_tick();
  ArduinoOTA.handle();
  webServer.handleClient();

  if (orient_pending) {
    orient_pending = false;
    is_landscape = !is_landscape;
    apply_orientation();
    save_ui_prefs();
  }

  // BOOT düyməsini 1.5 san basılı saxla = cari istiqamətdə yenidən kalibrləmə
  static uint32_t bootDown = 0;
  if (digitalRead(0) == LOW) {
    if (!bootDown) bootDown = millis();
    else if (millis() - bootDown > 1500) {
      while (!run_calibration()) {}
      while (digitalRead(0) == LOW) delay(10);
      bootDown = 0;
      lv_obj_invalidate(lv_screen_active());
    }
  } else {
    bootDown = 0;
  }

  uint32_t wait = lv_timer_handler();
  delay(constrain(wait, 1u, 5u));
}