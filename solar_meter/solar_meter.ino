/*
 * solar_meter.ino — 일사량 측정 노드 (DOIT ESP32 DevKit V1)
 *
 *  - 측정용 패널(5V 400mA, 125x125mm) 단락 전류: INA219 (R100 = 0.1Ω, 0x40)
 *  - 패널 온도: DS18B20 (GPIO 4, 4.7kΩ 풀업)
 *  - 1분마다 깨어나 5초 동안 500ms 간격 10회 측정 → 1분 평균을 RTC 메모리에 저장
 *  - 10분 구간(시계 기준 00,10,20…분)이 끝나면 10분 평균을 Firebase에 업로드
 *  - 업로드 실패 시 10분 데이터를 플래시(NVS)에 보관 → 다음 전송 때 함께 전송, 성공하면 삭제
 *  - 오류·재시작 이유는 플래시에 저장 후 measured/status 에 업로드
 *  - v2.0: 원격 디버그 모드 (Firebase measured/config/debug 를 읽어 적용)
 *  - v2.0: 인터넷·시계 없이도 저장 (켜진 뒤 경과 시간으로 기록 → 시계를 맞추는 순간 실제 시각으로 변환)
 *  - v2.2: 원격 측정 시작·종료 (measured/config: measuring, rev, start_at, stop_at)
 *          종료 후(보관 모드)에도 해가 떠 있으면 1분마다 측정해 보드에만 보관(최대 11시간)하고 올리지 않음
 *          시작 명령을 받으면 버튼을 누른 시각(start_at) 이후의 측정값만 10분 기록으로 묶어 올림
 *          종료 명령을 받으면 버튼을 누른 시각(stop_at) 이후의 측정값은 올리지 않고 보드에 보관
 *  - v2.3: 실수 대비. 종료 후 20분은 밤이어도 측정을 계속해 보관 → 종료 취소 시 빈틈 없이 이어서 올림
 *          측정 시작 취소 → 보관 모드로 돌아감 (이미 올린 기록은 지우지 않음. 웹사이트가 취소된 측정 기간으로 표시)
 *  - v2.4: 명령 경로를 control/config 로 이동 (측정기는 읽기만). status/t_c·t_time 은 연결할 때마다 마지막 측정 온도로 갱신
 *          측정기는 데이터베이스의 기록을 지우지 않음 (규칙에서도 삭제 금지)
 *  - v2.4.1: 측정 시작·종료 상태가 플래시에 저장되지 않던 문제 수정
 *  - v2.4.2: 1분 값은 10회 중앙값. 튄 값·해 진 뒤 높은 값은 오류 기록으로 전송
 *  - v2.5: 시계를 맞추기 전 밤에 잰 값은 버림(측정 모드·디버그 꺼짐일 때). 보관 버퍼 18시간 초과 시 전부 지우지 않고 오래된 값만 버림
 *          밤 보관 모드도 연결 실패가 이어지면 30분 간격으로만 시도. 전압 부족 재시작이 반복되면 30분 쉼
 *          콜드 부팅 때 남아 있던 RTC 값(시계 전 높은 값 대기 등) 초기화
 *  - v2.5.1: 밤에 디버그 켜기를 받으면 1시간 더 자지 않고 다음 분부터 측정 (밤 보관 모드도 같음)
 *  - v2.5.2: INA219 칩의 128회 평균을 끄고 소프트웨어 평균(16회)으로 바꿈. 어두울 때 0 근처 값이 204~435mA 로 튀던 문제 수정
 *
 * 필요 라이브러리: Adafruit INA219, OneWire, DallasTemperature
 */
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <Adafruit_INA219.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <esp_sleep.h>
#include <esp_sntp.h>
#include <time.h>
#include <sys/time.h>
#include <vector>
#include <algorithm>

// ======================= 사용자 설정 =======================
// Wi-Fi 비밀번호, Firebase 계정, 설치 위치는 secrets.h에 둡니다 (GitHub에 올리지 않음).
// secrets.example.h를 같은 폴더에 secrets.h로 복사한 뒤 값을 채우세요.
#include "secrets.h"

// Wi-Fi: 이름은 자동 검색(가장 센 신호), 비밀번호는 모두 같음 (secrets.h의 WIFI_PASSWORD)
const char* WIFI_SSID_PREFIX = "";        // 비우면 모든 Wi-Fi가 후보. 예: "School" → School로 시작하는 것만
const int   WIFI_MAX_TRIES   = 4;         // 검색 후 신호 센 순서로 최대 몇 개까지 시도할지

// 야간 측정 중단 (secrets.h의 SITE_LAT/SITE_LON으로 해의 높이를 계산)
const double NIGHT_SUN_ELEV  = -6.0;      // 해 높이가 이 값(도)보다 낮으면 밤. -0.833=일몰, -6=시민박명 끝
const uint32_t NIGHT_STATUS_MIN = 60;     // 밤에 상태만 올리는 간격(분). 0이면 밤새 전송 안 함
const uint32_t STOP_POLL_MIN    = 10;     // 보관 모드(측정 종료)에서 명령을 확인하는 간격(분)
const uint32_t STOP_GRACE_MIN   = 20;     // 측정 종료 후에도 밤낮 상관없이 측정을 계속하는 시간(분). 종료 취소 대비
// ==========================================================

#define SERIAL_LOG 1                      // 1: 시리얼(115200) 로그 출력 (배터리 영향 거의 없음)
#define DEFAULT_DEBUG false               // 원격 설정을 한 번도 받지 못했을 때의 디버그 모드
                                          // 디버그 모드: 밤에도 측정·10분 전송 (원격: control/config/debug)
#define FW_VERSION "2.5.2"

// 핀
constexpr uint8_t ONE_WIRE_BUS = 4;
constexpr uint8_t I2C_SDA = 21;
constexpr uint8_t I2C_SCL = 22;

// INA219
constexpr uint8_t  INA_ADDR = 0x40;
constexpr float    SHUNT_OHM = 0.1f;      // R100
// 설정 레지스터: 32V 버스 범위, PGA ÷2 (±80mV), 버스·션트 각각 128회 평균, 연속 측정
// v2.5.2: INA219 칩의 128회 평균 기능을 쓰지 않음. 값이 0 근처(어두울 때)이면 음수(-1)가 섞이는데,
// 이 모듈의 평균 기능이 음수를 부호 없이 더해 "음수 개수 x 25.6mA" 같은 큰 값(204.7, 230.3, 409.5 mA…)을 내놓았음
// → 12비트 1회 변환(0.5ms)으로 바꾸고, 평균은 아래에서 소프트웨어로(부호 있는 값으로) 계산
constexpr uint16_t INA_CFG_RUN  = 0x299F; // 32V, PGA /2(±80mV), 버스·분류 12비트 1회, 연속
constexpr uint16_t INA_CFG_DOWN = 0x2998; // 같은 설정 + 절전 모드
constexpr int      INA_SUBREADS = 16;     // 측정 1회 = 2ms 간격 16번 읽어 평균 (칩 평균 대신)

// 측정·주기
constexpr int      SAMPLES          = 10;     // 1회 깨어날 때 측정 횟수
constexpr float    SPIKE_MA         = 50.0f;  // 중앙값과 이만큼(mA) 넘게 다른 값 1~2개 → "튄 값" 오류로 전송
constexpr float    NIGHT_HIGH_MA    = 30.0f;  // 해가 진 뒤(일몰~일출) 이 값(mA) 이상이면 "밤 높은 값" 오류로 전송
constexpr double   SUNSET_ELEV      = -0.833; // 일몰·일출 기준 해 높이(도)
constexpr uint32_t SAMPLE_INTERVAL  = 500;    // ms
constexpr uint32_t FIRST_SAMPLE_MS  = 400;    // 첫 측정 전 대기(DS18B20 11비트 변환 375ms)
constexpr uint32_t WINDOW_SEC       = 600;    // 업로드 구간 10분
constexpr int      WIN_MAX          = 12;     // 구간당 최대 1분 기록 수
constexpr uint32_t WAKE_OFFSET_MS   = 5000;   // 매 분 05초에 깨어남
constexpr int      QUEUE_MAX        = 144;    // 플래시 보관 최대 10분 기록 수(1일)
constexpr int      EVENT_MAX        = 16;     // 플래시 보관 최대 오류 수
constexpr int      ERR_SLOTS        = 20;     // Firebase status/errors 에 남길 개수

// Wi-Fi·HTTP 시간 제한
constexpr uint32_t WIFI_FAST_TIMEOUT_MS = 5000;   // 저장된 BSSID/채널로 연결
constexpr uint32_t WIFI_SCAN_TIMEOUT_MS = 8000;   // 검색 후 후보별 연결
constexpr uint32_t SCAN_MS_PER_CH       = 150;
constexpr uint32_t HTTP_TIMEOUT_MS      = 12000;

#if SERIAL_LOG
  #define LOG(...) Serial.printf(__VA_ARGS__)
#else
  #define LOG(...)
#endif

// ======================= 자료형 =======================
struct MinuteSample { uint32_t t; float i, vsh, vbus, tc; };   // 1분 평균 (없으면 NAN), t = 측정 시각
struct HeldMin { uint16_t ds; uint16_t i10; int16_t tc100; };  // 보관 모드 1분 측정값 (6바이트로 압축)
constexpr int      HELD_MAX  = 660;                        // 보관 모드에서 보드에 쌓는 최대 분 수(11시간)
constexpr uint16_t HELD_NA_I = 0xFFFF;
constexpr int16_t  HELD_NA_T = INT16_MIN;
struct Rec {                                               // 10분 기록
  uint32_t t;                                              // 구간 시작 epoch
  float i, imin, imax, vsh, vbus, tc;
  uint8_t n, nt;                                           // 전류·온도 유효 분 수
  uint8_t kind, flags;                                     // kind 0: 낮 10분 기록, 1: 밤 온도
};
constexpr uint8_t REC_UNSYNCED = 0x01;                     // t가 실제 시각이 아니라 "켜진 뒤 경과 초"인 기록
constexpr uint8_t KIND_DROP = 0xFE;                        // 측정 기간 밖이라 올리지 않을 기록
struct Ev { uint32_t t; uint16_t cnt; char msg[58]; };     // 오류 기록

// ======================= RTC 메모리 (딥슬립 중 유지) =======================
constexpr uint32_t MAGIC = 0x534F4C31;
RTC_DATA_ATTR uint32_t rtcMagic = 0;
RTC_DATA_ATTR uint32_t winStart = 0;
RTC_DATA_ATTR uint32_t lastSpikeEv = 0;                    // 마지막 "튄 값" 오류 기록 시각 (10분에 1번만)
RTC_DATA_ATTR uint32_t lastNightEv = 0;                    // 마지막 "밤 높은 값" 오류 기록 시각 (10분에 1번만)
RTC_DATA_ATTR uint32_t pendNightT = 0;                     // 시계를 맞추기 전 측정한 높은 값: 시계를 맞춘 뒤 밤이었는지 판단
RTC_DATA_ATTR float    pendNightI = NAN;
RTC_DATA_ATTR uint8_t  brownouts = 0;                      // 연속 전압 부족 재시작 횟수 (플래시 "bo" 와 같음)
RTC_DATA_ATTR uint8_t  winN = 0;
RTC_DATA_ATTR MinuteSample winBuf[WIN_MAX];
RTC_DATA_ATTR uint16_t wakesSinceTry = 0;
RTC_DATA_ATTR uint8_t  failStreak = 0;                     // 연속 전송 실패 횟수 (3번 넘으면 30분 간격으로 시도)
RTC_DATA_ATTR uint8_t  faultMask = 0;                      // bit0 INA219, bit1 DS18B20
RTC_DATA_ATTR char     apSsid[33] = "";
RTC_DATA_ATTR uint8_t  apBssid[6];
RTC_DATA_ATTR int32_t  apCh = 0;
RTC_DATA_ATTR bool     apValid = false;
RTC_DATA_ATTR char     idToken[1400] = "";
RTC_DATA_ATTR uint32_t tokenExp = 0;
RTC_DATA_ATTR char     lastReset[24] = "";
RTC_DATA_ATTR uint32_t lastTryEpoch = 0;                   // 마지막 업로드 시도 시각
RTC_DATA_ATTR bool     winUnsynced = false;                // 지금 쌓는 10분 구간이 시계를 맞추기 전에 시작됐는지
RTC_DATA_ATTR bool     debugMode = DEFAULT_DEBUG;          // 원격 디버그 모드 (플래시에도 저장)
RTC_DATA_ATTR bool     measuringMode = true;               // 원격 측정 시작(true)·종료(false) (플래시에도 저장)
RTC_DATA_ATTR uint32_t appliedRev = 0;                     // 마지막으로 적용한 시작·종료 명령 번호
RTC_DATA_ATTR uint32_t graceUntil = 0;                     // 이 시각까지는 보관 모드여도 측정 계속
RTC_DATA_ATTR uint32_t heldBase = 0;                       // 보관 측정값 기준 시각 (각 값은 이 시각 + ds초)
RTC_DATA_ATTR uint16_t heldN = 0, heldHead = 0;            // 보관 측정값 개수, 링 버퍼 시작 위치
RTC_DATA_ATTR bool     heldUnsynced = false;               // 보관 측정값이 시계를 맞추기 전 기준인지
RTC_DATA_ATTR HeldMin  held[HELD_MAX];
static bool gStopped = false;                              // 이번 깨어남이 보관 모드인지
static bool gUploaded = false;                             // 이번 깨어남에서 이미 전송했는지
static int  gTimeFixed = 0;                                // 이번 깨어남에서 실제 시각으로 바꾼 기록 수
static bool gConfigSeen = false;                           // 이번 전송에서 원격 설정을 읽었는지
static bool gNight = false;
static float gNightTemp = NAN;                            // 밤 상태 전송 때 잰 온도
RTC_DATA_ATTR float    lastTc = NAN;                       // 마지막으로 잰 온도 (status/t_c)
RTC_DATA_ATTR uint32_t lastTcTime = 0;                     // 그 시각
static void noteTemp(float tc) { if (!isnan(tc)) { lastTc = tc; lastTcTime = (uint32_t)time(nullptr); } }
static double sunElevation(time_t t);
static void checkNightHigh(uint32_t t, float i);
static bool isNight(time_t t);
RTC_DATA_ATTR uint32_t bootCount = 0;

// ======================= 전역 =======================
Adafruit_INA219 ina219(INA_ADDR);
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);
Preferences prefs;
static Rec qbuf[QUEUE_MAX + 1];
static Ev  evbuf[EVENT_MAX];

// ======================= 유틸 =======================
static bool timeValid(time_t t) { return t > 1700000000; }

static void fmtTime(time_t t, char* buf, size_t n, const char* f) {
  struct tm tm; localtime_r(&t, &tm); strftime(buf, n, f, &tm);
}

static String fnum(float v, int d) {
  if (isnan(v) || isinf(v)) return "null";
  return String(v, d);
}

static String jstr(const char* s) {                       // JSON 문자열 이스케이프
  String o = "\"";
  for (; *s; s++) {
    char c = *s;
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if ((uint8_t)c < 0x20) o += ' ';
    else o += c;
  }
  return o + "\"";
}

static const char* resetName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "POWERON";
    case ESP_RST_EXT:      return "EXT_RESET";
    case ESP_RST_SW:       return "SOFTWARE";
    case ESP_RST_PANIC:    return "PANIC";
    case ESP_RST_INT_WDT:  return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT:      return "WDT";
    case ESP_RST_DEEPSLEEP:return "DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_SDIO:     return "SDIO";
    default:               return "UNKNOWN";
  }
}

// ======================= 플래시: 오류 기록 =======================
static int eventsLoad() {
  prefs.begin("solar", true);
  int n = prefs.getUChar("evn", 0);
  if (n > EVENT_MAX) n = 0;
  if (n) prefs.getBytes("ev", evbuf, sizeof(Ev) * n);
  prefs.end();
  return n;
}

static void eventsSave(int n) {
  prefs.begin("solar", false);
  if (n) prefs.putBytes("ev", evbuf, sizeof(Ev) * n); else prefs.remove("ev");
  prefs.putUChar("evn", n);
  prefs.end();
}

static void addEvent(const char* msg) {
  LOG("[EVENT] %s\n", msg);
  int n = eventsLoad();
  time_t now = time(nullptr);
  uint32_t t = timeValid(now) ? (uint32_t)now : 0;
  if (n > 0 && strncmp(evbuf[n - 1].msg, msg, sizeof(evbuf[0].msg) - 1) == 0) {
    evbuf[n - 1].cnt++;                                    // 같은 오류 반복이면 횟수만 증가
    evbuf[n - 1].t = t;
  } else {
    if (n >= EVENT_MAX) { memmove(evbuf, evbuf + 1, sizeof(Ev) * (EVENT_MAX - 1)); n--; }
    evbuf[n].t = t;
    evbuf[n].cnt = 1;
    strlcpy(evbuf[n].msg, msg, sizeof(evbuf[n].msg));
    n++;
  }
  eventsSave(n);
}

// ======================= 플래시: 미전송 10분 기록 =======================
static int queueLoad() {
  prefs.begin("solar", true);
  int n = prefs.getUShort("qn", 0);
  if (n > QUEUE_MAX) n = 0;
  if (n) prefs.getBytes("q", qbuf, sizeof(Rec) * n);
  prefs.end();
  return n;
}

static void queueSave(int n) {
  prefs.begin("solar", false);
  if (n) prefs.putBytes("q", qbuf, sizeof(Rec) * n); else prefs.remove("q");
  prefs.putUShort("qn", n);
  prefs.end();
}

static void queueAppendMany(const Rec* rs, int cnt) {
  if (cnt <= 0) return;
  int n = queueLoad();
  for (int k = 0; k < cnt; k++) {
    if (n >= QUEUE_MAX) { memmove(qbuf, qbuf + 1, sizeof(Rec) * (QUEUE_MAX - 1)); n--; }
    qbuf[n++] = rs[k];
  }
  queueSave(n);
  LOG("[QUEUE] saved to flash, %d pending\n", n);
}

static void queueAppend(const Rec& r) { queueAppendMany(&r, 1); }

// 시계를 처음 맞춘 순간: "켜진 뒤 경과 초"로 저장된 기록을 실제 시각으로 바꿈 (offset = 실제 시각 - 경과 시각)
static void fixUnsynced(int64_t offset, Rec* recs, int nrec) {
  // 측정 모드·디버그 꺼짐이면 원래 밤에는 재지 않음 → 시계를 몰라 밤에 잰 값은 버림
  // (밤에 전원이 들어온 직후 1분 값, Wi-Fi 없이 밤새 잰 값 등이 기록으로 올라가지 않게)
  const bool dropNight = measuringMode && !debugMode;
  auto nightRec = [&](const Rec& r) { return dropNight && r.kind == 0 && isNight(r.t + WINDOW_SEC / 2); };
  int fixed = 0, dropped = 0;
  int n = queueLoad(), m = 0;
  for (int k = 0; k < n; k++) {
    Rec r = qbuf[k];
    if (r.flags & REC_UNSYNCED) {
      r.t = (uint32_t)((int64_t)r.t + offset); r.flags &= ~REC_UNSYNCED; fixed++;
      if (nightRec(r)) { dropped++; continue; }
    }
    qbuf[m++] = r;
  }
  if (fixed) queueSave(m);
  for (int k = 0; k < nrec; k++)
    if (recs[k].flags & REC_UNSYNCED) {
      recs[k].t = (uint32_t)((int64_t)recs[k].t + offset); recs[k].flags &= ~REC_UNSYNCED; fixed++;
      if (nightRec(recs[k])) { recs[k].kind = KIND_DROP; dropped++; }
    }
  if (winN > 0 && winUnsynced) {
    winStart = (uint32_t)((int64_t)winStart + offset);
    int w = 0;
    for (int k = 0; k < winN; k++) {
      winBuf[k].t = (uint32_t)((int64_t)winBuf[k].t + offset);
      if (dropNight && isNight(winBuf[k].t)) { dropped++; continue; }
      winBuf[w++] = winBuf[k];
    }
    winN = w;
    winUnsynced = false;
  }
  if (heldN > 0 && heldUnsynced) { heldBase = (uint32_t)((int64_t)heldBase + offset); heldUnsynced = false; }
  if (lastTcTime && !timeValid(lastTcTime)) lastTcTime = (uint32_t)((int64_t)lastTcTime + offset);
  if (!timeValid(lastTryEpoch)) lastTryEpoch = (uint32_t)((int64_t)lastTryEpoch + offset);
  if (pendNightT) {                                        // 시계 맞추기 전에 잰 높은 값이 밤이었는지 이제 판단
    uint32_t t = (uint32_t)((int64_t)pendNightT + offset);
    pendNightT = 0;
    checkNightHigh(t, pendNightI);
  }
  gTimeFixed += fixed;
  LOG("[TIME] offset %lld s, %d offline records fixed, %d night values dropped\n", offset, fixed, dropped);
}

// 전원이 꺼졌다 켜지면 "경과 초" 기준이 사라지므로, 이전 전원에서 시계 없이 저장한 기록은 시각을 알 수 없음
static int dropStaleUnsynced() {
  int n = queueLoad(), m = 0;
  for (int k = 0; k < n; k++) if (!(qbuf[k].flags & REC_UNSYNCED)) qbuf[m++] = qbuf[k];
  if (m != n) queueSave(m);
  return n - m;
}

// ======================= 플래시: Wi-Fi 기억 =======================
static void apLoadFromFlash() {
  prefs.begin("solar", true);
  String s = prefs.getString("ssid", "");
  size_t b = prefs.getBytes("bssid", apBssid, 6);
  apCh = prefs.getInt("ch", 0);
  prefs.end();
  apValid = s.length() > 0 && b == 6 && apCh > 0;
  strlcpy(apSsid, s.c_str(), sizeof(apSsid));
}

static void apRemember(const char* ssid, const uint8_t* bssid, int32_t ch) {
  bool changed = !apValid || strcmp(ssid, apSsid) != 0 || memcmp(bssid, apBssid, 6) != 0 || ch != apCh;
  strlcpy(apSsid, ssid, sizeof(apSsid));
  memcpy(apBssid, bssid, 6);
  apCh = ch;
  apValid = true;
  if (changed) {                                           // 바뀌었을 때만 플래시에 기록
    prefs.begin("solar", false);
    prefs.putString("ssid", apSsid);
    prefs.putBytes("bssid", apBssid, 6);
    prefs.putInt("ch", apCh);
    prefs.end();
    LOG("[WIFI] remembered %s ch%d\n", apSsid, (int)apCh);
  }
}

// ======================= 센서 =======================
static bool inaWrite(uint8_t reg, uint16_t v) {
  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg);
  Wire.write(v >> 8);
  Wire.write(v & 0xFF);
  return Wire.endTransmission() == 0;
}

// 해가 진 뒤인데 전류가 높으면 오류로 전송. 시계를 모르면 맞춘 뒤(fixUnsynced) 판단
static void checkNightHigh(uint32_t t, float i) {
  if (isnan(i) || i < NIGHT_HIGH_MA) return;
  if (!timeValid(t)) { pendNightT = t; pendNightI = i; return; }
  double el = sunElevation(t);
  if (el >= SUNSET_ELEV) return;
  if (lastNightEv != 0 && t - lastNightEv < 600) return;
  lastNightEv = t;
  char m[58];
  snprintf(m, sizeof(m), "night high %.1f mA (sun %.1f)", i, el);
  addEvent(m);                                             // 예: "night high 87.0 mA (sun -25.3)"
}

static void measure(MinuteSample& s, bool& inaOk, bool& dsOk) {
  Wire.begin(I2C_SDA, I2C_SCL);
  inaOk = ina219.begin(&Wire) && inaWrite(0x00, INA_CFG_RUN);

  sensors.begin();
  DeviceAddress addr;
  dsOk = sensors.getAddress(addr, 0);
  if (dsOk) {
    if (sensors.getResolution(addr) != 11) sensors.setResolution(addr, 11);  // 다를 때만 기록(EEPROM 보호)
    sensors.setWaitForConversion(false);
    sensors.requestTemperaturesByAddress(addr);
  }

  float vs[SAMPLES];                                       // 10회 분류 전압 → 중앙값 사용 (한 번 튄 값에 끌려가지 않게)
  float svb = 0, st = 0;
  int ni = 0, nt = 0;
  uint32_t start = millis() + FIRST_SAMPLE_MS;
  for (int k = 0; k < SAMPLES; k++) {
    uint32_t due = start + k * SAMPLE_INTERVAL;
    int32_t wait = (int32_t)(due - millis());
    if (wait > 0) delay(wait);

    if (inaOk) {
      float acc = 0;
      for (int r = 0; r < INA_SUBREADS; r++) {               // 변환 1회 약 1.1ms(분류+버스) → 2ms 간격이면 매번 새 값
        if (r) delay(2);
        acc += ina219.getShuntVoltage_mV();                 // 부호 있는 값 그대로 더함
      }
      vs[ni++] = acc / INA_SUBREADS;
      svb += ina219.getBusVoltage_V();
    }
    if (dsOk) {
      float t = sensors.getTempC(addr);
      if (t != DEVICE_DISCONNECTED_C && t > -55 && t < 125 && t != 85.0f) { st += t; nt++; }
      if (k < SAMPLES - 1) sensors.requestTemperaturesByAddress(addr);
    }
  }
  if (inaOk) inaWrite(0x00, INA_CFG_DOWN);                 // 잠자는 동안 INA219 절전

  float vsh = NAN;
  if (ni) {
    float tmp[SAMPLES];
    memcpy(tmp, vs, sizeof(float) * ni);
    std::sort(tmp, tmp + ni);
    vsh = (ni % 2) ? tmp[ni / 2] : (tmp[ni / 2 - 1] + tmp[ni / 2]) / 2;
    if ((tmp[ni - 1] - tmp[0]) / SHUNT_OHM > 5.0f) {         // 5초 안에 5mA 넘게 흔들리면 10회 값을 모두 기록(원인 추적용)
      LOG("[MEAS] spread %.2f mA:", (tmp[ni - 1] - tmp[0]) / SHUNT_OHM);
      for (int k = 0; k < ni; k++) LOG(" %.2f", vs[k] / SHUNT_OHM);
      LOG("\n");
    }
    // 튄 값: 10회 중 1~2개만 중앙값과 50mA 넘게 다름 → 오류 기록으로 전송 (구름처럼 여러 값이 함께 바뀌는 경우는 제외)
    int bad[SAMPLES], nb = 0;
    for (int k = 0; k < ni; k++) if (fabsf(vs[k] - vsh) / SHUNT_OHM > SPIKE_MA) bad[nb++] = k;
    uint32_t nowS = (uint32_t)time(nullptr);
    if (nb >= 1 && nb <= 2 && (lastSpikeEv == 0 || nowS - lastSpikeEv >= 600)) {
      lastSpikeEv = nowS ? nowS : 1;
      char m[58];
      int len = snprintf(m, sizeof(m), "spike%s med %.1f:", timeValid(nowS) ? "" : "(pre-sync)", vsh / SHUNT_OHM);
      for (int j = 0; j < nb && len < (int)sizeof(m); j++)
        len += snprintf(m + len, sizeof(m) - len, " #%d %.1f", bad[j], vs[bad[j]] / SHUNT_OHM);
      addEvent(m);                                         // 예: "spike med 0.4: #3 2100.0"  (#번호 = 10회 중 몇 번째, mA)
    }
  }
  s.vsh  = vsh;
  s.vbus = ni ? svb / ni : NAN;
  s.i    = ni ? s.vsh / SHUNT_OHM : NAN;                   // mV / Ω = mA
  s.tc   = nt ? st / nt : NAN;
  if (dsOk && nt == 0) dsOk = false;
  checkNightHigh((uint32_t)time(nullptr), s.i);
  LOG("[MEAS] I=%.2f mA  Vsh=%.3f mV  Vbus=%.3f V  T=%.2f C\n", s.i, s.vsh, s.vbus, s.tc);
}

static void checkFaults(bool inaOk, bool dsOk) {          // 상태가 바뀔 때만 기록
  uint8_t m = (inaOk ? 0 : 1) | (dsOk ? 0 : 2);
  uint8_t ch = m ^ faultMask;
  if (ch & 1) addEvent(inaOk ? "sensor: INA219 recovered" : "sensor: INA219 not found");
  if (ch & 2) addEvent(dsOk ? "sensor: DS18B20 recovered" : "sensor: DS18B20 read failed");
  faultMask = m;
}

// 밤 상태 전송용: DS18B20만 3회(약 1.2초) 측정해 평균
static float readTempOnly() {
  sensors.begin();
  DeviceAddress addr;
  bool ok = sensors.getAddress(addr, 0);
  float st = 0;
  int nt = 0;
  if (ok) {
    if (sensors.getResolution(addr) != 11) sensors.setResolution(addr, 11);
    sensors.setWaitForConversion(true);
    for (int k = 0; k < 3; k++) {
      sensors.requestTemperaturesByAddress(addr);
      float t = sensors.getTempC(addr);
      if (t != DEVICE_DISCONNECTED_C && t > -55 && t < 125 && t != 85.0f) { st += t; nt++; }
    }
  }
  bool dsOk = nt > 0;
  if (((faultMask >> 1) & 1) != (dsOk ? 0 : 1)) {         // 상태가 바뀔 때만 기록
    addEvent(dsOk ? "sensor: DS18B20 recovered" : "sensor: DS18B20 read failed");
    faultMask = (faultMask & 1) | (dsOk ? 0 : 2);
  }
  float t = dsOk ? st / nt : NAN;
  LOG("[MEAS] night T=%.2f C\n", t);
  return t;
}

// 이번 깨어남에서 막 마감한 구간의 1분 값 (종료 명령이 오면 누른 시각 이후 분을 빼고 다시 계산하려고 보관)
static MinuteSample gPrev[WIN_MAX];
static int gPrevN = 0;
static uint32_t gPrevStart = 0;
static Rec* gPend = nullptr;                               // 이번 전송에 함께 보낼 기록 (upload 가 설정)
static int gPendN = 0;

static Rec finalizeWindow() {
  Rec r = {};
  r.t = winStart;
  float si = 0, svsh = 0, svb = 0, st = 0;
  r.imin = NAN; r.imax = NAN;
  for (int k = 0; k < winN; k++) {
    const MinuteSample& m = winBuf[k];
    if (!isnan(m.i)) {
      si += m.i; svsh += m.vsh; svb += m.vbus; r.n++;
      if (isnan(r.imin) || m.i < r.imin) r.imin = m.i;
      if (isnan(r.imax) || m.i > r.imax) r.imax = m.i;
    }
    if (!isnan(m.tc)) { st += m.tc; r.nt++; }
  }
  r.i    = r.n ? si / r.n : NAN;
  r.vsh  = r.n ? svsh / r.n : NAN;
  r.vbus = r.n ? svb / r.n : NAN;
  r.tc   = r.nt ? st / r.nt : NAN;
  return r;
}

// ---------- 보관 모드 측정값 (RTC 링 버퍼) ----------
static void heldAdd(uint32_t t, float i, float tc) {
  if (heldN == 0) { heldBase = t; heldHead = 0; heldUnsynced = !timeValid(t); }
  if (t < heldBase) { heldN = 0; heldHead = 0; heldBase = t; heldUnsynced = !timeValid(t); }   // 시각이 거꾸로 감(시계 기준 바뀜): 새로 시작
  else if (t - heldBase > 65000) {                         // 기준에서 18시간 넘게 지남: 11시간보다 오래된 값만 버리고 기준을 옮김
    static HeldMin tmp[HELD_MAX];
    uint32_t nb = t - (uint32_t)HELD_MAX * 60;
    int m = 0;
    for (int k = 0; k < heldN; k++) {
      HeldMin h = held[(heldHead + k) % HELD_MAX];
      uint32_t at = heldBase + h.ds;
      if (at < nb) continue;
      h.ds = (uint16_t)(at - nb);
      tmp[m++] = h;
    }
    memcpy(held, tmp, sizeof(HeldMin) * m);
    heldN = m; heldHead = 0; heldBase = nb;
    if (heldN == 0) heldBase = t;
  }
  if (heldN == HELD_MAX) { heldHead = (heldHead + 1) % HELD_MAX; heldN--; }   // 가장 오래된 값 버림
  HeldMin& h = held[(heldHead + heldN) % HELD_MAX];
  h.ds = (uint16_t)(t - heldBase);
  h.i10 = isnan(i) ? HELD_NA_I : (uint16_t)constrain(lroundf(i * 10), 0, 65534);
  h.tc100 = isnan(tc) ? HELD_NA_T : (int16_t)constrain(lroundf(tc * 100), -32767, 32767);
  heldN++;
}

// 보관 측정값 중 [from, to) 사이만 10분 구간으로 묶음. 지금 진행 중인 구간이면 열린 구간(winBuf)으로 이어 감
static void heldRelease(uint32_t from, uint32_t to, bool continueOpen) {
  static Rec out[HELD_MAX / 10 + 4];
  int nout = 0;
  uint32_t nowSlot = (uint32_t)time(nullptr) / WINDOW_SEC * WINDOW_SEC;
  winN = 0;
  for (int k = 0; k < heldN; k++) {
    const HeldMin& h = held[(heldHead + k) % HELD_MAX];
    uint32_t t = heldBase + h.ds;
    if (t < from || t >= to) continue;
    uint32_t slot = t - t % WINDOW_SEC;
    if (winN > 0 && slot != winStart) {                    // 구간이 바뀌면 앞 구간 마감
      if (nout < (int)(sizeof(out) / sizeof(out[0]))) out[nout++] = finalizeWindow();
      winN = 0;
    }
    if (winN == 0) { winStart = slot; winUnsynced = false; }
    if (winN < WIN_MAX) {
      MinuteSample& m = winBuf[winN++];
      m.t = t;
      m.i = h.i10 == HELD_NA_I ? NAN : h.i10 / 10.0f;
      m.vsh = isnan(m.i) ? NAN : m.i * SHUNT_OHM;
      m.vbus = NAN;
      m.tc = h.tc100 == HELD_NA_T ? NAN : h.tc100 / 100.0f;
    }
  }
  if (winN > 0 && !(continueOpen && winStart == nowSlot)) { out[nout++] = finalizeWindow(); winN = 0; }
  heldN = 0; heldHead = 0;
  queueAppendMany(out, nout);
  LOG("[HELD] released %d windows (+%d open minutes) from %u\n", nout, winN, from);
}

// 열린 구간에서 [from, to) 밖의 1분 값 버림 (시작 전·종료 후 값 제거)
static void trimOpenWindow(uint32_t from, uint32_t to) {
  int m = 0;
  for (int k = 0; k < winN; k++) if (winBuf[k].t >= from && winBuf[k].t < to) winBuf[m++] = winBuf[k];
  winN = m;
}

// 열린 구간 마감 + 1분 값 사본 보관
static Rec finalizeKeep() {
  memcpy(gPrev, winBuf, sizeof(MinuteSample) * winN);
  gPrevN = winN;
  gPrevStart = winStart;
  Rec r = finalizeWindow();
  if (winUnsynced) r.flags |= REC_UNSYNCED;
  winN = 0;
  return r;
}

// 측정 기간 [from, to) 밖의 10분 기록 정리: 완전히 밖이면 버리고, 걸쳐 있으면(1분 값이 남아 있을 때) 다시 계산
// holdFrom: 이 시각(종료 시각이 든 10분 칸 시작) 이후의 1분 값은 버리지 않고 보드에 보관 (종료 취소 대비)
static void applyPeriod(uint32_t from, uint32_t to, uint32_t holdFrom = UINT32_MAX) {
  auto outside = [&](const Rec& r) { return r.t + WINDOW_SEC <= from || r.t >= to; };
  int n = queueLoad(), m = 0;
  for (int k = 0; k < n; k++) {
    const Rec& r = qbuf[k];
    if (r.kind == 0 && !(r.flags & REC_UNSYNCED) && outside(r)) continue;
    qbuf[m++] = r;
  }
  if (m != n) { queueSave(m); LOG("[CFG] dropped %d queued windows outside period\n", n - m); }
  for (int k = 0; k < gPendN; k++) {
    Rec& r = gPend[k];
    if (r.kind != 0 || (r.flags & REC_UNSYNCED)) continue;
    if (r.t == gPrevStart && holdFrom != UINT32_MAX)
      for (int j = 0; j < gPrevN; j++) if (gPrev[j].t >= holdFrom) heldAdd(gPrev[j].t, gPrev[j].i, gPrev[j].tc);
    if (outside(r)) { r.kind = KIND_DROP; continue; }
    if ((r.t < from || r.t + WINDOW_SEC > to) && r.t == gPrevStart && gPrevN > 0) {
      MinuteSample keep[WIN_MAX];                          // 열린 구간을 잠시 비켜 두고 사본으로 다시 계산
      int keepN = winN; uint32_t keepStart = winStart;
      memcpy(keep, winBuf, sizeof(MinuteSample) * winN);
      memcpy(winBuf, gPrev, sizeof(MinuteSample) * gPrevN);
      winN = gPrevN; winStart = gPrevStart;
      trimOpenWindow(from, to);
      if (winN > 0) r = finalizeWindow(); else r.kind = KIND_DROP;
      memcpy(winBuf, keep, sizeof(MinuteSample) * keepN);
      winN = keepN; winStart = keepStart;
    }
  }
}

// ======================= Wi-Fi =======================
static bool waitConnected(uint32_t ms) {
  uint32_t s = millis();
  while (millis() - s < ms) {
    wl_status_t st = WiFi.status();
    if (st == WL_CONNECTED) return true;
    if (st == WL_CONNECT_FAILED) return false;
    delay(50);
  }
  return false;
}

static bool wifiConnect(String& why) {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);

  // 1) 기억한 Wi-Fi에 BSSID·채널 고정으로 바로 연결 (검색 생략)
  if (apValid) {
    WiFi.begin(apSsid, WIFI_PASSWORD, apCh, apBssid, true);
    if (waitConnected(WIFI_FAST_TIMEOUT_MS)) {
      LOG("[WIFI] fast connect %s (%d dBm)\n", apSsid, WiFi.RSSI());
      return true;
    }
    LOG("[WIFI] fast connect failed, scanning\n");
    WiFi.disconnect();
    delay(100);
  }

  // 2) 검색 → 신호 센 순서로 시도
  int n = WiFi.scanNetworks(false, false, false, SCAN_MS_PER_CH);
  if (n <= 0) { why = "wifi: no network found"; return false; }

  struct Cand { char ssid[33]; uint8_t bssid[6]; int32_t ch; int32_t rssi; };
  Cand cand[WIFI_MAX_TRIES];
  int nc = 0;
  bool used[64] = {false};
  int lim = n < 64 ? n : 64;
  while (nc < WIFI_MAX_TRIES) {
    int best = -1;
    for (int i = 0; i < lim; i++) {
      if (used[i]) continue;
      String s = WiFi.SSID(i);
      wifi_auth_mode_t enc = WiFi.encryptionType(i);
      if (s.length() == 0 || enc == WIFI_AUTH_OPEN || enc == WIFI_AUTH_WPA2_ENTERPRISE) { used[i] = true; continue; }
      if (WIFI_SSID_PREFIX[0] && !s.startsWith(WIFI_SSID_PREFIX)) { used[i] = true; continue; }
      if (best < 0 || WiFi.RSSI(i) > WiFi.RSSI(best)) best = i;
    }
    if (best < 0) break;
    used[best] = true;
    strlcpy(cand[nc].ssid, WiFi.SSID(best).c_str(), 33);
    memcpy(cand[nc].bssid, WiFi.BSSID(best), 6);
    cand[nc].ch = WiFi.channel(best);
    cand[nc].rssi = WiFi.RSSI(best);
    nc++;
  }
  WiFi.scanDelete();
  if (nc == 0) { why = "wifi: no usable network"; return false; }

  String failedSsid[WIFI_MAX_TRIES];
  int nf = 0;
  for (int k = 0; k < nc; k++) {
    bool skip = false;                                     // 이미 실패한 이름은 건너뜀(비밀번호 다른 Wi-Fi)
    for (int j = 0; j < nf; j++) if (failedSsid[j] == cand[k].ssid) skip = true;
    if (skip) continue;
    LOG("[WIFI] try %s ch%d %d dBm\n", cand[k].ssid, (int)cand[k].ch, (int)cand[k].rssi);
    WiFi.begin(cand[k].ssid, WIFI_PASSWORD, cand[k].ch, cand[k].bssid, true);
    if (waitConnected(WIFI_SCAN_TIMEOUT_MS)) {
      apRemember(cand[k].ssid, cand[k].bssid, cand[k].ch);
      return true;
    }
    failedSsid[nf++] = cand[k].ssid;
    WiFi.disconnect();
    delay(100);
  }
  why = String("wifi: connect failed (") + nc + " tried, best " + cand[0].ssid + ")";
  return false;
}

static void wifiOff() {
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
}

// ======================= 시간 동기화 =======================
static void sntpStart() {
  sntp_set_sync_status(SNTP_SYNC_STATUS_RESET);
  configTzTime("KST-9", "pool.ntp.org", "time.google.com", "kr.pool.ntp.org");
}

static bool sntpWait(uint32_t ms) {
  uint32_t s = millis();
  while (millis() - s < ms) {
    if (sntp_get_sync_status() == SNTP_SYNC_STATUS_COMPLETED) return true;
    delay(50);
  }
  return false;
}

// ======================= Firebase =======================
static String jsonField(const String& body, const char* key) {   // "key": "value" 에서 value 추출
  int k = body.indexOf(String("\"") + key + "\"");
  if (k < 0) return "";
  int c = body.indexOf(':', k);
  int q1 = body.indexOf('"', c + 1);
  int q2 = body.indexOf('"', q1 + 1);
  if (c < 0 || q1 < 0 || q2 < 0) return "";
  return body.substring(q1 + 1, q2);
}

static bool firebaseSignIn(String& why) {
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  String url = String("https://identitytoolkit.googleapis.com/v1/accounts:signInWithPassword?key=") + FIREBASE_API_KEY;
  if (!http.begin(client, url)) { why = "auth: begin failed"; return false; }
  http.setTimeout(HTTP_TIMEOUT_MS);
  http.setConnectTimeout(HTTP_TIMEOUT_MS);
  http.addHeader("Content-Type", "application/json");
  String body = String("{\"email\":") + jstr(FIREBASE_EMAIL) + ",\"password\":" + jstr(FIREBASE_PASSWORD) +
                ",\"returnSecureToken\":true}";
  int code = http.POST(body);
  String resp = code > 0 ? http.getString() : "";
  http.end();
  if (code != 200) {
    String msg = code > 0 ? jsonField(resp, "message") : HTTPClient::errorToString(code);
    why = String("auth: http ") + code + " " + msg;
    return false;
  }
  String tok = jsonField(resp, "idToken");
  long exp = jsonField(resp, "expiresIn").toInt();
  if (tok.length() == 0 || tok.length() >= sizeof(idToken)) { why = "auth: bad token"; return false; }
  strlcpy(idToken, tok.c_str(), sizeof(idToken));
  time_t now = time(nullptr);
  tokenExp = timeValid(now) ? (uint32_t)now + (exp > 0 ? exp : 3600) - 300 : 0;
  return true;
}

// 데이터베이스 요청 (같은 TLS 연결을 설정 읽기와 업로드에 다시 써서 시간·전력 절약)
static WiFiClientSecure dbClient;
static int dbRequest(const char* method, const String& path, const String& body, String& resp) {
  dbClient.setInsecure();
  HTTPClient http;
  http.setReuse(true);
  String url = String(FIREBASE_DB_URL) + "/" + path + ".json?auth=" + idToken;
  if (!http.begin(dbClient, url)) return -100;
  http.setTimeout(HTTP_TIMEOUT_MS);
  http.setConnectTimeout(HTTP_TIMEOUT_MS);
  int code;
  if (body.length()) {
    http.addHeader("Content-Type", "application/json");
    code = http.sendRequest(method, (uint8_t*)body.c_str(), body.length());
  } else {
    code = http.sendRequest(method);
  }
  resp = code > 0 ? http.getString() : HTTPClient::errorToString(code);
  http.end();
  return code;
}

// JSON 에서 "key": 다음 값(문자열 그대로) 꺼내기. 없으면 ""
static String jsonRaw(const String& body, const char* key) {
  int k = body.indexOf(String("\"") + key + "\"");
  if (k < 0) return "";
  int c = body.indexOf(':', k);
  if (c < 0) return "";
  int e = c + 1;
  while (e < (int)body.length() && body[e] != ',' && body[e] != '}') e++;
  String v = body.substring(c + 1, e);
  v.trim();
  return v;
}

// control/config 읽기: {"debug": bool, "measuring": bool, "rev": 명령 번호(초), "start_at", "stop_at"}
static void readRemoteConfig() {
  String resp;
  int code = dbRequest("GET", "control/config", "", resp);   // 관리자 명령 (측정기는 읽기만)
  if (code == 401) return;                                 // 업로드 쪽에서 재로그인 후 처리
  if (code != 200) { LOG("[CFG] GET %d\n", code); return; }
  gConfigSeen = true;
  // 주의: applyPeriod 등이 안에서 prefs.begin/end 를 하므로, 여기서는 저장할 때만 잠깐 열고 바로 닫음

  String dv = jsonRaw(resp, "debug");                      // 디버그: 값이 있으면 그대로 따름
  if (dv == "true" || dv == "false") {
    bool want = dv == "true";
    if (want != debugMode) { debugMode = want; prefs.begin("solar", false); prefs.putBool("dbg", debugMode); prefs.end(); LOG("[CFG] debug -> %d\n", debugMode); }
  }

  // 측정 시작·종료: 새 명령(rev 가 바뀜)일 때만 적용. 버튼을 누른 시각 기준으로 측정값을 자름
  String mv = jsonRaw(resp, "measuring");
  uint32_t rev = (uint32_t)jsonRaw(resp, "rev").toInt();
  uint32_t startAt = (uint32_t)jsonRaw(resp, "start_at").toInt();
  uint32_t stopAt  = (uint32_t)jsonRaw(resp, "stop_at").toInt();
  if ((mv == "true" || mv == "false") && rev != 0 && rev != appliedRev && timeValid(time(nullptr))) {
    bool want = mv == "true";
    // 측정 기간: 측정 중이면 [시작, 끝없음), 보관이면 [시작, 종료) — 종료가 시작보다 앞이면 빈 기간
    uint32_t from = startAt;
    uint32_t to = want ? UINT32_MAX : (stopAt > startAt ? stopAt : startAt);
    if (want) {                                            // 측정 시작 또는 종료 취소
      applyPeriod(from, to);                               // 마감된 기록 중 시작 전 것 정리
      if (heldN > 0) heldRelease(from, to, true);          // 보관 값 중 시작 이후(종료 취소면 종료 뒤 값까지) 올림
      else if (winN > 0) trimOpenWindow(from, to);
    } else {                                               // 측정 종료 또는 시작 취소
      uint32_t holdFrom = to - to % WINDOW_SEC;            // 종료 시각이 든 칸부터는 1분 값을 보드에 보관
      applyPeriod(from, to, holdFrom);
      for (int j = 0; j < winN; j++) if (winBuf[j].t >= holdFrom) heldAdd(winBuf[j].t, winBuf[j].i, winBuf[j].tc);
      if (winN > 0) trimOpenWindow(from, to);
      if (stopAt > startAt) graceUntil = stopAt + STOP_GRACE_MIN * 60;   // 종료 후 20분은 계속 측정
    }
    measuringMode = want;
    appliedRev = rev;
    prefs.begin("solar", false);                           // 다른 함수가 prefs 를 닫은 뒤이므로 여기서 다시 열어 저장
    bool okM = prefs.putBool("meas", measuringMode) > 0;
    bool okR = prefs.putUInt("rev", appliedRev) > 0;
    prefs.end();
    LOG("[CFG] measuring -> %d (rev %u)%s\n", measuringMode, appliedRev, (okM && okR) ? "" : " [NVS save failed]");
  }
}

static String recObject(const Rec& r) {
  char ts[20];
  fmtTime(r.t, ts, sizeof(ts), "%Y-%m-%d %H:%M");
  String o = "{";
  o += "\"t\":" + String(r.t);
  o += ",\"time\":\"" + String(ts) + "\"";
  if (r.kind == 1) return o + ",\"t_c\":" + fnum(r.tc, 2) + "}";   // 밤 온도 기록
  o += ",\"i_ma\":" + fnum(r.i, 2);
  o += ",\"i_min\":" + fnum(r.imin, 2);
  o += ",\"i_max\":" + fnum(r.imax, 2);
  o += ",\"vshunt_mv\":" + fnum(r.vsh, 3);
  o += ",\"vbus_v\":" + fnum(r.vbus, 3);
  o += ",\"t_c\":" + fnum(r.tc, 2);
  o += ",\"n\":" + String(r.n);
  o += ",\"nt\":" + String(r.nt);
  return o + "}";
}

static String recPath(const Rec& r) {                     // log/ 또는 night/ YYYY-MM-DD/HHMM
  char d[11], hm[5];
  // 낮 기록은 10분 칸으로 맞춤. 시계 없이 쌓은 구간은 칸과 어긋날 수 있어 구간 가운데가 속한 칸을 씀
  time_t key = r.kind == 0 ? (time_t)((r.t + WINDOW_SEC / 2) / WINDOW_SEC * WINDOW_SEC) : (time_t)r.t;
  fmtTime(key, d, sizeof(d), "%Y-%m-%d");
  fmtTime(key, hm, sizeof(hm), "%H%M");
  return String(r.kind == 1 ? "night/" : "log/") + d + "/" + hm;
}

// 업로드: 플래시에 남은 기록 + 이번 기록 + 오류 + 상태를 한 번의 PATCH로 전송
// recs 는 이 함수가 책임짐: 보내지 못한 기록(실패, 또는 아직 시각을 모르는 기록)은 플래시에 보관
static bool upload(Rec* recs, int nrec) {
  String why;
  if (!wifiConnect(why)) { addEvent(why.c_str()); wifiOff(); for (int k = 0; k < nrec; k++) if (recs[k].kind != KIND_DROP) queueAppend(recs[k]); return false; }
  int32_t rssi = WiFi.RSSI();
  String ssid = WiFi.SSID();

  // 시계 맞추기. 처음 맞추는 순간이면 그때까지 "경과 초"로 저장한 기록을 실제 시각으로 변환
  time_t pre = time(nullptr);
  uint32_t m0 = millis();
  bool wasValid = timeValid(pre);
  sntpStart();
  if (!wasValid) {
    if (sntpWait(6000)) LOG("[TIME] synced\n");
    else LOG("[TIME] sync failed\n");
  }
  time_t now = time(nullptr);
  bool tv = timeValid(now);
  if (!wasValid && tv) fixUnsynced((int64_t)now - ((int64_t)pre + (millis() - m0) / 1000), recs, nrec);

  bool ok = false;
  if (FIREBASE_DB_URL[0] == 0 || FIREBASE_API_KEY[0] == 0) {
    addEvent("config: Firebase settings empty");
  } else if ((idToken[0] == 0 || !tv || tokenExp == 0 || (uint32_t)now >= tokenExp) && !firebaseSignIn(why)) {
    addEvent(why.c_str());
  } else {
    gPend = recs; gPendN = nrec;
    readRemoteConfig();                                    // 원격 디버그·측정 시작/종료 반영

    int qn = queueLoad();
    int en = eventsLoad();

    prefs.begin("solar", true);
    int slot = prefs.getUChar("errslot", 0) % ERR_SLOTS;
    prefs.end();

    char nowStr[20] = "unknown";
    if (tv) fmtTime(now, nowStr, sizeof(nowStr), "%Y-%m-%d %H:%M:%S");

    String b = "{";
    bool first = true;
    auto add = [&](const String& path, const String& val) {
      if (!first) b += ",";
      first = false;
      b += "\"" + path + "\":" + val;
    };

    const Rec* latest = nullptr;
    int sentQ = 0, holdQ = 0;
    std::vector<String> sentPaths;                         // 이번에 올리는 기록 경로
    for (int k = 0; k < qn; k++) {
      if (qbuf[k].flags & REC_UNSYNCED) { holdQ++; continue; }   // 아직 시각 모름 → 보관 유지
      sentPaths.push_back(recPath(qbuf[k]));
      add(sentPaths.back(), recObject(qbuf[k]));
      if (qbuf[k].kind == 0) latest = &qbuf[k];            // latest는 낮 측정 기록만
      sentQ++;
    }
    for (int k = 0; k < nrec; k++) {
      if ((recs[k].flags & REC_UNSYNCED) || recs[k].kind == KIND_DROP) continue;
      sentPaths.push_back(recPath(recs[k]));
      add(sentPaths.back(), recObject(recs[k]));
      if (recs[k].kind == 0) latest = &recs[k];
    }
    if (latest) {
      String lo = recObject(*latest);
      lo.remove(lo.length() - 1);
      lo += ",\"uploaded_at\":\"" + String(nowStr) + "\"}";
      add("latest", lo);
    }

    for (int k = 0; k < en; k++) {
      char et[24];
      if (evbuf[k].t) fmtTime(evbuf[k].t, et, sizeof(et), "%Y-%m-%d %H:%M:%S");
      else snprintf(et, sizeof(et), "<= %s", nowStr);      // 시간 동기화 전 오류
      String eo = String("{\"time\":\"") + et + "\",\"msg\":" + jstr(evbuf[k].msg) +
                  ",\"count\":" + evbuf[k].cnt + "}";
      add(String("status/errors/") + slot, eo);
      if (k == en - 1) add("status/last_error", eo);
      slot = (slot + 1) % ERR_SLOTS;
    }

    add("status/last_upload", String("\"") + nowStr + "\"");
    if (tv) add("status/last_upload_epoch", String((uint32_t)now));
    add("status/ssid", jstr(ssid.c_str()));
    add("status/rssi", String(rssi));
    add("status/channel", String(WiFi.channel()));
    add("status/backlog_sent", String(sentQ));
    add("status/offline_fixed", String(gTimeFixed));      // 이번에 실제 시각으로 바꾼 오프라인 기록 수
    add("status/boot_count", String(bootCount));
    add("status/last_reset", jstr(lastReset));
    add("status/ina219_ok", (faultMask & 1) ? "false" : "true");
    add("status/ds18b20_ok", (faultMask & 2) ? "false" : "true");
    add("status/fw", jstr(FW_VERSION));
    if (!isnan(lastTc)) {                                  // 마지막으로 잰 온도 (낮·밤·보관 모드 모두)
      char tt[20] = "unknown";
      if (timeValid(lastTcTime)) fmtTime(lastTcTime, tt, sizeof(tt), "%Y-%m-%d %H:%M:%S");
      add("status/t_c", fnum(lastTc, 2));
      add("status/t_time", String("\"") + tt + "\"");
    }
    // 모드는 "지금" 해의 높이로 판단 (밤에 전원이 다시 들어온 직후 첫 전송도 night 로 표시되게)
    bool nightNow = tv && isNight(now);
    add("status/mode", !measuringMode ? "\"stopped\"" : ((gNight || nightNow) && !debugMode) ? "\"night\"" : (debugMode && (nightNow || gNight)) ? "\"debug-night\"" : "\"day\"");
    add("status/measuring", measuringMode ? "true" : "false");
    add("status/config_rev", String(appliedRev));
    add("status/held_min", String(heldN));                // 보관 모드에서 보드에 쌓아 둔 측정 분 수
    add("status/debug", debugMode ? "true" : "false");
    if (gConfigSeen) add("status/config_seen", String("\"") + nowStr + "\"");
    if (tv) add("status/sun_elev", fnum((float)sunElevation(now), 1));
    b += "}";

    String resp;
    int code = dbRequest("PATCH", "measured", b, resp);
    if (code == 401 && firebaseSignIn(why)) {              // 토큰 만료 시 1회 재시도
      if (!gConfigSeen) { gPend = recs; gPendN = nrec; readRemoteConfig(); }
      code = dbRequest("PATCH", "measured", b, resp);
    }
    LOG("[FB] PATCH %d (%u bytes, %d backlog, %d held, %d events, debug %d)\n", code, b.length(), sentQ, holdQ, en, debugMode);

    if (code == 200) {
      ok = true;
      if (brownouts) {                                     // 전송까지 버텼으면 전원 정상으로 봄
        brownouts = 0;
        prefs.begin("solar", false); prefs.putUChar("bo", 0); prefs.end();
      }
      if (sentQ) {                                         // 보낸 기록만 삭제, 시각 모르는 기록은 남김
        int m = 0;
        for (int k = 0; k < qn; k++) if (qbuf[k].flags & REC_UNSYNCED) qbuf[m++] = qbuf[k];
        queueSave(m);
      }
      for (int k = 0; k < nrec; k++) if (recs[k].flags & REC_UNSYNCED) queueAppend(recs[k]);
      if (en) {
        eventsSave(0);
        prefs.begin("solar", false);
        prefs.putUChar("errslot", slot);
        prefs.end();
      }
    } else {
      String msg = String("upload: http ") + code + " " + resp;
      addEvent(msg.c_str());
    }
  }
  if (!ok) for (int k = 0; k < nrec; k++) if (recs[k].kind != KIND_DROP) queueAppend(recs[k]);   // 실패 → 플래시 보관

  // 늦게라도 시계가 맞춰지면 보관 기록을 실제 시각으로 바꿔 둠 (다음 전송 때 올라감)
  if (sntp_get_sync_status() != SNTP_SYNC_STATUS_COMPLETED) sntpWait(1500);
  time_t now2 = time(nullptr);
  if (!wasValid && !tv && timeValid(now2)) fixUnsynced((int64_t)now2 - ((int64_t)pre + (millis() - m0) / 1000), nullptr, 0);
  wifiOff();
  return ok;
}

// ======================= 해 높이 =======================
// 설치 위치의 태양 고도(도). 오차 약 0.1° 이내의 간이 천문식
static double sunElevation(time_t t) {
  const double D = M_PI / 180.0;
  double n = t / 86400.0 + 2440587.5 - 2451545.0;          // J2000 기준 일수
  double L = fmod(280.460 + 0.9856474 * n, 360.0);
  double g = fmod(357.528 + 0.9856003 * n, 360.0) * D;
  double lam = (L + 1.915 * sin(g) + 0.020 * sin(2 * g)) * D;
  double eps = (23.439 - 0.0000004 * n) * D;
  double ra  = atan2(cos(eps) * sin(lam), cos(lam));
  double dec = asin(sin(eps) * sin(lam));
  double gmst = fmod(280.46061837 + 360.98564736629 * n, 360.0);
  double ha = (gmst + SITE_LON) * D - ra;
  double lat = SITE_LAT * D;
  return asin(sin(lat) * sin(dec) + cos(lat) * cos(dec) * cos(ha)) / D;
}

static bool isNight(time_t t) { return sunElevation(t) < NIGHT_SUN_ELEV; }

static time_t nextDayStart(time_t now) {                   // 다음에 해가 기준 높이를 넘는 시각
  if (!isNight(now)) return now;                           // 이미 낮(밤 처리·전송 중에 해가 뜬 경우): 바로 다음 분에 깨어남
  for (time_t t = now + 300; t < now + 36 * 3600; t += 300) {
    if (!isNight(t)) {
      for (time_t u = t - 300; u <= t; u += 30) if (!isNight(u)) return u;
      return t;
    }
  }
  return now + 3600;
}

// ======================= 딥슬립 =======================
static void sleepMs(uint64_t ms) {
  LOG("[SLEEP] %llu ms\n", ms);
#if SERIAL_LOG
  Serial.flush();
#endif
  esp_sleep_enable_timer_wakeup(ms * 1000ULL);
  esp_deep_sleep_start();
}

static void goSleepNight() {                               // 아침 또는 다음 상태 전송 시각까지
  time_t now = time(nullptr);
  time_t dawn = nextDayStart(now);
  time_t target = dawn - dawn % 60 + 60 + WAKE_OFFSET_MS / 1000;   // 다음 분 05초
  if (NIGHT_STATUS_MIN > 0) {
    time_t hb = (time_t)lastTryEpoch + NIGHT_STATUS_MIN * 60;
    if (hb < target) target = hb;
  }
  int64_t ms = ((int64_t)target - now) * 1000;
  if (ms < 20000) ms = 20000;
  char a[20], b[20];
  fmtTime(dawn, a, sizeof(a), "%m-%d %H:%M");
  fmtTime(target, b, sizeof(b), "%m-%d %H:%M:%S");
  LOG("[NIGHT] sun %.1f deg, day starts %s, next wake %s\n", sunElevation(now), a, b);
  sleepMs((uint64_t)ms);
}

static void goSleep(uint32_t wakeMs) {
  struct timeval tv;
  gettimeofday(&tv, nullptr);
  uint64_t ms;
  if (timeValid(tv.tv_sec)) {                              // 매 분 05초에 맞춰 깨어남
    uint32_t inMin = (tv.tv_sec % 60) * 1000 + tv.tv_usec / 1000;
    ms = (60000 + WAKE_OFFSET_MS - inMin) % 60000;
    if (ms < 20000) ms += 60000;
  } else {
    uint32_t awake = millis() - wakeMs;
    ms = awake < 55000 ? 60000 - awake : 5000;
  }
  sleepMs(ms);
}

// ======================= 메인 =======================
void setup() {
  uint32_t wakeMs = millis();
  setCpuFrequencyMhz(80);
#if SERIAL_LOG
  Serial.begin(115200);
#endif
  setenv("TZ", "KST-9", 1);
  tzset();

  esp_reset_reason_t rr = esp_reset_reason();
  bool cold = (rr != ESP_RST_DEEPSLEEP) || rtcMagic != MAGIC;
  if (cold) {                                              // 전원 투입·재시작
    rtcMagic = MAGIC;
    winN = 0; winStart = 0; wakesSinceTry = 0; faultMask = 0; failStreak = 0;
    idToken[0] = 0; tokenExp = 0; lastTryEpoch = 0; winUnsynced = false;
    apLoadFromFlash();
    prefs.begin("solar", false);
    bootCount = prefs.getUInt("boots", 0) + 1;
    prefs.putUInt("boots", bootCount);
    debugMode = prefs.getBool("dbg", DEFAULT_DEBUG);       // 마지막으로 받은 원격 설정
    measuringMode = prefs.getBool("meas", true);
    appliedRev = prefs.getUInt("rev", 0);
    heldN = 0; heldHead = 0; graceUntil = 0;
    pendNightT = 0; lastSpikeEv = 0; lastNightEv = 0; lastTc = NAN; lastTcTime = 0;
    // 전압 부족 재시작이 연달아 나면(배터리 거의 바닥) Wi-Fi 를 켜지 않고 30분 쉼 → 재시작 반복으로 배터리를 더 쓰지 않게
    uint8_t boPrev = prefs.getUChar("bo", 0);
    brownouts = (rr == ESP_RST_BROWNOUT) ? (uint8_t)(boPrev < 250 ? boPrev + 1 : 250) : 0;
    if (brownouts != boPrev) prefs.putUChar("bo", brownouts);
    prefs.end();
    strlcpy(lastReset, resetName(rr), sizeof(lastReset));
    String m = String("reset: ") + lastReset;
    addEvent(m.c_str());
    int lost = dropStaleUnsynced();
    if (lost) {
      String l = String("time: ") + lost + " offline records lost (power off before sync)";
      addEvent(l.c_str());
    }
    if (brownouts >= 2) {
      addEvent("power: brownout repeated, resting 30 min");
      sleepMs(30ULL * 60000ULL);                             // 깨어나면 일반 딥슬립 깨어남으로 다시 시작
    }
  }
  LOG("\n[BOOT] %s wake, window %u/%d\n", cold ? "cold" : "sleep", winN, WIN_MAX);

  // 0-a) 보관 모드(관리자가 측정 종료)
  //   해가 떠 있으면 1분마다 측정해 보드(RTC)에만 쌓고 올리지 않음. 10분마다(밤에는 깰 때마다) 명령 확인
  //   시작 명령을 받으면 버튼을 누른 시각 이후 값만 10분 기록으로 묶어 바로 올림
  if (!measuringMode) {
    gStopped = true;
    time_t nowS = time(nullptr);
    bool tvS = timeValid(nowS);
    bool day = debugMode || !tvS || !isNight(nowS) || (uint32_t)nowS < graceUntil;   // 종료 후 20분은 밤에도 측정
    Rec last;
    int nrec = 0;
    if (winN > 0) {                                        // 종료 직전까지 쌓은 덜 찬 구간(종료 시각 이후 값은 이미 버림)
      last = finalizeKeep();
      nrec = 1;
    }
    if (day) {
      MinuteSample sm;
      bool inaOk, dsOk;
      measure(sm, inaOk, dsOk);                            // INA219는 측정 후 절전
      noteTemp(sm.tc);
      checkFaults(inaOk, dsOk);
      heldAdd((uint32_t)time(nullptr), sm.i, sm.tc);
    } else {
      Wire.begin(I2C_SDA, I2C_SCL);
      inaWrite(0x00, INA_CFG_DOWN);
    }
    wakesSinceTry++;
    int gap = failStreak >= 3 ? 30 : (int)STOP_POLL_MIN;
    bool nightDue = !day && (failStreak < 3 || wakesSinceTry >= 3);   // 밤에는 10분마다 깨므로 3번 = 30분
    if (cold || nrec || nightDue || wakesSinceTry >= gap) {
      wakesSinceTry = 0;
      bool okUp = upload(nrec ? &last : nullptr, nrec);    // 여기서 시작 명령을 받으면 보관 값이 올라감
      gUploaded = true;
      failStreak = okUp ? 0 : (failStreak < 255 ? failStreak + 1 : 255);
      lastTryEpoch = (uint32_t)time(nullptr);
    }
    if (!measuringMode && !day && !debugMode) sleepMs((uint64_t)STOP_POLL_MIN * 60000ULL);   // 밤 보관: 10분마다 확인 (방금 디버그를 켰으면 다음 분부터 측정)
    goSleep(wakeMs);                                       // 낮 보관 또는 측정 시작: 다음 분에 깨어남
  }

  // 0) 밤이면 측정하지 않음: 남은 구간만 정리하고, 정해진 간격으로 상태만 전송
  time_t now0 = time(nullptr);
  if (!debugMode && timeValid(now0) && isNight(now0)) {   // 디버그 모드에서는 밤에도 계속 측정
    gNight = true;
    Wire.begin(I2C_SDA, I2C_SCL);
    inaWrite(0x00, INA_CFG_DOWN);                          // 전원 투입 직후에도 INA219 절전
    Rec recs[2];
    int nrec = 0;
    bool haveLast = false;
    if (winN > 0) {                                        // 해 질 무렵 덜 찬 10분 구간
      recs[nrec++] = finalizeKeep();
      haveLast = true;
    }
    bool hbDue = NIGHT_STATUS_MIN > 0 && (uint32_t)now0 >= lastTryEpoch + NIGHT_STATUS_MIN * 60;
    if (haveLast || (cold && !gUploaded) || hbDue) {
      gNightTemp = readTempOnly();
      noteTemp(gNightTemp);
      if (!isnan(gNightTemp)) {                            // 밤 온도 기록 (measured/night)
        Rec nr = {};
        nr.t = (uint32_t)time(nullptr);
        nr.kind = 1;
        nr.tc = gNightTemp;
        nr.nt = 1;
        nr.i = nr.imin = nr.imax = nr.vsh = nr.vbus = NAN;
        recs[nrec++] = nr;
      }
      upload(recs, nrec);                                  // 실패하면 upload 안에서 플래시 보관
      lastTryEpoch = (uint32_t)time(nullptr);
    }
    if (debugMode) goSleep(wakeMs);                          // 방금 디버그 켜기를 받았으면 1시간 기다리지 않고 다음 분부터 측정
    goSleepNight();
  }

  // 1) 5초 측정
  MinuteSample s;
  bool inaOk, dsOk;
  measure(s, inaOk, dsOk);
  noteTemp(s.tc);
  checkFaults(inaOk, dsOk);

  // 2) 10분 구간 정리 → RTC 저장
  Rec ready;
  bool haveReady = false;
  time_t now = time(nullptr);
  bool tv = timeValid(now);
  {
    // 시계를 아직 못 맞췄으면 now 는 "켜진 뒤 경과 초"(딥슬립 중에도 계속 흐름). 그 기준으로 10분 구간을 나눠 저장
    uint32_t ws = (uint32_t)now - (uint32_t)now % WINDOW_SEC;
    // 시계를 맞추며 실제 시각으로 바뀐 구간은 칸과 어긋나 있음. 그 구간의 칸이 지금 칸이면 이어서 쌓음(같은 칸 중복 방지)
    if (winN > 0 && !winUnsynced && winStart % WINDOW_SEC != 0 &&
        (winStart + WINDOW_SEC / 2) / WINDOW_SEC * WINDOW_SEC >= ws) winStart = ws;
    if (winN > 0 && ws != winStart) {                      // 이전 10분 구간 완료
      ready = finalizeKeep();
      haveReady = true;
    }
    if (winN == 0) { winStart = ws; winUnsynced = !tv; }
    s.t = (uint32_t)now;
    if (winN < WIN_MAX) winBuf[winN++] = s;
  }

  // 3) 업로드
  // 연결이 계속 안 되면(3번 연속 실패) Wi-Fi 검색으로 배터리를 쓰지 않도록 30분 간격으로만 시도
  wakesSinceTry++;
  int gap = failStreak >= 3 ? 30 : 10;
  bool attempt = (cold && !gUploaded) || (haveReady && (failStreak < 3 || wakesSinceTry >= gap)) || (!tv && wakesSinceTry >= gap);
  if (attempt) {
    wakesSinceTry = 0;
    bool ok = upload(haveReady ? &ready : nullptr, haveReady ? 1 : 0);   // 실패하면 upload 안에서 플래시 보관
    failStreak = ok ? 0 : (failStreak < 255 ? failStreak + 1 : 255);
    lastTryEpoch = (uint32_t)time(nullptr);
  } else if (haveReady) {
    queueAppend(ready);                                    // 이번엔 시도하지 않음 → 플래시 보관
  }

  // 4) 다음 분까지 딥슬립
  goSleep(wakeMs);
}

void loop() {}
