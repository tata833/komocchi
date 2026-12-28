// M5Stack AtomS3 Lite + WS2812B 24連リング — 近接マッチ版 v5
//
// 状態は3つだけ
//   ・オン（待機）  : リング全体が弱く点灯
//   ・マッチング    : 互いに最寄りの相手が近くにいると、共通点の数に応じて、いきなり光る
//   ・オフ（スリープ）: 消灯
//
// v4 からの変更（2026-12-21 の班の話し合い）
// ・話しかけOK/NG、合図、同期演出、気配をなくした
// ・共通点が0個と1個は同じ光り方（個数の表示 d=0 では、どちらも1個分が光る）
//   質問ごとの色の表示 d=1 では、0個と1個の光り方が未決定。決まるまでは待機のまま
// ・ボタン: 5秒以上押す=スリープ / スリープ中に押す=起動 / それ以外は何もしない
//   （登録の消去は、編集ページの「消去」か、登録し直しで行う）
// ・質問は12問まで。v5サイト(v=4)と v4サイト(v=3, 8問) のどちらからも登録できる
// ・表示形式を登録データで切り替えられる: d=1 質問ごとの色の区画 / d=0 一致した数だけ点灯
// ・v4 のバッジとは照合しない（全台を v5 にそろえる）
// ・2026-12-28: バッジの番号に、1台ごとに違う部分を必ず使うように直した（下の addrBytes）
// ・2026-12-28: 起動したとき（スリープから起きたときも）、登録があれば、その内容を2秒間光らせる
// ・2026-12-28: 全台に同じプログラムを書き込めるようにした。こもっち本体の番号は、運営ページの
//   「バッジ診断」から1台に1回設定する（本体に保存。電源を切っても、書き込み直しても、登録を消しても残る）
// ・2026-12-28: リングの0番（光り始める位置）を、運営ページの「バッジ診断」から1台ごとに変えられるようにした
//
// 仕組み: 各Atomが「イベントID」「自分の回答」「自分にとって最寄りの相手のID」を
//         アドバタイズに載せて発信。相手の発信に自分のIDがあれば「互いに最寄り」
//
// ボード: "M5AtomS3"（または ESP32S3 Dev Module） / Tools > USB CDC On Boot: Enabled
// ライブラリ: FastLED
// 書き込むとき: スリープ中は書き込めない。ボタンで起動してから、または側面ボタン約2秒で書込モードにする
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <Preferences.h>
#include <FastLED.h>
#include <esp_sleep.h>
#include <driver/gpio.h>

// ===== 共通設定（全台同じ。台ごとに変える所はない）=====
#define NAME_HEAD        "KOMOCCHI"   // 番号がないときの名前。番号を付けると KOMOCCHI-07 になる（11文字まで）
#define SERVICE_UUID     "b5f3a1c0-4d2e-4f8a-9c1b-2a7e3d5f6a01"
#define CONFIG_CHAR_UUID "b5f3a1c1-4d2e-4f8a-9c1b-2a7e3d5f6a01"
#define STATUS_CHAR_UUID "b5f3a1c2-4d2e-4f8a-9c1b-2a7e3d5f6a01"
#define DEBUG_CHAR_UUID  "b5f3a1c3-4d2e-4f8a-9c1b-2a7e3d5f6a01"   // デバッグ情報（読み出し）
#define SIM_MS           30000   // 仮想の相手を有効にしておく時間
#define NQ               12     // 問題数の上限（Web側の問題はこれ以下にする）
#define ANSB             (NQ / 2)   // 回答のバイト数（4bit×12問）

// ===== 近接判定の初期値（Webから t=近く,切れる,気配 で上書きできる。気配は使わない）=====
#define DEF_NEAR      61    // -61dBm より強いと「範囲内」
#define DEF_EXIT      76    // -76dBm より弱くなると「範囲外」（NEARとの差でチラつき防止）
#define DEF_BRIGHT    60
#define HOLD_MS       1500  // 一致が途切れてもこの時間は点灯を保つ（瞬断対策）
#define FADE_OUT_MS   500   // 保持時間が過ぎたらこの時間で消える
#define SWITCH_MARGIN 6     // 最寄りを乗り換えるのに必要な差(dB)。チラつき防止
#define LOST_MS       3000  // この時間届かなければ消えた扱い
#define MAX_PEERS     12

// ===== 光り方 =====
#define MIN_MATCH     2     // 質問ごとの色の表示(d=1)だけで使う: 共通点がこの数以上で光る（0個と1個は未決定）
#define IDLE_LEVEL    40    // 待機中の弱い点灯の強さ（0〜255。0なら待機中は消灯）
#define SLEEP_HOLD_MS 5000  // これ以上押し続けるとスリープ
#define BOOT_SHOW_MS  2000  // 起動したとき、登録した内容を光らせる時間（受付での動作の確認用）
#define TOP_SHOW_MS   60000 // 0番の位置を決めている間、0番を光らせておく時間（切断するか topoff で終わる）
#define STATUS_DEBUG  0     // 1にすると本体LEDに照合の状態を出す（調整用。撮影・本番は0）

// ===== ハード =====
#define LED_PIN     2    // GroveのG2（黄線）→ リングのDI。光らなければ 1 に変更
#define LED_NUM     24   // リングのLED数（40個まで。それ以上はデータ形式の拡張が必要）
#define STATUS_PIN  35
#define BTN_PIN     41
#define MAX_MA      150  // 電池3個並列＋昇圧モジュール向けの電流制限（以前は400）

const uint16_t COMPANY_ID = 0xFFFF;
const uint8_t  MAGIC0 = 'H', MAGIC1 = 'X', PROTO = 4;
const uint64_t ALL_LEDS = (1ULL << LED_NUM) - 1;
const uint8_t  FLAG_GROUP = 0x04;
#define ADV_LEN (11 + ANSB)   // cid(2) magic(2) proto(1) event(2) flags(1) ans(6) nearest(3)

CRGB hexLeds[LED_NUM];   // 光らせる内容。0番は「光り始める位置」
CRGB ringOut[LED_NUM];   // 実際にリングへ送る並び。0番は配線の先頭のLED（showAll で hexLeds から作る）
CRGB statusLed[1];

Preferences prefs;
BLECharacteristic *configChar;
BLECharacteristic *statusChar;
BLECharacteristic *debugChar;
BLEScan *scanner;

// ---- 自分の登録内容 ----
uint8_t  answers[NQ];   // 0=未回答, 1〜15=選んだ選択肢
uint8_t  qcolor[NQ];    // 一致時の色（パレット番号）
uint64_t qmask[NQ];     // 一致時に光らせるLED
uint8_t  myId[3];       // 自分のBLEアドレス下位3バイト
uint8_t  unitNo = 0;    // こもっち本体の番号（1〜99。0=まだ設定していない）
char     unitName[12];  // Bluetoothの画面に出る名前
uint8_t  topLed = 0;    // 0番の位置。配線の先頭から数えて何個目のLEDを0番にするか（0〜LED_NUM-1）
uint16_t eventHash = 0; // イベントID（Webでハッシュ化した16bit）
int      nearRssi = -DEF_NEAR, exitRssi = -DEF_EXIT;
uint8_t  bright = DEF_BRIGHT;
bool     groupMode = false;
bool     countMode = false;  // true=一致した数だけ点灯 / false=質問ごとの色の区画
uint8_t  countColor = 7;     // 数で表示するときの色
uint8_t  segCount = NQ;      // 数で表示するときの区切りの数（登録した質問の数）

// ---- 状態 ----
uint8_t heldAns[ANSB];            // 一致表示に使う相手の回答（途切れても保持）
unsigned long pressedAt = 0;      // ボタンを押し始めた時刻（0=押していない）
#define SLEEP_MAGIC 0x4B4F4D4FUL
RTC_NOINIT_ATTR uint32_t sleepMagic;   // 再起動をまたいで「スリープに入る」を伝える

volatile bool phoneConnected = false;
volatile bool scanDone = true;

// スマホからの受信（分割送信を組み立てる。固定長バッファで受ける）
#define RX_MAX 400
char rxBuf[RX_MAX + 1];
int rxLen = 0;
char pendingBuf[RX_MAX + 1];
volatile bool hasPending = false;
volatile bool rxOverflow = false;
portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;

unsigned long flashUntil = 0, previewUntil = 0;
unsigned long testUntil = 0;              // LEDテスト（番号順に点灯）
unsigned long topUntil = 0;               // 0番の位置を決めている間、0番だけを赤く光らせる
unsigned long restartAt = 0;              // 番号を設定したあと、再起動する時刻（0=しない）

// ---- デバッグ: 仮想の相手（同じイベントの、互いに最寄りの相手として扱う）----
bool simActive = false;
unsigned long simUntil = 0;
uint8_t simAns[ANSB] = {0};
bool dbgMutual = false, dbgMatched = false;
bool lastMatched = false;

// ---- 周囲のAtom（同じイベントのものだけ記録）----
struct Peer {
  bool used;
  uint8_t addr[6];
  uint8_t flags;
  uint8_t ans[ANSB];     // 回答(4bit×12問)
  uint8_t nearestId[3];  // 相手にとっての最寄り
  float rssi;
  bool inRange;
  uint32_t lastSeen;
};
Peer peers[MAX_PEERS];
portMUX_TYPE peerMux = portMUX_INITIALIZER_UNLOCKED;

bool hasNearest = false;
uint8_t nearestAddr[6];
bool advDirty = true;

// ================= 共通 =================

// Web側の PALETTE と同じ番号
CRGB colorOf(int c) {
  switch (c) {
    case 1: return CRGB(255, 0, 0);     // 赤
    case 2: return CRGB(0, 255, 0);     // 緑
    case 3: return CRGB(0, 0, 255);     // 青
    case 4: return CRGB(255, 180, 0);   // 黄
    case 5: return CRGB(160, 0, 255);   // 紫
    case 6: return CRGB(0, 200, 255);   // 水色
    case 7: return CRGB(255, 255, 255); // 白
    case 8: return CRGB(255, 80, 0);    // 橙
    default: return CRGB(255, 255, 255);
  }
}
const CRGB WARM = CRGB(255, 110, 40);   // 待機中とスリープ操作の色（ロゴの暖色）

int hexNibble(char ch) {
  if (ch >= '0' && ch <= '9') return ch - '0';
  if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
  if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
  return -1;
}

bool allHex(const String &s) {
  for (unsigned int i = 0; i < s.length(); i++) if (hexNibble(s[i]) < 0) return false;
  return true;
}

String getVal(const String &s, const char *key) {
  String src = ";" + s, k = String(";") + key + "=";
  int i = src.indexOf(k);
  if (i < 0) return "";
  int st = i + k.length(), en = src.indexOf(';', st);
  return src.substring(st, en < 0 ? src.length() : en);
}

// BLEアドレスを、画面に書かれる順（aa:bb:cc:dd:ee:ff）の6バイトにそろえる
//   前の3つはメーカー共通、後ろの3つが1台ごとに違う。後ろの3つをバッジの番号に使う
//   getNative() はボード定義の版によって並びが逆になるため使わない（逆だと、全台が同じ番号になる）
void addrBytes(BLEAddress address, uint8_t *out) {
  auto s = address.toString();
  const char *p = s.c_str();
  for (int i = 0; i < 6; i++) out[i] = (hexNibble(p[i * 3]) << 4) | hexNibble(p[i * 3 + 1]);
}

uint8_t nibOf(const uint8_t *a, int q) { return (a[q / 2] >> ((q % 2) ? 0 : 4)) & 0x0F; }
void setNib(uint8_t *a, int q, uint8_t v) {
  if (q % 2) a[q / 2] = (a[q / 2] & 0xF0) | (v & 0x0F);
  else       a[q / 2] = (a[q / 2] & 0x0F) | (v << 4);
}

// 形式: v=4;e=<4桁>;a=<12桁>;c=<12桁>;m=<10桁×12>;t=<近く>,<切れる>,<気配>;b=<明るさ>;g=<0|1>;d=<0|1>;k=<色>;s=<区切り>
//   e: イベントID(16進4桁)  a: 各問の回答(16進1桁, 0=未回答)  c: 各問の色  m: 各問のLED(16進10桁)
//   t: 電波の閾値(dBmの絶対値)  b: 明るさ(5〜255)  g: グループモード
//   d: 0=一致した数だけ点灯 1=質問ごとの色  k: 数で表示するときの色  s: 数で表示するときの区切りの数
//   v=3（8問）も受け付ける。足りない値は初期値になる。z と n（0個の表示、OK/NG）は使わない（0個は常に1個と同じ）
bool parseConfig(const String &s) {
  String a = getVal(s, "a"), c = getVal(s, "c"), m = getVal(s, "m");
  int nq = a.length();
  if ((nq != 8 && nq != NQ) || (int)c.length() != nq || (int)m.length() != nq * 10) {
    Serial.printf("parse NG: 長さ a=%d c=%d m=%d（a は 8 か %d、m は a の10倍）\n",
                  (int)a.length(), (int)c.length(), (int)m.length(), NQ);
    return false;
  }
  if (!allHex(a + c + m)) { Serial.println("parse NG: 16進数でない文字"); return false; }

  uint16_t ev = 0;
  String e = getVal(s, "e");
  if (e.length()) {
    if (e.length() != 4 || !allHex(e)) { Serial.println("parse NG: e は16進4桁"); return false; }
    ev = (uint16_t)strtoul(e.c_str(), nullptr, 16);
  }
  int tn = DEF_NEAR, te = DEF_EXIT;
  String t = getVal(s, "t");
  if (t.length() && sscanf(t.c_str(), "%d,%d", &tn, &te) != 2) {
    Serial.println("parse NG: t は 近く,切れる"); return false;
  }
  tn = constrain(tn, 30, 100);
  te = constrain(te, tn + 3, 105);   // 切れる閾値は近くより弱く
  int b = DEF_BRIGHT;
  String bs = getVal(s, "b");
  if (bs.length()) b = constrain((int)bs.toInt(), 5, 255);
  String gs = getVal(s, "g"), ds = getVal(s, "d"), ks = getVal(s, "k"), ss = getVal(s, "s");

  for (int i = 0; i < NQ; i++) {
    answers[i] = (i < nq) ? hexNibble(a[i]) : 0;
    qcolor[i]  = (i < nq) ? hexNibble(c[i]) : 0;
    qmask[i]   = (i < nq) ? (strtoull(m.substring(i * 10, i * 10 + 10).c_str(), nullptr, 16) & ALL_LEDS) : 0;
  }
  eventHash = ev;
  nearRssi = -tn; exitRssi = -te;
  bright = b;
  groupMode  = (gs == "1");
  countMode  = (ds == "0");
  countColor = ks.length() ? constrain((int)ks.toInt(), 1, 8) : 7;
  segCount   = ss.length() ? constrain((int)ss.toInt(), 1, NQ) : nq;
  FastLED.setBrightness(bright);
  return true;
}

String emptyConfig() {
  String s = "v=4;e=0000;a=";
  for (int i = 0; i < NQ; i++) s += "0";
  s += ";c=";
  for (int i = 0; i < NQ; i++) s += "0";
  s += ";m=";
  for (int i = 0; i < NQ * 10; i++) s += "0";
  return s;
}

// スマホが読み出す値（回答と、本体の番号と、0番の位置）
void updateReadValue() {
  String a = "a=";
  for (int i = 0; i < NQ; i++) a += String(answers[i], HEX);
  char no[20];
  snprintf(no, sizeof(no), ";no=%02d;top=%02d", unitNo, topLed);
  a += no;
  configChar->setValue(a.c_str());
}

// ================= アドバタイズ =================
uint8_t myFlags() { return groupMode ? FLAG_GROUP : 0; }

void updateAdvertising() {
  uint8_t d[ADV_LEN];
  d[0] = COMPANY_ID & 0xFF;
  d[1] = COMPANY_ID >> 8;
  d[2] = MAGIC0; d[3] = MAGIC1; d[4] = PROTO;
  d[5] = eventHash & 0xFF; d[6] = eventHash >> 8;
  d[7] = myFlags();
  for (int k = 0; k < ANSB; k++) d[8 + k] = (answers[2 * k] << 4) | (answers[2 * k + 1] & 0x0F);
  if (hasNearest) memcpy(&d[8 + ANSB], &nearestAddr[3], 3);
  else memset(&d[8 + ANSB], 0, 3);

  BLEAdvertisementData adv;
  adv.setFlags(0x06);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  String md; md.concat((const char *)d, sizeof(d));
  adv.setManufacturerData(md);
#else
  adv.setManufacturerData(std::string((const char *)d, sizeof(d)));
#endif
  // 名前はスキャン応答側へ（アドバタイズ本体31バイトに収めるため）
  BLEAdvertisementData resp;
  resp.setCompleteServices(BLEUUID(SERVICE_UUID));
  resp.setName(unitName);

  BLEAdvertising *a = BLEDevice::getAdvertising();
  a->stop();
  a->setAdvertisementData(adv);
  a->setScanResponseData(resp);
  a->start();
}

void saveAndApply(const String &cfg) {
  prefs.putString("config", cfg);
  updateReadValue();
  advDirty = true;
  flashUntil   = millis() + 600;
  previewUntil = millis() + 2400;
  topUntil = 0;
  Serial.println("saved: " + cfg);
}

// ================= スキャン =================
class ScanCB : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) override {
    if (!dev.haveManufacturerData()) return;
    auto md = dev.getManufacturerData();
    if (md.length() < ADV_LEN) return;
    const uint8_t *d = (const uint8_t *)md.c_str();
    if (d[0] != (COMPANY_ID & 0xFF) || d[1] != (COMPANY_ID >> 8) ||
        d[2] != MAGIC0 || d[3] != MAGIC1 || d[4] != PROTO) return;
    uint16_t ev = d[5] | (d[6] << 8);
    if (ev != eventHash) return;           // 別イベントのバッジは無視

    int rssi = dev.getRSSI();
    uint8_t a[6];
    addrBytes(dev.getAddress(), a);
    uint32_t now = millis();

    portENTER_CRITICAL(&peerMux);
    int idx = -1, freeIdx = -1, oldest = 0;
    for (int i = 0; i < MAX_PEERS; i++) {
      if (peers[i].used && memcmp(peers[i].addr, a, 6) == 0) { idx = i; break; }
      if (!peers[i].used && freeIdx < 0) freeIdx = i;
      if (peers[i].lastSeen < peers[oldest].lastSeen) oldest = i;
    }
    if (idx < 0) {
      idx = (freeIdx >= 0) ? freeIdx : oldest;
      peers[idx].used = true;
      memcpy(peers[idx].addr, a, 6);
      peers[idx].rssi = rssi;
      peers[idx].inRange = false;
    }
    Peer &p = peers[idx];
    p.flags = d[7];
    memcpy(p.ans, &d[8], ANSB);
    memcpy(p.nearestId, &d[8 + ANSB], 3);
    p.rssi = p.rssi * 0.8f + rssi * 0.2f;   // ゆらぎを平滑化（大きいほどなめらか・反応は遅め）
    p.lastSeen = now;
    if (!p.inRange && p.rssi > nearRssi) p.inRange = true;
    else if (p.inRange && p.rssi < exitRssi) p.inRange = false;
    portEXIT_CRITICAL(&peerMux);
  }
};

void onScanComplete(BLEScanResults results) { scanDone = true; }

void keepScanning() {
  if (!scanDone) return;
  scanDone = false;
  scanner->clearResults();
  scanner->start(2, onScanComplete, false);
}

// 共通点の数（同じ回答をした質問の数）
int countMatch(const uint8_t *peerAns) {
  int n = 0;
  for (int q = 0; q < NQ; q++) if (answers[q] && nibOf(peerAns, q) == answers[q]) n++;
  return n;
}

// 光る条件: 個数の表示なら共通点が0個でも光る / 質問ごとの色の表示なら MIN_MATCH 個以上
bool lightsWith(int n) { return countMode || n >= MIN_MATCH; }

// 最寄りの相手を決め、「互いに最寄り」かどうかを判定
// 戻り値: 互いに最寄りの相手が見つかったら true（その回答を peerAns に入れる）
bool updatePairing(uint8_t *peerAns, bool &oneSided) {
  uint32_t now = millis();
  bool mutual = false;
  oneSided = false;

  portENTER_CRITICAL(&peerMux);
  int cur = -1, best = -1;
  for (int i = 0; i < MAX_PEERS; i++) {
    Peer &p = peers[i];
    if (!p.used) continue;
    if (now - p.lastSeen > LOST_MS) { p.used = false; continue; }
    if (!p.inRange) continue;
    if (hasNearest && memcmp(p.addr, nearestAddr, 6) == 0) cur = i;
    if (best < 0 || p.rssi > peers[best].rssi) best = i;
  }
  // 今の相手が範囲内なら、十分に強い相手が現れたときだけ乗り換える
  int chosen = best;
  if (cur >= 0 && best >= 0 && best != cur && peers[best].rssi < peers[cur].rssi + SWITCH_MARGIN) chosen = cur;

  bool changed;
  if (chosen < 0) {
    changed = hasNearest;
    hasNearest = false;
  } else {
    changed = !hasNearest || memcmp(nearestAddr, peers[chosen].addr, 6) != 0;
    hasNearest = true;
    memcpy(nearestAddr, peers[chosen].addr, 6);
    oneSided = true;
    if (memcmp(peers[chosen].nearestId, myId, 3) == 0) {   // 相手の最寄りも自分
      mutual = true;
      oneSided = false;
      memcpy(peerAns, peers[chosen].ans, ANSB);
    }
  }
  portEXIT_CRITICAL(&peerMux);

  if (changed) advDirty = true;
  return mutual;
}

// グループモード: 範囲内にいる「光る条件に合う人」との一致をまとめる
// outAns には「誰かと一致した問題だけ自分の回答、それ以外は0」を入れる（drawMasks にそのまま渡せる形）
bool groupMatch(uint8_t *outAns) {
  memset(outAns, 0, ANSB);
  bool any = false;
  uint32_t now = millis();
  portENTER_CRITICAL(&peerMux);
  for (int i = 0; i < MAX_PEERS; i++) {
    Peer &p = peers[i];
    if (!p.used || !p.inRange || now - p.lastSeen > LOST_MS) continue;
    if (!lightsWith(countMatch(p.ans))) continue;
    any = true;
    for (int q = 0; q < NQ; q++)
      if (answers[q] && nibOf(p.ans, q) == answers[q]) setNib(outAns, q, answers[q]);
  }
  portEXIT_CRITICAL(&peerMux);
  return any;
}

// ================= スマホとの接続（登録用）=================
class ServerCB : public BLEServerCallbacks {
  void onConnect(BLEServer *s) override {
    phoneConnected = true;
    BLEDevice::startAdvertising();
  }
  void onDisconnect(BLEServer *s) override {
    phoneConnected = false;
    BLEDevice::startAdvertising();
  }
};

// 分割送信の受信: "!" で開始、"#" で終了
class ConfigCB : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    auto val = c->getValue();
    const char *p = val.c_str();
    int n = val.length();
    portENTER_CRITICAL(&rxMux);
    for (int i = 0; i < n; i++) {
      char ch = p[i];
      if (ch == '!') { rxLen = 0; continue; }            // 送信開始
      if (ch == '#') {                                    // 送信終了
        memcpy(pendingBuf, rxBuf, rxLen);
        pendingBuf[rxLen] = 0;
        rxLen = 0;
        hasPending = true;
        continue;
      }
      if (rxLen < RX_MAX) rxBuf[rxLen++] = ch;
      else rxOverflow = true;
    }
    portEXIT_CRITICAL(&rxMux);
  }
};

// LEDテスト: 0番を赤、以降を白で番号順に点灯 → 登録内容を表示
void startLedTest() {
  testUntil = millis() + LED_NUM * 80 + 300;
  previewUntil = testUntil + 2400;
  topUntil = 0;
}

void handlePending() {
  if (rxOverflow) { rxOverflow = false; Serial.println("recv NG: データが長すぎます"); }
  if (!hasPending) return;
  static char local[RX_MAX + 1];
  portENTER_CRITICAL(&rxMux);
  hasPending = false;
  memcpy(local, pendingBuf, sizeof(local));
  portEXIT_CRITICAL(&rxMux);
  String cfg = String(local);

  Serial.println("recv: " + cfg);

  // ---- デバッグ用コマンド ----
  if (cfg.startsWith("sim=")) {          // 仮想の相手: sim=<回答12桁（8桁も可）>
    String a = cfg.substring(4);
    if ((a.length() == NQ || a.length() == 8) && allHex(a)) {
      memset(simAns, 0, ANSB);
      for (int q = 0; q < (int)a.length(); q++) setNib(simAns, q, hexNibble(a[q]));
      simActive = true;
      simUntil = millis() + SIM_MS;
      statusChar->setValue("SIM");
    } else {
      statusChar->setValue("ERR");
    }
    statusChar->notify();
    return;
  }
  if (cfg == "simoff")   { simActive = false; statusChar->setValue("SIMOFF"); statusChar->notify(); return; }
  if (cfg == "test")     { startLedTest(); statusChar->setValue("TEST"); statusChar->notify(); return; }
  if (cfg == "clear") {                  // 登録を消す
    String e = emptyConfig();
    parseConfig(e);
    saveAndApply(e);
    statusChar->setValue("RESET"); statusChar->notify(); return;
  }
  if (cfg.startsWith("no=")) {           // こもっち本体の番号: no=<1〜99>。保存して再起動し、新しい名前にする
    int no = cfg.substring(3).toInt();
    if (no >= 1 && no <= 99) {
      prefs.putUChar("no", no);
      restartAt = millis() + 800;        // 返事を送り終えるまで待つ
      statusChar->setValue("NO");
    } else {
      statusChar->setValue("ERR");
    }
    statusChar->notify();
    return;
  }
  if (cfg.startsWith("top=")) {          // 0番の位置: top=<0〜23>。保存して、新しい0番を赤く光らせる
    String t = cfg.substring(4);
    bool digits = t.length() >= 1 && t.length() <= 2;
    for (unsigned int i = 0; i < t.length(); i++) if (t[i] < '0' || t[i] > '9') digits = false;
    int top = digits ? t.toInt() : LED_NUM;
    if (top < LED_NUM) {
      if (top != topLed) { topLed = top; prefs.putUChar("top", topLed); updateReadValue(); }
      testUntil = flashUntil = previewUntil = 0;
      topUntil = millis() + TOP_SHOW_MS;
      statusChar->setValue("TOP");
    } else {
      statusChar->setValue("ERR");
    }
    statusChar->notify();
    return;
  }
  if (cfg == "topoff")   { topUntil = 0; statusChar->setValue("TOPOFF"); statusChar->notify(); return; }
  if (cfg == "wave")     { statusChar->setValue("ERR"); statusChar->notify(); return; }     // 合図はなくした
  if (cfg == "toggleok") { statusChar->setValue("NGOFF"); statusChar->notify(); return; }   // OK/NGはなくした

  if (parseConfig(cfg)) {
    saveAndApply(cfg);
    statusChar->setValue("OK");
  } else {
    parseConfig(prefs.getString("config", emptyConfig()));
    statusChar->setValue("ERR");
  }
  statusChar->notify();
}

// ================= 表示 =================
// 質問ごとの色の区画（onlyMatched=true なら一致した質問だけ）
void drawMasks(const uint8_t *peerAns, bool onlyMatched) {
  fill_solid(hexLeds, LED_NUM, CRGB::Black);
  for (int q = 0; q < NQ; q++) {
    if (answers[q] == 0) continue;
    if (onlyMatched && nibOf(peerAns, q) != answers[q]) continue;   // この問題は不一致
    CRGB col = colorOf(qcolor[q]);
    for (int i = 0; i < LED_NUM; i++) if ((qmask[q] >> i) & 1) hexLeds[i] = col;
  }
}

// 一致した数だけ、0番から区画を点灯
void drawCount(int n) {
  fill_solid(hexLeds, LED_NUM, CRGB::Black);
  int segs = segCount;
  int to = (min(n, segs) * LED_NUM * 2 + segs) / (2 * segs);   // 四捨五入（サイトの countFills と同じ）
  for (int i = 0; i < to; i++) hexLeds[i] = colorOf(countColor);
}

void drawMatch(const uint8_t *peerAns) {
  if (countMode) drawCount(max(1, countMatch(peerAns)));   // 0個は1個と同じ
  else           drawMasks(peerAns, true);
}

CRGB idleColor() { CRGB c = WARM; c.nscale8(IDLE_LEVEL); return c; }

void drawHex(bool matched, const uint8_t *peerAns) {
  static unsigned long lastMatchAt = 0;
  unsigned long now = millis();
  if (matched) {            // 一致している間は相手の回答を覚えておく
    memcpy(heldAns, peerAns, ANSB);
    lastMatchAt = now;
    lastMatched = true;
  }
  if (pressedAt && now - pressedAt > 800) {   // スリープ操作: 押している間、リングが埋まっていく
    int lit = (int)((now - pressedAt - 800) * LED_NUM / (SLEEP_HOLD_MS - 800));
    for (int i = 0; i < LED_NUM; i++) hexLeds[i] = (i <= lit) ? WARM : CRGB(CRGB::Black);
    return;
  }
  if (now < topUntil) {     // 0番の位置を決めている間: 0番だけを赤く光らせる
    fill_solid(hexLeds, LED_NUM, CRGB::Black);
    hexLeds[0] = CRGB::Red;
    return;
  }
  if (now < testUntil) {    // LEDテスト: 0番=赤、1番から白で順に点灯（向きと配線の確認用）
    int k = (int)((now - (testUntil - LED_NUM * 80 - 300)) / 80);
    for (int i = 0; i < LED_NUM; i++)
      hexLeds[i] = (i > k) ? CRGB(CRGB::Black) : (i == 0 ? CRGB(CRGB::Red) : CRGB(80, 80, 80));
    return;
  }
  if (now < flashUntil) {   // 登録直後: 白い光がリングを一周する
    int lit = (int)((600 - (flashUntil - now)) * LED_NUM / 600);
    for (int i = 0; i < LED_NUM; i++) hexLeds[i] = (i <= lit) ? CRGB(CRGB::White) : CRGB(CRGB::Black);
    return;
  }
  if (now < previewUntil) { // 登録内容の確認（全問一致したときの光り方）
    int n = 0;
    for (int q = 0; q < NQ; q++) if (answers[q]) n++;
    if (countMode) drawCount(n);
    else           drawMasks(peerAns, false);
    return;
  }

  // 一致: いきなり点灯。途切れても HOLD_MS は保ち、そのあと待機の弱い点灯へ戻る
  unsigned long since = now - lastMatchAt;
  if (lastMatched && since < HOLD_MS + FADE_OUT_MS) {
    drawMatch(heldAns);
    if (since >= HOLD_MS) {
      uint8_t back = (uint8_t)((since - HOLD_MS) * 255 / FADE_OUT_MS);
      CRGB idle = idleColor();
      for (int i = 0; i < LED_NUM; i++) hexLeds[i] = blend(hexLeds[i], idle, back);
    }
    return;
  }
  lastMatched = false;
  fill_solid(hexLeds, LED_NUM, idleColor());   // 待機中
}

// 0番の位置のぶんだけ並びをずらして、リングへ送る
void showAll() {
  for (int i = 0; i < LED_NUM; i++) ringOut[(i + topLed) % LED_NUM] = hexLeds[i];
  FastLED.show();
}

// 本体LED: スマホ接続中=緑、それ以外は消灯
// STATUS_DEBUG=1 のときだけ、互いに最寄り=青 / 片側だけ最寄り=青の点滅
void drawStatus(bool mutual, bool oneSided) {
  statusLed[0] = CRGB::Black;
  if (phoneConnected) statusLed[0] = CRGB(0, 30, 0);
#if STATUS_DEBUG
  else if (mutual)    statusLed[0] = CRGB(0, 0, 30);
  else if (oneSided && millis() % 600 < 300) statusLed[0] = CRGB(0, 0, 30);
#endif
}

// ================= スリープ =================
// 5秒押したら、消灯 → 再起動 → BLEを始める前にライトスリープに入る（BLEの後始末をしなくて済む）
void enterSleep() {
  Serial.println("スリープ");
  fill_solid(hexLeds, LED_NUM, CRGB::Black);
  statusLed[0] = CRGB::Black;
  showAll();
  while (digitalRead(BTN_PIN) == LOW) delay(10);   // 指を離すまで待つ
  delay(50);
  sleepMagic = SLEEP_MAGIC;
  ESP.restart();
}

// ボタンが押されるまで眠る。戻ったら通常の起動を続ける
void sleepUntilButton() {
  pinMode(LED_PIN, OUTPUT);    digitalWrite(LED_PIN, LOW);
  pinMode(STATUS_PIN, OUTPUT); digitalWrite(STATUS_PIN, LOW);
  gpio_num_t btn = (gpio_num_t)BTN_PIN;
  gpio_sleep_sel_dis(btn);                    // スリープ中もプルアップを保つ
  gpio_sleep_sel_dis((gpio_num_t)LED_PIN);    // スリープ中も信号線をLOWに保つ（ちらつき防止）
  gpio_sleep_sel_dis((gpio_num_t)STATUS_PIN);
  gpio_wakeup_enable(btn, GPIO_INTR_LOW_LEVEL);
  esp_sleep_enable_gpio_wakeup();
  do {
    esp_light_sleep_start();
    delay(30);                                // ノイズで起きたときは、もう一度眠る
  } while (digitalRead(BTN_PIN) == HIGH);
  gpio_wakeup_disable(btn);
  while (digitalRead(BTN_PIN) == LOW) delay(10);
}

// ボタン: 5秒以上押す=スリープ。短く押しても何もしない
void checkButton() {
  if (digitalRead(BTN_PIN) == LOW) {
    if (pressedAt == 0) pressedAt = millis();
    if (millis() - pressedAt >= SLEEP_HOLD_MS) enterSleep();
  } else {
    pressedAt = 0;
  }
}

// デバッグ情報をまとめる（Webのデバッグ画面が読み出す）
// 1行目: me=<自分ID>;a=<回答>;mu=<互いに最寄り>;mt=<点灯中>;sim=<仮想相手>;ph=<スマホ接続>;ok=1;wv=0;ev=;g=;d=;z=;n=0
// 2行目以降: p=<ID>,<RSSI>,<範囲内>,<自分の最寄り>,<相手の最寄りが自分>,<回答>,<フラグ>
void updateDebugValue() {
  static unsigned long last = 0;
  if (millis() - last < 300) return;
  last = millis();
  char buf[600];
  int n = snprintf(buf, sizeof(buf), "me=%02X%02X%02X;a=", myId[0], myId[1], myId[2]);
  for (int q = 0; q < NQ; q++) n += snprintf(buf + n, sizeof(buf) - n, "%X", answers[q]);
  n += snprintf(buf + n, sizeof(buf) - n, ";mu=%d;mt=%d;sim=%d;ph=%d;ok=1;wv=0;ev=%04X;g=%d;d=%d;z=1;n=0",
                dbgMutual, dbgMatched, simActive ? (int)((simUntil - millis()) / 1000) + 1 : 0, phoneConnected,
                eventHash, groupMode, countMode ? 0 : 1);
  Peer copy[MAX_PEERS];
  portENTER_CRITICAL(&peerMux);
  memcpy(copy, peers, sizeof(peers));
  portEXIT_CRITICAL(&peerMux);
  for (int i = 0; i < MAX_PEERS && n < (int)sizeof(buf) - 60; i++) {
    if (!copy[i].used) continue;
    bool isNearest = hasNearest && memcmp(copy[i].addr, nearestAddr, 6) == 0;
    bool back = memcmp(copy[i].nearestId, myId, 3) == 0;
    n += snprintf(buf + n, sizeof(buf) - n, "\np=%02X%02X%02X,%d,%d,%d,%d,",
                  copy[i].addr[3], copy[i].addr[4], copy[i].addr[5], (int)copy[i].rssi,
                  copy[i].inRange, isNearest, back);
    for (int k = 0; k < ANSB; k++) n += snprintf(buf + n, sizeof(buf) - n, "%02X", copy[i].ans[k]);
    n += snprintf(buf + n, sizeof(buf) - n, ",%X", copy[i].flags);
  }
  debugChar->setValue((uint8_t *)buf, min(n, 510));
}

void debugPrint(bool mutual) {
  static unsigned long last = 0;
  if (millis() - last < 1000) return;
  last = millis();
  Peer copy[MAX_PEERS];
  portENTER_CRITICAL(&peerMux);
  memcpy(copy, peers, sizeof(peers));
  portEXIT_CRITICAL(&peerMux);
  for (int i = 0; i < MAX_PEERS; i++) {
    if (!copy[i].used) continue;
    bool isNearest = hasNearest && memcmp(copy[i].addr, nearestAddr, 6) == 0;
    Serial.printf("peer ..%02X%02X  rssi=%4.0f %s 共通点%d%s\n", copy[i].addr[4], copy[i].addr[5], copy[i].rssi,
                  copy[i].inRange ? "IN " : "out", countMatch(copy[i].ans),
                  isNearest ? (mutual ? "  <= 互いに最寄り" : "  <= 最寄り(片側)") : "");
  }
}

void setup() {
  pinMode(BTN_PIN, INPUT_PULLUP);
  if (sleepMagic == SLEEP_MAGIC) { sleepMagic = 0; sleepUntilButton(); }
  sleepMagic = 0;
  Serial.begin(115200);
  memset(peers, 0, sizeof(peers));
  memset(heldAns, 0, sizeof(heldAns));

  FastLED.addLeds<WS2812B, LED_PIN, GRB>(ringOut, LED_NUM);
  FastLED.addLeds<WS2812, STATUS_PIN, GRB>(statusLed, 1);
  FastLED.setBrightness(DEF_BRIGHT);
  FastLED.setMaxPowerInVoltsAndMilliamps(5, MAX_MA);

  prefs.begin("devcfg2", false);
  String saved = prefs.getString("config", emptyConfig());
  if (!parseConfig(saved)) parseConfig(emptyConfig());

  unitNo = prefs.getUChar("no", 0);
  if (unitNo >= 1 && unitNo <= 99) snprintf(unitName, sizeof(unitName), "%s-%02d", NAME_HEAD, unitNo);
  else { unitNo = 0; snprintf(unitName, sizeof(unitName), "%s", NAME_HEAD); }

  topLed = prefs.getUChar("top", 0);
  if (topLed >= LED_NUM) topLed = 0;

  BLEDevice::init(unitName);
  uint8_t me[6];
  addrBytes(BLEDevice::getAddress(), me);
  memcpy(myId, me + 3, 3);

  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCB());
  BLEService *service = server->createService(SERVICE_UUID);

  configChar = service->createCharacteristic(
      CONFIG_CHAR_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE);
  configChar->setCallbacks(new ConfigCB());
  updateReadValue();

  statusChar = service->createCharacteristic(
      STATUS_CHAR_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  statusChar->addDescriptor(new BLE2902());

  debugChar = service->createCharacteristic(DEBUG_CHAR_UUID, BLECharacteristic::PROPERTY_READ);
  debugChar->setValue("me=");
  service->start();
  BLEDevice::setMTU(247);

  updateAdvertising();

  scanner = BLEDevice::getScan();
  scanner->setAdvertisedDeviceCallbacks(new ScanCB(), true);
  scanner->setActiveScan(false);
  scanner->setInterval(160);
  scanner->setWindow(80);

  // 登録があれば、その内容を光らせる。登録がなければ待機の弱い光だけ（書き込み忘れに気づける）
  for (int q = 0; q < NQ; q++) if (answers[q]) { previewUntil = millis() + BOOT_SHOW_MS; break; }

  Serial.printf("start: %s  id=%02X%02X%02X  event=%04X\n", unitName, myId[0], myId[1], myId[2],
                eventHash);
}

void loop() {
  handlePending();
  if (restartAt && (long)(millis() - restartAt) > 0) ESP.restart();
  if (!phoneConnected) topUntil = 0;     // 0番の位置を決めている途中で切断されたら、ふつうの光り方に戻す
  keepScanning();
  checkButton();

  uint8_t peerAns[ANSB] = {0};
  bool oneSided;
  bool mutual = updatePairing(peerAns, oneSided);

  // グループモード: 範囲内の全員との一致をまとめて表示
  if (groupMode) {
    mutual = groupMatch(peerAns);
    oneSided = false;
  }

  // デバッグ: 仮想の相手がいるときは、その相手と「互いに最寄り」として扱う
  if (simActive && (long)(millis() - simUntil) > 0) simActive = false;
  if (simActive) {
    mutual = true;
    oneSided = false;
    memcpy(peerAns, simAns, ANSB);
  }
  // グループモードは、共通点の数を人ごとに groupMatch で確かめてある
  bool matched = mutual && ((groupMode && !simActive) || lightsWith(countMatch(peerAns)));
  dbgMutual = mutual;
  dbgMatched = matched;

  // 発信内容を更新（頻繁になりすぎないよう間隔を空ける）
  static unsigned long lastAdv = 0;
  if (advDirty && millis() - lastAdv > 300) {
    advDirty = false;
    lastAdv = millis();
    updateAdvertising();
  }

  drawHex(matched, peerAns);
  drawStatus(mutual, oneSided);
  showAll();

  updateDebugValue();
  debugPrint(mutual);
  delay(16);
}
