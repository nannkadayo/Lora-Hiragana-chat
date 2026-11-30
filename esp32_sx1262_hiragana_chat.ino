/*
  ESP32 + M5Stack Cap LoRa-1262 (SX1262 SPI直接制御) LoRa P2P ひらがなチャット
  Arduino ESP32 core + RadioLib + U8g2 + Keypad

  Wio-E5のATコマンド処理は使用しない。ESP32からSX1262へSPIで直接アクセスする。
  Cap LoRa-1262では、SPI初期化に加えてPI4IOE5V6408のP0をHighにし、外部アンテナ
  スイッチを有効化する必要がある。

  周波数・帯域幅・出力は添付試験報告書 2504A09666E-RF に合わせる:
   - 中心周波数 922.0～923.4MHz (200kHz刻み)
   - BW 125kHz時の定格出力 5mW: RadioLib設定 7dBm
   - 長CSプロファイル: 送信直前にRSSI方式で5ms以上のキャリアセンス
   - 長CSプロファイル: 送信ON 4秒未満、休止50ms以上
   - 1チャネル360秒/任意の1時間未満、全チャネル720秒/任意の1時間未満

  重要: 添付試験報告書の送信時間制限試験は400ms/2msの短CS構成である。
  5ms/4秒/50msの長CS運用が当該技適番号の認証範囲に含まれるかは、認証書本体で
  別途確認すること。本スケッチでは安全側として360秒/hの積算制限も維持する。

  RadioLibのscanChannel()はLoRa CADであり、無変調波を含むエネルギー検出ではない。
  そのため本スケッチはstartReceive()+getRSSI(false)でLBTを行う。

  注意: ソフトウェアだけで法適合を保証するものではない。認証対象のCap本体・
  アンテナ・RF回路を無改造で使用し、最終構成を実機測定で確認すること。
*/
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <RadioLib.h>
#include <U8g2lib.h>
#include <Keypad.h>
#include <math.h>

// ===================== ハードウェア割り当て(ESP32 DevKit例) =====================
// Cap-Bus: NSS/MISO/MOSI/SCK/BUSY/IRQ/RSTを各信号へ接続。ロジックは3.3V。
// Cap本体は5V_INとGNDへ給電する。
static constexpr int LORA_NSS_PIN  = 5;
static constexpr int LORA_IRQ_PIN  = 16;  // SX1262 DIO1
static constexpr int LORA_RST_PIN  = 17;
static constexpr int LORA_BUSY_PIN = 34;  // ESP32入力専用ピンで可
static constexpr int LORA_SCK_PIN  = 18;
static constexpr int LORA_MISO_PIN = 19;
static constexpr int LORA_MOSI_PIN = 23;
static constexpr int I2C_SDA_PIN   = 21;
static constexpr int I2C_SCL_PIN   = 22;
static constexpr uint8_t CAP_IOE_ADDR = 0x43;

// OLED (SSD1306, I2C): ESP32のデフォルトI2Cピン(SDA=21, SCL=22)をそのまま使用
// キーパッド(4x4): ROW=出力, COL=入力(プルアップ)。ブートストラップピン(0/2/12/15)と
// 入力専用ピン(34-39)は避けている。
const byte ROWS = 4, COLS = 4;
char keys[ROWS][COLS] = {{'1', '2', '3', 'A'}, {'4', '5', '6', 'B'},
                         {'7', '8', '9', 'C'}, {'*', '0', '#', 'D'}};
byte rowPins[ROWS] = {25, 26, 27, 14};
byte colPins[COLS] = {32, 33, 4, 13};
Keypad keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
SX1262 radio = new Module(LORA_NSS_PIN, LORA_IRQ_PIN, LORA_RST_PIN, LORA_BUSY_PIN);

// ===== 5ms長CS構成。UIから変更させないこと。 =====
static constexpr float LORA_FREQ_MHZ = 923.2f;
static constexpr uint8_t T108_UNIT_CHANNEL = 37;
static constexpr uint8_t T108_UNIT_CHANNELS_N = 1;
static constexpr float LORA_BW_KHZ = 125.0f;
static constexpr uint8_t MIN_LORA_SF = 7;
static constexpr uint8_t MAX_LORA_SF = 12;
static constexpr uint8_t DEFAULT_LORA_SF = 12;
static constexpr uint8_t LORA_CR = 5;          // 4/5
static constexpr uint8_t LORA_SYNC_WORD = 0x34;
static constexpr int8_t LORA_POWER_DBM = 7;    // 認証試験の定格5mW相当
static constexpr uint16_t PREAMBLE_SYMBOLS = 8;
static constexpr uint32_t T108_TX_ON_LIMIT_MS = 3990;     // 4秒未満に10ms余裕
static constexpr uint32_t T108_MIN_TX_GAP_MS = 51;        // 50ms以上に1ms余裕
static constexpr uint32_t T108_CS_SETTLE_US = 200;
static constexpr uint32_t T108_CS_WINDOW_US = 5000;       // RX安定待ちとは別に5ms観測
static constexpr float T108_CS_THRESHOLD_DBM = -80.0f;    // 2.14dBi認証アンテナ基準
static constexpr uint32_t DUTY_LIMIT_MS = 359000;         // 360秒/h未満に1秒余裕
static constexpr uint32_t DUTY_WINDOW_MS = 3600000;
static constexpr uint8_t MAX_RADIO_PACKET = 255;
static constexpr uint8_t FRAME_HDR = 7;  // type + 32bit ID + message id + seq
static constexpr uint8_t MAX_MESSAGE_CHARS = 120;
static constexpr uint8_t MAX_CHAT_LINES = 3;
static constexpr uint16_t MAX_MESSAGE_UTF8 = MAX_MESSAGE_CHARS * 3 + 1;

static_assert(LORA_POWER_DBM <= 7, "Cap LoRa-1262認証試験の125kHz定格5mW以下を維持");
static_assert(T108_UNIT_CHANNELS_N == 1, "このスケッチは単一ユニットチャンネルのみ");

enum : uint8_t { FRAME_DATA = 0x01, FRAME_EOF = 0x02 };
struct DutyEntry {
  uint32_t at;
  uint16_t ms;
};
DutyEntry duty[2048];
uint16_t dutyHead = 0, dutyCount = 0;
char compose[MAX_MESSAGE_UTF8] = "";
char chat[360] = "";
char digitBuf[3] = "";
uint8_t digitCount = 0;
uint8_t messageId = 0, nextSeq = 0;
uint32_t lastTxEndMs = 0;
bool settingsPage = false, radioBusy = false;
uint8_t currentSf = DEFAULT_LORA_SF;
volatile bool receivedFlag = false;
bool clearArmed = false;
uint32_t clearArmedAtMs = 0;
static constexpr uint32_t CLEAR_CONFIRM_WINDOW_MS = 3000;
uint32_t digitOverflowAtMs = 0;
bool uiDirty = true;
uint32_t lastDrawMs = 0;
uint8_t rxMessageId = 0, rxExpectedSeq = 0, rxBitCount = 0;
uint32_t rxBits = 0;
uint32_t rxStationId = 0;
uint32_t rxLastFrameMs = 0;
static constexpr uint32_t RX_SESSION_TIMEOUT_MS = 3000;
uint32_t stationId = 0;

const char* const HIRA[] = {
  u8"あ", u8"い", u8"う", u8"え", u8"お", u8"か", u8"が", u8"き", u8"ぎ", u8"く", u8"ぐ", u8"け", u8"げ", u8"こ", u8"ご",
  u8"さ", u8"ざ", u8"し", u8"じ", u8"す", u8"ず", u8"せ", u8"ぜ", u8"そ", u8"ぞ", u8"た", u8"だ", u8"ち", u8"ぢ", u8"っ",
  u8"つ", u8"づ", u8"て", u8"で", u8"と", u8"ど", u8"な", u8"に", u8"ぬ", u8"ね", u8"の", u8"は", u8"ば", u8"ぱ", u8"ひ",
  u8"び", u8"ぴ", u8"ふ", u8"ぶ", u8"ぷ", u8"へ", u8"べ", u8"ぺ", u8"ほ", u8"ぼ", u8"ぽ", u8"ま", u8"み", u8"む", u8"め",
  u8"も", u8"や", u8"ゆ", u8"よ", u8"ら", u8"り", u8"る", u8"れ", u8"ろ", u8"わ", u8"を", u8"ん"
};
constexpr uint8_t HIRA_COUNT = sizeof(HIRA) / sizeof(HIRA[0]);

// ===================== ステーションID (T108 3.6 識別符号) =====================
// 識別符号の素材としてESP32のeFuse MACを使う。
uint32_t loadStationId() {
  uint64_t mac = ESP.getEfuseMac();
  uint32_t id = (uint32_t)(mac ^ (mac >> 32));
  if (id == 0) id = 1;
  return id;
}

void putStationId(uint8_t* dest, uint32_t id) {
  dest[0] = (uint8_t)(id >> 24);
  dest[1] = (uint8_t)(id >> 16);
  dest[2] = (uint8_t)(id >> 8);
  dest[3] = (uint8_t)id;
}

uint32_t getStationId(const uint8_t* src) {
  return ((uint32_t)src[0] << 24) | ((uint32_t)src[1] << 16) | ((uint32_t)src[2] << 8) | src[3];
}

// ===================== エアタイム計算 (Semtech LoRa式、CR4/5前提) =====================
uint32_t airtimeMs(uint8_t payloadBytes, uint8_t spreadingFactor) {
  const uint8_t de = spreadingFactor >= 11;
  const int32_t numerator = 8 * payloadBytes - 4 * spreadingFactor + 28 + 16;
  const int32_t denominator = 4 * (spreadingFactor - 2 * de);
  const uint32_t n = numerator > 0 ? (uint32_t)((numerator + denominator - 1) / denominator) : 0;
  const uint32_t symbols = 8 + n * LORA_CR;
  const float symbolMs = (float)(1UL << spreadingFactor) / (LORA_BW_KHZ * 1000.0f) * 1000.0f;
  return (uint32_t)((PREAMBLE_SYMBOLS + 4.25f + symbols) * symbolMs + 0.999f);
}

uint8_t maxPayloadForSf(uint8_t spreadingFactor) {
  uint8_t answer = 0;
  while (answer < MAX_RADIO_PACKET && airtimeMs(answer + 1, spreadingFactor) < T108_TX_ON_LIMIT_MS) {
    ++answer;
  }
  return answer;
}

void pruneDuty() {
  const uint32_t now = millis();
  while (dutyCount && (uint32_t)(now - duty[dutyHead].at) >= DUTY_WINDOW_MS) {
    dutyHead = (dutyHead + 1) % 2048;
    --dutyCount;
  }
}

uint32_t dutyUsed() {
  pruneDuty();
  uint32_t sum = 0;
  for (uint16_t i = 0; i < dutyCount; i++) sum += duty[(dutyHead + i) % 2048].ms;
  return sum;
}

bool canSpend(uint32_t ms) {
  const uint32_t used = dutyUsed();
  return dutyCount < 2048 && used + ms <= DUTY_LIMIT_MS;
}

void recordAirtime(uint32_t ms) {
  pruneDuty();
  // 現在のBW/SF/フレーム長では2048件で1時間分を保持できる。
  // 万一満杯なら安全側で追加送信を禁止する。古い未期限イベントは捨てない。
  if (dutyCount == 2048) return;
  duty[(dutyHead + dutyCount) % 2048] = {millis(), (uint16_t)ms};
  ++dutyCount;
}

void enforceMinGap() {
  if (!lastTxEndMs) return;
  const uint32_t elapsed = millis() - lastTxEndMs;
  if (elapsed < T108_MIN_TX_GAP_MS) delay(T108_MIN_TX_GAP_MS - elapsed);
}

// ===================== ひらがな符号化/復号 (元スケッチと同一ロジック) =====================
uint8_t utf8SeqLen(uint8_t lead) {
  if ((lead & 0x80) == 0x00) return 1;
  if ((lead & 0xE0) == 0xC0) return 2;
  if ((lead & 0xF0) == 0xE0) return 3;
  if ((lead & 0xF8) == 0xF0) return 4;
  return 1;
}

uint16_t encodeHiragana(const char* text, uint8_t* out, uint16_t cap) {
  uint32_t bits = 0;
  uint8_t bitCount = 0;
  uint16_t n = 0;
  while (*text) {
    uint8_t index = 0;
    for (; index < HIRA_COUNT; ++index) {
      if (!strncmp(text, HIRA[index], strlen(HIRA[index]))) break;
    }
    if (index == HIRA_COUNT) {
      text += utf8SeqLen((uint8_t)*text);
      continue;
    }
    text += strlen(HIRA[index]);
    bits = (bits << 7) | index;
    bitCount += 7;
    while (bitCount >= 8) {
      bitCount -= 8;
      if (n >= cap) return n;
      out[n++] = (uint8_t)(bits >> bitCount);
    }
  }
  if (bitCount && n < cap) out[n++] = (uint8_t)(bits << (8 - bitCount));
  return n;
}

uint32_t messageAirtime(uint16_t count) {
  const uint8_t maxData = maxPayloadForSf(currentSf) - FRAME_HDR;
  uint32_t total = 0;
  while (count) {
    uint8_t n = (count < maxData) ? (uint8_t)count : maxData;
    total += airtimeMs(n + FRAME_HDR, currentSf);
    count -= n;
  }
  return total + airtimeMs(FRAME_HDR, currentSf);
}

bool t108ChannelSelected() {
  static const float permitted[] = {922.0f, 922.2f, 922.4f, 922.6f,
                                    922.8f, 923.0f, 923.2f, 923.4f};
  for (float channel : permitted) {
    if (fabsf(LORA_FREQ_MHZ - channel) < 0.01f) return true;
  }
  return false;
}

// ===================== Capアンテナスイッチ / SX1262直接制御 =====================
bool ioeRead(uint8_t reg, uint8_t& value) {
  Wire.beginTransmission(CAP_IOE_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(CAP_IOE_ADDR, (uint8_t)1) != 1) return false;
  value = Wire.read();
  return true;
}

bool ioeWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(CAP_IOE_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool enableCapAntennaSwitch() {
  uint8_t output = 0, direction = 0, highZ = 0;
  if (!ioeRead(0x05, output) || !ioeRead(0x03, direction) || !ioeRead(0x07, highZ)) {
    return false;
  }
  // P0: SX_ANT_SW。出力ラッチを先にHighへ設定してからドライバを有効にする。
  output |= 0x01;
  direction |= 0x01;
  highZ &= (uint8_t)~0x01;
  return ioeWrite(0x05, output) && ioeWrite(0x03, direction) && ioeWrite(0x07, highZ);
}

void IRAM_ATTR onRadioReceived() {
  receivedFlag = true;
}

bool startRadioReceive() {
  receivedFlag = false;
  return radio.startReceive() == RADIOLIB_ERR_NONE;
}

bool initRadio() {
  int16_t state = radio.begin(LORA_FREQ_MHZ, LORA_BW_KHZ, currentSf, LORA_CR,
                              LORA_SYNC_WORD, LORA_POWER_DBM, PREAMBLE_SYMBOLS,
                              3.0f, true);
  if (state != RADIOLIB_ERR_NONE) {
    Serial.printf("SX1262 begin failed: %d\n", state);
    return false;
  }
  if (radio.setCurrentLimit(140) != RADIOLIB_ERR_NONE) return false;
  if (radio.explicitHeader() != RADIOLIB_ERR_NONE) return false;
  if (radio.setCRC(true) != RADIOLIB_ERR_NONE) return false;
  radio.setPacketReceivedAction(onRadioReceived);
  return startRadioReceive();
}

bool changeSpreadingFactor(int8_t step) {
  if (radioBusy) return false;

  const int target = (int)currentSf + step;
  if (target < MIN_LORA_SF || target > MAX_LORA_SF) return false;
  if (maxPayloadForSf((uint8_t)target) <= FRAME_HDR) return false;

  radioBusy = true;
  const uint8_t previous = currentSf;
  bool ok = radio.standby() == RADIOLIB_ERR_NONE;
  if (ok) ok = radio.setSpreadingFactor((uint8_t)target) == RADIOLIB_ERR_NONE;

  if (ok) {
    currentSf = (uint8_t)target;
    // 旧SFで受信中だった分割メッセージは継続できないため破棄する。
    rxStationId = 0;
    rxMessageId = 0;
    rxExpectedSeq = 0;
    rxBitCount = 0;
    rxBits = 0;
  } else {
    radio.setSpreadingFactor(previous);
  }

  const bool rxOk = startRadioReceive();
  radioBusy = false;
  uiDirty = true;
  return ok && rxOk;
}

// 無変調波も検出するため、LoRa CADではなく瞬時RSSIを観測する。
bool lbtClear() {
  receivedFlag = false;
  if (radio.startReceive() != RADIOLIB_ERR_NONE) return false;
  delayMicroseconds(T108_CS_SETTLE_US);

  bool clear = true;
  const uint32_t started = micros();
  do {
    if (radio.getRSSI(false) >= T108_CS_THRESHOLD_DBM) {
      clear = false;
      break;
    }
  } while ((uint32_t)(micros() - started) < T108_CS_WINDOW_US);

  if (radio.standby() != RADIOLIB_ERR_NONE) return false;
  return clear;
}

bool directTxFrame(const uint8_t* frame, uint8_t length) {
  const uint32_t air = airtimeMs(length, currentSf);
  const uint32_t radioAirUs = radio.getTimeOnAir(length);
  if (air >= T108_TX_ON_LIMIT_MS || radioAirUs >= T108_TX_ON_LIMIT_MS * 1000UL) return false;
  return radio.transmit(frame, length) == RADIOLIB_ERR_NONE;
}

void fillHeader(uint8_t* frame, uint8_t type, uint8_t seq) {
  frame[0] = type;
  putStationId(frame + 1, stationId);
  frame[5] = messageId;
  frame[6] = seq;
}

// ===================== チャットログ (元スケッチと同一ロジック) =====================
void chatDropOldestLine() {
  char* nl = strchr(chat, '\n');
  if (nl) {
    memmove(chat, nl + 1, strlen(nl + 1) + 1);
  } else {
    chat[0] = 0;
  }
}

void chatTrimToMaxLines() {
  uint8_t lines = 0;
  for (const char* p = chat; *p; ++p) {
    if (*p == '\n') ++lines;
  }
  while (lines > MAX_CHAT_LINES) {
    chatDropOldestLine();
    --lines;
  }
}

void chatAppend(const char* s) {
  size_t sLen = strlen(s);
  if (sLen >= sizeof(chat) - 1) {
    s += sLen - (sizeof(chat) - 1);
    sLen = sizeof(chat) - 1;
  }
  while (chat[0] != 0 && strlen(chat) + sLen > sizeof(chat) - 1) {
    chatDropOldestLine();
  }
  strncat(chat, s, sizeof(chat) - strlen(chat) - 1);
  chatTrimToMaxLines();
  uiDirty = true;
}

void appendChat(const char* s) { chatAppend(s); }

void decodeByteToChat(uint8_t value) {
  rxBits = (rxBits << 8) | value;
  rxBitCount += 8;
  while (rxBitCount >= 7) {
    rxBitCount -= 7;
    uint8_t index = (rxBits >> rxBitCount) & 0x7F;
    chatAppend(index < HIRA_COUNT ? HIRA[index] : "?");
  }
}

// ===================== 送信 =====================
// 各フレームの直前に休止時間、RSSI方式LBT、エアタイム上限を再確認する。
bool transmitLegalFrame(const uint8_t* frame, uint8_t length) {
  const uint32_t air = airtimeMs(length, currentSf);
  if (air >= T108_TX_ON_LIMIT_MS || !canSpend(air)) return false;
  enforceMinGap();
  if (!lbtClear()) return false;
  if (!directTxFrame(frame, length)) return false;
  recordAirtime(air);
  lastTxEndMs = millis();
  return true;
}

void sendMessage() {
  uint8_t packed[MAX_RADIO_PACKET];
  const uint16_t count = encodeHiragana(compose, packed, sizeof(packed));
  if (!count || radioBusy) return;
  const uint32_t wholeCost = messageAirtime(count);
  if (!canSpend(wholeCost)) return;

  radioBusy = true;
  radio.standby();
  bool ok = true;

  if (ok) {
    ++messageId;
    nextSeq = 0;
    const uint8_t maxData = maxPayloadForSf(currentSf) - FRAME_HDR;
    for (uint16_t offset = 0; offset < count && ok;) {
      uint8_t n = ((count - offset) < maxData) ? (uint8_t)(count - offset) : maxData;
      uint8_t frame[FRAME_HDR + MAX_RADIO_PACKET];
      fillHeader(frame, FRAME_DATA, nextSeq++);
      memcpy(frame + FRAME_HDR, packed + offset, n);
      ok = transmitLegalFrame(frame, n + FRAME_HDR);
      if (ok) {
        offset += n;
      }
    }
    if (ok) {
      uint8_t eof[FRAME_HDR];
      fillHeader(eof, FRAME_EOF, nextSeq);
      if (transmitLegalFrame(eof, FRAME_HDR)) {
        appendChat(compose);
        chatAppend("\n");
        compose[0] = 0;
      } else {
        ok = false;
      }
    }
  }

  startRadioReceive();
  radioBusy = false;
}

// ===================== 受信 =====================
void checkRxSessionTimeout() {
  if (rxStationId && (uint32_t)(millis() - rxLastFrameMs) > RX_SESSION_TIMEOUT_MS) {
    rxStationId = 0;
    rxMessageId = 0;
    rxExpectedSeq = 0;
    rxBitCount = 0;
    rxBits = 0;
  }
}

void processRxFrame(const uint8_t* frame, size_t length) {
  if (length < FRAME_HDR) return;
  const uint32_t sid = getStationId(frame + 1);
  const uint8_t mid = frame[5];
  const uint8_t seq = frame[6];
  if (frame[0] == FRAME_DATA) {
    rxLastFrameMs = millis();
    if (sid != rxStationId || mid != rxMessageId || seq == 0) {
      rxStationId = sid;
      rxMessageId = mid;
      rxExpectedSeq = 0;
      rxBitCount = 0;
      rxBits = 0;
      char tag[20];
      snprintf(tag, sizeof(tag), "RX %08lX ", (unsigned long)sid);
      appendChat(tag);
    }
    if (sid == rxStationId && mid == rxMessageId && seq == rxExpectedSeq) {
      for (size_t i = FRAME_HDR; i < length; ++i) decodeByteToChat(frame[i]);
      ++rxExpectedSeq;
    }
  } else if (frame[0] == FRAME_EOF && sid == rxStationId && mid == rxMessageId) {
    chatAppend("\n");
    rxBitCount = 0;
    rxBits = 0;
  }
}

void pollRadio() {
  if (radioBusy || !receivedFlag) return;
  receivedFlag = false;

  const size_t length = radio.getPacketLength();
  if (length >= FRAME_HDR && length <= MAX_RADIO_PACKET) {
    uint8_t frame[MAX_RADIO_PACKET];
    if (radio.readData(frame, length) == RADIOLIB_ERR_NONE) {
      processRxFrame(frame, length);
    }
  } else {
    radio.standby();
  }
  startRadioReceive();
}

// ===================== UI (元スケッチと同一ロジック) =====================
void drawUi() {
  uint8_t packed[MAX_RADIO_PACKET];
  uint16_t n = encodeHiragana(compose, packed, sizeof(packed));
  const uint32_t cost = n ? messageAirtime(n) : 0, used = dutyUsed();
  const bool allowed = n && !radioBusy && canSpend(cost);
  oled.clearBuffer();
  oled.setFont(u8g2_font_6x10_tf);
  oled.drawStr(0, 9, settingsPage ? "RADIO SET" : "LoRa CHAT");
  oled.drawStr(91, 9, "[C]");
  char stat[32];
  snprintf(stat, sizeof(stat), "CH%u SF%u %lus", T108_UNIT_CHANNEL, currentSf, (DUTY_LIMIT_MS - used) / 1000);
  oled.drawStr(0, 20, stat);
  oled.drawFrame(0, 23, 128, 7);
  oled.drawBox(1, 24, (uint8_t)(126UL * used / DUTY_LIMIT_MS), 5);
  if (settingsPage) {
    char idline[24];
    snprintf(idline, sizeof(idline), "ID %08lX", (unsigned long)stationId);
    oled.drawStr(0, 40, idline);
    char sfline[28];
    snprintf(sfline, sizeof(sfline), "SF%u MAX%uB A+ B-", currentSf,
             maxPayloadForSf(currentSf) - FRAME_HDR);
    oled.drawStr(0, 51, sfline);
    const bool armed = clearArmed && (uint32_t)(millis() - clearArmedAtMs) < CLEAR_CONFIRM_WINDOW_MS;
    oled.drawStr(0, 62, armed ? "D again:CLEAR" : "C:BACK D*2:CLEAR");
  } else {
    oled.setFont(u8g2_font_unifont_t_japanese1);
    oled.drawUTF8(0, 41, chat);
    char input[40];
    const bool showOverflow = digitOverflowAtMs && (uint32_t)(millis() - digitOverflowAtMs) < 500;
    if (digitCount == 2) {
      int previewId = atoi(digitBuf);
      const char* preview =
          (previewId >= 1 && previewId <= HIRA_COUNT) ? HIRA[previewId - 1] : "?";
      snprintf(input, sizeof(input), ">%s %s[%s]%s", compose, digitBuf, preview,
               showOverflow ? "!" : "");
    } else {
      snprintf(input, sizeof(input), ">%s %s", compose, digitCount ? digitBuf : "");
    }
    oled.drawUTF8(0, 51, input);
    oled.setFont(u8g2_font_6x10_tf);
    oled.setDrawColor(allowed ? 1 : 0);
    oled.drawBox(0, 54, 128, 10);
    oled.setDrawColor(allowed ? 0 : 1);
    oled.drawStr(43, 63, allowed ? "A SEND" : "A LOCKED");
    oled.setDrawColor(1);
  }
  oled.sendBuffer();
}

// ===================== キー入力 (元スケッチと同一ロジック) =====================
void handleKey(char k) {
  uiDirty = true;
  if (settingsPage) {
    if (k == 'A') {
      clearArmed = false;
      changeSpreadingFactor(+1);
      return;
    }
    if (k == 'B') {
      clearArmed = false;
      changeSpreadingFactor(-1);
      return;
    }
    if (k == 'C') {
      settingsPage = false;
      clearArmed = false;
      return;
    }
    if (k == 'D') {
      const uint32_t now = millis();
      if (clearArmed && (uint32_t)(now - clearArmedAtMs) < CLEAR_CONFIRM_WINDOW_MS) {
        chat[0] = 0;
        clearArmed = false;
      } else {
        clearArmed = true;
        clearArmedAtMs = now;
      }
      return;
    }
    return;
  }
  if (k == 'C') {
    settingsPage = true;
    return;
  }
  if (k == 'A') {
    sendMessage();
    return;
  }
  if (k == 'B') {
    size_t l = strlen(compose);
    if (l) {
      do {
        --l;
      } while (l && ((uint8_t)compose[l] & 0xC0) == 0x80);
      compose[l] = 0;
    }
    return;
  }
  if (k >= '0' && k <= '9') {
    if (digitCount < 2) {
      digitBuf[digitCount++] = k;
      digitBuf[digitCount] = 0;
    } else {
      digitOverflowAtMs = millis();
    }
  }
  if (k == '#' && digitCount == 2) {
    int id = atoi(digitBuf);
    if (id >= 1 && id <= HIRA_COUNT && strlen(compose) + strlen(HIRA[id - 1]) < MAX_MESSAGE_UTF8 - 1) {
      strcat(compose, HIRA[id - 1]);
    }
    digitCount = 0;
    digitBuf[0] = 0;
  }
  if (k == '*') {
    digitCount = 0;
    digitBuf[0] = 0;
  }
}

// ===================== setup / loop =====================
void haltWithMessage(const char* msg) {
  while (true) {
    oled.clearBuffer();
    oled.setFont(u8g2_font_6x10_tf);
    oled.drawStr(0, 20, msg);
    oled.sendBuffer();
    delay(1000);
  }
}

void setup() {
  Serial.begin(115200);
  stationId = loadStationId();
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 400000);
  oled.begin();

  if (!t108ChannelSelected() || T108_UNIT_CHANNEL < 31 || T108_UNIT_CHANNEL > 38) {
    haltWithMessage("Invalid T108 channel");
  }

  if (!enableCapAntennaSwitch()) haltWithMessage("Cap IOE init failed");
  SPI.begin(LORA_SCK_PIN, LORA_MISO_PIN, LORA_MOSI_PIN, LORA_NSS_PIN);
  delay(20);
  if (!initRadio()) haltWithMessage("SX1262 init failed");
}

void loop() {
  char k = keypad.getKey();
  if (k) handleKey(k);
  checkRxSessionTimeout();
  pollRadio();
  const uint32_t now = millis();
  if (uiDirty || (uint32_t)(now - lastDrawMs) >= 1000) {
    drawUi();
    uiDirty = false;
    lastDrawMs = now;
  }
  delay(25);
}
