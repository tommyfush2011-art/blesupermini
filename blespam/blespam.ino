/*
 * BLE Popup Spam - Apple / Samsung / Windows Swift Pair / Fast Pair
 * ESP32-C3 SuperMini
 *
 * Boot self-test: emits one Apple packet on the public address and verifies
 * the controller reports advertising active. LED reports the outcome.
 *   1 slow blink  = healthy, spam running
 *   2 fast blinks = BLE host never synced
 *   3 fast blinks = controller will not start advertising
 *   4 fast blinks = set_data rejected
 *   5 fast blinks = repeated emit failures while running
 * Serial @115200 carries the same information in detail.
 *
 * Bring-up order: run with the defaults below, confirm popups, then flip
 * ADDR_MODE to 1. Only touch USE_TX_POWER after that.
 *
 * Keep every function signature on builtin types: the .ino preprocessor
 * hoists prototypes above the top of the file.
 */

#include <NimBLEDevice.h>
#include <esp_bt.h>
#include <esp_random.h>
#include <string.h>

extern "C" {
int  ble_hs_id_set_rnd(const uint8_t *rand_addr);
int  ble_hs_synced(void);
int  ble_hs_util_ensure_addr(int prefer_random);
void neopixelWrite(uint8_t pin, uint8_t red_val, uint8_t green_val, uint8_t blue_val);
}

/* ================= CONFIG ================= */
#define CYCLE_MS        25
#define HOLD_CYCLES     10     /* cycles to keep one packet on air (~250 ms) */
#define LED_PIN         8
#define DIAG            1
#define SELFTEST        1

/* 0 = public address (known good)
 * 1 = new random address per packet (best popup rate, most HCI traffic)
 * 2 = one random address at boot, never rotated (middle ground)          */
#define ADDR_MODE       0

#define USE_TX_POWER    0      /* 1 = call setPower, 0 = controller default */
#define TX_POWER        ESP_PWR_LVL_P6

#define ENABLE_APPLE    1
#define ENABLE_SAMSUNG  1
#define ENABLE_WINDOWS  1
#define ENABLE_FASTPAIR 1
/* ========================================== */

#if !ENABLE_APPLE && !ENABLE_SAMSUNG && !ENABLE_WINDOWS && !ENABLE_FASTPAIR
#error "enable at least one packet family"
#endif

#ifndef LED_IS_RGB
  #if defined(RGB_BUILTIN) && (RGB_BUILTIN == LED_PIN)
    #define LED_IS_RGB 1
  #else
    #define LED_IS_RGB 0
  #endif
#endif
#ifndef RGB_BRIGHTNESS
  #define RGB_BRIGHTNESS 64
#endif

/* ---------- packet tables ---------- */

static const uint8_t APPLE[][31] = {
  {0x1E,0xFF,0x4C,0x00,0x07,0x19,0x07,0x02,0x20,0x02,0x1A,0x5B,0x8C,0x6E,0x1E,0x1E,0x0D,0x1F,0x3C,0x3D,0x5A,0x5B,0x5C,0,0,0,0,0,0,0,0},
  {0x1E,0xFF,0x4C,0x00,0x07,0x19,0x07,0x0E,0x20,0x02,0x1A,0x5B,0x8C,0x6E,0x1E,0x1E,0x0D,0x1F,0x3C,0x3D,0x5A,0x5B,0x5C,0,0,0,0,0,0,0,0},
  {0x1E,0xFF,0x4C,0x00,0x07,0x19,0x07,0x0F,0x20,0x02,0x1A,0x5B,0x8C,0x6E,0x1E,0x1E,0x0D,0x1F,0x3C,0x3D,0x5A,0x5B,0x5C,0,0,0,0,0,0,0,0},
  {0x1E,0xFF,0x4C,0x00,0x07,0x19,0x07,0x13,0x20,0x02,0x1A,0x5B,0x8C,0x6E,0x1E,0x1E,0x0D,0x1F,0x3C,0x3D,0x5A,0x5B,0x5C,0,0,0,0,0,0,0,0},
  {0x1E,0xFF,0x4C,0x00,0x07,0x19,0x07,0x14,0x20,0x02,0x1A,0x5B,0x8C,0x6E,0x1E,0x1E,0x0D,0x1F,0x3C,0x3D,0x5A,0x5B,0x5C,0,0,0,0,0,0,0,0},
  {0x1E,0xFF,0x4C,0x00,0x07,0x19,0x07,0x0A,0x20,0x02,0x1A,0x5B,0x8C,0x6E,0x1E,0x1E,0x0D,0x1F,0x3C,0x3D,0x5A,0x5B,0x5C,0,0,0,0,0,0,0,0},
  {0x1E,0xFF,0x4C,0x00,0x07,0x19,0x07,0x0B,0x20,0x02,0x1A,0x5B,0x8C,0x6E,0x1E,0x1E,0x0D,0x1F,0x3C,0x3D,0x5A,0x5B,0x5C,0,0,0,0,0,0,0,0},
  {0x1E,0xFF,0x4C,0x00,0x07,0x19,0x07,0x0C,0x20,0x02,0x1A,0x5B,0x8C,0x6E,0x1E,0x1E,0x0D,0x1F,0x3C,0x3D,0x5A,0x5B,0x5C,0,0,0,0,0,0,0,0},
  {0x1E,0xFF,0x4C,0x00,0x07,0x19,0x07,0x10,0x20,0x02,0x1A,0x5B,0x8C,0x6E,0x1E,0x1E,0x0D,0x1F,0x3C,0x3D,0x5A,0x5B,0x5C,0,0,0,0,0,0,0,0},
  {0x1E,0xFF,0x4C,0x00,0x07,0x19,0x07,0x11,0x20,0x02,0x1A,0x5B,0x8C,0x6E,0x1E,0x1E,0x0D,0x1F,0x3C,0x3D,0x5A,0x5B,0x5C,0,0,0,0,0,0,0,0},
  {0x1E,0xFF,0x4C,0x00,0x07,0x19,0x07,0x12,0x20,0x02,0x1A,0x5B,0x8C,0x6E,0x1E,0x1E,0x0D,0x1F,0x3C,0x3D,0x5A,0x5B,0x5C,0,0,0,0,0,0,0,0},
  {0x1E,0xFF,0x4C,0x00,0x07,0x19,0x07,0x06,0x20,0x02,0x1A,0x5B,0x8C,0x6E,0x1E,0x1E,0x0D,0x1F,0x3C,0x3D,0x5A,0x5B,0x5C,0,0,0,0,0,0,0,0},
  {0x1E,0xFF,0x4C,0x00,0x07,0x19,0x07,0x09,0x20,0x02,0x1A,0x5B,0x8C,0x6E,0x1E,0x1E,0x0D,0x1F,0x3C,0x3D,0x5A,0x5B,0x5C,0,0,0,0,0,0,0,0},
  {0x1E,0xFF,0x4C,0x00,0x07,0x19,0x07,0x01,0x20,0x02,0x1A,0x5B,0x8C,0x6E,0x1E,0x1E,0x0D,0x1F,0x3C,0x3D,0x5A,0x5B,0x5C,0,0,0,0,0,0,0,0},
  {0x1E,0xFF,0x4C,0x00,0x07,0x19,0x07,0x03,0x20,0x02,0x1A,0x5B,0x8C,0x6E,0x1E,0x1E,0x0D,0x1F,0x3C,0x3D,0x5A,0x5B,0x5C,0,0,0,0,0,0,0,0},
  {0x1E,0xFF,0x4C,0x00,0x07,0x19,0x07,0x16,0x20,0x02,0x1A,0x5B,0x8C,0x6E,0x1E,0x1E,0x0D,0x1F,0x3C,0x3D,0x5A,0x5B,0x5C,0,0,0,0,0,0,0,0},
};

static const uint8_t SAMSUNG[][31] = {
  {0x1E,0xFF,0x75,0x00,0x01,0x00,0x02,0x00,0x01,0x01,0xFF,0x00,0x00,0x43,0x02,0x0F,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0},
  {0x1E,0xFF,0x75,0x00,0x01,0x00,0x02,0x00,0x01,0x01,0xFF,0x00,0x00,0x43,0x03,0x0F,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0},
  {0x1E,0xFF,0x75,0x00,0x01,0x00,0x02,0x00,0x01,0x01,0xFF,0x00,0x00,0x43,0x04,0x0F,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0},
  {0x1E,0xFF,0x75,0x00,0x01,0x00,0x02,0x00,0x01,0x01,0xFF,0x00,0x00,0x43,0x05,0x0F,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0},
};

static const uint8_t FASTPAIR[][7] = {
  {0x06,0x16,0xFE,0x9F,0x00,0x00,0x06},
  {0x06,0x16,0xFE,0x9F,0x05,0x82,0xFD},
  {0x06,0x16,0xFE,0x9F,0x00,0xE2,0xE6},
};

static const char *NAMES[] = {
  "AirPods Pro", "Galaxy S25 Ultra", "JBL Flip 6", "MX Master 3S",
  "Xbox Wireless Controller", "Bose QC45", "Pixel Buds Pro",
  "Galaxy Buds3 Pro", "Beats Studio Pro", "Surface Pen",
  "Apple TV 4K", "Sony WH-1000XM5", "DualSense", "Magic Keyboard"
};
static const uint8_t NAME_COUNT = sizeof(NAMES) / sizeof(NAMES[0]);

/* ---------- state ---------- */

static ble_gap_adv_params advParams;
static uint8_t pktBuf[31];
static uint8_t lastBuf[31];
static uint8_t lastLen = 0;
static uint8_t holdLeft = 0;
static uint32_t g_ok = 0, g_fail = 0;
static uint8_t g_streak = 0;
static uint8_t g_lastErr = 0;

#define ERR_NONE     0
#define ERR_SETDATA  1
#define ERR_START    2
#define FAULT_STREAK 5

/* ---------- LED ---------- */

static void ledWrite(bool on) {
#if LED_IS_RGB
  uint8_t v = on ? RGB_BRIGHTNESS : 0;
  neopixelWrite(LED_PIN, v, v, v);
#else
  digitalWrite(LED_PIN, on ? LOW : HIGH);   /* active low */
#endif
}

static void blink(uint8_t n, uint16_t onMs, uint16_t offMs) {
  for (uint8_t i = 0; i < n; i++) {
    ledWrite(true);
    delay(onMs);
    ledWrite(false);
    if (i + 1 < n) delay(offMs);
  }
}

/* ---------- address ---------- */

static void setRandomAddr(void) {
  uint8_t b[6];
  esp_fill_random(b, 6);
  b[5] |= 0xC0;                       /* static random address */
  int rc = ble_hs_id_set_rnd(b);
  if (rc && DIAG) Serial.printf("id_set_rnd rc=%d\n", rc);
}

/* ---------- radio ---------- */

static bool advStart(uint8_t ownAddrType) {
  if (ble_gap_adv_start(ownAddrType, NULL, BLE_HS_FOREVER,
                        &advParams, NULL, NULL) == 0) return true;
  return ble_gap_adv_active() != 0;
}

static bool advStop(void) {
  ble_gap_adv_stop();
  uint32_t t0 = millis();
  while (ble_gap_adv_active()) {
    if (millis() - t0 > 20) return false;
    delay(1);
  }
  return true;
}

/* Set a new packet and (re)start advertising on it. */
static bool emitEx(const uint8_t *data, uint8_t len, bool useRandom) {
  g_lastErr = ERR_NONE;
  if (len == 0 || len > 31) { g_lastErr = ERR_SETDATA; return false; }

  advStop();          /* set_data returns EBUSY while advertising */

#if ADDR_MODE == 1
  if (useRandom) setRandomAddr();
#else
  (void)useRandom;
#endif

  int rc = ble_gap_adv_set_data(data, len);
  if (rc != 0) {
    advStop();
    rc = ble_gap_adv_set_data(data, len);
  }
  if (rc != 0) {
    if (DIAG) Serial.printf("set_data rc=%d len=%u\n", rc, len);
    g_fail++;
    g_lastErr = ERR_SETDATA;
    return false;
  }

#if ADDR_MODE != 0
  if (useRandom && advStart(BLE_OWN_ADDR_RANDOM)) { g_ok++; return true; }
#endif
  if (advStart(BLE_OWN_ADDR_PUBLIC)) { g_ok++; return true; }

  if (DIAG) Serial.println("adv_start failed on all address types");
  g_fail++;
  g_lastErr = ERR_START;
  return false;
}

static bool transmit(const uint8_t *data, uint8_t len) {
  memcpy(lastBuf, data, len);
  lastLen = len;
  return emitEx(lastBuf, lastLen, true) || emitEx(lastBuf, lastLen, true);
}

static void buildSwiftPair(const char *name) {
  size_t n = strlen(name);
  if (n == 0) return;
  if (n > 24) n = 24;
  pktBuf[0] = 6 + n;
  pktBuf[1] = 0xFF;
  pktBuf[2] = 0x06; pktBuf[3] = 0x00;
  pktBuf[4] = 0x03;
  pktBuf[5] = 0x00;
  pktBuf[6] = 0x80;
  memcpy(pktBuf + 7, name, n);
  if (transmit(pktBuf, 7 + n)) { g_streak = 0; }
  else if (++g_streak >= FAULT_STREAK) { g_streak = 0; blink(5, 60, 60); }
}

static void sendRandomPacket(void) {
  uint32_t r = esp_random() % 100;
  bool ok = false;

#if ENABLE_APPLE
  if (r < 42) {
    ok = transmit(APPLE[esp_random() % (sizeof(APPLE) / sizeof(APPLE[0]))],
                  sizeof(APPLE[0]));
  }
#endif
#if ENABLE_SAMSUNG
  if (!ok && r >= 42 && r < 64) {
    ok = transmit(SAMSUNG[esp_random() % (sizeof(SAMSUNG) / sizeof(SAMSUNG[0]))],
                  sizeof(SAMSUNG[0]));
  }
#endif
#if ENABLE_WINDOWS
  if (!ok && r >= 64 && r < 90) {
    buildSwiftPair(NAMES[esp_random() % NAME_COUNT]);
    return;                      /* buildSwiftPair tracks its own streak */
  }
#endif
#if ENABLE_FASTPAIR
  if (!ok && r >= 90) {
    ok = transmit(FASTPAIR[esp_random() % (sizeof(FASTPAIR) / sizeof(FASTPAIR[0]))],
                  sizeof(FASTPAIR[0]));
  }
#endif

  if (ok) {
    g_streak = 0;
  } else if (++g_streak >= FAULT_STREAK) {
    g_streak = 0;
    blink(5, 60, 60);
  }
}

/* ---------- lifecycle ---------- */

void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(LED_PIN, OUTPUT);
  ledWrite(false);

  Serial.println("\nboot");
  Serial.printf("addr_mode=%d tx_power=%d\n", ADDR_MODE, USE_TX_POWER);

  NimBLEDevice::init("blespam");
#if USE_TX_POWER
  NimBLEDevice::setPower(TX_POWER);
  Serial.println("tx power set");
#endif
  Serial.printf("init done, ctrl status %d\n", (int)esp_bt_controller_get_status());

  while (!ble_hs_synced()) {
    Serial.println("waiting for host sync...");
    for (uint16_t i = 0; i < 500 && !ble_hs_synced(); i++) delay(10);
  }
  Serial.println("host synced");

#if ADDR_MODE == 2
  setRandomAddr();
#endif
  Serial.printf("public addr %s\n", NimBLEDevice::getAddress().toString().c_str());

  memset(&advParams, 0, sizeof(advParams));
  advParams.conn_mode    = BLE_GAP_CONN_MODE_NON;
  advParams.disc_mode    = BLE_GAP_DISC_MODE_GEN;
  advParams.itvl_min     = 0x0020;   /* 20 ms */
  advParams.itvl_max     = 0x0028;   /* 25 ms */
  advParams.channel_map  = 7;

#if SELFTEST
  Serial.println("SELFTEST: public addr, Apple packet");
  if (!emitEx(APPLE[0], sizeof(APPLE[0]), false)) {
    Serial.println(g_lastErr == ERR_SETDATA ? "SELFTEST: set_data FAILED"
                                            : "SELFTEST: adv_start FAILED");
    blink(g_lastErr == ERR_SETDATA ? 4 : 3, 80, 80);
  } else {
    delay(300);
    if (!ble_gap_adv_active()) {
      Serial.println("SELFTEST: not active");
      blink(3, 80, 80);
    } else {
      Serial.println("SELFTEST: PASS - radio transmits");
      blink(1, 300, 0);
    }
  }
  holdLeft = 0;   /* loop takes over from the selftest packet */
#endif
}

void loop() {
  static uint32_t lastBeat = 0;
  static bool beat = false;

  if (holdLeft == 0) {
    sendRandomPacket();
    holdLeft = HOLD_CYCLES;
  } else {
    holdLeft--;
  }

  beat = !beat;
  if (millis() - lastBeat > 5000) {
    lastBeat = millis();
    if (DIAG) Serial.printf("ok=%u fail=%u active=%d\n", g_ok, g_fail,
                            ble_gap_adv_active());
    ledWrite(true);
  } else {
    ledWrite(beat);
  }

  delay(CYCLE_MS);
}
