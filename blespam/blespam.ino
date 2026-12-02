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
 * Serial @115200 carries the same information in detail.
 *
 * GPIO8 on the SuperMini is a WS2812 RGB LED on current boards and a plain
 * active-low LED on older ones. Auto-detected; override with LED_IS_RGB 0/1.
 */

#include <NimBLEDevice.h>
#include <esp_bt.h>
#include <esp_random.h>
#include <string.h>

extern "C" {
int ble_hs_id_set_rnd(const uint8_t *rand_addr);
int ble_hs_synced(void);
int ble_hs_util_ensure_addr(int prefer_random);
}

/* ================= CONFIG ================= */
#define CYCLE_MS        25
#define HOLD_CYCLES     2      /* repeat each packet N cycles */
#define LED_PIN         8
#define DIAG            1
#define SELFTEST        1
#define RANDOMIZE_ADDR  1      /* 0 to isolate the address path   */
#define ENABLE_APPLE    1
#define ENABLE_SAMSUNG  1
#define ENABLE_WINDOWS  1
#define ENABLE_FASTPAIR 1
/* ========================================== */

#if !ENABLE_APPLE && !ENABLE_SAMSUNG && !ENABLE_WINDOWS && !ENABLE_FASTPAIR
#error "enable at least one packet family"
#endif

static const esp_power_level_t TXP = ESP_PWR_LVL_P9;

/* ---------- LED ---------- */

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

static inline void ledWrite(bool on) {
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

/* ---------- radio ---------- */

static ble_gap_adv_params advParams;
static uint8_t pktBuf[31];
static uint8_t lastBuf[31];
static uint8_t lastLen = 0;
static uint8_t holdLeft = 0;
static uint32_t g_ok = 0, g_fail = 0;

enum EmitResult : uint8_t { EMIT_OK = 0, EMIT_SETDATA = 1, EMIT_START = 2 };

static bool advStart(uint8_t ownAddrType) {
  if (ble_gap_adv_start(ownAddrType, NULL, BLE_HS_FOREVER,
                        &advParams, NULL, NULL) == 0) return true;
  return ble_gap_adv_active() != 0;
}

/* stop and wait for the controller to actually drop advertising */
static bool advStop(void) {
  ble_gap_adv_stop();
  uint32_t t0 = millis();
  while (ble_gap_adv_active()) {
    if (millis() - t0 > 20) return false;
    delay(1);
  }
  return true;
}

static EmitResult emitEx(const uint8_t *data, uint8_t len, bool allowRandom) {
  if (len == 0 || len > 31) return EMIT_SETDATA;

  advStop();          /* set_data returns EBUSY while advertising */

#if RANDOMIZE_ADDR
  if (allowRandom) {
    uint8_t b[6];
    esp_fill_random(b, 6);
    b[5] |= 0xC0;     /* non-resolvable private address */
    if (ble_hs_id_set_rnd(b) != 0 && DIAG) Serial.println("id_set_rnd failed");
  }
#else
  (void)allowRandom;
#endif

  int rc = ble_gap_adv_set_data(data, len);
  if (rc != 0) {
    advStop();        /* one retry after a hard stop */
    rc = ble_gap_adv_set_data(data, len);
  }
  if (rc != 0) {
    if (DIAG) Serial.printf("set_data rc=%d len=%u\n", rc, len);
    g_fail++;
    return EMIT_SETDATA;
  }

#if RANDOMIZE_ADDR
  if (allowRandom && advStart(BLE_OWN_ADDR_RANDOM)) { g_ok++; return EMIT_OK; }
#endif
  if (advStart(BLE_OWN_ADDR_PUBLIC)) { g_ok++; return EMIT_OK; }

  if (DIAG) Serial.println("adv_start failed on all address types");
  g_fail++;
  return EMIT_START;
}

static void transmit(const uint8_t *data, uint8_t len) {
  memcpy(lastBuf, data, len);
  lastLen = len;
  if (emitEx(lastBuf, lastLen, true) != EMIT_OK &&
      emitEx(lastBuf, lastLen, true) != EMIT_OK) {
    holdLeft = 0;
    return;
  }
  holdLeft = HOLD_CYCLES > 1 ? (HOLD_CYCLES - 1) : 0;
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
  transmit(pktBuf, 7 + n);
}

/* ---------- lifecycle ---------- */

void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(LED_PIN, OUTPUT);
  ledWrite(false);

  Serial.println("\nboot");

  NimBLEDevice::init("blespam");
  NimBLEDevice::setPower(TXP);
  Serial.printf("init done, ctrl status %d\n", (int)esp_bt_controller_get_status());

  while (!ble_hs_synced()) {
    Serial.println("waiting for host sync...");
    for (uint16_t i = 0; i < 500 && !ble_hs_synced(); i++) delay(10);
  }
  Serial.println("host synced");

  if (ble_hs_util_ensure_addr(0) != 0) Serial.println("ensure_addr failed");
  Serial.printf("public addr %s\n", NimBLEDevice::getAddress().toString().c_str());

  memset(&advParams, 0, sizeof(advParams));
  advParams.conn_mode    = BLE_GAP_CONN_MODE_NON;
  advParams.disc_mode    = BLE_GAP_DISC_MODE_GEN;
  advParams.itvl_min     = 0x0020;   /* 20 ms */
  advParams.itvl_max     = 0x0028;   /* 25 ms */
  advParams.channel_map  = 7;

#if SELFTEST
  Serial.println("SELFTEST: public addr, Apple packet");
  EmitResult r = emitEx(APPLE[0], sizeof(APPLE[0]), false);
  if (r == EMIT_SETDATA) {
    Serial.println("SELFTEST: set_data FAILED");
    blink(4, 80, 80);
  } else if (r == EMIT_START) {
    Serial.println("SELFTEST: adv_start FAILED");
    blink(3, 80, 80);
  } else {
    delay(300);
    if (!ble_gap_adv_active()) {
      Serial.println("SELFTEST: not active");
      blink(3, 80, 80);
    } else {
      Serial.println("SELFTEST: PASS - radio transmits");
      blink(1, 300, 0);
    }
    advStop();
  }
#endif
}

void loop() {
  static uint32_t lastBeat = 0;

  if (holdLeft > 0) {
    holdLeft--;
    if (emitEx(lastBuf, lastLen, true) != EMIT_OK) holdLeft = 0;
  } else {
    uint32_t r = esp_random() % 100;
    bool fired = false;

#if ENABLE_APPLE
    if (r < 42) {
      transmit(APPLE[esp_random() % (sizeof(APPLE) / sizeof(APPLE[0]))],
               sizeof(APPLE[0]));
      fired = true;
    }
#endif
#if ENABLE_SAMSUNG
    if (!fired && r >= 42 && r < 64) {
      transmit(SAMSUNG[esp_random() % (sizeof(SAMSUNG) / sizeof(SAMSUNG[0]))],
               sizeof(SAMSUNG[0]));
      fired = true;
    }
#endif
#if ENABLE_WINDOWS
    if (!fired && r >= 64 && r < 90) {
      buildSwiftPair(NAMES[esp_random() % NAME_COUNT]);
      fired = true;
    }
#endif
#if ENABLE_FASTPAIR
    if (!fired) {
      transmit(FASTPAIR[esp_random() % (sizeof(FASTPAIR) / sizeof(FASTPAIR[0]))],
               sizeof(FASTPAIR[0]));
    }
#endif
  }

  if (millis() - lastBeat > 5000) {
    lastBeat = millis();
    if (DIAG) Serial.printf("ok=%u fail=%u\n", g_ok, g_fail);
    ledWrite(true);
  } else {
    ledWrite(!digitalRead(LED_PIN) || LED_IS_RGB);  /* toggles each cycle */
  }

  delay(CYCLE_MS);
}
