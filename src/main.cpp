#include <Arduino.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>
#include <SPI.h>
#include <Adafruit_GFX.h>

/*
 * Radiation-Tolerant Memory: A Live Bit-Flip Demo (HAMMING + REED-SOLOMON)
 *   Bank A (RAW): 4096 bytes, unprotected
 *   Bank B (ECC): 4096 x uint16_t Hamming(13,8) SECDED words (8 KB)
 *                 + 1024 x uint16_t Hamming-protected RS parity words (2 KB)
 *   Outer code  : Reed-Solomon RS(40,32) over GF(256), 32 pixels + 8 parity per block
 *
 * NOTE: Radiation bit-flips are a SOFTWARE SIMULATION, NOT real radiation.
 */

// ===================== DISPLAY SELECTION =====================
#define USE_ILI9341      0     // 0 = 1.8" ST7735, 1 = 2.4"/2.8" ILI9341

#if USE_ILI9341
  #include <Adafruit_ILI9341.h>
  #define PIN_TFT_CS     27
  #define PIN_TFT_DC     26
  #define PIN_TFT_RST    25
  #define PIN_TFT_MOSI   23
  #define PIN_TFT_SCK    18
  Adafruit_ILI9341 tft = Adafruit_ILI9341(PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
#else
  #include <Adafruit_ST7735.h>
  #define TFT_TAB        INITR_BLACKTAB   // try INITR_GREENTAB or INITR_REDTAB if colors/shift look wrong
  #define PIN_TFT_CS     15
  #define PIN_TFT_DC     2
  #define PIN_TFT_RST    4
  #define PIN_TFT_MOSI   23
  #define PIN_TFT_SCK    18
  Adafruit_ST7735 tft = Adafruit_ST7735(PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
#endif

// ===================== PINS =====================
#define PIN_BTN_INJECT   32
#define PIN_BTN_SCRUBBER 33
#define PIN_BTN_RESET    14
#define PIN_POT          34
#define PIN_LED_GREEN    22
#define PIN_LED_YELLOW   16
#define PIN_LED_RED      21

// ===================== CONSTANTS =====================
#define IMG_W            64
#define IMG_H            64
#define IMG_BYTES        (IMG_W * IMG_H)
#define MIN_FLIPS        50
#define MAX_FLIPS        2000
#define DRAW_INTERVAL_MS 120
#define LONG_PRESS_MS    700
#define TELEMETRY_MS     2000
#define MBU_PERCENT      8      // % of hits that flip 2 adjacent bits in one word

// Reed-Solomon block geometry: 32 data pixels + 8 parity bytes = 40 symbols
#define RS_K             32
#define RS_P             8
#define RS_N             (RS_K + RS_P)
#define RS_BLK           (IMG_BYTES / RS_K)     // 128 blocks
#define RS_PWORDS        (RS_BLK * RS_P)        // 1024 parity words

#define COL_BLACK  0x0000
#define COL_WHITE  0xFFFF
#define COL_RED    0xF800
#define COL_GREEN  0x07E0
#define COL_BLUE   0x001F
#define COL_YELLOW 0xFFE0
#define COL_CYAN   0x07FF

#define DEC_OK            0
#define DEC_CORRECTED     1
#define DEC_UNCORRECTABLE 2

// Final status of one pixel in Bank B after Hamming + RS decoding
#define EFF_OK   0   // clean
#define EFF_HAM  1   // 1-bit error, fixed on the fly by Hamming
#define EFF_RS   2   // rebuilt on the fly by Reed-Solomon
#define EFF_BAD  3   // detected but not recoverable (drawn red)

// RS block results
#define RS_CLEAN 0
#define RS_FIXED 1
#define RS_FAIL  2

enum FaultType { FAULT_BITFLIP = 0, FAULT_REGISTER = 1, FAULT_RETADDR = 2 };
const char *FAULT_NAMES[3] = { "bitflip", "register", "retaddr" };

// ===================== MEMORY =====================
uint8_t  golden[IMG_BYTES];    // clean reference (ONLY used to grade damage, never to repair)
uint8_t  goldenP[RS_PWORDS];   // clean RS parity (grading / safe mode only)
uint8_t  memA[IMG_BYTES];      // Bank A: unprotected
uint16_t memB[IMG_BYTES];      // Bank B: Hamming SECDED data words
uint16_t memP[RS_PWORDS];      // Bank B: Hamming-protected RS parity words
uint8_t  effB[IMG_BYTES];      // cached decoded pixel values (what the ECC image shows)
uint8_t  effSt[IMG_BYTES];     // cached EFF_* status per pixel

// ===================== STATE =====================
uint32_t  totalFlipped = 0, totalCorrected = 0, totalRecovered = 0, totalRsFixed = 0;
bool      scrubberOn  = false;
bool      rsOn        = true;    // Reed-Solomon layer (key e)
bool      recoverOn   = true;    // last resort: reload a failed block from flash
bool      safeMode    = false;   // realistic: hits may land twice in one word
bool      highlight   = false;   // no staged coloring
bool      visibleBits = false;   // false = RAW flips any of 8 bits (realistic)
bool      storm       = false;   // continuous radiation storm
bool      csvMode     = false;
bool      eccSelfTestOk = false, rsSelfTestOk = false;
uint16_t  scrubIndex = 0;
uint16_t  scrubWords = 128;      // words checked per 20 ms step
FaultType faultType  = FAULT_BITFLIP;
FaultType lastFault  = FAULT_BITFLIP;
uint32_t  lastCount  = 0;
uint32_t  passFixed  = 0, passRecovered = 0, passRs = 0;

// Results of the latest scan
uint32_t badPixA = 0, badPixB = 0, pendingFixable = 0, uncorrectableNow = 0, sdcNow = 0;
float    psnrA = 99.0f, psnrB = 99.0f;

// Counters filled by rsDecodeBlock()
uint32_t gHamFix = 0, gRsFix = 0, gBlkParPend = 0;

// Auto-demo and storm state
bool          autoDemo = false;
int           autoStep = 0;
unsigned long autoNextMs = 0;
float         stormAcc = 0;
uint32_t      stormHits = 0;
unsigned long lastStormMs = 0, stormLogMs = 0;
unsigned long healStartMs = 0;
bool          reportPending = false;

bool memoryDirty = true;
bool statsDirty  = true;
unsigned long lastScrubMs = 0, lastStatusMs = 0, lastPotMs = 0;
unsigned long lastFixMs = 0, lastDrawMs = 0, lastLedMs = 0;
char lastLed = ' ';
int  cachedPotFlips = MIN_FLIPS;

uint16_t lineBuf[IMG_W * 2];

// Layout (set in setup)
int scrW = 160, scrH = 128;
int leftX = 10, rightX = 84, imgY = 12, statY = 80, imgScale = 1;

// ===================== LOGGING =====================
// Prints one timestamped log line: [ seconds ] TAG message
void logEvent(const char *tag, const char *fmt, ...) {
  char b[360];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(b, sizeof(b), fmt, ap);
  va_end(ap);
  Serial.printf("[%8.3f] %-8s %s\n", millis() / 1000.0, tag, b);
}

// ===================== BUTTONS =====================
struct Button {
  uint8_t pin; const char *name;
  bool state, lastRead; uint32_t lastChange, downAt;
};
Button btnInject = { PIN_BTN_INJECT,   "INJECT",   HIGH, HIGH, 0, 0 };
Button btnScrub  = { PIN_BTN_SCRUBBER, "SCRUBBER", HIGH, HIGH, 0, 0 };
Button btnReset  = { PIN_BTN_RESET,    "RESET",    HIGH, HIGH, 0, 0 };

// Debounces one button. Returns 1 on press, 2 on release (heldMs = hold time), else 0.
uint8_t pollButton(Button &b, uint32_t &heldMs) {
  bool r = digitalRead(b.pin);
  if (r != b.lastRead) { b.lastRead = r; b.lastChange = millis(); }
  if ((millis() - b.lastChange) > 35 && r != b.state) {
    b.state = r;
    if (r == LOW) {
      b.downAt = millis();
      logEvent("BUTTON", "%s pressed", b.name);
      return 1;
    }
    heldMs = millis() - b.downAt;
    logEvent("BUTTON", "%s released after %lu ms", b.name, (unsigned long)heldMs);
    return 2;
  }
  return 0;
}

// ===================== TEST IMAGE (acts as the flash copy) =====================
// Generates a 64x64 grayscale "Earth in space" pattern (no file needed).
uint8_t getSourcePixel(uint16_t idx) {
  int x = idx % IMG_W, y = idx / IMG_W;
  int dx = x - 32, dy = y - 32;
  int r2 = dx * dx + dy * dy;
  if (r2 > 28 * 28) return ((x * 37 + y * 17) % 97 == 0) ? 240 : 12;
  bool land = ((dx + dy / 2) * (dx - dy) % 73) > 15 && (x > 14 && x < 50);
  int shade = 220 - (r2 / 5);
  return land ? constrain(shade, 80, 255) : constrain(shade / 2, 40, 140);
}

// ===================== HAMMING(13,8) SECDED (inner code) =====================
// Bit index = position - 1. p1,p2,p4,p8 = bits 0,1,3,7. Overall parity P0 = bit 12.

// Encodes one data byte into a 13-bit SECDED codeword.
uint16_t hammingEncode(uint8_t d) {
  uint8_t d0 = (d >> 0) & 1, d1 = (d >> 1) & 1, d2 = (d >> 2) & 1, d3 = (d >> 3) & 1;
  uint8_t d4 = (d >> 4) & 1, d5 = (d >> 5) & 1, d6 = (d >> 6) & 1, d7 = (d >> 7) & 1;
  uint8_t p1 = d0 ^ d1 ^ d3 ^ d4 ^ d6;
  uint8_t p2 = d0 ^ d2 ^ d3 ^ d5 ^ d6;
  uint8_t p4 = d1 ^ d2 ^ d3 ^ d7;
  uint8_t p8 = d4 ^ d5 ^ d6 ^ d7;
  uint16_t cw = (p1 << 0) | (p2 << 1) | (d0 << 2) | (p4 << 3) |
                (d1 << 4) | (d2 << 5) | (d3 << 6) | (p8 << 7) |
                (d4 << 8) | (d5 << 9) | (d6 << 10) | (d7 << 11);
  cw |= ((uint16_t)__builtin_parity(cw) << 12);
  return cw;
}

// Decodes a codeword: fixes 1-bit errors, flags 2-bit errors, returns the data byte.
uint8_t hammingDecode(uint16_t *cwPtr, uint8_t *outByte) {
  uint16_t cw = (*cwPtr) & 0x1FFF;
  uint8_t s1 = __builtin_parity(cw & 0x0555);   // positions 1,3,5,7,9,11
  uint8_t s2 = __builtin_parity(cw & 0x0666);   // positions 2,3,6,7,10,11
  uint8_t s4 = __builtin_parity(cw & 0x0878);   // positions 4,5,6,7,12
  uint8_t s8 = __builtin_parity(cw & 0x0F80);   // positions 8,9,10,11,12
  uint8_t syndrome = s1 | (s2 << 1) | (s4 << 2) | (s8 << 3);
  uint8_t overall  = __builtin_parity(cw);      // 0 = overall parity OK
  uint8_t status;

  if (syndrome == 0 && overall == 0)       status = DEC_OK;
  else if (syndrome == 0 && overall == 1) { cw ^= (1 << 12); status = DEC_CORRECTED; }   // only P0 flipped
  else if (syndrome != 0 && overall == 1) {                                              // single-bit error
    if (syndrome <= 12) { cw ^= (1 << (syndrome - 1)); status = DEC_CORRECTED; }
    else status = DEC_UNCORRECTABLE;
  } else status = DEC_UNCORRECTABLE;                                                     // double-bit error

  *cwPtr = cw;
  *outByte = (((cw>>2)&1)<<0) | (((cw>>4)&1)<<1) | (((cw>>5)&1)<<2) | (((cw>>6)&1)<<3) |
             (((cw>>8)&1)<<4) | (((cw>>9)&1)<<5) | (((cw>>10)&1)<<6) | (((cw>>11)&1)<<7);
  return status;
}

// Proves the Hamming code works: every byte, every 1-bit flip, every 2-bit flip.
bool eccSelfTest() {
  uint32_t okSingle = 0, okDouble = 0, fail = 0;
  for (int d = 0; d < 256; d++) {
    uint16_t cw = hammingEncode((uint8_t)d);
    uint16_t t = cw; uint8_t out;
    if (hammingDecode(&t, &out) != DEC_OK || out != d) fail++;
    for (int b = 0; b < 13; b++) {
      t = cw ^ (1 << b);
      if (hammingDecode(&t, &out) == DEC_CORRECTED && out == d && t == cw) okSingle++; else fail++;
    }
    for (int b1 = 0; b1 < 13; b1++)
      for (int b2 = b1 + 1; b2 < 13; b2++) {
        t = cw ^ (1 << b1) ^ (1 << b2);
        if (hammingDecode(&t, &out) == DEC_UNCORRECTABLE) okDouble++; else fail++;
      }
  }
  logEvent("SELFTEST", "Hamming: 256 bytes x 13 single flips: %lu corrected (expect 3328)", (unsigned long)okSingle);
  logEvent("SELFTEST", "Hamming: 256 bytes x 78 double flips: %lu detected  (expect 19968)", (unsigned long)okDouble);
  logEvent("SELFTEST", "Hamming self-test %s (failures=%lu)", fail == 0 ? "PASS" : "FAIL", (unsigned long)fail);
  return fail == 0;
}

// ===================== REED-SOLOMON RS(40,32) over GF(256) (outer code) =====================
// Field polynomial 0x11D, generator roots alpha^0..alpha^7, corrects e erasures + t errors when e + 2t <= 8.
uint8_t gfExp[512], gfLog[256], rsGen[RS_P + 1];

// Builds the GF(256) log and antilog tables.
void gfInit() {
  int x = 1;
  for (int i = 0; i < 255; i++) {
    gfExp[i] = (uint8_t)x;
    gfLog[x] = (uint8_t)i;
    x <<= 1;
    if (x & 0x100) x ^= 0x11D;
  }
  for (int i = 255; i < 512; i++) gfExp[i] = gfExp[i - 255];
  gfLog[0] = 0;
}

// Multiplies two GF(256) numbers.
inline uint8_t gfMul(uint8_t a, uint8_t b) { return (a && b) ? gfExp[gfLog[a] + gfLog[b]] : 0; }

// Inverse of a non-zero GF(256) number.
inline uint8_t gfInv(uint8_t a) { return gfExp[255 - gfLog[a]]; }

// Builds the RS generator polynomial (highest power first).
void rsInit() {
  uint8_t g[RS_P + 1] = {0};
  g[0] = 1;
  int len = 1;
  for (int i = 0; i < RS_P; i++) {
    uint8_t a = gfExp[i];
    uint8_t nw[RS_P + 1] = {0};
    for (int k = 0; k <= len; k++) {
      uint8_t v = (k < len) ? g[k] : 0;
      if (k > 0) v ^= gfMul(a, g[k - 1]);
      nw[k] = v;
    }
    len++;
    memcpy(g, nw, sizeof(g));
  }
  memcpy(rsGen, g, sizeof(g));
}

// Computes the 8 parity bytes for 32 data bytes.
void rsEncode(const uint8_t *d, uint8_t *par) {
  memset(par, 0, RS_P);
  for (int i = 0; i < RS_K; i++) {
    uint8_t fb = d[i] ^ par[0];
    for (int j = 0; j < RS_P - 1; j++) par[j] = par[j + 1];
    par[RS_P - 1] = 0;
    if (fb) for (int j = 0; j < RS_P; j++) par[j] ^= gfMul(rsGen[j + 1], fb);
  }
}

// Computes the 8 syndromes of a 40-byte codeword (all zero means a valid codeword).
void rsSyndromes(const uint8_t *cw, uint8_t *S) {
  for (int i = 0; i < RS_P; i++) {
    uint8_t x = gfExp[i], y = cw[0];
    for (int j = 1; j < RS_N; j++) y = gfMul(y, x) ^ cw[j];
    S[i] = y;
  }
}

// Repairs a 40-byte codeword in place. era[] = known-bad positions (erasures).
// Marks repaired positions in fx[]. Returns true on success (verified), false if unrecoverable.
bool rsDecodeCore(uint8_t *cw, const int *era, int e, uint8_t *fx) {
  uint8_t S[RS_P];
  rsSyndromes(cw, S);
  bool any = false;
  for (int i = 0; i < RS_P; i++) if (S[i]) any = true;
  if (!any) return true;                         // already a valid codeword
  if (e > RS_P) return false;                    // too many erasures

  // Errata locator, lowest power first. Start with the erasure locator.
  uint8_t lam[24] = {0}, old[24] = {0};
  int lamLen = 1, oldLen;
  lam[0] = 1;
  for (int k = 0; k < e; k++) {
    uint8_t a = gfExp[RS_N - 1 - era[k]];
    for (int d = lamLen; d >= 1; d--) lam[d] ^= gfMul(lam[d - 1], a);
    lamLen++;
  }
  memcpy(old, lam, sizeof(lam));
  oldLen = lamLen;

  // Berlekamp-Massey for the remaining unknown errors
  for (int i = 0; i < RS_P - e; i++) {
    int K = e + i;
    uint8_t delta = S[K];
    for (int j = 1; j < lamLen && j <= K; j++) delta ^= gfMul(lam[j], S[K - j]);
    for (int d = oldLen; d >= 1; d--) old[d] = old[d - 1];    // old = old * x
    old[0] = 0;
    oldLen++;
    if (delta) {
      if (oldLen > lamLen) {
        uint8_t nw[24] = {0};
        for (int k = 0; k < oldLen; k++) nw[k] = gfMul(old[k], delta);
        int newLen = oldLen, prevLam = lamLen;
        uint8_t inv = gfInv(delta);
        for (int k = 0; k < 24; k++) old[k] = (k < prevLam) ? gfMul(lam[k], inv) : 0;
        oldLen = prevLam;
        memcpy(lam, nw, sizeof(lam));
        lamLen = newLen;
      }
      for (int k = 0; k < oldLen; k++) lam[k] ^= gfMul(old[k], delta);
      if (oldLen > lamLen) lamLen = oldLen;
    }
  }
  while (lamLen > 1 && lam[lamLen - 1] == 0) lamLen--;
  int errs = lamLen - 1;
  if (errs < e || (errs - e) * 2 + e > RS_P) return false;

  // Chien search: find where the locator has roots
  int pos[RS_P], cnt = 0;
  for (int p = 0; p < RS_N; p++) {
    int j = RS_N - 1 - p;
    uint8_t xi = gfExp[(255 - j) % 255];
    uint8_t y = 0;
    for (int k = lamLen - 1; k >= 0; k--) y = gfMul(y, xi) ^ lam[k];
    if (y == 0) { if (cnt < RS_P) pos[cnt] = p; cnt++; }
  }
  if (cnt != errs || cnt > RS_P) return false;

  // Forney: error magnitudes
  uint8_t om[RS_P];
  for (int k = 0; k < RS_P; k++) {
    uint8_t v = 0;
    for (int m = 0; m <= k; m++) if (k - m < lamLen) v ^= gfMul(S[m], lam[k - m]);
    om[k] = v;
  }
  uint8_t orig[RS_N];
  memcpy(orig, cw, RS_N);
  for (int i = 0; i < errs; i++) {
    uint8_t X  = gfExp[RS_N - 1 - pos[i]];
    uint8_t xi = gfInv(X);
    uint8_t o = 0;
    for (int k = RS_P - 1; k >= 0; k--) o = gfMul(o, xi) ^ om[k];
    uint8_t den = 1;
    for (int m = 0; m < errs; m++)
      if (m != i) den = gfMul(den, 1 ^ gfMul(gfExp[RS_N - 1 - pos[m]], xi));
    if (den == 0) { memcpy(cw, orig, RS_N); return false; }
    cw[pos[i]] ^= gfMul(o, gfInv(den));
  }

  // Verify: a correct repair gives all-zero syndromes
  uint8_t S2[RS_P];
  rsSyndromes(cw, S2);
  for (int i = 0; i < RS_P; i++) if (S2[i]) { memcpy(cw, orig, RS_N); return false; }
  for (int i = 0; i < errs; i++) fx[pos[i]] = 1;
  return true;
}

// Proves the RS code works: errors only, erasures only, and mixed, using random data.
bool rsSelfTest() {
  uint32_t pass[4] = {0, 0, 0, 0}, total[4] = {0, 0, 0, 0};
  const int nErr[4] = {4, 0, 2, 3};
  const int nEra[4] = {0, 8, 4, 2};
  for (int trial = 0; trial < 240; trial++) {
    int mode = trial % 4;
    uint8_t cw[RS_N], orig[RS_N], fx[RS_N] = {0};
    for (int i = 0; i < RS_K; i++) cw[i] = random(256);
    rsEncode(cw, cw + RS_K);
    memcpy(orig, cw, RS_N);
    bool used[RS_N] = {false};
    int era[RS_P], e = 0;
    for (int k = 0; k < nEra[mode]; k++) {
      int p; do { p = random(RS_N); } while (used[p]);
      used[p] = true; era[e++] = p; cw[p] = random(256);
    }
    for (int k = 0; k < nErr[mode]; k++) {
      int p; do { p = random(RS_N); } while (used[p]);
      used[p] = true; cw[p] ^= (uint8_t)(1 + random(255));
    }
    total[mode]++;
    if (rsDecodeCore(cw, era, e, fx) && memcmp(cw, orig, RS_N) == 0) pass[mode]++;
  }
  logEvent("SELFTEST", "RS: 4 unknown errors   %lu/%lu fixed", (unsigned long)pass[0], (unsigned long)total[0]);
  logEvent("SELFTEST", "RS: 8 erasures         %lu/%lu fixed", (unsigned long)pass[1], (unsigned long)total[1]);
  logEvent("SELFTEST", "RS: 2 errors+4 erasures %lu/%lu fixed", (unsigned long)pass[2], (unsigned long)total[2]);
  logEvent("SELFTEST", "RS: 3 errors+2 erasures %lu/%lu fixed", (unsigned long)pass[3], (unsigned long)total[3]);
  bool ok = true;
  for (int m = 0; m < 4; m++) if (pass[m] != total[m]) ok = false;
  logEvent("SELFTEST", "RS self-test %s", ok ? "PASS" : "FAIL");
  return ok;
}

// Decodes one RS block (inner Hamming first, then RS with erasures).
// Fills out[32] and st[32]. If wb is true, writes repaired words back to memory.
// Returns RS_CLEAN, RS_FIXED or RS_FAIL.
uint8_t rsDecodeBlock(int b, uint8_t *out, uint8_t *st, bool wb) {
  uint8_t  sym[RS_N], pst[RS_N], fx[RS_N];
  uint16_t hw[RS_N];
  int era[RS_N], e = 0;

  for (int p = 0; p < RS_N; p++) {                      // inner Hamming decode of all 40 symbols
    uint16_t w = (p < RS_K) ? memB[b * RS_K + p] : memP[b * RS_P + (p - RS_K)];
    pst[p] = hammingDecode(&w, &sym[p]);
    hw[p] = w;
    if (pst[p] == DEC_UNCORRECTABLE) era[e++] = p;      // Hamming-detected bad byte = erasure
  }
  memset(fx, 0, sizeof(fx));
  bool ok = rsDecodeCore(sym, era, e, fx);

  bool problem = false;
  for (int p = 0; p < RS_N; p++) {
    bool rest = ok && (fx[p] || pst[p] == DEC_UNCORRECTABLE);
    uint8_t es = rest ? EFF_RS
               : (pst[p] == DEC_UNCORRECTABLE ? EFF_BAD
               : (pst[p] == DEC_CORRECTED ? EFF_HAM : EFF_OK));
    if (es != EFF_OK) problem = true;
    if (p < RS_K) { out[p] = sym[p]; st[p] = es; }
    else if (es == EFF_HAM || es == EFF_RS) gBlkParPend++;
    if (wb) {
      uint16_t *dst = (p < RS_K) ? &memB[b * RS_K + p] : &memP[b * RS_P + (p - RS_K)];
      if (es == EFF_RS)       { *dst = hammingEncode(sym[p]); gRsFix++; }
      else if (es == EFF_HAM) { *dst = hw[p];                 gHamFix++; }
    }
  }
  if (!ok) return RS_FAIL;
  return problem ? RS_FIXED : RS_CLEAN;
}

// Converts 8-bit gray to RGB565.
inline uint16_t grayTo565(uint8_t g) {
  return ((g & 0xF8) << 8) | ((g & 0xFC) << 3) | (g >> 3);
}

// ===================== METRICS =====================
// Converts a sum of squared errors into PSNR in dB (99 = perfect).
float psnrFromSse(uint32_t sse) {
  if (sse == 0) return 99.0f;
  float mse = (float)sse / IMG_BYTES;
  return 10.0f * log10f(65025.0f / mse);
}

// Formats a PSNR value as text ("inf" when perfect).
void fmtPsnr(char *out, float p) {
  if (p >= 99.0f) strcpy(out, "inf"); else snprintf(out, 8, "%.1f", p);
}

// Grades damage like the C tool: LOW / HIGH / CRITICAL.
const char *severityOf(uint32_t bad) {
  if (bad == 0) return "LOW";
  if (bad * 10 < IMG_BYTES) return "HIGH";
  return "CRITICAL";
}

// ===================== POT =====================
// Reads the pot (4-sample average) and updates the flip count.
void updatePot() {
  long s = 0;
  for (int i = 0; i < 4; i++) s += analogRead(PIN_POT);
  int raw = (int)(s / 4);
  cachedPotFlips = constrain(map(raw, 0, 4095, MIN_FLIPS, MAX_FLIPS), MIN_FLIPS, MAX_FLIPS);
}

// ===================== SCAN + LEDS =====================
// Decodes both banks (cached for drawing) and counts errors without changing memory.
void scanAll() {
  badPixA = badPixB = pendingFixable = uncorrectableNow = sdcNow = 0;
  uint32_t sseA = 0, sseB = 0;

  if (rsOn) {
    for (int b = 0; b < RS_BLK; b++) {
      gBlkParPend = 0;
      rsDecodeBlock(b, &effB[b * RS_K], &effSt[b * RS_K], false);
      pendingFixable += gBlkParPend;
    }
  } else {
    for (uint16_t i = 0; i < IMG_BYTES; i++) {
      uint16_t cw = memB[i];
      uint8_t px;
      uint8_t s = hammingDecode(&cw, &px);
      effB[i] = px;
      effSt[i] = (s == DEC_UNCORRECTABLE) ? EFF_BAD : (s == DEC_CORRECTED ? EFF_HAM : EFF_OK);
    }
  }

  for (uint16_t i = 0; i < IMG_BYTES; i++) {
    int da = (int)memA[i] - golden[i];
    if (da) { badPixA++; sseA += da * da; }
    if (effSt[i] == EFF_HAM || effSt[i] == EFF_RS) pendingFixable++;
    int db = (int)effB[i] - golden[i];
    sseB += db * db;
    if (effSt[i] == EFF_BAD) uncorrectableNow++;
    else if (db) sdcNow++;                       // silent data corruption (fooled the codes)
  }
  badPixB = uncorrectableNow + sdcNow;
  psnrA = psnrFromSse(sseA);
  psnrB = psnrFromSse(sseB);
}

// Sets LEDs from the latest scan. Called every 100 ms so the yellow hold can expire.
void updateLEDs() {
  bool red    = (uncorrectableNow > 0);
  bool yellow = (pendingFixable > 0) || (lastFixMs && (millis() - lastFixMs < 1200));
  bool green  = (!red && !yellow);
  digitalWrite(PIN_LED_RED,    red    ? HIGH : LOW);
  digitalWrite(PIN_LED_YELLOW, yellow ? HIGH : LOW);
  digitalWrite(PIN_LED_GREEN,  green  ? HIGH : LOW);
  char now = red ? 'R' : (yellow ? 'Y' : 'G');
  if (now != lastLed) {
    logEvent("LED", "%c -> %c (fixable=%lu uncorrectable=%lu)",
             lastLed, now, (unsigned long)pendingFixable, (unsigned long)uncorrectableNow);
    lastLed = now;
  }
}

// Blinks each LED once at boot to prove the wiring.
void ledSelfTest() {
  const uint8_t pins[3] = { PIN_LED_GREEN, PIN_LED_YELLOW, PIN_LED_RED };
  for (int i = 0; i < 3; i++) { digitalWrite(pins[i], HIGH); delay(200); digitalWrite(pins[i], LOW); }
}

// ===================== RESET =====================
// Writes the clean image (and its RS parity) into the banks and clears counters.
void resetSystem() {
  for (uint16_t i = 0; i < IMG_BYTES; i++) {
    uint8_t px = getSourcePixel(i);
    golden[i] = px; memA[i] = px; memB[i] = hammingEncode(px);
  }
  for (int b = 0; b < RS_BLK; b++) {
    uint8_t par[RS_P];
    rsEncode(&golden[b * RS_K], par);
    for (int j = 0; j < RS_P; j++) {
      goldenP[b * RS_P + j] = par[j];
      memP[b * RS_P + j] = hammingEncode(par[j]);
    }
  }
  totalFlipped = totalCorrected = totalRecovered = totalRsFixed = 0;
  scrubberOn = false;
  storm = false;
  stormAcc = 0; stormHits = 0;
  healStartMs = 0;
  scrubIndex = 0;
  passFixed = passRecovered = passRs = 0;
  lastFixMs = 0;
  lastCount = 0;
  reportPending = false;
  memoryDirty = statsDirty = true;
  lastDrawMs = 0;
  logEvent("SYSTEM", "reset: memory restored to clean state (RS parity regenerated)");
}

// ===================== SIMULATED FAULT INJECTION =====================
// Changes one pixel in BOTH banks at the same index and counts changed Bank B bits.
void corruptBoth(uint16_t idx, uint8_t newA, uint16_t newB) {
  newB &= 0x1FFF;
  totalFlipped += __builtin_popcount((uint16_t)(memB[idx] ^ newB));
  memA[idx] = newA;
  memB[idx] = newB;
}

// Flips bits in one RS parity word (Bank B only, RAW has no parity).
void corruptParity(uint16_t k, uint16_t mask) {
  mask &= 0x1FFF;
  totalFlipped += __builtin_popcount(mask);
  memP[k] = (memP[k] ^ mask) & 0x1FFF;
}

// Picks a hit mask for a 13-bit word: usually 1 bit, sometimes 2 adjacent bits (multi-bit upset).
uint16_t pickMask() {
  uint16_t m = (uint16_t)(1 << random(0, 13));
  if (random(100) < MBU_PERCENT) {
    int b = random(0, 12);
    m = (uint16_t)(3 << b);
  }
  return m;
}

// Injects n SIMULATED hits of one fault type. Returns how many were placed.
int injectHits(int n, FaultType ft, bool quiet) {
  int done = 0;
  if (!quiet) {
    lastCount = n; lastFault = ft;
    logEvent("INJECT", "%d hits, type=%s, safeMode=%s, rs=%s", n, FAULT_NAMES[ft], safeMode ? "ON" : "OFF", rsOn ? "ON" : "OFF");
  }
  if (ft == FAULT_BITFLIP) {
    int tries = 0;
    while (done < n && tries < n * 20) {
      tries++;
      uint16_t idx = random(0, IMG_BYTES);
      // Optional demo aid: skip already-damaged words (only when safeMode is ON)
      if (safeMode && memB[idx] != hammingEncode(golden[idx])) continue;

      int bitA = visibleBits ? random(4, 8) : random(0, 8);   // RAW: any bit by default
      corruptBoth(idx, memA[idx] ^ (1 << bitA), memB[idx] ^ pickMask());

      // The RS parity area is extra memory, so it is hit too (25% extra exposure)
      if (rsOn && random(IMG_BYTES) < RS_PWORDS) {
        uint16_t k = random(0, RS_PWORDS);
        if (!(safeMode && memP[k] != hammingEncode(goldenP[k]))) corruptParity(k, pickMask());
      }
      done++;
    }
    if (!quiet) logEvent("INJECT", "placed %d of %d hits (MBU=%d%%, safeMode=%s)",
                         done, n, MBU_PERCENT, safeMode ? "ON" : "OFF");
  } else if (ft == FAULT_REGISTER) {
    for (int i = 0; i < n; i++) {                       // overwrite words with low bits of 0xDEADBEEF
      uint16_t idx = random(0, IMG_BYTES);
      corruptBoth(idx, 0xEF, 0xBEEF);
    }
    done = n;
  } else {
    if (n > IMG_BYTES) n = IMG_BYTES;
    uint16_t start = random(0, IMG_BYTES - n + 1);      // smash a run of words with 0x41
    for (int i = 0; i < n; i++) corruptBoth(start + i, 0x41, 0x4141);
    done = n;
    if (!quiet) logEvent("INJECT", "retaddr run: pixels %u..%u smashed with 0x41", start, (unsigned)(start + n - 1));
  }
  memoryDirty = statsDirty = true;
  if (!quiet) { lastDrawMs = 0; reportPending = true; }
  return done;
}

// Injects using the pot-set count and the selected fault type.
void injectFault() {
  updatePot();
  injectHits(cachedPotFlips, faultType, false);
}

// ===================== SCRUBBER =====================
// Checks one RS block: repairs it with Hamming + RS and writes clean words back.
// If the block is beyond RS capacity and recoverOn, reloads the whole block from flash.
void serviceBlock(int b) {
  uint8_t d[RS_K], s[RS_K];
  gHamFix = gRsFix = 0;
  uint8_t r = rsDecodeBlock(b, d, s, true);
  if (gHamFix || gRsFix) {
    totalCorrected += gHamFix; passFixed += gHamFix;
    totalRsFixed   += gRsFix;  passRs    += gRsFix;
    lastFixMs = millis();
  }
  if (r == RS_FAIL && recoverOn) {                      // last resort: reload block (data + parity) from flash
    uint8_t src[RS_K], par[RS_P];
    for (int i = 0; i < RS_K; i++) {
      uint16_t idx = b * RS_K + i;
      src[i] = getSourcePixel(idx);
      uint16_t good = hammingEncode(src[i]);
      if (memB[idx] != good) { memB[idx] = good; totalRecovered++; passRecovered++; }
    }
    rsEncode(src, par);
    for (int j = 0; j < RS_P; j++) memP[b * RS_P + j] = hammingEncode(par[j]);
    lastFixMs = millis();
  }
  if (r != RS_CLEAN || gHamFix || gRsFix) memoryDirty = statsDirty = true;
}

// Scrubs a slice of Bank B. Without RS: 1-bit errors fixed by Hamming, detected 2-bit errors reloaded
// from flash (original behavior). With RS: Hamming per word, then a full RS repair at the end of each block.
void runScrubberStep(uint16_t words) {
  bool repaired = false;
  for (uint16_t i = 0; i < words; i++) {
    uint16_t cw = memB[scrubIndex];
    uint8_t px;
    uint8_t st = hammingDecode(&cw, &px);

    if (st == DEC_CORRECTED) {                         // single-bit error: Hamming repairs it
      memB[scrubIndex] = cw;
      totalCorrected++;
      passFixed++;
      lastFixMs = millis();
      repaired = true;
    } else if (st == DEC_UNCORRECTABLE && !rsOn && recoverOn) {   // original path: reload from flash
      memB[scrubIndex] = hammingEncode(getSourcePixel(scrubIndex));
      totalRecovered++;
      passRecovered++;
      lastFixMs = millis();
      repaired = true;
    }

    scrubIndex++;
    if (rsOn && (scrubIndex % RS_K) == 0) serviceBlock((scrubIndex / RS_K) - 1);

    if (scrubIndex >= IMG_BYTES) {
      scrubIndex = 0;
      if (passFixed > 0 || passRecovered > 0 || passRs > 0)
        logEvent("SCRUB", "pass complete: Hamming-fixed %lu, RS-restored %lu, flash-reloaded %lu",
                 (unsigned long)passFixed, (unsigned long)passRs, (unsigned long)passRecovered);
      passFixed = passRecovered = passRs = 0;
    }
  }
  if (repaired) memoryDirty = statsDirty = true;
}

// ===================== DISPLAY =====================
// Prints one text line padded to the screen width so it fully overwrites old text.
void drawTextLine(int x, int y, uint16_t color, const char *fmt, ...) {
  char buf[60];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  int maxChars = (scrW - x) / 6;
  if (maxChars > (int)sizeof(buf) - 1) maxChars = sizeof(buf) - 1;
  int len = strlen(buf);
  for (int i = len; i < maxChars; i++) buf[i] = ' ';
  buf[maxChars] = 0;
  tft.setTextSize(1);
  tft.setTextWrap(false);
  tft.setTextColor(color, COL_BLACK);
  tft.setCursor(x, y);
  tft.print(buf);
}

// Draws one row of one image, scaled horizontally and vertically.
void pushRow(int x0, int y, int srcLen) {
  for (int s = 0; s < imgScale; s++)
    tft.drawRGBBitmap(x0, imgY + y * imgScale + s, lineBuf, srcLen * imgScale, 1);
}

// Draws Bank A (raw) on the left and the cached decoded Bank B on the right.
void drawImages() {
  for (int y = 0; y < IMG_H; y++) {
    for (int x = 0; x < IMG_W; x++) {                    // left: raw Bank A
      uint16_t c = grayTo565(memA[y * IMG_W + x]);
      for (int k = 0; k < imgScale; k++) lineBuf[x * imgScale + k] = c;
    }
    pushRow(leftX, y, IMG_W);

    for (int x = 0; x < IMG_W; x++) {                    // right: decoded Bank B (display never repairs)
      uint16_t i = y * IMG_W + x;
      uint16_t c;
      if (effSt[i] == EFF_BAD)                                          c = COL_RED;      // detected, not recoverable
      else if ((effSt[i] == EFF_HAM || effSt[i] == EFF_RS) && highlight) c = COL_YELLOW;   // optional highlight
      else                                                               c = grayTo565(effB[i]);
      for (int k = 0; k < imgScale; k++) lineBuf[x * imgScale + k] = c;
    }
    pushRow(rightX, y, IMG_W);
  }
}

// Draws titles and the 5-line stats panel.
void drawStats() {
  tft.setTextSize(1);
  tft.setTextWrap(false);
  tft.setTextColor(COL_WHITE, COL_BLACK);
  tft.setCursor(leftX, 2);   tft.print("RAW 4KB ");
  tft.setCursor(rightX, 2);  tft.print(rsOn ? "ECC 10KB" : "ECC 8KB ");

  char pa[8], pb[8];
  fmtPsnr(pa, psnrA);
  fmtPsnr(pb, psnrB);
  const char *mode = autoDemo ? "AUTO" : (storm ? "STORM" : "SIM");

  drawTextLine(leftX, statY,      COL_WHITE,  "Flips:%-6lu Fixed:%-5lu", (unsigned long)totalFlipped,
                                              (unsigned long)(totalCorrected + totalRecovered + totalRsFixed));
  drawTextLine(leftX, statY + 10, COL_RED,    "Unc:%-4lu SDC:%-4lu Fx:%-4lu", (unsigned long)uncorrectableNow, (unsigned long)sdcNow, (unsigned long)pendingFixable);
  drawTextLine(leftX, statY + 20, COL_GREEN,  "PSNR A:%-5s B:%-5s dB", pa, pb);
  drawTextLine(leftX, statY + 30, COL_YELLOW, "Scr:%-3s x%-4u %s:%-4d", scrubberOn ? "ON" : "OFF", (unsigned)scrubWords,
                                              storm ? "Flx" : "Nxt", storm ? cachedPotFlips / 10 : cachedPotFlips);
  drawTextLine(leftX, statY + 40, COL_CYAN,   "%-7s S%c F%c %-4s %s", FAULT_NAMES[faultType],
                                              safeMode ? '1' : '0', recoverOn ? '1' : '0', rsOn ? "H+RS" : "HAM", mode);
}

// Draws the borders around both images.
void drawBorders() {
  tft.drawRect(leftX - 1,  imgY - 1, IMG_W * imgScale + 2, IMG_H * imgScale + 2, COL_RED);
  tft.drawRect(rightX - 1, imgY - 1, IMG_W * imgScale + 2, IMG_H * imgScale + 2, COL_GREEN);
}

// ===================== REPORTS =====================
// Prints the report for the last injection, using the latest scan.
void printReport() {
  char pa[8], pb[8];
  fmtPsnr(pa, psnrA); fmtPsnr(pb, psnrB);
  logEvent("REPORT", "fault=%s hits=%lu ecc=%s | RAW: bad=%lu %s psnr=%s | ECC: fixable=%lu unc=%lu sdc=%lu %s psnr=%s",
           FAULT_NAMES[lastFault], (unsigned long)lastCount, rsOn ? "H+RS" : "HAM",
           (unsigned long)badPixA, severityOf(badPixA), pa,
           (unsigned long)pendingFixable, (unsigned long)uncorrectableNow, (unsigned long)sdcNow,
           severityOf(badPixB), pb);
}

// Prints the periodic status line (text or CSV).
void printTelemetry() {
  if (csvMode) {
    Serial.printf("CSV,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%.1f,%.1f,%d,%d,%d,%d\n",
                  (unsigned long)millis(), (unsigned long)totalFlipped, (unsigned long)totalCorrected,
                  (unsigned long)totalRsFixed, (unsigned long)totalRecovered,
                  (unsigned long)pendingFixable, (unsigned long)uncorrectableNow, (unsigned long)sdcNow,
                  (unsigned long)badPixA, (unsigned long)badPixB, psnrA, psnrB,
                  scrubberOn, safeMode, storm, rsOn);
    return;
  }
  char pa[8], pb[8];
  fmtPsnr(pa, psnrA); fmtPsnr(pb, psnrB);
  logEvent("TELEM", "flips=%lu fixed=%lu rs=%lu reloaded=%lu fixable=%lu unc=%lu sdc=%lu badA=%lu badB=%lu psnrA=%s psnrB=%s scrub=%s(x%u) ecc=%s recover=%s safe=%s storm=%s auto=%s",
           (unsigned long)totalFlipped, (unsigned long)totalCorrected, (unsigned long)totalRsFixed, (unsigned long)totalRecovered,
           (unsigned long)pendingFixable, (unsigned long)uncorrectableNow, (unsigned long)sdcNow,
           (unsigned long)badPixA, (unsigned long)badPixB,
           pa, pb, scrubberOn ? "ON" : "OFF", (unsigned)scrubWords, rsOn ? "H+RS" : "HAM",
           recoverOn ? "ON" : "OFF", safeMode ? "ON" : "OFF", storm ? "ON" : "OFF", autoDemo ? "ON" : "OFF");
}

// ===================== ACTIONS =====================
// Turns the scrubber on or off.
void setScrubber(bool on) {
  scrubberOn = on;
  statsDirty = true;
  healStartMs = (on && (pendingFixable > 0 || (recoverOn && uncorrectableNow > 0))) ? millis() : 0;
  logEvent("ACTION", "scrubber %s (fixable=%lu, uncorrectable=%lu, ecc=%s, recover=%s, speed=%u words/20ms)",
           on ? "ON" : "OFF", (unsigned long)pendingFixable, (unsigned long)uncorrectableNow,
           rsOn ? "H+RS" : "HAM", recoverOn ? "ON" : "OFF", (unsigned)scrubWords);
}

// Cycles the fault type.
void doNextFault() {
  faultType = (FaultType)((faultType + 1) % 3);
  statsDirty = true;
  logEvent("ACTION", "fault type = %s", FAULT_NAMES[faultType]);
}

// Toggles safe mode (1 flip per word) versus pure random flips.
void doSafeToggle() {
  safeMode = !safeMode;
  statsDirty = true;
  logEvent("ACTION", "safeMode = %s", safeMode ? "ON (1 flip per word, demo aid)" : "OFF (realistic)");
}

// Toggles flash-reload recovery (last resort).
void doRecoverToggle() {
  recoverOn = !recoverOn;
  statsDirty = true;
  logEvent("ACTION", "flash recovery = %s", recoverOn ? "ON (failed words/blocks reloaded from flash)"
                                                       : "OFF (unrecoverable words stay red)");
}

// Toggles the Reed-Solomon layer on top of Hamming.
void doRsToggle() {
  rsOn = !rsOn;
  scrubIndex = 0;
  passFixed = passRecovered = passRs = 0;
  memoryDirty = statsDirty = true;
  lastDrawMs = 0;
  logEvent("ACTION", "ECC = %s", rsOn ? "Hamming + Reed-Solomon RS(40,32), 2.5x overhead"
                                      : "Hamming only, 2x overhead");
}

// Toggles the continuous radiation storm.
void doStormToggle() {
  storm = !storm;
  stormAcc = 0; stormHits = 0; stormLogMs = millis();
  statsDirty = true;
  logEvent("STORM", "%s (flux = %d hits/s from pot)", storm ? "ON" : "OFF", cachedPotFlips / 10);
}

// Changes scrub speed (words per 20 ms step).
void changeScrubSpeed(bool faster) {
  if (faster && scrubWords < 1024) scrubWords *= 2;
  if (!faster && scrubWords > 8)   scrubWords /= 2;
  statsDirty = true;
  logEvent("ACTION", "scrub speed = %u words per 20 ms (full pass about %u ms)",
           (unsigned)scrubWords, (unsigned)((IMG_BYTES / scrubWords) * 20));
}

// ===================== AUTO-DEMO =====================
// Stops the scripted demo if it is running.
void stopAuto() {
  if (autoDemo) { autoDemo = false; statsDirty = true; logEvent("AUTO", "auto-demo stopped"); }
}

// Starts or stops the scripted demo.
void toggleAuto() {
  if (autoDemo) { stopAuto(); return; }
  autoDemo = true; autoStep = 0; autoNextMs = millis();
  statsDirty = true;
  logEvent("AUTO", "auto-demo started");
}

// Runs the next step of the 7-step scripted demo (no forced settings).
void autoDemoTick() {
  switch (autoStep) {
    case 0: resetSystem();
            logEvent("AUTO", "step 1/7: clean start, both images identical");
            autoNextMs = millis() + 2000; break;
    case 1: injectHits(60, FAULT_BITFLIP, false);
            logEvent("AUTO", "step 2/7: 60 hits, scrubber OFF");
            autoNextMs = millis() + 3500; break;
    case 2: setScrubber(true);
            logEvent("AUTO", "step 3/7: scrubber ON (Hamming fixes singles, RS rebuilds doubles)");
            autoNextMs = millis() + 3500; break;
    case 3: storm = true; stormAcc = 0; stormLogMs = millis();
            logEvent("AUTO", "step 4/7: radiation storm with scrubber ON");
            autoNextMs = millis() + 5000; break;
    case 4: resetSystem();
            logEvent("AUTO", "step 5/7: fresh memory, scrubber OFF");
            autoNextMs = millis() + 1500; break;
    case 5: injectHits(600, FAULT_BITFLIP, false);
            logEvent("AUTO", "step 6/7: 600 hits, errors pile up with no scrubber");
            autoNextMs = millis() + 4500; break;
    case 6: resetSystem();
            logEvent("AUTO", "step 7/7: restored, looping");
            autoNextMs = millis() + 2500; break;
  }
  autoStep = (autoStep + 1) % 7;
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== Radiation-Tolerant Memory Demo (HAMMING + REED-SOLOMON) - SIMULATION, not real radiation ===");
  randomSeed(esp_random());

  gfInit();
  rsInit();
  eccSelfTestOk = eccSelfTest();
  rsSelfTestOk  = rsSelfTest();
  logEvent("BOOT", "free heap=%u bytes, banks: A=%u B=%u P=%u golden=%u",
           (unsigned)ESP.getFreeHeap(), (unsigned)sizeof(memA), (unsigned)sizeof(memB),
           (unsigned)sizeof(memP), (unsigned)sizeof(golden));
  logEvent("BOOT", "model: MBU=%d%% safeMode=%s visibleBits=%s highlight=%s recover=%s ecc=%s",
           MBU_PERCENT, safeMode ? "ON" : "OFF", visibleBits ? "ON" : "OFF",
           highlight ? "ON" : "OFF", recoverOn ? "ON" : "OFF", rsOn ? "H+RS" : "HAM");

  pinMode(PIN_BTN_INJECT,   INPUT_PULLUP);
  pinMode(PIN_BTN_SCRUBBER, INPUT_PULLUP);
  pinMode(PIN_BTN_RESET,    INPUT_PULLUP);
  pinMode(PIN_LED_GREEN,  OUTPUT);
  pinMode(PIN_LED_YELLOW, OUTPUT);
  pinMode(PIN_LED_RED,    OUTPUT);
  ledSelfTest();
  logEvent("BOOT", "buttons idle: INJECT=%d SCRUB=%d RESET=%d (all should be 1)",
           digitalRead(PIN_BTN_INJECT), digitalRead(PIN_BTN_SCRUBBER), digitalRead(PIN_BTN_RESET));

  SPI.begin(PIN_TFT_SCK, -1, PIN_TFT_MOSI, PIN_TFT_CS);

#if USE_ILI9341
  tft.begin();
  tft.setRotation(3);                 // landscape 320x240
  imgScale = 2;
  scrW = tft.width(); scrH = tft.height();
  leftX = 16; rightX = 176; imgY = 20; statY = 160;
#else
  tft.initR(TFT_TAB);
  tft.setRotation(1);                 // landscape 160x128
  imgScale = 1;
  scrW = tft.width(); scrH = tft.height();
  int gap = max(2, (scrW - 2 * IMG_W) / 3);
  leftX = gap; rightX = leftX + IMG_W + gap; imgY = 12; statY = imgY + IMG_H + 4;
#endif
  logEvent("BOOT", "screen=%dx%d leftX=%d rightX=%d imgY=%d statY=%d", scrW, scrH, leftX, rightX, imgY, statY);

  tft.fillScreen(COL_BLUE);
  tft.setTextColor(COL_WHITE, COL_BLUE);
  tft.setTextSize(2); tft.setCursor(8, 8);  tft.print("ECC DEMO");
  tft.setTextSize(1); tft.setCursor(8, 30); tft.print("Bit-flips are a SIMULATION");
  tft.setCursor(8, 44); tft.printf("Hamming test: %s", eccSelfTestOk ? "PASS" : "FAIL");
  tft.setCursor(8, 56); tft.printf("RS test:      %s", rsSelfTestOk ? "PASS" : "FAIL");
  delay(1500);
  tft.fillScreen(COL_BLACK);
  drawBorders();

  updatePot();
  resetSystem();
  scanAll();
  updateLEDs();
  drawImages();
  drawStats();
  memoryDirty = statsDirty = false;
  lastDrawMs = millis();
  logEvent("SYSTEM", "ready. Keys: i s r f m u e h b a v + - c p ?   |   hold INJECT = auto-demo");
}

// ===================== LOOP =====================
void loop() {
  uint32_t held = 0;

  // ---- Buttons (act on release so a long hold can be told from a tap) ----
  if (pollButton(btnInject, held) == 2) {
    if (held >= LONG_PRESS_MS) toggleAuto();
    else { stopAuto(); injectFault(); }
  }
  if (pollButton(btnReset, held) == 2) {
    stopAuto();
    if (held >= LONG_PRESS_MS) doSafeToggle(); else resetSystem();
  }
  if (pollButton(btnScrub, held) == 2) {
    stopAuto();
    if (held >= LONG_PRESS_MS) doNextFault(); else setScrubber(!scrubberOn);
  }

  // ---- Serial keys ----
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'i')      { stopAuto(); injectFault(); }
    else if (c == 's') { stopAuto(); setScrubber(!scrubberOn); }
    else if (c == 'r') { stopAuto(); resetSystem(); }
    else if (c == 'f') doNextFault();
    else if (c == 'm') doSafeToggle();
    else if (c == 'u') doRecoverToggle();
    else if (c == 'e') doRsToggle();
    else if (c == 'b') doStormToggle();
    else if (c == 'a') toggleAuto();
    else if (c == 'v') { visibleBits = !visibleBits;
                         logEvent("ACTION", "RAW flips use %s", visibleBits ? "high bits only (easier to see)" : "all 8 bits (realistic)"); }
    else if (c == '+') changeScrubSpeed(true);
    else if (c == '-') changeScrubSpeed(false);
    else if (c == 'c') { csvMode = !csvMode; logEvent("ACTION", "csv mode = %s", csvMode ? "ON" : "OFF");
                         if (csvMode) Serial.println("CSV,ms,flips,fixed,rs,reloaded,fixable,unc,sdc,badA,badB,psnrA,psnrB,scrub,safe,storm,rs_on"); }
    else if (c == 'h') { highlight = !highlight; memoryDirty = true; logEvent("ACTION", "highlight = %s", highlight ? "ON" : "OFF"); }
    else if (c == 'p') printTelemetry();
    else if (c == '?') logEvent("HELP", "i=inject s=scrubber r=reset f=fault m=safe u=flash recover e=RS layer b=storm a=auto v=visible bits +/-=scrub speed c=csv h=highlight p=status");
  }

  // ---- Auto-demo script ----
  if (autoDemo && (long)(millis() - autoNextMs) >= 0) autoDemoTick();

  // ---- Radiation storm: continuous random hits, flux set by the pot ----
  if (storm && millis() - lastStormMs >= 100) {
    lastStormMs = millis();
    stormAcc += (cachedPotFlips / 10.0f) * 0.1f;          // hits per 100 ms
    int n = (int)stormAcc;
    if (n > 0) { stormAcc -= n; stormHits += injectHits(n, FAULT_BITFLIP, true); }
    if (millis() - stormLogMs >= 1000) {
      stormLogMs = millis();
      logEvent("STORM", "+%lu hits in last 1 s (total flips=%lu)", (unsigned long)stormHits, (unsigned long)totalFlipped);
      stormHits = 0;
    }
  }

  // ---- Scrubber: scrubWords words every 20 ms ----
  if (scrubberOn && (millis() - lastScrubMs >= 20)) {
    lastScrubMs = millis();
    runScrubberStep(scrubWords);
  }

  // ---- Pot every 100 ms ----
  if (millis() - lastPotMs >= 100) {
    lastPotMs = millis();
    int old = cachedPotFlips;
    updatePot();
    if (abs(cachedPotFlips - old) > 15) statsDirty = true;
  }

  // ---- LEDs every 100 ms so the yellow hold expires and green returns ----
  if (millis() - lastLedMs >= 100) {
    lastLedMs = millis();
    updateLEDs();
  }

  // ---- Redraw at most once per DRAW_INTERVAL_MS ----
  if ((memoryDirty || statsDirty) && (millis() - lastDrawMs >= DRAW_INTERVAL_MS)) {
    lastDrawMs = millis();
    if (memoryDirty) {
      scanAll();
      updateLEDs();
      drawImages();
      if (healStartMs && pendingFixable == 0 && (!recoverOn || uncorrectableNow == 0)) {
        logEvent("HEAL", "ECC image fully repaired in %lu ms", (unsigned long)(millis() - healStartMs));
        healStartMs = 0;
      }
      if (reportPending) { printReport(); reportPending = false; }
    }
    drawStats();
    memoryDirty = statsDirty = false;
  }

  // ---- Telemetry ----
  if (millis() - lastStatusMs >= TELEMETRY_MS) {
    lastStatusMs = millis();
    printTelemetry();
  }
}