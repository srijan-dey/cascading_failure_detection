#include <Arduino.h>
#include <stdarg.h>
#include <SPI.h>
#include <Adafruit_GFX.h>

/*
 * Radiation-Tolerant Memory: A Live Bit-Flip Demo
 * Architecture: ESP32 Internal SRAM Partitioned into:
 *   - Bank A (RAW): 4096 bytes (Unprotected)
 *   - Bank B (ECC): 8192 bytes (Hamming SECDED Codewords, 2x Overhead)
 *
 * NOTE: Radiation bit-flips are a SOFTWARE SIMULATION, not real radiation.
 */

// ===================== DISPLAY DRIVER SELECTION =====================
// Set to 0 if you are using the 1.8" ST7735 screen
// Set to 1 if you are using the 2.4"/2.8" ILI9341 screen
#define USE_ILI9341      0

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
  #define TFT_TAB        INITR_BLACKTAB   // Try INITR_GREENTAB or INITR_REDTAB if colors invert
  #define PIN_TFT_CS     15
  #define PIN_TFT_DC     2
  #define PIN_TFT_RST    4
  #define PIN_TFT_MOSI   23
  #define PIN_TFT_SCK    18
  Adafruit_ST7735 tft = Adafruit_ST7735(PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
#endif

// ===================== PIN CONFIGURATION =====================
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
#define IMG_BYTES        (IMG_W * IMG_H) // 4096 bytes
#define MIN_FLIPS        5
#define MAX_FLIPS        2000

#define DEC_OK            0
#define DEC_CORRECTED     1
#define DEC_UNCORRECTABLE 2

enum FaultType { FAULT_BITFLIP = 0, FAULT_REGISTER = 1, FAULT_RETADDR = 2 };
const char *FAULT_NAMES[3] = { "bitflip", "register", "retaddr" };

// ===================== MEMORY PARTITIONS =====================
uint8_t  golden[IMG_BYTES];   // Clean reference used to verify visual corruption
uint8_t  memA[IMG_BYTES];     // Bank A: Unprotected Raw Bytes (4 KB)
uint16_t memB[IMG_BYTES];     // Bank B: Hamming SECDED Encoded Words (8 KB)

// System Counters
uint32_t  totalFlipped   = 0;
uint32_t  totalCorrected = 0;
bool      scrubberOn     = false;
uint16_t  scrubIndex     = 0;
FaultType faultType      = FAULT_BITFLIP;
uint32_t  lastCount      = 0;
FaultType lastFault      = FAULT_BITFLIP;

// Metrics from scan
uint32_t badPixA = 0, badPixB = 0;
uint32_t pendingFixable = 0, uncorrectableNow = 0;

// Efficiency & State Flags
bool memoryDirty   = true;   // Set true only when memory content changes
bool statsDirty    = true;   // Set true when counters or status change
unsigned long lastScrubMs  = 0;
unsigned long lastStatusMs = 0;
unsigned long lastPotMs    = 0;
unsigned long lastFixMs    = 0;
char lastLed = ' ';
int cachedPotFlips = 50;

// Pixel drawing buffer
uint16_t lineBuf[IMG_W * 2]; // Line buffer supports 1x or 2x scaling

// Display Layout (calculated in setup)
int scrW = 160, scrH = 128;
int leftX = 10, rightX = 84, imgY = 14, statY = 82;
int imgScale = 1;

// ===================== BUTTON STRUCTURE =====================
struct Button {
  uint8_t     pin;
  const char *name;
  bool        state;
  bool        lastRead;
  uint32_t    lastChange;
  uint32_t    downAt;
};
Button btnInject = { PIN_BTN_INJECT,   "INJECT",   HIGH, HIGH, 0, 0 };
Button btnScrub  = { PIN_BTN_SCRUBBER, "SCRUBBER", HIGH, HIGH, 0, 0 };
Button btnReset  = { PIN_BTN_RESET,    "RESET",    HIGH, HIGH, 0, 0 };

// Polls and debounces one button. Returns 1 on press, 2 on release, else 0.
uint8_t pollButton(Button &b, uint32_t &heldMs) {
  bool r = digitalRead(b.pin);
  if (r != b.lastRead) {
    b.lastRead = r;
    b.lastChange = millis();
  }
  if ((millis() - b.lastChange) > 35 && r != b.state) {
    b.state = r;
    if (r == LOW) {
      b.downAt = millis();
      Serial.printf("[BUTTON] %s PRESSED\n", b.name);
      return 1; // Pressed
    }
    heldMs = millis() - b.downAt;
    Serial.printf("[BUTTON] %s RELEASED (%lu ms)\n", b.name, (unsigned long)heldMs);
    return 2;   // Released
  }
  return 0;
}

// ===================== TEST IMAGE GENERATOR =====================
// Generates a 64x64 grayscale Planet Earth pattern without using flash storage.
uint8_t getSourcePixel(uint16_t idx) {
  int x = idx % IMG_W, y = idx / IMG_W;
  int dx = x - 32, dy = y - 32;
  int r2 = dx * dx + dy * dy;
  if (r2 > 28 * 28) return ((x * 37 + y * 17) % 97 == 0) ? 240 : 12; // Stars / Space
  bool land = ((dx + dy / 2) * (dx - dy) % 73) > 15 && (x > 14 && x < 50);
  int shade = 220 - (r2 / 5);
  return land ? constrain(shade, 80, 255) : constrain(shade / 2, 40, 140);
}

// ===================== OPTIMIZED HAMMING(13,8) SECDED =====================
// Uses hardware-accelerated parity bitmasks for maximum execution speed.

// Encodes one 8-bit byte into a 13-bit SECDED codeword.
inline uint16_t hammingEncode(uint8_t d) {
  uint8_t d0 = (d >> 0) & 1, d1 = (d >> 1) & 1, d2 = (d >> 2) & 1, d3 = (d >> 3) & 1;
  uint8_t d4 = (d >> 4) & 1, d5 = (d >> 5) & 1, d6 = (d >> 6) & 1, d7 = (d >> 7) & 1;

  uint8_t p1 = d0 ^ d1 ^ d3 ^ d4 ^ d6;
  uint8_t p2 = d0 ^ d2 ^ d3 ^ d5 ^ d6;
  uint8_t p4 = d1 ^ d2 ^ d3 ^ d7;
  uint8_t p8 = d4 ^ d5 ^ d6 ^ d7;

  uint16_t cw = (p1 << 0) | (p2 << 1) | (d0 << 2) | (p4 << 3) |
                (d1 << 4) | (d2 << 5) | (d3 << 6) | (p8 << 7) |
                (d4 << 8) | (d5 << 9) | (d6 << 10) | (d7 << 11);

  // Overall parity P0 placed at bit 12
  cw |= ((uint16_t)__builtin_parity(cw) << 12);
  return cw;
}

// Decodes codeword: corrects 1-bit errors, flags 2-bit uncorrectable errors.
inline uint8_t hammingDecode(uint16_t *cwPtr, uint8_t *outByte) {
  uint16_t cw = (*cwPtr) & 0x1FFF;

  // Ultra-fast syndrome computation using bitmasks and GCC hardware parity
  uint8_t s1 = __builtin_parity(cw & 0x0555); // positions 1, 3, 5, 7, 9, 11
  uint8_t s2 = __builtin_parity(cw & 0x0666); // positions 2, 3, 6, 7, 10, 11
  uint8_t s4 = __builtin_parity(cw & 0x0878); // positions 4, 5, 6, 7, 12
  uint8_t s8 = __builtin_parity(cw & 0x0F80); // positions 8, 9, 10, 11, 12

  uint8_t syndrome = s1 | (s2 << 1) | (s4 << 2) | (s8 << 3);
  uint8_t overall  = __builtin_parity(cw);
  uint8_t status;

  if (syndrome == 0 && overall == 0) {
    status = DEC_OK;
  } else if (syndrome == 0 && overall == 1) {
    // Only overall parity bit (bit 12) flipped
    cw ^= (1 << 12);
    status = DEC_CORRECTED;
  } else if (syndrome != 0 && overall == 1) {
    // Single-bit error in data or Hamming parity
    if (syndrome <= 12) {
      cw ^= (1 << (syndrome - 1));
      status = DEC_CORRECTED;
    } else {
      status = DEC_UNCORRECTABLE;
    }
  } else {
    // Syndrome != 0 and overall == 0 indicates an uncorrectable Double-Bit Error
    status = DEC_UNCORRECTABLE;
  }

  *cwPtr = cw;
  *outByte = (((cw>>2)&1)<<0) | (((cw>>4)&1)<<1) | (((cw>>5)&1)<<2) | (((cw>>6)&1)<<3) |
             (((cw>>8)&1)<<4) | (((cw>>9)&1)<<5) | (((cw>>10)&1)<<6) | (((cw>>11)&1)<<7);
  return status;
}

// Converts 8-bit grayscale to 16-bit RGB565 color.
inline uint16_t grayTo565(uint8_t g) {
  return ((g & 0xF8) << 8) | ((g & 0xFC) << 3) | (g >> 3);
}

// ===================== EFFICIENT POTENTIOMETER READING =====================
// Reads analog pot non-blockingly and clamps to flip count range.
void updatePot() {
  int raw = analogRead(PIN_POT);
  int flips = map(raw, 0, 4095, MIN_FLIPS, MAX_FLIPS);
  cachedPotFlips = constrain(flips, MIN_FLIPS, MAX_FLIPS);
}

// ===================== ERROR SCANNER =====================
// Scans banks only when memory changes. Never blocks the display loop.
void scanAll() {
  badPixA = badPixB = pendingFixable = uncorrectableNow = 0;
  for (uint16_t i = 0; i < IMG_BYTES; i++) {
    if (memA[i] != golden[i]) badPixA++;

    uint16_t cw = memB[i];
    uint8_t px;
    uint8_t st = hammingDecode(&cw, &px);

    if (st == DEC_CORRECTED) pendingFixable++;
    if (st == DEC_UNCORRECTABLE) {
      uncorrectableNow++;
      badPixB++;
    } else if (px != golden[i]) {
      badPixB++;
    }
  }
}

// ===================== LED CONTROLLER =====================
// Sets LEDs based on system health status.
void updateLEDs() {
  bool red    = (uncorrectableNow > 0);
  bool yellow = (pendingFixable > 0) || (lastFixMs && (millis() - lastFixMs < 1200));
  bool green  = (!red && !yellow);

  digitalWrite(PIN_LED_RED,    red    ? HIGH : LOW);
  digitalWrite(PIN_LED_YELLOW, yellow ? HIGH : LOW);
  digitalWrite(PIN_LED_GREEN,  green  ? HIGH : LOW);

  char now = red ? 'R' : (yellow ? 'Y' : 'G');
  if (now != lastLed) {
    Serial.printf("[LED] State -> %c (Fixable: %lu, Uncorrectable: %lu)\n",
                  now, (unsigned long)pendingFixable, (unsigned long)uncorrectableNow);
    lastLed = now;
  }
}

// Self-test LEDs at startup to verify breadboard wiring.
void ledSelfTest() {
  const uint8_t pins[3] = { PIN_LED_GREEN, PIN_LED_YELLOW, PIN_LED_RED };
  for (int i = 0; i < 3; i++) {
    digitalWrite(pins[i], HIGH);
    delay(200);
    digitalWrite(pins[i], LOW);
  }
}

// ===================== MEMORY INITIALIZATION =====================
// Writes the clean image into both banks and clears all counters.
void resetSystem() {
  for (uint16_t i = 0; i < IMG_BYTES; i++) {
    uint8_t px = getSourcePixel(i);
    golden[i] = px;
    memA[i]   = px;
    memB[i]   = hammingEncode(px);
  }
  totalFlipped   = 0;
  totalCorrected = 0;
  scrubberOn     = false;
  scrubIndex     = 0;
  lastFixMs      = 0;
  lastCount      = 0;
  memoryDirty    = true;
  statsDirty     = true;
  Serial.println("[SYSTEM] Reset: Memory restored to clean golden state.");
}

// ===================== SIMULATED FAULT INJECTION =====================
// Flips bits at identical locations in Bank A and Bank B.
void corruptBoth(uint16_t idx, uint8_t newA, uint16_t newB) {
  newB &= 0x1FFF;
  totalFlipped += __builtin_popcount((uint16_t)(memB[idx] ^ newB));
  memA[idx] = newA;
  memB[idx] = newB;
}

// Injects simulated radiation faults into both memory banks.
void injectFault() {
  updatePot();
  int n = cachedPotFlips;
  lastCount = n;
  lastFault = faultType;
  Serial.printf("[INJECT] Simulating cosmic rays: %d flips (Type: %s)\n", n, FAULT_NAMES[faultType]);

  if (faultType == FAULT_BITFLIP) {
    for (int i = 0; i < n; i++) {
      uint16_t idx = random(0, IMG_BYTES);
      // Flip a high bit in Bank A for high visual contrast; flip any of 13 bits in Bank B
      corruptBoth(idx, memA[idx] ^ (1 << random(4, 8)), memB[idx] ^ (1 << random(0, 13)));
    }
  } else if (faultType == FAULT_REGISTER) {
    for (int i = 0; i < n; i++) {
      uint16_t idx = random(0, IMG_BYTES);
      corruptBoth(idx, 0xEF, 0xBEEF);
    }
  } else {
    uint16_t start = random(0, IMG_BYTES - n + 1);
    for (int i = 0; i < n; i++) corruptBoth(start + i, 0x41, 0x4141);
  }

  memoryDirty = true;
  statsDirty  = true;
}

// ===================== MEMORY SCRUBBER =====================
// Reads, repairs, and writes back clean codewords in Bank B.
void runScrubberStep(uint16_t wordsPerStep) {
  bool repairedAny = false;
  for (uint16_t i = 0; i < wordsPerStep; i++) {
    uint16_t cw = memB[scrubIndex];
    uint8_t px;
    if (hammingDecode(&cw, &px) == DEC_CORRECTED) {
      memB[scrubIndex] = cw; // Write back healed codeword
      totalCorrected++;
      lastFixMs = millis();
      repairedAny = true;
    }
    scrubIndex++;
    if (scrubIndex >= IMG_BYTES) {
      scrubIndex = 0;
    }
  }
  if (repairedAny) {
    memoryDirty = true;
    statsDirty  = true;
  }
}

// ===================== FLICKER-FREE DISPLAY ENGINE =====================

// Prints formatted text line overwriting background to prevent flicker.
void drawTextLine(int x, int y, uint16_t color, const char *fmt, ...) {
  char buf[36];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  tft.setTextSize(1);
  tft.setTextWrap(false);
  // Setting text color with background color wipes previous text cleanly without calling fillRect
  tft.setTextColor(color, 0x0000 /* BLACK */);
  tft.setCursor(x, y);
  tft.print(buf);
}

// Renders Bank A (raw) and Bank B (decoded) side-by-side.
void drawImages() {
  for (int y = 0; y < IMG_H; y++) {
    // Render Bank A (Unprotected)
    for (int x = 0; x < IMG_W; x++) {
      lineBuf[x] = grayTo565(memA[y * IMG_W + x]);
    }
    tft.drawRGBBitmap(leftX, imgY + (y * imgScale), lineBuf, IMG_W, 1);
    if (imgScale == 2) {
      tft.drawRGBBitmap(leftX, imgY + (y * imgScale) + 1, lineBuf, IMG_W, 1);
    }

    // Render Bank B (Protected & Decoded)
    for (int x = 0; x < IMG_W; x++) {
      uint16_t cw = memB[y * IMG_W + x];
      uint8_t px;
      uint8_t st = hammingDecode(&cw, &px);
      lineBuf[x] = (st == DEC_UNCORRECTABLE) ? 0xF800 /* RED */ : grayTo565(px);
    }
    tft.drawRGBBitmap(rightX, imgY + (y * imgScale), lineBuf, IMG_W, 1);
    if (imgScale == 2) {
      tft.drawRGBBitmap(rightX, imgY + (y * imgScale) + 1, lineBuf, IMG_W, 1);
    }
  }
}

// Updates titles and statistics panel.
void drawStats() {
  tft.setTextSize(1);
  tft.setTextColor(0xFFFF /* WHITE */, 0x0000 /* BLACK */);
  tft.setCursor(leftX, 2);   tft.print("RAW 4KB (UNPROT)");
  tft.setCursor(rightX, 2);  tft.print("ECC 8KB (SECDED)");

  drawTextLine(leftX, statY,      0xFFFF, "Flips:%-5lu Fix:%-5lu ", (unsigned long)totalFlipped, (unsigned long)totalCorrected);
  drawTextLine(leftX, statY + 10, 0xF800, "Uncorr:%-4lu Fixable:%-4lu", (unsigned long)uncorrectableNow, (unsigned long)pendingFixable);
  drawTextLine(leftX, statY + 20, 0xFFE0, "Scrubber:%-3s Next:%-4d", scrubberOn ? "ON" : "OFF", cachedPotFlips);
  drawTextLine(leftX, statY + 30, 0x07FF, "Sim Mode: %-8s  ", FAULT_NAMES[faultType]);
}

// Full display refresh.
void refreshDisplay() {
  drawImages();
  drawStats();
}

// ===================== SYSTEM SETUP =====================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== Radiation-Tolerant Memory Demo (Internal SRAM) ===");

  pinMode(PIN_BTN_INJECT,   INPUT_PULLUP);
  pinMode(PIN_BTN_SCRUBBER, INPUT_PULLUP);
  pinMode(PIN_BTN_RESET,    INPUT_PULLUP);

  pinMode(PIN_LED_GREEN,  OUTPUT);
  pinMode(PIN_LED_YELLOW, OUTPUT);
  pinMode(PIN_LED_RED,    OUTPUT);

  ledSelfTest();

  // Initialize SPI bus with custom pins before display init
  SPI.begin(PIN_TFT_SCK, -1, PIN_TFT_MOSI, PIN_TFT_CS);

  // Initialize display
#if USE_ILI9341
  tft.begin();
  tft.setRotation(3); // Landscape 320x240
  scrW = 320; scrH = 240;
  imgScale = 2; // 128x128 pixel display for 64x64 source
  leftX  = 16;
  rightX = 176;
  imgY   = 16;
  statY  = 160;
#else
  tft.initR(TFT_TAB);
  tft.setRotation(1); // Landscape 160x128
  scrW = tft.width();
  scrH = tft.height();
  imgScale = 1;
  int gap = (scrW - 2 * IMG_W) / 3;
  leftX  = max(2, gap);
  rightX = leftX + IMG_W + max(4, gap);
  imgY   = 12;
  statY  = imgY + IMG_H + 4;
#endif

  // Boot diagnostic banner
  tft.fillScreen(0x001F /* BLUE */);
  tft.setTextColor(0xFFFF /* WHITE */, 0x001F /* BLUE */);
  tft.setTextSize(2);
  tft.setCursor(8, 8);
  tft.print("ECC DEMO");
  tft.setTextSize(1);
  tft.setCursor(8, 30);
  tft.print("Booting system...");
  tft.setCursor(8, 45);
  tft.print("Simulation Mode");
  delay(1200);

  tft.fillScreen(0x0000 /* BLACK */);

  // Borders around image boxes
  tft.drawRect(leftX - 1,  imgY - 1, (IMG_W * imgScale) + 2, (IMG_H * imgScale) + 2, 0xF800 /* RED */);
  tft.drawRect(rightX - 1, imgY - 1, (IMG_W * imgScale) + 2, (IMG_H * imgScale) + 2, 0x07E0 /* GREEN */);

  updatePot();
  resetSystem();

  scanAll();
  updateLEDs();
  refreshDisplay();

  Serial.println("[SYSTEM] Ready! Press INJECT (GPIO32), SCRUBBER (GPIO33), or RESET (GPIO14).");
}

// ===================== MAIN LOOP =====================
void loop() {
  uint32_t held = 0;

  // Poll Inputs
  if (pollButton(btnInject, held) == 1) {
    injectFault();
  }
  if (pollButton(btnReset, held) == 1) {
    resetSystem();
  }
  if (pollButton(btnScrub, held) == 2) {
    if (held >= 700) {
      faultType = (FaultType)((faultType + 1) % 3);
      statsDirty = true;
      Serial.printf("[ACTION] Fault type changed to: %s\n", FAULT_NAMES[faultType]);
    } else {
      scrubberOn = !scrubberOn;
      statsDirty = true;
      Serial.printf("[ACTION] Scrubber toggled: %s\n", scrubberOn ? "ON" : "OFF");
    }
  }

  // Serial Monitor shortcuts
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'i') injectFault();
    else if (c == 's') { scrubberOn = !scrubberOn; statsDirty = true; }
    else if (c == 'r') resetSystem();
    else if (c == 'f') { faultType = (FaultType)((faultType + 1) % 3); statsDirty = true; }
  }

  // Background Scrubber (runs in small non-blocking 64-word slices every 25ms)
  if (scrubberOn && (millis() - lastScrubMs >= 25)) {
    lastScrubMs = millis();
    runScrubberStep(64);
  }

  // Read Potentiometer every 100ms
  if (millis() - lastPotMs >= 100) {
    lastPotMs = millis();
    int oldVal = cachedPotFlips;
    updatePot();
    if (abs(cachedPotFlips - oldVal) > 15) {
      statsDirty = true;
    }
  }

  // If memory changed, rescan and update LEDs
  if (memoryDirty) {
    scanAll();
    updateLEDs();
    drawImages();
    drawStats();
    memoryDirty = false;
    statsDirty  = false;
  } else if (statsDirty) {
    updateLEDs();
    drawStats();
    statsDirty = false;
  }

  // Serial status telemetry every 1.5 seconds
  if (millis() - lastStatusMs >= 1500) {
    lastStatusMs = millis();
    Serial.printf("[TELEMETRY] Flips: %lu | Fixed: %lu | Uncorrectable: %lu | Scrub: %s | Next: %d\n",
                  (unsigned long)totalFlipped, (unsigned long)totalCorrected,
                  (unsigned long)uncorrectableNow, scrubberOn ? "ON" : "OFF", cachedPotFlips);
  }
}
