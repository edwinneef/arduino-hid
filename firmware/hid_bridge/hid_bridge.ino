// hid_bridge: serial line protocol -> USB HID keyboard (ATmega32u4: Pro Micro / Leonardo).
// Board in the Arduino IDE: "Arduino Leonardo".
//
// Protocol 2, one command per line ('\n'), 115200 baud:
//   P                     -> replies "A2" (handshake; protocol version 2)
//   K:<mod>:<usage>:<ms>  -> presses HID key <usage> (decimal; letters 4..29, digits 30..39,
//                            F1..F12 58..69), with left Shift first when <mod> is 2 (0 = none),
//                            holding both <ms> (1..1000) on the device
//   REL                   -> releases every key
// Anything else is ignored. Keys are released in setup(), on REL, before every chord,
// on a malformed or oversized line, and once after any 1 s gap with no serial input.

#include <Keyboard.h>

const unsigned long GAP_MS = 1000;
const int MAX_HOLD_MS = 1000;
const uint8_t LINE_MAX = 24;
const long SHIFT_MOD = 2;           // the HID modifier bit for left Shift
const uint8_t RAW_KEY_OFFSET = 136; // Keyboard.press() takes a raw HID usage as usage + 136
const uint8_t RX_BUDGET = 32;

char line[LINE_MAX + 1];
uint8_t len = 0;
bool overflow = false;
unsigned long lastRx = 0;
bool gapReleased = true;
bool holding = false;
uint32_t heldAt = 0;
uint16_t holdMs = 0;

void releaseAll() {
  Keyboard.releaseAll();
  holding = false;
}

void expireHold() {
  if (holding && uint32_t(millis() - heldAt) >= holdMs) releaseAll();
}

void setup() {
  Keyboard.begin();
  releaseAll();
  Serial.begin(115200);
  Serial.setTimeout(5);
  lastRx = millis();
}

// Parses a non-negative decimal integer from s[from..to); returns -1 if empty or not digits.
long parseUint(const char *s, uint8_t from, uint8_t to) {
  if (from >= to || to - from > 5) return -1;
  long v = 0;
  for (uint8_t i = from; i < to; i++) {
    if (s[i] < '0' || s[i] > '9') return -1;
    v = v * 10 + (s[i] - '0');
  }
  return v;
}

// Letters a..z, digits 1..0 and F1..F12 only: no Enter, Escape, modifiers or system keys.
bool allowedUsage(long usage) {
  return (usage >= 4 && usage <= 39) || (usage >= 58 && usage <= 69);
}

void handle(const char *s, uint8_t n) {
  if (n == 1 && s[0] == 'P') {
    Serial.println("A2");
    return;
  }
  if (n == 3 && strncmp(s, "REL", 3) == 0) {
    releaseAll();
    return;
  }
  if (n >= 7 && s[0] == 'K' && s[1] == ':') {
    uint8_t a = 2;
    while (a < n && s[a] != ':') a++;
    uint8_t b = a + 1;
    while (b < n && s[b] != ':') b++;
    long mod = parseUint(s, 2, a);
    long usage = a < n ? parseUint(s, a + 1, b) : -1;
    long ms = b < n ? parseUint(s, b + 1, n) : -1;
    if (b >= n || (mod != 0 && mod != SHIFT_MOD) || !allowedUsage(usage) || ms < 1 || ms > MAX_HOLD_MS) {
      releaseAll();
      return;
    }
    releaseAll();
    if (mod == SHIFT_MOD) Keyboard.press(KEY_LEFT_SHIFT);
    Keyboard.press(uint8_t(usage + RAW_KEY_OFFSET));
    heldAt = millis();
    holdMs = ms;
    holding = true;
    return;
  }
  releaseAll();
}

void loop() {
  expireHold();
  if (!gapReleased && uint32_t(millis() - lastRx) >= GAP_MS) {
    releaseAll();
    len = 0;
    overflow = false;
    gapReleased = true;
  }
  uint8_t consumed = 0;
  while (Serial.available() > 0 && consumed++ < RX_BUDGET) {
    expireHold();
    char ch = (char)Serial.read();
    lastRx = millis();
    gapReleased = false;
    if (ch == '\r') continue;
    if (ch == '\n') {
      if (overflow) {
        releaseAll();
      } else if (len > 0) {
        line[len] = '\0';
        handle(line, len);
      }
      len = 0;
      overflow = false;
      continue;
    }
    if (len < LINE_MAX) {
      line[len++] = ch;
    } else {
      overflow = true;
      releaseAll();
    }
  }

  expireHold();
}
