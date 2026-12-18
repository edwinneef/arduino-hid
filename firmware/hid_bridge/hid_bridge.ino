// hid_bridge: serial line protocol -> USB HID keyboard & mouse (ATmega32u4: Pro Micro / Leonardo).
// Board in the Arduino IDE: "Arduino Leonardo".
//
// Protocol 3 (backwards-compatible with Protocol 2 framing), one command per line ('\n'), 115200 baud:
//   P                     -> replies "A3" (handshake; protocol version 3)
//   K:<mod>:<usage>:<ms>  -> presses HID key <usage> (decimal; letters 4..29, digits 30..39,
//                            enter/escape/tab/space and punctuation 40..56, F1..F12 58..69,
//                            or a modifier 224..231 pressed alone with mod=0), with left
//                            modifiers held first per bitmask <mod> in 0..7 (1=Ctrl, 2=Shift,
//                            4=Alt; combinations allowed), holding all <ms> (1..1000) on device
//   REL                   -> releases every key
//   MM:<dx>:<dy>          -> queues relative mouse move (dx/dy in -127..127); plays non-blocking
//                            with randomized inter-step spacing, replies "AD\n" when queue drains
//   MB:<btn>:<ms>         -> atomic mouse click (btn: 1=left, 2=right, 4=middle; ms clamped 1..1000),
//                            replies "AD\n"
//   MR                    -> releases all mouse buttons and cancels queued/playing path, replies "AD\n"
// Anything else is ignored. Keys and mouse state are released in setup(), on malformed/oversized
// lines, and once after any 1 s gap with no serial input. Keyboard and mouse state are otherwise
// independent (K/REL only affect keys; MR only affects mouse).

#include <Keyboard.h>
#include <Mouse.h>

#define MM_STEP_MIN_US 2200
#define MM_STEP_MAX_US 5200

const unsigned long GAP_MS = 1000;
const int MAX_HOLD_MS = 1000;
const uint8_t LINE_MAX = 24;
const long CTRL_MOD = 1;            // the HID modifier bit for left Ctrl
const long SHIFT_MOD = 2;           // the HID modifier bit for left Shift
const long ALT_MOD = 4;             // the HID modifier bit for left Alt
const long MOD_MASK = CTRL_MOD | SHIFT_MOD | ALT_MOD;
const uint8_t RAW_KEY_OFFSET = 136; // Keyboard.press() takes a raw HID usage as usage + 136
const uint8_t RX_BUDGET = 32;
const uint8_t MM_QUEUE_CAP = 48;

char line[LINE_MAX + 1];
uint8_t len = 0;
bool overflow = false;
unsigned long lastRx = 0;
bool gapReleased = true;
bool holding = false;
uint32_t heldAt = 0;
uint16_t holdMs = 0;

int16_t mmDx[MM_QUEUE_CAP];
int16_t mmDy[MM_QUEUE_CAP];
uint8_t mmHead = 0;
uint8_t mmTail = 0;
uint8_t mmCount = 0;
bool mmActive = false;
uint32_t mmLastStepUs = 0;
uint32_t mmStepDelayUs = 0;

void releaseAll() {
  Keyboard.releaseAll();
  holding = false;
}

void mouseReleaseAll() {
  Mouse.release(MOUSE_LEFT);
  Mouse.release(MOUSE_RIGHT);
  Mouse.release(MOUSE_MIDDLE);
  mmHead = 0;
  mmTail = 0;
  mmCount = 0;
  mmActive = false;
  mmStepDelayUs = 0;
}

void expireHold() {
  if (holding && uint32_t(millis() - heldAt) >= holdMs) releaseAll();
}

void tickMouse() {
  if (!mmActive) return;
  if (uint32_t(micros() - mmLastStepUs) < mmStepDelayUs) return;

  int8_t dx = (int8_t)mmDx[mmHead];
  int8_t dy = (int8_t)mmDy[mmHead];
  mmHead = (mmHead + 1) % MM_QUEUE_CAP;
  mmCount--;

  Mouse.move(dx, dy, 0);

  if (mmCount == 0) {
    mmActive = false;
    Serial.print("AD\n");
  } else {
    mmLastStepUs = micros();
    mmStepDelayUs = (uint32_t)random(MM_STEP_MIN_US, MM_STEP_MAX_US);
  }
}

void setup() {
  Keyboard.begin();
  Mouse.begin();
  releaseAll();
  mouseReleaseAll();
  Serial.begin(115200);
  Serial.setTimeout(5);
  randomSeed(micros());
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

// Parses a signed decimal integer in [-127, 127] from s[from..to).
bool parseInt8Range(const char *s, uint8_t from, uint8_t to, int16_t *out) {
  if (from >= to) return false;
  bool neg = false;
  if (s[from] == '-') {
    neg = true;
    from++;
  }
  if (from >= to || to - from > 3) return false;
  int16_t v = 0;
  for (uint8_t i = from; i < to; i++) {
    if (s[i] < '0' || s[i] > '9') return false;
    v = v * 10 + (s[i] - '0');
  }
  if (neg) v = -v;
  if (v < -127 || v > 127) return false;
  *out = v;
  return true;
}

// Letters a..z, digits 1..0, enter/escape/tab/space, punctuation, F1..F12, and the modifiers
// 224..231 (pressed on their own; e.g. 226 = left Alt).
bool allowedUsage(long usage) {
  return (usage >= 4 && usage <= 56) || (usage >= 58 && usage <= 69) ||
         (usage >= 224 && usage <= 231);
}

void handle(const char *s, uint8_t n) {
  if (n == 1 && s[0] == 'P') {
    Serial.println("A3");
    return;
  }
  if (n == 3 && strncmp(s, "REL", 3) == 0) {
    releaseAll();
    return;
  }
  if (n == 2 && s[0] == 'M' && s[1] == 'R') {
    mouseReleaseAll();
    Serial.print("AD\n");
    return;
  }
  if (n >= 6 && s[0] == 'M' && s[1] == 'M' && s[2] == ':') {
    uint8_t a = 3;
    while (a < n && s[a] != ':') a++;
    int16_t dx = 0;
    int16_t dy = 0;
    if (a >= n || !parseInt8Range(s, 3, a, &dx) || !parseInt8Range(s, a + 1, n, &dy)) {
      releaseAll();
      mouseReleaseAll();
      return;
    }
    if (mmCount < MM_QUEUE_CAP) {
      mmDx[mmTail] = dx;
      mmDy[mmTail] = dy;
      mmTail = (mmTail + 1) % MM_QUEUE_CAP;
      mmCount++;
      if (!mmActive) {
        mmActive = true;
        mmLastStepUs = micros();
        mmStepDelayUs = 0;
      }
    } else {
      Mouse.move((int8_t)dx, (int8_t)dy, 0);
    }
    return;
  }
  if (n >= 6 && s[0] == 'M' && s[1] == 'B' && s[2] == ':') {
    uint8_t a = 3;
    while (a < n && s[a] != ':') a++;
    long btn = a < n ? parseUint(s, 3, a) : -1;
    long ms = a < n ? parseUint(s, a + 1, n) : -1;
    uint8_t mouseBtn = 0;
    if (btn == 1) mouseBtn = MOUSE_LEFT;
    else if (btn == 2) mouseBtn = MOUSE_RIGHT;
    else if (btn == 4) mouseBtn = MOUSE_MIDDLE;
    if (a >= n || mouseBtn == 0 || ms < 0) {
      releaseAll();
      mouseReleaseAll();
      return;
    }
    if (ms < 1) ms = 1;
    else if (ms > MAX_HOLD_MS) ms = MAX_HOLD_MS;
    Mouse.press(mouseBtn);
    delay((unsigned long)ms);
    Mouse.release(mouseBtn);
    lastRx = millis();
    expireHold();
    Serial.print("AD\n");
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
    if (b >= n || mod < 0 || mod > MOD_MASK || !allowedUsage(usage) ||
        (mod != 0 && usage >= 224 && usage <= 231) || ms < 1 || ms > MAX_HOLD_MS) {
      releaseAll();
      mouseReleaseAll();
      return;
    }
    releaseAll();
    if (mod & CTRL_MOD) Keyboard.press(KEY_LEFT_CTRL);
    if (mod & SHIFT_MOD) Keyboard.press(KEY_LEFT_SHIFT);
    if (mod & ALT_MOD) Keyboard.press(KEY_LEFT_ALT);
    if (usage >= 224 && usage <= 231) {
      Keyboard.press(uint8_t(usage - 96)); // modifier: 226 -> 130 = left Alt
    } else {
      Keyboard.press(uint8_t(usage + RAW_KEY_OFFSET));
    }
    heldAt = millis();
    holdMs = ms;
    holding = true;
    return;
  }
  releaseAll();
  mouseReleaseAll();
}

void loop() {
  expireHold();
  tickMouse();
  if (!gapReleased && uint32_t(millis() - lastRx) >= GAP_MS) {
    releaseAll();
    mouseReleaseAll();
    len = 0;
    overflow = false;
    gapReleased = true;
  }
  uint8_t consumed = 0;
  while (Serial.available() > 0 && consumed++ < RX_BUDGET) {
    expireHold();
    tickMouse();
    char ch = (char)Serial.read();
    lastRx = millis();
    gapReleased = false;
    if (ch == '\r') continue;
    if (ch == '\n') {
      if (overflow) {
        releaseAll();
        mouseReleaseAll();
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
      mouseReleaseAll();
    }
  }

  expireHold();
  tickMouse();
}
