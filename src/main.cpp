// Curls on the LOLIN S3 Mini Pro: renders with the software engine in lib/puppet and pushes frames over SPI DMA.
#include <Arduino.h>
#include <string.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "board_config.h"
#include "screen_choice.h"
#include "puppet.h"
#include "orientation.h"

static spi_device_handle_t lcd;
static uint16_t* fb;               // render target, native-endian RGB565
static uint8_t* dmaBuf[2];         // byte-swapped copies that the DMA engine reads
static spi_transaction_t dataTr[2][2];
static int curBuf = 0;
static bool inflight = false;

static void IRAM_ATTR preCb(spi_transaction_t* t) { gpio_set_level((gpio_num_t)LCD_DC, (int)(intptr_t)t->user); }

static void lcdCmd(uint8_t c, const uint8_t* d = nullptr, size_t n = 0) {
  spi_transaction_t t = {}; t.length = 8; t.tx_buffer = &c; t.user = (void*)0; spi_device_polling_transmit(lcd, &t);
  if (n) { spi_transaction_t u = {}; u.length = n * 8; u.tx_buffer = d; u.user = (void*)1; spi_device_polling_transmit(lcd, &u); }
}

static void lcdInit() {
  pinMode(LCD_DC, OUTPUT); pinMode(LCD_RST, OUTPUT); pinMode(LCD_BL, OUTPUT); digitalWrite(LCD_BL, LOW);
  spi_bus_config_t bus = {}; bus.mosi_io_num = LCD_MOSI; bus.miso_io_num = -1; bus.sclk_io_num = LCD_SCLK; bus.quadwp_io_num = -1; bus.quadhd_io_num = -1;
  bus.max_transfer_sz = 128 * 128;   // bytes per queued half-frame (16384)
  ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));
  spi_device_interface_config_t dev = {}; dev.clock_speed_hz = LCD_SPI_HZ; dev.mode = 0; dev.spics_io_num = LCD_CS; dev.queue_size = 4; dev.pre_cb = preCb;
  ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &dev, &lcd));
}

static void lcdStartPlain() {
  digitalWrite(LCD_RST, HIGH); delay(10); digitalWrite(LCD_RST, LOW); delay(20); digitalWrite(LCD_RST, HIGH); delay(120);
  lcdCmd(0x01); delay(120);                                  // software reset
  lcdCmd(0x11); delay(120);                                  // sleep out
  uint8_t colmod = 0x55; lcdCmd(0x3A, &colmod, 1);           // 16-bit colour
  uint8_t madctl = LCD_MADCTL; lcdCmd(0x36, &madctl, 1);
  lcdCmd(LCD_INVERT ? 0x21 : 0x20);                          // inversion on/off
  lcdCmd(0x13);                                              // normal display mode
  lcdCmd(0x29); delay(20);                                   // display on
}

// Byte-swap the frame (the panel wants big-endian pixels), wait for the previous DMA, then queue this one.
// turn is in quarter turns clockwise.
static void present(int turn) {
  uint16_t* out = (uint16_t*)dmaBuf[curBuf];
  for (int y=0; y<128; ++y) for(int x=0; x<128; ++x) {
    int dx=x, dy=y;
    switch(turn & 3) {
      case 1: dx=127-y; dy=x; break;
      case 2: dx=127-x; dy=127-y; break;
      case 3: dx=y; dy=127-x; break;
    }
    out[dy*128+dx]=__builtin_bswap16(fb[y*128+x]);
  }
  if (inflight) { spi_transaction_t* r; for (int i = 0; i < 2; i++) spi_device_get_trans_result(lcd, &r, portMAX_DELAY); inflight = false; }
  uint8_t ca[4] = {0, (uint8_t)screen::winX, 0, (uint8_t)(screen::winX + 127)}, ra[4] = {0, (uint8_t)screen::winY, 0, (uint8_t)(screen::winY + 127)};
  lcdCmd(0x2A, ca, 4); lcdCmd(0x2B, ra, 4); lcdCmd(0x2C);
  for (int h = 0; h < 2; h++) {
    spi_transaction_t& t = dataTr[curBuf][h]; memset(&t, 0, sizeof(t));
    t.length = 128 * 64 * 2 * 8; t.tx_buffer = (uint8_t*)out + h * 128 * 64 * 2; t.user = (void*)1;
    spi_device_queue_trans(lcd, &t, portMAX_DELAY);
  }
  inflight = true; curBuf ^= 1;
}

// Send the frame as it is and wait until the panel has all of it.
static void presentNow() {
  present(0);
  spi_transaction_t* r; for (int i = 0; i < 2; i++) spi_device_get_trans_result(lcd, &r, portMAX_DELAY);
  inflight = false;
}

// Find out which screen this is and start it: see screen_choice.h.
static void screenBegin() {
  bool known = screen::readId() == screen::KNOWN_ID;
  lcdInit();
  screen::begin(known, fb, lcdStartPlain, [](uint8_t c, const uint8_t* d, size_t n) { lcdCmd(c, d, n); }, presentNow);
}

// Alignment / colour test: red, green, blue, grey ramp, white border, a marker in the top-left corner.
static void testPattern() {
  for (int y = 0; y < 128; y++) for (int x = 0; x < 128; x++) {
    uint16_t c;
    if (y < 28) c = 0xF800; else if (y < 56) c = 0x07E0; else if (y < 84) c = 0x001F; else { int g = x * 31 / 127; c = (g << 11) | ((g * 2) << 5) | g; }
    if (x == 0 || y == 0 || x == 127 || y == 127) c = 0xFFFF;
    if (x < 14 && y < 14) c = 0xFFFF;
    if (x == y && x < 60) c = 0x0000;
    fb[y * 128 + x] = c;
  }
}

// ---------------------------------------------------------------- buttons
struct Btn { uint8_t pin; bool down; uint32_t t0; bool longFired; };
static Btn btns[3] = {{BTN_LEFT, false, 0, false}, {BTN_MIDDLE, false, 0, false}, {BTN_RIGHT, false, 0, false}};
static uint32_t autoResumeAt = 0;
static int nextAction = 0, nextExpr = 0;
static void userTouched() { pup::setAuto(false); autoResumeAt = millis() + AUTOPILOT_RESUME; }
static void onPress(int b, bool longPress) {
  if (b == 0) { if (longPress) { pup::setAuto(!pup::autopilot()); autoResumeAt = 0; } else { userTouched(); pup::play(nextAction); nextAction = (nextAction + 1) % pup::A_COUNT; } }
  if (b == 1) { userTouched(); if (longPress) pup::micro(-1); else { pup::setExpr(nextExpr); nextExpr = (nextExpr + 1) % pup::E_COUNT; } }
  if (b == 2) { userTouched(); if (longPress) pup::poke(); else pup::setCloseup(!pup::closeup()); }
}
static void pollButtons() {
  for (int i = 0; i < 3; i++) {
    Btn& b = btns[i]; bool d = digitalRead(b.pin) == LOW; uint32_t now = millis();
    if (d && !b.down) { b.down = true; b.t0 = now; b.longFired = false; }
    else if (d && b.down && !b.longFired && now - b.t0 > 700) { b.longFired = true; onPress(i, true); }
    else if (!d && b.down) { b.down = false; if (!b.longFired && now - b.t0 > 30) onPress(i, false); }
  }
  if (autoResumeAt && millis() > autoResumeAt) { pup::setAuto(true); autoResumeAt = 0; }
}

// ---------------------------------------------------------------- serial control (handy for testing / future hooks)
static void pollSerial() {
  while (Serial.available()) {
    int c = Serial.read();
    switch (c) {
      case 'v': orientation::rx=-orientation::rx; orientation::ry=-orientation::ry; orientation::save(); Serial.println("Sideways rotation direction reversed and saved"); break;
      case 'u': orientation::calibrate(false); break;
      case 'r': orientation::calibrate(true); break;
      case 'i': orientation::status(); Serial.printf("Camera shot %d, mood %s\n",pup::currentCameraShot(),pup::moodName()); break;
      case 'k': pup::setCameraAuto(true); break;
      case '1': case '2': case '3': case '4': case '5': case '6': case '7': case '8': pup::setCameraShot(c-'1'); break;
      case 'a': userTouched(); pup::play(nextAction); nextAction = (nextAction + 1) % pup::A_COUNT; break;
      case 'e': userTouched(); pup::setExpr(nextExpr); nextExpr = (nextExpr + 1) % pup::E_COUNT; break;
      case 'c': pup::setCloseup(!pup::closeup()); break;
      case 'm': pup::micro(-1); break;
      case 'p': pup::poke(); break;
      case 'h': pup::shakeHair(1.5f); Serial.println("Hair shake test"); break;
      case 't': { static bool tk = false; tk = !tk; pup::setTalking(tk); } break;
      case 'z': pup::setAuto(!pup::autopilot()); break;
    }
  }
}

// ---------------------------------------------------------------- LED mirrors the mood
static int lastLedExpr = -1;
static void updateLed() {
  int e = pup::currentExpr(); if (e == lastLedExpr) return; lastLedExpr = e;
  uint8_t r, g, b; pup::exprColor(e, r, g, b); rgbLedWrite(LED_DATA, (uint8_t)(r * LED_LEVEL), (uint8_t)(g * LED_LEVEL), (uint8_t)(b * LED_LEVEL));
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_POWER, OUTPUT); digitalWrite(LED_POWER, HIGH);
  for (int i = 0; i < 3; i++) pinMode(btns[i].pin, INPUT_PULLUP);
  fb = (uint16_t*)heap_caps_malloc(128 * 128 * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  dmaBuf[0] = (uint8_t*)heap_caps_malloc(128 * 128 * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  dmaBuf[1] = (uint8_t*)heap_caps_malloc(128 * 128 * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  if (!fb || !dmaBuf[0] || !dmaBuf[1]) { Serial.println("out of RAM for frame buffers"); while (true) delay(1000); }
  screenBegin();
  if (digitalRead(BTN_MIDDLE) == LOW) {                          // hold the middle button while plugging in to see a test pattern
    testPattern(); present(0); while (digitalRead(BTN_MIDDLE) == LOW) delay(10);
  }
  pup::init((uint32_t)esp_random());
  orientation::begin();
  Serial.printf("puppet ready. free internal heap: %u bytes\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
}

void loop() {
  static uint32_t last = micros(), fpsT = millis(); static int frames = 0; static uint32_t busy = 0;
  uint32_t t0 = micros(); float dt = (t0 - last) * 1e-6f; last = t0;
  orientation::poll(); pollButtons(); pollSerial();
  pup::update(dt); pup::render(fb); present(orientation::rotation + 2);   // the sensor sits upside down to the screen
  updateLed();
  uint32_t spent = micros() - t0; busy += spent; frames++;
  if (spent < FRAME_MS * 1000UL) delay((FRAME_MS * 1000UL - spent) / 1000);
  if (millis() - fpsT >= 5000) {
    Serial.printf("%.1f fps, avg frame work %.1f ms (cap %d ms)\n", frames * 1000.f / (millis() - fpsT), busy / 1000.f / frames, FRAME_MS);
    frames = 0; busy = 0; fpsT = millis();
  }
}
