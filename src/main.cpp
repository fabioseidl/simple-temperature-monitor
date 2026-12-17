/*
 * ============================================================================
 *  Waveshare ESP32-C6-LCD-1.47  +  AHT20 & BMP280 Environmental Monitor
 * ============================================================================
 *  Standalone offline display (no Wi-Fi).
 *  Hardware configuration:
 *   - Shared I2C bus (SDA=GPIO18, SCL=GPIO19, 100 kHz, 3.3V):
 *       * AHT20  (0x38): primary ambient temperature (°C) & relative humidity (%)
 *       * BMP280 (0x77 or 0x76): barometric pressure (hPa), altitude (m), and
 *         fallback temperature if AHT20 is absent
 *   - Onboard 1.47" ST7789 172x320 IPS SPI LCD driven via Arduino_GFX + LVGL 9.
 *   - Shared SPI bus: TF-card CS (GPIO4) parked HIGH before LCD init.
 *   - Time-boxed USB-CDC wait so the board boots cleanly on wall power.
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <lvgl.h>
#include <Arduino_GFX_Library.h>
#include <Adafruit_AHTX0.h>
#include <Adafruit_BMP280.h>

// ----------------------------------------------------------------------------
//  Pin & Panel Configuration (Waveshare ESP32-C6-LCD-1.47)
// ----------------------------------------------------------------------------
#define I2C_SDA_PIN         18
#define I2C_SCL_PIN         19
#define SERIAL_BAUD         115200

#define LCD_MOSI_PIN        6
#define LCD_SCLK_PIN        7
#define LCD_CS_PIN          14
#define LCD_DC_PIN          15
#define LCD_RST_PIN         21
#define LCD_BL_PIN          22
#define LCD_BL_BRIGHTNESS   150     // PWM 0..255 (~60% backlight)
#define SD_CS_PIN           4       // Parked HIGH so TF slot never contends on SPI
#define RGB_LED_PIN         8

#define LCD_WIDTH           172
#define LCD_HEIGHT          320
#define LCD_COL_OFFSET      34      // (240 - 172) / 2
#define LCD_ROW_OFFSET      0

// ----------------------------------------------------------------------------
//  Measurement Constants
// ----------------------------------------------------------------------------
#define SAMPLE_INTERVAL_MS  2000    // Poll AHT20 + BMP280 every 2s
#define PULSE_FLASH_MS      160     // Status dot pulse duration per reading
#define SEA_LEVEL_HPA       1013.25f
#define TREND_POINTS        60      // 60 samples x 2s = 2-minute rolling trend

// ----------------------------------------------------------------------------
//  Hardware Objects
// ----------------------------------------------------------------------------
Adafruit_AHTX0  aht;
Adafruit_BMP280 bmp(&Wire);

Arduino_DataBus *gfxBus = new Arduino_ESP32SPI(
    LCD_DC_PIN, LCD_CS_PIN, LCD_SCLK_PIN, LCD_MOSI_PIN, GFX_NOT_DEFINED);
Arduino_GFX *gfx = new Arduino_ST7789(
    gfxBus, LCD_RST_PIN, 0 /*portrait*/, true /*IPS*/,
    LCD_WIDTH, LCD_HEIGHT, LCD_COL_OFFSET, LCD_ROW_OFFSET,
    LCD_COL_OFFSET, LCD_ROW_OFFSET);

// Partial LVGL render buffer (40 rows x 172 px x 2 B = 13.76 KB)
#define LVGL_BUF_ROWS       40
static uint8_t lvBuf[LCD_WIDTH * LVGL_BUF_ROWS * 2];

// ----------------------------------------------------------------------------
//  LVGL Widgets
// ----------------------------------------------------------------------------
static lv_obj_t          *dotLive     = nullptr;
static lv_obj_t          *lblStatus   = nullptr;
static lv_obj_t          *lblComfort  = nullptr;

static lv_obj_t          *lblTempUnit = nullptr;
static lv_obj_t          *lblTemp     = nullptr;
static lv_obj_t          *barTemp     = nullptr;

static lv_obj_t          *lblHum      = nullptr;
static lv_obj_t          *lblDew      = nullptr;
static lv_obj_t          *barHum      = nullptr;

static lv_obj_t          *lblPres     = nullptr;
static lv_obj_t          *lblAlt      = nullptr;

static lv_obj_t          *lblRange    = nullptr;
static lv_obj_t          *chartTemp   = nullptr;
static lv_chart_series_t *seriesTemp  = nullptr;

// ----------------------------------------------------------------------------
//  Sensor & UI State
// ----------------------------------------------------------------------------
static bool     g_hasAht         = false;
static bool     g_hasBmp         = false;

static float    g_tempC          = NAN;
static float    g_humPct         = NAN;
static float    g_presHpa        = NAN;
static float    g_altM           = NAN;

static int32_t  trendBuf[TREND_POINTS]; // Tenths of °C for LVGL integer chart
static int      trendCount       = 0;

static uint32_t lastSampleMs     = 0;
static uint32_t pulseUntilMs     = 0;
static bool     pulseLit         = false;

// ----------------------------------------------------------------------------
//  LVGL Flush Callback (no byte-swap: Arduino_GFX emits big-endian RGB565)
// ----------------------------------------------------------------------------
static void lvglFlush(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
  uint32_t w = area->x2 - area->x1 + 1;
  uint32_t h = area->y2 - area->y1 + 1;
  gfx->draw16bitRGBBitmap(area->x1, area->y1, (uint16_t *)px_map, w, h);
  lv_display_flush_ready(disp);
}

// ----------------------------------------------------------------------------
//  Environmental Helpers
// ----------------------------------------------------------------------------
static float dewPointC(float tempC, float rh)
{
  float clampedRh = constrain(rh, 1.0f, 100.0f);
  float gamma = logf(clampedRh / 100.0f) + (17.625f * tempC) / (243.04f + tempC);
  return (243.04f * gamma) / (17.625f - gamma);
}

static uint32_t tempAccentHex(float tempC)
{
  if (isnan(tempC))   return 0x8b949e;
  if (tempC < 18.0f)  return 0x4dabf7; // cool blue
  if (tempC < 22.0f)  return 0x38bdf8; // fresh cyan
  if (tempC <= 26.0f) return 0x3fb950; // comfortable green
  if (tempC <= 30.0f) return 0xf0ad4e; // warm amber
  return 0xff6b6b;                     // hot coral
}

static uint32_t humAccentHex(float rh)
{
  if (isnan(rh))   return 0x38bdf8;
  if (rh < 30.0f)  return 0xf0ad4e;    // dry amber
  if (rh <= 65.0f) return 0x38bdf8;    // ideal sky blue
  return 0x818cf8;                     // humid indigo
}

static void updateLed()
{
  if (!g_hasAht && !g_hasBmp) { rgbLedWrite(RGB_LED_PIN, 40, 0, 0); return; }
  if (isnan(g_tempC))         { rgbLedWrite(RGB_LED_PIN, 18, 10, 0); return; }

  if (g_tempC < 18.0f)        rgbLedWrite(RGB_LED_PIN, 0, 4, 16);  // cool blue
  else if (g_tempC <= 26.0f)  rgbLedWrite(RGB_LED_PIN, 0, 14, 2);  // comfort green
  else if (g_tempC <= 30.0f)  rgbLedWrite(RGB_LED_PIN, 16, 8, 0);  // warm amber
  else                        rgbLedWrite(RGB_LED_PIN, 20, 2, 0);  // hot red
}

// ----------------------------------------------------------------------------
//  UI Helpers
// ----------------------------------------------------------------------------
static lv_obj_t *createCard(lv_obj_t *parent, int32_t h, int32_t padV, int32_t padH)
{
  lv_obj_t *card = lv_obj_create(parent);
  lv_obj_set_size(card, LV_PCT(100), h);
  lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_style_bg_color(card, lv_color_hex(0x141a22), 0);
  lv_obj_set_style_bg_opa(card, LV_OPA_COVER, 0);
  lv_obj_set_style_border_color(card, lv_color_hex(0x232b36), 0);
  lv_obj_set_style_border_width(card, 1, 0);
  lv_obj_set_style_radius(card, 12, 0);
  lv_obj_set_style_pad_ver(card, padV, 0);
  lv_obj_set_style_pad_hor(card, padH, 0);
  return card;
}

static lv_obj_t *createRow(lv_obj_t *parent, lv_flex_align_t crossAlign)
{
  lv_obj_t *row = lv_obj_create(parent);
  lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
  lv_obj_remove_flag(row, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);
  lv_obj_set_style_border_width(row, 0, 0);
  lv_obj_set_style_pad_all(row, 0, 0);
  lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(row, LV_FLEX_ALIGN_SPACE_BETWEEN, crossAlign, crossAlign);
  return row;
}

static void setPulseDot(bool lit)
{
  if (pulseLit == lit) return;
  pulseLit = lit;
  uint32_t onColor = (g_hasAht && g_hasBmp) ? 0x3fb950 : 0xf0ad4e;
  lv_obj_set_style_bg_color(
      dotLive, lv_color_hex(lit ? onColor : 0x2b313a), 0);
}

static void pushTrendSample(float tempC)
{
  int32_t tenths = (int32_t)lroundf(tempC * 10.0f);

  if (trendCount == 0)
  {
    for (int i = 0; i < TREND_POINTS; i++) trendBuf[i] = tenths;
    lv_chart_set_all_value(chartTemp, seriesTemp, tenths);
    trendCount = 1;
  }
  else
  {
    if (trendCount < TREND_POINTS)
    {
      trendBuf[trendCount++] = tenths;
    }
    else
    {
      for (int i = 1; i < TREND_POINTS; i++) trendBuf[i - 1] = trendBuf[i];
      trendBuf[TREND_POINTS - 1] = tenths;
    }
    lv_chart_set_next_value(chartTemp, seriesTemp, tenths);
  }

  // Auto-scale Y axis around observed samples with at least +/-1.0°C span
  int32_t lo = trendBuf[0], hi = trendBuf[0];
  for (int i = 1; i < trendCount; i++)
  {
    if (trendBuf[i] < lo) lo = trendBuf[i];
    if (trendBuf[i] > hi) hi = trendBuf[i];
  }
  int32_t mid = (lo + hi) / 2;
  int32_t halfSpan = max((int32_t)10, (hi - lo) / 2 + 3);
  lv_chart_set_range(chartTemp, LV_CHART_AXIS_PRIMARY_Y,
                     mid - halfSpan, mid + halfSpan);

  char rangeText[20];
  snprintf(rangeText, sizeof(rangeText), "%.1f-%.1f\xC2\xB0", lo / 10.0f, hi / 10.0f);
  lv_label_set_text(lblRange, rangeText);
}

static void refreshUI()
{
  char buf[24];

  // Header status
  if (g_hasAht && g_hasBmp)
  {
    lv_label_set_text(lblStatus, "LIVE");
    lv_obj_set_style_text_color(lblStatus, lv_color_hex(0x3fb950), 0);
  }
  else if (g_hasAht)
  {
    lv_label_set_text(lblStatus, "AHT ONLY");
    lv_obj_set_style_text_color(lblStatus, lv_color_hex(0xf0ad4e), 0);
  }
  else if (g_hasBmp)
  {
    lv_label_set_text(lblStatus, "BMP ONLY");
    lv_obj_set_style_text_color(lblStatus, lv_color_hex(0xf0ad4e), 0);
  }

  // Comfort badge
  if (!isnan(g_tempC))
  {
    const char *badge = "COMFORT";
    uint32_t color    = 0x3fb950;
    if (g_tempC < 18.0f)                       { badge = "COOL";  color = 0x4dabf7; }
    else if (g_tempC > 27.0f)                  { badge = "WARM";  color = 0xff6b6b; }
    else if (!isnan(g_humPct) && g_humPct < 30.0f) { badge = "DRY";   color = 0xf0ad4e; }
    else if (!isnan(g_humPct) && g_humPct > 65.0f) { badge = "HUMID"; color = 0x818cf8; }

    lv_label_set_text(lblComfort, badge);
    lv_obj_set_style_text_color(lblComfort, lv_color_hex(color), 0);
  }
  else
  {
    lv_label_set_text(lblComfort, "--");
    lv_obj_set_style_text_color(lblComfort, lv_color_hex(0x8b949e), 0);
  }

  // Temperature card
  uint32_t tColor = tempAccentHex(g_tempC);
  lv_obj_set_style_text_color(lblTemp, lv_color_hex(tColor), 0);
  lv_obj_set_style_text_color(lblTempUnit, lv_color_hex(tColor), 0);
  lv_obj_set_style_bg_color(barTemp, lv_color_hex(tColor), LV_PART_INDICATOR);
  lv_chart_set_series_color(chartTemp, seriesTemp, lv_color_hex(tColor));

  if (!isnan(g_tempC))
  {
    snprintf(buf, sizeof(buf), "%.1f", g_tempC);
    lv_label_set_text(lblTemp, buf);
    // Map 0..45 °C across the thermal bar
    int pct = (int)constrain((g_tempC / 45.0f) * 100.0f, 0.0f, 100.0f);
    lv_bar_set_value(barTemp, pct, LV_ANIM_OFF);
  }
  else
  {
    lv_label_set_text(lblTemp, "--.-");
    lv_bar_set_value(barTemp, 0, LV_ANIM_OFF);
  }

  // Humidity card
  uint32_t hColor = humAccentHex(g_humPct);
  lv_obj_set_style_bg_color(barHum, lv_color_hex(hColor), LV_PART_INDICATOR);

  if (!isnan(g_humPct))
  {
    snprintf(buf, sizeof(buf), "%.1f", g_humPct);
    lv_label_set_text(lblHum, buf);
    lv_bar_set_value(barHum, (int)constrain(g_humPct, 0.0f, 100.0f), LV_ANIM_OFF);

    if (!isnan(g_tempC))
    {
      snprintf(buf, sizeof(buf), "DP %.1f\xC2\xB0", dewPointC(g_tempC, g_humPct));
      lv_label_set_text(lblDew, buf);
    }
    else
    {
      lv_label_set_text(lblDew, "");
    }
  }
  else
  {
    lv_label_set_text(lblHum, "--.-");
    lv_label_set_text(lblDew, "");
    lv_bar_set_value(barHum, 0, LV_ANIM_OFF);
  }

  // Pressure card
  if (!isnan(g_presHpa))
  {
    snprintf(buf, sizeof(buf), "%.1f", g_presHpa);
    lv_label_set_text(lblPres, buf);
    snprintf(buf, sizeof(buf), "%.0fm", g_altM);
    lv_label_set_text(lblAlt, buf);
  }
  else
  {
    lv_label_set_text(lblPres, "----.-");
    lv_label_set_text(lblAlt, "--m");
  }

  updateLed();
}

static void setupDisplay()
{
  pinMode(SD_CS_PIN, OUTPUT);
  digitalWrite(SD_CS_PIN, HIGH);

  if (!gfx->begin())
    Serial.println(F("WARNING: ST7789 LCD init failed."));
  gfx->fillScreen(0x0000);

  pinMode(LCD_BL_PIN, OUTPUT);
  analogWrite(LCD_BL_PIN, LCD_BL_BRIGHTNESS);

  lv_init();
  lv_tick_set_cb((lv_tick_get_cb_t)millis);

  lv_display_t *disp = lv_display_create(LCD_WIDTH, LCD_HEIGHT);
  lv_display_set_flush_cb(disp, lvglFlush);
  lv_display_set_buffers(disp, lvBuf, nullptr, sizeof(lvBuf),
                         LV_DISPLAY_RENDER_MODE_PARTIAL);

  lv_obj_t *scr = lv_screen_active();
  lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_style_bg_color(scr, lv_color_hex(0x0b0f14), 0);
  lv_obj_set_style_pad_all(scr, 6, 0);
  lv_obj_set_style_pad_row(scr, 6, 0);
  lv_obj_set_flex_flow(scr, LV_FLEX_FLOW_COLUMN);

  // --- Header row (20 px): pulse dot + status | comfort badge ---
  lv_obj_t *hdr = lv_obj_create(scr);
  lv_obj_set_size(hdr, LV_PCT(100), 20);
  lv_obj_remove_flag(hdr, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_style_bg_opa(hdr, LV_OPA_TRANSP, 0);
  lv_obj_set_style_border_width(hdr, 0, 0);
  lv_obj_set_style_pad_hor(hdr, 4, 0);
  lv_obj_set_style_pad_ver(hdr, 0, 0);
  lv_obj_set_flex_flow(hdr, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(hdr, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER,
                        LV_FLEX_ALIGN_CENTER);

  lv_obj_t *hdrLeft = lv_obj_create(hdr);
  lv_obj_set_size(hdrLeft, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
  lv_obj_remove_flag(hdrLeft, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_style_bg_opa(hdrLeft, LV_OPA_TRANSP, 0);
  lv_obj_set_style_border_width(hdrLeft, 0, 0);
  lv_obj_set_style_pad_all(hdrLeft, 0, 0);
  lv_obj_set_style_pad_column(hdrLeft, 6, 0);
  lv_obj_set_flex_flow(hdrLeft, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(hdrLeft, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER,
                        LV_FLEX_ALIGN_CENTER);

  dotLive = lv_obj_create(hdrLeft);
  lv_obj_set_size(dotLive, 8, 8);
  lv_obj_set_style_radius(dotLive, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_style_border_width(dotLive, 0, 0);
  lv_obj_set_style_bg_color(dotLive, lv_color_hex(0x2b313a), 0);

  lblStatus = lv_label_create(hdrLeft);
  lv_obj_set_style_text_font(lblStatus, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(lblStatus, lv_color_hex(0x8b949e), 0);
  lv_label_set_text(lblStatus, "STARTING...");

  lblComfort = lv_label_create(hdr);
  lv_obj_set_style_text_font(lblComfort, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(lblComfort, lv_color_hex(0x8b949e), 0);
  lv_label_set_text(lblComfort, "--");

  // --- Temperature Hero Card (92 px) ---
  lv_obj_t *cardTemp = createCard(scr, 92, 6, 10);
  lv_obj_set_flex_flow(cardTemp, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_flex_align(cardTemp, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_START,
                        LV_FLEX_ALIGN_START);

  lv_obj_t *tempTop = createRow(cardTemp, LV_FLEX_ALIGN_CENTER);
  lv_obj_t *capTemp = lv_label_create(tempTop);
  lv_obj_set_style_text_font(capTemp, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(capTemp, lv_color_hex(0x8b949e), 0);
  lv_label_set_text(capTemp, "TEMPERATURE");

  lblTempUnit = lv_label_create(tempTop);
  lv_obj_set_style_text_font(lblTempUnit, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(lblTempUnit, lv_color_hex(0x3fb950), 0);
  lv_label_set_text(lblTempUnit, "\xC2\xB0" "C");

  lblTemp = lv_label_create(cardTemp);
  lv_obj_set_style_text_font(lblTemp, &lv_font_montserrat_42, 0);
  lv_obj_set_style_text_color(lblTemp, lv_color_hex(0x3fb950), 0);
  lv_label_set_text(lblTemp, "--.-");

  barTemp = lv_bar_create(cardTemp);
  lv_obj_set_size(barTemp, LV_PCT(100), 5);
  lv_bar_set_range(barTemp, 0, 100);
  lv_bar_set_value(barTemp, 0, LV_ANIM_OFF);
  lv_obj_set_style_bg_color(barTemp, lv_color_hex(0x232b36), LV_PART_MAIN);
  lv_obj_set_style_bg_color(barTemp, lv_color_hex(0x3fb950), LV_PART_INDICATOR);
  lv_obj_set_style_radius(barTemp, 3, LV_PART_MAIN);
  lv_obj_set_style_radius(barTemp, 3, LV_PART_INDICATOR);

  // --- Humidity Card (66 px) ---
  lv_obj_t *cardHum = createCard(scr, 66, 6, 10);
  lv_obj_set_flex_flow(cardHum, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_flex_align(cardHum, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_START,
                        LV_FLEX_ALIGN_START);

  lv_obj_t *humTop = createRow(cardHum, LV_FLEX_ALIGN_CENTER);
  lv_obj_t *capHum = lv_label_create(humTop);
  lv_obj_set_style_text_font(capHum, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(capHum, lv_color_hex(0x8b949e), 0);
  lv_label_set_text(capHum, "HUMIDITY");

  lv_obj_t *unitHum = lv_label_create(humTop);
  lv_obj_set_style_text_font(unitHum, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(unitHum, lv_color_hex(0x38bdf8), 0);
  lv_label_set_text(unitHum, "% RH");

  lv_obj_t *humMid = createRow(cardHum, LV_FLEX_ALIGN_END);
  lblHum = lv_label_create(humMid);
  lv_obj_set_style_text_font(lblHum, &lv_font_montserrat_24, 0);
  lv_obj_set_style_text_color(lblHum, lv_color_hex(0x38bdf8), 0);
  lv_label_set_text(lblHum, "--.-");

  lblDew = lv_label_create(humMid);
  lv_obj_set_style_text_font(lblDew, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(lblDew, lv_color_hex(0x8b949e), 0);
  lv_label_set_text(lblDew, "");

  barHum = lv_bar_create(cardHum);
  lv_obj_set_size(barHum, LV_PCT(100), 5);
  lv_bar_set_range(barHum, 0, 100);
  lv_bar_set_value(barHum, 0, LV_ANIM_OFF);
  lv_obj_set_style_bg_color(barHum, lv_color_hex(0x232b36), LV_PART_MAIN);
  lv_obj_set_style_bg_color(barHum, lv_color_hex(0x38bdf8), LV_PART_INDICATOR);
  lv_obj_set_style_radius(barHum, 3, LV_PART_MAIN);
  lv_obj_set_style_radius(barHum, 3, LV_PART_INDICATOR);

  // --- Pressure Card (56 px) ---
  lv_obj_t *cardPres = createCard(scr, 56, 6, 10);
  lv_obj_set_flex_flow(cardPres, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_flex_align(cardPres, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_START,
                        LV_FLEX_ALIGN_START);

  lv_obj_t *presTop = createRow(cardPres, LV_FLEX_ALIGN_CENTER);
  lv_obj_t *capPres = lv_label_create(presTop);
  lv_obj_set_style_text_font(capPres, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(capPres, lv_color_hex(0x8b949e), 0);
  lv_label_set_text(capPres, "PRESSURE");

  lv_obj_t *unitPres = lv_label_create(presTop);
  lv_obj_set_style_text_font(unitPres, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(unitPres, lv_color_hex(0xa78bfa), 0);
  lv_label_set_text(unitPres, "hPa");

  lv_obj_t *presMid = createRow(cardPres, LV_FLEX_ALIGN_END);
  lblPres = lv_label_create(presMid);
  lv_obj_set_style_text_font(lblPres, &lv_font_montserrat_24, 0);
  lv_obj_set_style_text_color(lblPres, lv_color_hex(0xa78bfa), 0);
  lv_label_set_text(lblPres, "----.-");

  lblAlt = lv_label_create(presMid);
  lv_obj_set_style_text_font(lblAlt, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(lblAlt, lv_color_hex(0x8b949e), 0);
  lv_label_set_text(lblAlt, "--m");

  // --- Temperature Trend Card (50 px) ---
  lv_obj_t *cardTrend = createCard(scr, 50, 4, 8);
  lv_obj_set_flex_flow(cardTrend, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_flex_align(cardTrend, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_START,
                        LV_FLEX_ALIGN_START);
  lv_obj_set_style_pad_row(cardTrend, 2, 0);

  lv_obj_t *trendTop = createRow(cardTrend, LV_FLEX_ALIGN_CENTER);
  lv_obj_t *capTrend = lv_label_create(trendTop);
  lv_obj_set_style_text_font(capTrend, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(capTrend, lv_color_hex(0x8b949e), 0);
  lv_label_set_text(capTrend, "TREND");

  lblRange = lv_label_create(trendTop);
  lv_obj_set_style_text_font(lblRange, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(lblRange, lv_color_hex(0x8b949e), 0);
  lv_label_set_text(lblRange, "--");

  chartTemp = lv_chart_create(cardTrend);
  lv_obj_set_size(chartTemp, LV_PCT(100), 24);
  lv_chart_set_type(chartTemp, LV_CHART_TYPE_LINE);
  lv_chart_set_point_count(chartTemp, TREND_POINTS);
  lv_chart_set_update_mode(chartTemp, LV_CHART_UPDATE_MODE_SHIFT);
  lv_chart_set_range(chartTemp, LV_CHART_AXIS_PRIMARY_Y, 150, 350);
  lv_chart_set_div_line_count(chartTemp, 2, 0);
  lv_obj_set_style_bg_opa(chartTemp, LV_OPA_TRANSP, 0);
  lv_obj_set_style_border_width(chartTemp, 0, 0);
  lv_obj_set_style_pad_all(chartTemp, 0, 0);
  lv_obj_set_style_line_color(chartTemp, lv_color_hex(0x1e2631), LV_PART_MAIN);
  lv_obj_set_style_line_width(chartTemp, 2, LV_PART_ITEMS);
  lv_obj_set_style_size(chartTemp, 0, 0, LV_PART_INDICATOR);

  seriesTemp = lv_chart_add_series(chartTemp, lv_color_hex(0x3fb950),
                                   LV_CHART_AXIS_PRIMARY_Y);
  lv_chart_set_all_value(chartTemp, seriesTemp, 220);

  lv_timer_handler();
}

// ----------------------------------------------------------------------------
//  Sensor Sampling
// ----------------------------------------------------------------------------
static void sampleSensors()
{
  float temp = NAN;
  float hum  = NAN;
  float pres = NAN;
  float alt  = NAN;

  if (g_hasAht)
  {
    sensors_event_t humEvent, tempEvent;
    if (aht.getEvent(&humEvent, &tempEvent))
    {
      if (tempEvent.temperature >= -40.0f && tempEvent.temperature <= 85.0f)
        temp = tempEvent.temperature;
      if (humEvent.relative_humidity >= 0.0f && humEvent.relative_humidity <= 100.0f)
        hum = humEvent.relative_humidity;
    }
  }

  if (g_hasBmp)
  {
    float p = bmp.readPressure() / 100.0f;
    if (p >= 300.0f && p <= 1100.0f)
    {
      pres = p;
      alt  = bmp.readAltitude(SEA_LEVEL_HPA);
    }
    // Fall back to BMP280 temperature if AHT20 is missing or failed a read
    if (isnan(temp))
    {
      float bt = bmp.readTemperature();
      if (bt >= -40.0f && bt <= 85.0f) temp = bt;
    }
  }

  g_tempC   = temp;
  g_humPct  = hum;
  g_presHpa = pres;
  g_altM    = alt;

  if (!isnan(g_tempC))
    pushTrendSample(g_tempC);

  refreshUI();

  setPulseDot(true);
  pulseUntilMs = millis() + PULSE_FLASH_MS;

  Serial.print(F("T: "));
  if (!isnan(g_tempC))   { Serial.print(g_tempC, 1); Serial.print(F(" C")); }
  else                   { Serial.print(F("--")); }
  Serial.print(F("  |  RH: "));
  if (!isnan(g_humPct))  { Serial.print(g_humPct, 1); Serial.print(F(" %")); }
  else                   { Serial.print(F("--")); }
  Serial.print(F("  |  P: "));
  if (!isnan(g_presHpa)) { Serial.print(g_presHpa, 1); Serial.print(F(" hPa (")); Serial.print(g_altM, 0); Serial.print(F(" m)")); }
  else                   { Serial.print(F("--")); }
  Serial.println();
}

static bool initSensors()
{
  g_hasAht = aht.begin(&Wire);
  g_hasBmp = bmp.begin(0x77) || bmp.begin(0x76);

  if (g_hasBmp)
  {
    bmp.setSampling(
        Adafruit_BMP280::MODE_NORMAL,
        Adafruit_BMP280::SAMPLING_X2,
        Adafruit_BMP280::SAMPLING_X16,
        Adafruit_BMP280::FILTER_X16,
        Adafruit_BMP280::STANDBY_MS_500);
  }

  Serial.print(F("AHT20:  ")); Serial.println(g_hasAht ? F("OK (0x38)") : F("NOT FOUND"));
  Serial.print(F("BMP280: ")); Serial.println(g_hasBmp ? F("OK")        : F("NOT FOUND"));
  return g_hasAht || g_hasBmp;
}

// ----------------------------------------------------------------------------
//  setup()
// ----------------------------------------------------------------------------
void setup()
{
  Serial.begin(SERIAL_BAUD);
  // Time-box USB-CDC wait so the device boots on wall power with no host open.
  const uint32_t serialStart = millis();
  while (!Serial && (millis() - serialStart) < 2000) { delay(10); }
  delay(100);
  Serial.println(F("\nESP32-C6-LCD-1.47 + AHT20/BMP280 Monitor starting..."));

  setupDisplay();

  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
  pinMode(I2C_SCL_PIN, INPUT_PULLUP);
  delay(5);
  Serial.printf("I2C idle levels -> SDA(GPIO%d)=%d, SCL(GPIO%d)=%d\n",
                I2C_SDA_PIN, digitalRead(I2C_SDA_PIN),
                I2C_SCL_PIN, digitalRead(I2C_SCL_PIN));

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(100000);

  if (!initSensors())
  {
    Serial.println(F("Scanning I2C (SDA=18, SCL=19)..."));
    int found = 0;
    for (uint8_t addr = 0x08; addr <= 0x77; addr++)
    {
      Wire.beginTransmission(addr);
      if (Wire.endTransmission() == 0)
      {
        Serial.printf("  Found I2C device at 0x%02X\n", addr);
        found++;
      }
    }
    if (found == 0) Serial.println(F("  No I2C devices responded."));

    Serial.println(F("ERROR: No sensors found on SDA=18/SCL=19. Check 3.3V/GND/SDA/SCL; retrying every 2s..."));
    lv_label_set_text(lblStatus, "NO SENSOR");
    lv_obj_set_style_text_color(lblStatus, lv_color_hex(0xff5c5c), 0);
    updateLed();
    lastSampleMs = millis();
    return;
  }

  sampleSensors();
  lastSampleMs = millis();
}

// ----------------------------------------------------------------------------
//  loop()
// ----------------------------------------------------------------------------
void loop()
{
  lv_timer_handler();

  uint32_t now = millis();
  if (pulseLit && (int32_t)(now - pulseUntilMs) >= 0)
    setPulseDot(false);

  if ((uint32_t)(now - lastSampleMs) >= SAMPLE_INTERVAL_MS)
  {
    lastSampleMs = now;
    if (!g_hasAht && !g_hasBmp)
    {
      if (initSensors()) sampleSensors();
    }
    else
    {
      sampleSensors();
    }
  }

  delay(5);
}
