#include <led_manager.h>

static uint8_t baseColor = COLOR_RED;
static uint8_t blinkToggles = 0;
static bool blinkOn = false;
static uint32_t lastToggleMs = 0;

static void writeColor(uint8_t color) {
    uint8_t on = LED_ON_LEVEL;
    uint8_t off = !LED_ON_LEVEL;
    digitalWrite(LED_PIN_R, color == COLOR_RED ? on : off);
    digitalWrite(LED_PIN_G, color == COLOR_GREEN ? on : off);
    digitalWrite(LED_PIN_B, color == COLOR_BLUE ? on : off);
}

static void setBase(uint8_t color) {
    baseColor = color;
    if (blinkToggles == 0)
        writeColor(baseColor);
}

void led_init() {
    pinMode(LED_PIN_R, OUTPUT);
    pinMode(LED_PIN_G, OUTPUT);
    pinMode(LED_PIN_B, OUTPUT);
    baseColor = COLOR_RED;
    blinkToggles = 0;
    writeColor(baseColor);
}

void led_setRed() { setBase(COLOR_RED); }
void led_setGreen() { setBase(COLOR_GREEN); }
void led_setBlue() { setBase(COLOR_BLUE); }

void led_blinkRedOnAssignment() {
    blinkToggles = BLINK_TOGGLES;
    blinkOn = true;
    lastToggleMs = millis();
    writeColor(COLOR_RED);
}

void led_update() {
    if (blinkToggles == 0)
        return;
    if (millis() - lastToggleMs < BLINK_STEP_MS)
        return;

    lastToggleMs = millis();
    blinkOn = !blinkOn;
    blinkToggles--;

    if (blinkToggles == 0)
        writeColor(baseColor);
    else
        writeColor(blinkOn ? COLOR_RED : COLOR_OFF);
}