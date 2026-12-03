#include <Arduino.h>
#include <iic_manager.h>
#include <led_manager.h>

void setup() {
	Serial.begin(115200);
	led_init();

	// First flash only: write the unique UDID, then comment it out again
	// iic_writeUDID(0x00000002);

	iic_init();
}

void loop() {
	iic_update();
	led_update();
}