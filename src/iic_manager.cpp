#include <iic_manager.h>

// Frames received from the ESP32, filled in the receive callback
static volatile uint8_t frameQueue[QUEUE_LEN][FRAME_MAX];
static volatile uint8_t frameLen[QUEUE_LEN];
static volatile uint8_t qHead = 0;
static volatile uint8_t qTail = 0;

static bool wasResolved = false;

// Upstream callbacks (ISR context)

static void onUpReceive(int numBytes) {
    (void)numBytes;

    uint8_t next = (qHead + 1) % QUEUE_LEN;
    if (next == qTail)
        return;

    uint8_t tmp[FRAME_MAX];
    size_t n = ARCBus::copyLastRx(tmp, FRAME_MAX);
    if (n == 0)
        return;

    uint8_t cmd = tmp[0];
    if (cmd != CMD_SCAN_MODULES && cmd != CMD_SYNC_PSA && cmd != CMD_LED_GREEN &&
        cmd != CMD_LED_RED && cmd != CMD_LED_BLUE)
        return;

    for (uint8_t i = 0; i < n; i++)
        frameQueue[qHead][i] = tmp[i];
    frameLen[qHead] = (uint8_t)n;
    qHead = next;
}

static void onUpRequest() { upBus.getPort()->write(replyBuf, REPLY_LEN); }

// Scan reply

static void buildReply(uint8_t *out) {
	memset(out, 0xFF, REPLY_LEN);
	uint8_t count = 0;
	uint8_t pos = 1;

	for (uint8_t i = 0; i < downBus.getDeviceCount() && count < MAX_TINY_PER_DRAWER; i++) {
		ARCDeviceRecord rec;
		if (!downBus.getDevice(i, rec))
			continue;
		out[pos++] = rec.assignedAddr;
		memcpy(&out[pos], rec.udid, ARC_UDID_SIZE);
		pos += ARC_UDID_SIZE;
		count++;
	}
	out[0] = count;
}

static void refreshReply() {
	uint8_t tmp[REPLY_LEN];
	buildReply(tmp);
	if (memcmp(tmp, replyBuf, REPLY_LEN) == 0)
			return;

	noInterrupts();
	memcpy(replyBuf, tmp, REPLY_LEN);
	interrupts();
}

// Command handlers

static void handleScan() {
    downBus.refreshDevices();
	downBus.enumerateUnassigned(TINY_ADDR_START, TINY_ADDR_END);
}

// Frame: [CMD_SYNC_PSA][count][index][udid 9][addr]
// When count is 0 the frame is only [CMD_SYNC_PSA][0][0]
static void handleSyncPsa(const uint8_t *f, uint8_t len) {
	if (len < 3)
		return;
	uint8_t count = f[1];
	uint8_t index = f[2];

	if (count == 0 || index == 0)
		downBus.clearReservations();

	if (count > 0) {
		if (len < 3 + ARC_UDID_SIZE + 1)
			return;
		downBus.reserveAddress(&f[3], f[3 + ARC_UDID_SIZE]);
	}

	if (count == 0 || index + 1 >= count)
		downBus.applyReservations();
}

// Frame: [CMD_LED_x][tiny addr]
static void handleLed(const uint8_t *f, uint8_t len) {
	if (len < 2)
		return;
	uint8_t cmd = f[0];
	uint8_t tinyAddr = f[1];

	if (tinyAddr >= 0x08 && tinyAddr <= 0x77)
		downBus.transmit(tinyAddr, &cmd, 1);

	if (cmd == CMD_LED_GREEN)
		led_setGreen();
	else if (cmd == CMD_LED_RED)
		led_setRed();
	else if (cmd == CMD_LED_BLUE)
		led_setBlue();
}

static void handleFrame(const uint8_t *f, uint8_t len) {
	switch (f[0]) {
	case CMD_SCAN_MODULES:
		handleScan();
		break;
	case CMD_SYNC_PSA:
		handleSyncPsa(f, len);
		break;
	case CMD_LED_GREEN:
	case CMD_LED_RED:
	case CMD_LED_BLUE:
		handleLed(f, len);
		break;
	default:
		break;
	}
}

static void processQueue() {
	while (qTail != qHead) {
		uint8_t frame[FRAME_MAX];
		uint8_t len = frameLen[qTail];
		for (uint8_t i = 0; i < len; i++)
			frame[i] = frameQueue[qTail][i];
		qTail = (qTail + 1) % QUEUE_LEN;
		handleFrame(frame, len);
	}
}

// Public

void iic_writeUDID(uint32_t serialNumber) {
	uint8_t u[ARC_UDID_SIZE];
	u[0] = (uint8_t)(PROTOCOL_VERSION >> 8);
	u[1] = (uint8_t)(PROTOCOL_VERSION);
	u[2] = (uint8_t)(DEVICE_TYPE_RP2040 >> 8);
	u[3] = (uint8_t)(DEVICE_TYPE_RP2040);
	u[4] = (uint8_t)(serialNumber >> 24);
	u[5] = (uint8_t)(serialNumber >> 16);
	u[6] = (uint8_t)(serialNumber >> 8);
	u[7] = (uint8_t)(serialNumber);
	u[8] = CAPABILITIES;

	upBus.enablePersistentUdid(EE_UDID_OFFSET);
	upBus.savePersistentUdid(u);
}

void iic_init() {
	upBus.enablePersistentUdid(EE_UDID_OFFSET);
	if (!upBus.loadPersistentUdid(nullptr))
		Serial.println("UDID not set, call iic_writeUDID() once");

	// Downstream first, upstream last, since the library ISRs follow the last begun instance
	downBus.begin(DOWN_SDA, DOWN_SCL, I2C_FREQ);
	downBus.enableHotPlugAlert(PIN_ALERT_DOWN, ALERT_DEBOUNCE_MS, TINY_ADDR_START,
								TINY_ADDR_END);

	upBus.attachAlertPin(PIN_ALERT_UP);
	upBus.begin(UP_SDA, UP_SCL, ARC_ADDR_DEFAULT, false, I2C_FREQ);
	upBus.onReceive(onUpReceive);
	upBus.onRequest(onUpRequest);

	buildReply(replyBuf);

	while (millis() < WAIT_FOR_ESP32_MS && digitalRead(PIN_ALERT_UP) == HIGH) {
	}
	upBus.assertAlert();
}

void iic_update() {
	upBus.update();
	downBus.update();
	processQueue();
	refreshReply();

	bool resolved = upBus.isResolved();
	if (resolved && !wasResolved)
		led_blinkRedOnAssignment();
	wasResolved = resolved;
}

bool iic_isResolved() { return upBus.isResolved(); }

uint8_t iic_getAddr() { return upBus.getSlaveAddress(); }

uint8_t iic_getTinyCount() {
	uint8_t n = downBus.getDeviceCount();
	return (n > MAX_TINY_PER_DRAWER) ? MAX_TINY_PER_DRAWER : n;
}

uint8_t iic_getTinyAddr(uint8_t idx) {
	ARCDeviceRecord rec;
	if (idx >= MAX_TINY_PER_DRAWER || !downBus.getDevice(idx, rec))
		return 0xFF;
	return rec.assignedAddr;
}