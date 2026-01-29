#include <Arduino.h>

// SBUS input (from RX) on USART2 RX=PA3
HardwareSerial SBUS(USART2);

// CRSF link to FC on USART1: TX=PA9, RX=PA10
HardwareSerial CRSF(USART1);

// Where to forward CRSF telemetry FROM FC (choose one):
// Option A (recommended): separate UART to your radio/module/ground station
HardwareSerial TELEM(USART3); // typical pins: TX=PB10, RX=PB11 (depends on board)

// If you want to forward telemetry to USB Serial instead, comment TELEM and enable Serial below.
// #define TELEM_TO_USB_SERIAL

static uint8_t  sbusFrame[25];
static uint16_t sbusCh[16];

static uint8_t crc8_dvb_s2(const uint8_t *data, size_t len) {
  uint8_t crc = 0;
  while (len--) {
    crc ^= *data++;
    for (uint8_t i = 0; i < 8; i++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

static void decodeSBUS(const uint8_t *b, uint16_t *ch) {
  ch[0]  = (uint16_t)((b[1]       | b[2]  << 8) & 0x07FF);
  ch[1]  = (uint16_t)((b[2]  >> 3 | b[3]  << 5) & 0x07FF);
  ch[2]  = (uint16_t)((b[3]  >> 6 | b[4]  << 2 | b[5] << 10) & 0x07FF);
  ch[3]  = (uint16_t)((b[5]  >> 1 | b[6]  << 7) & 0x07FF);
  ch[4]  = (uint16_t)((b[6]  >> 4 | b[7]  << 4) & 0x07FF);
  ch[5]  = (uint16_t)((b[7]  >> 7 | b[8]  << 1 | b[9] << 9) & 0x07FF);
  ch[6]  = (uint16_t)((b[9]  >> 2 | b[10] << 6) & 0x07FF);
  ch[7]  = (uint16_t)((b[10] >> 5 | b[11] << 3) & 0x07FF);
  ch[8]  = (uint16_t)((b[12]      | b[13] << 8) & 0x07FF);
  ch[9]  = (uint16_t)((b[13] >> 3 | b[14] << 5) & 0x07FF);
  ch[10] = (uint16_t)((b[14] >> 6 | b[15] << 2 | b[16] << 10) & 0x07FF);
  ch[11] = (uint16_t)((b[16] >> 1 | b[17] << 7) & 0x07FF);
  ch[12] = (uint16_t)((b[17] >> 4 | b[18] << 4) & 0x07FF);
  ch[13] = (uint16_t)((b[18] >> 7 | b[19] << 1 | b[20] << 9) & 0x07FF);
  ch[14] = (uint16_t)((b[20] >> 2 | b[21] << 6) & 0x07FF);
  ch[15] = (uint16_t)((b[21] >> 5 | b[22] << 3) & 0x07FF);
}

// Non-blocking SBUS frame collector (state machine)
static bool readSBUSFrame(uint8_t *out25) {
  static uint8_t idx = 0;

  while (SBUS.available()) {
    uint8_t b = (uint8_t)SBUS.read();

    if (idx == 0) {
      if (b != 0x0F) continue;  // wait for start byte
      out25[idx++] = b;
      continue;
    }

    out25[idx++] = b;

    if (idx >= 25) {
      idx = 0;

      // Optional light sanity check: end byte often 0x00
      // if (out25[24] != 0x00) return false;

      return true;
    }
  }
  return false;
}

static inline uint16_t clamp11(uint16_t v) { return (v > 2047) ? 2047 : v; }

static void packCrsfChannels(uint8_t *out22, const uint16_t *in16) {
  uint32_t bitbuf = 0;
  uint8_t bits = 0;
  uint8_t outIdx = 0;

  for (int i = 0; i < 16; i++) {
    uint16_t v = clamp11(in16[i]);
    bitbuf |= ((uint32_t)v) << bits;
    bits += 11;

    while (bits >= 8) {
      out22[outIdx++] = (uint8_t)(bitbuf & 0xFF);
      bitbuf >>= 8;
      bits -= 8;
    }
  }
  while (outIdx < 22) {
    out22[outIdx++] = (uint8_t)(bitbuf & 0xFF);
    bitbuf >>= 8;
  }
}

static void sendCRSFChannels(const uint16_t *ch16) {
  uint8_t f[26];
  f[0] = 0xC8;     // FC address
  f[1] = 24;       // type(1)+payload(22)+crc(1)
  f[2] = 0x16;     // RC Channels Packed
  packCrsfChannels(&f[3], ch16);
  f[25] = crc8_dvb_s2(&f[2], 23);
  CRSF.write(f, sizeof(f));
}

// CRSF telemetry reader (from FC) + forward
static void crsfTelemetryTask() {
  static uint8_t buf[64];
  static uint8_t idx = 0;
  static uint8_t need = 0;

  while (CRSF.available()) {
    uint8_t b = (uint8_t)CRSF.read();

    if (idx == 0) {
      // CRSF sync/address byte - accept any (0xC8/0xEA/0xEE/...)
      buf[idx++] = b;
      need = 0;
      continue;
    }

    if (idx == 1) {
      buf[idx++] = b;
      need = b + 2; // total frame bytes = addr(1)+len(1)+len_value
      if (need > sizeof(buf)) { idx = 0; continue; }
      continue;
    }

    buf[idx++] = b;

    if (need && idx >= need) {
      // Validate CRC: last byte is CRC over type+payload (len-1 bytes starting at buf[2])
      uint8_t len = buf[1];
      if (len >= 2) {
        uint8_t crcCalc = crc8_dvb_s2(&buf[2], (size_t)(len - 1));
        uint8_t crcRx   = buf[2 + (len - 1)];
        if (crcCalc == crcRx) {
#ifdef TELEM_TO_USB_SERIAL
          Serial.write(buf, idx);
#else
          TELEM.write(buf, idx);
#endif
        }
      }
      idx = 0;
      need = 0;
    }
  }
}

void setup() {
#ifdef TELEM_TO_USB_SERIAL
  Serial.begin(115200);
#else
  // Telemetry forward UART (adjust baud if your target differs)
  TELEM.begin(420000, SERIAL_8N1);
#endif

  SBUS.begin(100000, SERIAL_8E2);
  CRSF.begin(420000, SERIAL_8N1);
}

void loop() {
  // 1) Always service incoming telemetry from FC (RX=PA10)
  crsfTelemetryTask();

  // 2) When SBUS frame is ready -> decode -> send CRSF RC frame
  if (!readSBUSFrame(sbusFrame)) return;

  decodeSBUS(sbusFrame, sbusCh);

  uint8_t flags = sbusFrame[23];
  bool failsafe = (flags & (1 << 3));

  if (failsafe) {
    for (int i = 0; i < 16; i++) sbusCh[i] = 992;
    sbusCh[2] = 172;
  }

  sendCRSFChannels(sbusCh);
}
