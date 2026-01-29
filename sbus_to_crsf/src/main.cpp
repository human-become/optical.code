#include <Arduino.h>

// SBUS input on USART2: RX=PA3
HardwareSerial SBUS(USART2);

// CRSF output to FC on USART1: TX=PA9, RX=PA10 (RX optional)
HardwareSerial CRSF(USART1);

#define LED_PIN PC13

static uint8_t sbusFrame[25];
static uint16_t sbusCh[16];  // 0..2047

// ---------- CRC8 DVB-S2 (CRSF) ----------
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

// ---------- SBUS decode ----------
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

// ---------- read one SBUS frame ----------
static bool readSBUSFrame(uint8_t *out25) {
  // find 0x0F
  int start = -1;
  while (SBUS.available()) {
    start = SBUS.read();
    if (start == 0x0F) break;
  }
  if (start != 0x0F) return false;

  out25[0] = 0x0F;

  // read 24 more with timeout
  uint32_t t0 = micros();
  for (int i = 1; i < 25; i++) {
    while (!SBUS.available()) {
      if ((micros() - t0) > 3000) return false;
    }
    out25[i] = (uint8_t)SBUS.read();
  }
  return true;
}

// ---------- map SBUS (≈172..1811) -> CRSF (172..1811), clamp to 11-bit ----------
static uint16_t clamp11(uint16_t v) {
  if (v > 2047) v = 2047;
  return v;
}

// pack 16x11bit into 22 bytes (CRSF payload)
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
  // CRSF frame:
  // [0]=addr, [1]=len, [2]=type, [3..24]=payload(22), [25]=crc
  uint8_t f[26];
  f[0] = 0xC8;   //f[0] = 0xEE; // Flight Controller address
  f[1] = 24;     // type(1)+payload(22)+crc(1)
  f[2] = 0x16;   // RC Channels Packed
  packCrsfChannels(&f[3], ch16);
  f[25] = crc8_dvb_s2(&f[2], 23);
  CRSF.write(f, sizeof(f));
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);

//   Serial.begin(115200);

  // SBUS input
  SBUS.begin(100000, SERIAL_8E2);

  // CRSF output
  CRSF.begin(420000, SERIAL_8N1);

//   Serial.println("=== SBUS -> CRSF bridge started ===");
}

void loop() {
  // heartbeat LED
  static uint32_t lastBlink = 0;
  uint32_t now = millis();
  if (now - lastBlink >= 250) {
    lastBlink = now;
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  }

  if (!readSBUSFrame(sbusFrame)) return;

  decodeSBUS(sbusFrame, sbusCh);

  // flags
  uint8_t flags = sbusFrame[23];
  bool failsafe = flags & (1 << 3);

  // If failsafe, optionally force safe values
  if (failsafe) {
    for (int i = 0; i < 16; i++) sbusCh[i] = 992;
    sbusCh[2] = 172; // throttle low
  }

  // send CRSF at ~100 Hz (SBUS is typically 100 Hz anyway)
  sendCRSFChannels(sbusCh);

  // debug print
//   static uint32_t lastPrint = 0;
//   if (now - lastPrint >= 200) {
//     lastPrint = now;
//     Serial.print("CRSF sent  CH1=");
//     Serial.print(sbusCh[0]);
//     Serial.print(" CH2=");
//     Serial.print(sbusCh[1]);
//     Serial.print(" CH3=");
//     Serial.print(sbusCh[2]);
//     Serial.print(" CH4=");
//     Serial.print(sbusCh[3]);
//     Serial.print(" flags=0x");
//     if (flags < 16) Serial.print("0");
//     Serial.println(flags, HEX);
//   }
}
