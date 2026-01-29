#include <Arduino.h>

HardwareSerial SBUS(USART2); // RX: PA3
HardwareSerial CRSF(USART1); // TX: PA9, RX: PA10

static uint8_t sbusFrame[25];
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

static bool readSBUS() {
    if (SBUS.available() < 25) return false;
    while (SBUS.available() > 0 && SBUS.peek() != 0x0F) SBUS.read();
    if (SBUS.available() < 25) return false;
    SBUS.readBytes(sbusFrame, 25);
    return (sbusFrame[24] == 0x00); 
}

static void sendCRSF() {
    uint8_t f[26];
    f[0] = 0xC8; 
    f[1] = 24;   
    f[2] = 0x16; 
    
    uint32_t b = 0;
    uint8_t bits = 0, i = 0, j = 3;
    for (i = 0; i < 16; i++) {
        b |= (uint32_t)(sbusCh[i] & 0x07FF) << bits;
        bits += 11;
        while (bits >= 8) {
            f[j++] = b & 0xFF;
            b >>= 8;
            bits -= 8;
        }
    }
    f[25] = crc8_dvb_s2(&f[2], 23);
    CRSF.write(f, 26);
}

void handleTelemetry() {
    if (CRSF.available()) {
        uint8_t incoming = CRSF.read();
    }
}

void setup() {
    SBUS.begin(100000, SERIAL_8E2);
    CRSF.begin(420000, SERIAL_8N1);
}

void loop() {
    handleTelemetry();

    if (readSBUS()) {
        decodeSBUS(sbusFrame, sbusCh);
        if (sbusFrame[23] & (1 << 3)) {
            for (int i = 0; i < 16; i++) sbusCh[i] = 992;
            sbusCh[2] = 172; 
        }
        sendCRSF();
    }
}