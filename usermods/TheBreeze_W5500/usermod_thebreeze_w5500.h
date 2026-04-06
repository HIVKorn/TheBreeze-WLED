#pragma once
#include "wled.h"
#include <WiFiUdp.h>
#include <SPI.h>
#define SPI_ETHERNET_SETTINGS SPISettings(4000000, MSBFIRST, SPI_MODE0)
#include <Ethernet.h>
#include <EthernetUdp.h>

/*
 * TheBreeze W5500 — Ethernet DDP Receiver
 *
 * W5500 SPI pinleri (ESP32 DevKit WROOM):
 *   MOSI=23  MISO=17  SCK=22  CS=19  INT=21  RST=18
 *
 * Ethernet IP: 192.168.10.2 (Master ESP: 192.168.10.1)
 * DDP port   : 4048
 *
 * Master ESP bu adrese chunked DDP paketleri gönderir.
 * Bu usermod paketleri alır ve WLED'in handleDDPPacket() fonksiyonuna iletir.
 */

class TheBreezeW5500 : public Usermod {
private:
  static const IPAddress ETH_IP;
  static const IPAddress ETH_SUBNET;
  static const uint16_t  DDP_PORT = 4048;

  // W5500 MAC — her cihaz için benzersiz olmalı
  byte mac[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0x02};

  EthernetUDP udp;  // DDP alımı — sadece Ethernet
  bool initialized = false;

  // DDP ham paket tamponu (maks 1452 bayt: 10 header + 1440 data + 2 margin)
  uint8_t  packetBuf[1452];
  uint32_t ddpPacketCount = 0;

  // Röle kontrolü
  enum RelayPending { NONE, ON, OFF } relayPending = NONE;
  uint8_t lastBri   = 255;  // 255: ilk döngü sentinel
  bool    firstLoop = true;

  void sendRelay(const char* cmd) {
    // WiFiUDP — W5500 SPI'ya dokunmaz, DDP soketi bozulmaz
    static const IPAddress MASTER_WIFI(192, 168, 1, 210);
    WiFiUDP wudp;
    wudp.beginPacket(MASTER_WIFI, 4049);
    wudp.write((const uint8_t*)cmd, strlen(cmd));
    wudp.endPacket();
    Serial.printf("[RELAY] %s\n", cmd);
  }

  // ── DDP paketi işle ────────────────────────────────────────────────────
  void processDDP(uint8_t* buf, int len) {
    if (len < 10) return;  // çok kısa

    ddpPacketCount++;
    Serial.printf("[W5500] DDP #%lu len=%d | %02X %02X %02X %02X %02X %02X\n",
      (unsigned long)ddpPacketCount, len,
      buf[0], buf[1], buf[2], buf[3], buf[4], buf[5]);

    // Byte 0: flags
    uint8_t flags    = buf[0];
    // Byte 2: data type
    uint8_t dataType = buf[2];
    // Bytes 4-7: channel offset (big-endian)
    uint32_t channelOffset = ((uint32_t)buf[4] << 24) |
                             ((uint32_t)buf[5] << 16) |
                             ((uint32_t)buf[6] <<  8) |
                              (uint32_t)buf[7];
    // Bytes 8-9: data length (big-endian)
    uint16_t dataLen = ((uint16_t)buf[8] << 8) | buf[9];

    uint8_t* data = buf + 10;
    int dataAvail = len - 10;
    if (dataLen > dataAvail) dataLen = dataAvail;

    unsigned chPerLed = ((dataType & 0b00111000) >> 3 == 0b011) ? 4 : 3;
    if (chPerLed == 0) chPerLed = 3;

    uint32_t startLed = channelOffset / chPerLed;
    uint32_t stopLed  = startLed + dataLen / chPerLed;

    unsigned c = 0;
    if (flags & 0x10) c = 4;  // DDP_TIMECODE_FLAG — 4 bayt atla

    realtimeLock(realtimeTimeoutMs, REALTIME_MODE_DDP);
    realtimeIP = udp.remoteIP();

    if (!realtimeOverride || (realtimeMode && useMainSegmentOnly)) {
      for (uint32_t i = startLed; i < stopLed && c + chPerLed <= dataLen; i++, c += chPerLed) {
        setRealtimePixel(i, data[c], data[c+1], data[c+2],
                         chPerLed > 3 ? data[c+3] : 0);
      }
    }

    bool push = flags & 0x01;  // DDP_PUSH_FLAG
    if (push) {
      e131NewData = true;
    }
  }

public:
  void setup() override {
    // CS pini HIGH — SPI.begin öncesi zorunlu
    pinMode(W5500_CS, OUTPUT);
    digitalWrite(W5500_CS, HIGH);

    // W5500 donanım reset
    pinMode(W5500_RST, OUTPUT);
    digitalWrite(W5500_RST, LOW);
    delay(2);
    digitalWrite(W5500_RST, HIGH);
    delay(500);

    // SPI başlat — özel pinler
    SPI.begin(W5500_SCK, W5500_MISO, W5500_MOSI, W5500_CS);

    Ethernet.init(W5500_CS);
    Ethernet.begin(mac, ETH_IP, IPAddress(8,8,8,8), IPAddress(192,168,10,1), ETH_SUBNET);

    if (Ethernet.hardwareStatus() == EthernetNoHardware) {
      Serial.println(F("[W5500] Donanim bulunamadi! SPI pinlerini kontrol et."));
      return;
    }
    Serial.println(F("[W5500] Hardware OK"));

    // PHY link negotiate — 5 saniye, 500ms aralık
    Serial.print(F("[W5500] Link bekleniyor"));
    for (int i = 0; i < 10; i++) {
      delay(500);
      Serial.print(".");
      if (Ethernet.linkStatus() == LinkON) break;
    }
    Serial.println();

    if (Ethernet.linkStatus() == LinkOFF) {
      Serial.println(F("[W5500] Link yok"));
    } else {
      Serial.println(F("[W5500] Link UP"));
    }

    udp.begin(DDP_PORT);
    initialized = true;
    Serial.printf("[W5500] DDP dinleniyor: %d.%d.%d.%d:%d\n",
      ETH_IP[0], ETH_IP[1], ETH_IP[2], ETH_IP[3], DDP_PORT);
  }

  void loop() override {
    if (!initialized) return;

    // ── Röle — önceki loop'ta tespit edilen geçişi şimdi gönder ──────────
    if (relayPending == ON)  { sendRelay("RELAY_ON");  relayPending = NONE; }
    if (relayPending == OFF) { sendRelay("RELAY_OFF"); relayPending = NONE; }

    // ── Bri geçişini tespit et (gönderimi BIR SONRAKI loop'a ertele) ─────
    uint8_t currentBri = bri;
    if (firstLoop) {
      firstLoop = false;
      if (currentBri > 0) relayPending = ON;
    } else {
      if      (lastBri == 0 && currentBri > 0) relayPending = ON;
      else if (lastBri >  0 && currentBri == 0) relayPending = OFF;
      // TODO: Power OFF animasyonlu hook — Tetikleyici 3
    }
    lastBri = currentBri;

    // ── DDP paket alma ────────────────────────────────────────────────────
    int size = udp.parsePacket();
    while (size > 0) {
      if (size > (int)sizeof(packetBuf)) size = sizeof(packetBuf);
      int n = udp.read(packetBuf, size);
      if (n > 0) processDDP(packetBuf, n);
      size = udp.parsePacket();
    }
  }

  uint16_t getId() override { return USERMOD_ID_UNSPECIFIED; }
};

const IPAddress TheBreezeW5500::ETH_IP(192, 168, 10, 2);
const IPAddress TheBreezeW5500::ETH_SUBNET(255, 255, 255, 0);
