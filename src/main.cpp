// Sonda Wi-Fi: server GDB (TCP 3333), CMSIS-DAP (TCP 4441), protocollo J-Link (TCP/UDP 19020),
// SWO grezzo (TCP 4442). Un solo client di debug alla volta.
#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "config.h"
#include "dap.h"
#include "gdb.h"
#include "jlink.h"
#include "pic18.h"
#include "probe_io.h"

namespace {

WiFiServer gdb_server(GDB_TCP_PORT);
WiFiServer dap_server(DAP_TCP_PORT);
WiFiServer jlink_server(JLINK_PORT);
WiFiServer swo_server(SWO_TCP_PORT);
WiFiUDP discovery;

enum Mode { IDLE, DAP, JLINK, GDB };
Mode mode = IDLE;
WiFiClient client;
WiFiClient swo_client;
uint32_t last_activity = 0;
bool swo_by_jlink = false;
bool swo_open = false;

char serial_text[11];
uint32_t serial_number = 0;

uint8_t request[4096];
uint8_t response[8 + 4096];

bool read_exact(void *, uint8_t *buf, size_t n) {
  uint32_t start = millis();
  size_t got = 0;
  while (got < n) {
    int r = client.read(buf + got, n - got);
    if (r > 0) {
      got += r;
      start = millis();
      continue;
    }
    if (!client.connected() || millis() - start > 2000) return false;
    taskYIELD();
  }
  return true;
}

bool write_all(void *, const uint8_t *buf, size_t n) {
  return n == 0 || client.write(buf, n) == n;
}

const JlinkStream stream{nullptr, read_exact, write_all};
const GdbOut gdb_out{nullptr, [](void *, const char *d, size_t n) { client.write((const uint8_t *)d, n); }};

void uart_start(uint32_t baud) {
  if (swo_open) Serial1.end();
  Serial1.setRxBufferSize(16384);
  Serial1.begin(baud, SERIAL_8N1, PIN_SWO, -1);
  swo_open = true;
}

void uart_stop() {
  if (swo_open) Serial1.end();
  swo_open = false;
}

void drop_client() {
  if (mode == IDLE) return;
  if (mode == GDB) gdb_detach();
  client.stop();
  mode = IDLE;
  if (swo_by_jlink) plat_swo_stop();
  io_off();
  Serial.println("client scollegato");
}

void accept_client(WiFiServer &server, Mode wanted) {
  WiFiClient incoming = server.available();
  if (!incoming) return;
  // Un client fermo da 30 s si considera perso e viene sostituito.
  if (mode != IDLE && client.connected() && millis() - last_activity < 30000) {
    if (wanted == JLINK) {
      const uint8_t busy[4] = {0xFE, 0, 0, 0};
      incoming.write(busy, sizeof busy);
    }
    incoming.stop();
    return;
  }
  drop_client();
  client = incoming;
  client.setNoDelay(true);
  mode = wanted;
  last_activity = millis();
  Serial.printf("client %s: %s\n", wanted == DAP ? "CMSIS-DAP" : wanted == GDB ? "GDB" : "J-Link",
                client.remoteIP().toString().c_str());
  if (wanted == GDB) {
    if (!gdb_attach(gdb_out, GDB_CLOCK_HZ)) {
      Serial.println("GDB: nessun target in SWD");
      drop_client();
    }
  } else if (wanted == DAP) {
    dap_reset(serial_text);
  } else {
    jlink_reset();
    if (!jlink_hello(stream)) drop_client();
  }
}

// Incapsulamento di OpenOCD: "DAP\0", lunghezza (LE), tipo, riservato.
bool serve_dap() {
  uint8_t h[8];
  if (!read_exact(nullptr, h, sizeof h)) return false;
  size_t len = h[4] | h[5] << 8;
  if (memcmp(h, "DAP", 4) != 0 || h[6] != 0x01 || len > sizeof request) return false;
  if (!read_exact(nullptr, request, len)) return false;
  size_t n = dap_process(request, len, response + 8, DAP_PACKET_SIZE);
  if (n == 0) return true;
  memcpy(response, "DAP", 4);
  response[4] = n & 0xFF;
  response[5] = n >> 8;
  response[6] = 0x02;
  response[7] = 0;
  return write_all(nullptr, response, n + 8);
}

void serve_discovery() {
  int size = discovery.parsePacket();
  if (size <= 0) return;
  uint8_t msg[64] = {0};
  discovery.read(msg, sizeof msg);
  if (size != 64 || memcmp(msg, "Discover", 8) != 0) return;
  IPAddress ip = WiFi.getMode() == WIFI_AP ? WiFi.softAPIP() : WiFi.localIP();
  uint8_t ip_bytes[4] = {ip[0], ip[1], ip[2], ip[3]};
  uint8_t mac[6];
  WiFi.macAddress(mac);
  uint8_t reply[128];
  jlink_advert(reply, ip_bytes, mac, serial_number);
  discovery.beginPacket(discovery.remoteIP(), discovery.remotePort());
  discovery.write(reply, sizeof reply);
  discovery.endPacket();
}

void serve_swo_raw() {
  WiFiClient incoming = swo_server.available();
  if (incoming) {
    swo_client.stop();
    swo_client = incoming;
    if (!swo_by_jlink) uart_start(SWO_RAW_BAUD);
  }
  if (swo_by_jlink || !swo_client) return;
  if (!swo_client.connected()) {
    swo_client.stop();
    uart_stop();
    return;
  }
  static uint8_t chunk[1024];
  int avail = Serial1.available();
  if (avail > 0) {
    size_t n = Serial1.read(chunk, min((size_t)avail, sizeof chunk));
    swo_client.write(chunk, n);
  }
}

WebServer web(80);
bool pic_file;

const char PAGE[] =
    "<meta charset=utf-8><h3>Programmatore PIC18F</h3>"
    "<form method=post action=/program enctype=multipart/form-data>"
    "<select name=fam><option value=q10>Q10<option value=q43>Q43 / Q83 / Q84<option value=k40>K40</select> "
    "<label><input type=checkbox name=hv value=1>Alta tensione</label> "
    "<input type=file name=hex accept=.hex> <button>Programma</button> "
    "<button formaction=/eeprom formmethod=get>Leggi EEPROM</button> "
    "<button formaction=/id formmethod=get>Leggi ID</button></form>";

PicFamily web_family() {
  pic_set_hv(web.arg("hv") == "1");
  return web.arg("fam") == "q43" ? PIC_Q43 : web.arg("fam") == "k40" ? PIC_K40 : PIC_Q10;
}

void web_setup() {
  web.on("/", [] { web.send(200, "text/html", PAGE); });
  web.on("/id", [] {
    if (mode != IDLE) return web.send(409, "text/plain", "debug in corso");
    web_family();  // applica la scelta dell'alta tensione
    char t[16];
    snprintf(t, sizeof t, "ID 0x%04X", pic_device_id());
    web.send(200, "text/plain", t);
  });
  web.on("/eeprom", [] {
    if (mode != IDLE) return web.send(409, "text/plain", "debug in corso");
    const char *hex = pic_read_eeprom(web_family());
    if (!hex) return web.send(500, "text/plain", "ERRORE: nessun PIC risponde");
    web.sendHeader("Content-Disposition", "attachment; filename=eeprom.hex");
    web.send(200, "text/plain", hex);
  });
  web.on(
      "/program", HTTP_POST,
      [] {
        const char *r = !pic_file ? "ERRORE: nessun file"
                        : mode != IDLE ? "ERRORE: debug in corso"
                                       : pic_program(web_family());
        pic_file = false;
        web.send(200, "text/plain; charset=utf-8", r);
      },
      [] {
        HTTPUpload &up = web.upload();
        if (up.status == UPLOAD_FILE_START) pic_hex_begin();
        if (up.status == UPLOAD_FILE_WRITE) pic_hex_feed((const char *)up.buf, up.currentSize);
        if (up.status == UPLOAD_FILE_END) pic_file = true;
      });
  web.begin();
}

void start_wifi() {
  if (strlen(WIFI_SSID)) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) delay(200);
  }
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASSWORD);
  }
  WiFi.setSleep(false);  // il risparmio energetico aggiunge decine di ms
}

}  // namespace

bool plat_swo_start(uint32_t baud) {
  if (baud == 0 || baud > 5000000) return false;
  swo_by_jlink = true;
  uart_start(baud);
  return true;
}

void plat_swo_stop() {
  swo_by_jlink = false;
  uart_stop();
}

size_t plat_swo_read(uint8_t *buf, size_t max) {
  if (!swo_by_jlink) return 0;
  int avail = Serial1.available();
  return avail > 0 ? Serial1.read(buf, min((size_t)avail, max)) : 0;
}

uint16_t plat_target_mv() {
#if PIN_VTREF >= 0
  return analogReadMilliVolts(PIN_VTREF) * VTREF_DIVIDER;
#else
  return 3300;
#endif
}

void setup() {
  Serial.begin(115200);
  io_off();
  io_hv_init();
  start_wifi();
  uint8_t mac[6];
  WiFi.macAddress(mac);
  serial_number = (uint32_t)mac[3] << 16 | (uint32_t)mac[4] << 8 | mac[5];
  snprintf(serial_text, sizeof serial_text, "%u", (unsigned)serial_number);
  gdb_server.begin();
  dap_server.begin();
  jlink_server.begin();
  swo_server.begin();
  discovery.begin(JLINK_PORT);
  web_setup();
  IPAddress ip = WiFi.getMode() == WIFI_AP ? WiFi.softAPIP() : WiFi.localIP();
  Serial.printf("IP %s  seriale J-Link %s  CMSIS-DAP %d\n", ip.toString().c_str(),
                serial_text, DAP_TCP_PORT);
}

void loop() {
  accept_client(gdb_server, GDB);
  accept_client(dap_server, DAP);
  accept_client(jlink_server, JLINK);
  serve_discovery();
  serve_swo_raw();
  web.handleClient();
  if (mode == GDB) {
    static uint8_t chunk[1024];
    int avail = client.available();
    if (avail > 0) {
      int n = client.read(chunk, min((size_t)avail, sizeof chunk));
      if (n > 0) gdb_feed(chunk, n);
      last_activity = millis();
      if (gdb_closed()) drop_client();
      return;
    }
    gdb_poll();
    if (gdb_running()) last_activity = millis();
    if (!client.connected()) drop_client();
  } else if (mode != IDLE) {
    if (client.available()) {
      last_activity = millis();
      bool ok = mode == DAP ? serve_dap() : jlink_command(stream);
      if (!ok) drop_client();
      return;  // subito il comando successivo, senza pause
    }
    if (!client.connected()) drop_client();
  }
  delay(1);
}
