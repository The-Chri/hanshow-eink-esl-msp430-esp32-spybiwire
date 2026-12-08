// MSP430_dump v3 - ESP32-S3 mini
// Legge via Spy-Bi-Wire TUTTA la memoria dell'MSP430 (info + flash) e la
// rende scaricabile come file. SOLO LETTURA: non cancella e non scrive la flash.
// Porting fedele del "Replicator430" di TI (SLAU320), versione SBW
// (riferimento: terjeio/GRBL_MPG_DRO_BoosterPack, Firmware/RP2040/msp430).
//
// Collegamenti (pile TOLTE, MAI 5V):
//   S3 3V3 -> VCC   S3 GND -> GND   S3 GPIO4 -> TEST   S3 GPIO5 -> NRST
//
// Uso: carica, premi RST, monitor seriale a 115200.
// A lettura finita: rete WiFi "MSP430_DUMP" (password 12345678),
// apri http://192.168.4.1 e si scarica dump.txt

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "driver/gpio.h"
#include "soc/gpio_reg.h"

#define PIN_TCK 4   // pad TEST  (SBWTCK)
#define PIN_DIO 5   // pad NRST  (SBWTDIO)

#define TCK_H()    REG_WRITE(GPIO_OUT_W1TS_REG, 1UL << PIN_TCK)
#define TCK_L()    REG_WRITE(GPIO_OUT_W1TC_REG, 1UL << PIN_TCK)
#define DIO_H()    REG_WRITE(GPIO_OUT_W1TS_REG, 1UL << PIN_DIO)
#define DIO_L()    REG_WRITE(GPIO_OUT_W1TC_REG, 1UL << PIN_DIO)
#define DIO_OUT()  REG_WRITE(GPIO_ENABLE_W1TS_REG, 1UL << PIN_DIO)
#define DIO_IN()   REG_WRITE(GPIO_ENABLE_W1TC_REG, 1UL << PIN_DIO)
#define DIO_READ() ((REG_READ(GPIO_IN_REG) >> PIN_DIO) & 1)

// Ritardo in cicli CPU, calcolato dal clock reale: SBW_DELAY = 400 ns
static uint32_t cyc400 = 96;
static inline void cyc(uint32_t n) {
  uint32_t s = ESP.getCycleCount();
  while (ESP.getCycleCount() - s < n) {}
}
#define SBW_DELAY() cyc(cyc400)

static uint8_t tclkSaved = 1;
static uint8_t tdoBit = 0;

// ---- slot SBW (come le macro TMSH/TMSL/TMSLDH/TDIH/TDIL/TDOsbw/TDO_RD) ----
static inline void sTMSH()  { DIO_H(); SBW_DELAY(); TCK_L(); SBW_DELAY(); TCK_H(); }
static inline void sTMSL()  { DIO_L(); SBW_DELAY(); TCK_L(); SBW_DELAY(); TCK_H(); }
static inline void sTMSLDH(){ DIO_L(); SBW_DELAY(); TCK_L(); SBW_DELAY(); DIO_H(); TCK_H(); }
static inline void sTDIH()  { DIO_H(); SBW_DELAY(); TCK_L(); SBW_DELAY(); TCK_H(); }
static inline void sTDIL()  { DIO_L(); SBW_DELAY(); TCK_L(); SBW_DELAY(); TCK_H(); }
static inline void sTDO()   { DIO_IN(); SBW_DELAY(); TCK_L(); SBW_DELAY(); TCK_H(); DIO_OUT(); }
static inline void sTDORD() { DIO_IN(); SBW_DELAY(); TCK_L(); SBW_DELAY(); tdoBit = DIO_READ(); SBW_DELAY(); TCK_H(); DIO_OUT(); }

static void TMSL_TDIL() { sTMSL(); sTDIL(); sTDO(); }
static void TMSH_TDIL() { sTMSH(); sTDIL(); sTDO(); }
static void TMSL_TDIH() { sTMSL(); sTDIH(); sTDO(); }
static void TMSH_TDIH() { sTMSH(); sTDIH(); sTDO(); }
static void TMSL_TDIH_RD() { sTMSL(); sTDIH(); sTDORD(); }
static void TMSL_TDIL_RD() { sTMSL(); sTDIL(); sTDORD(); }
static void TMSH_TDIH_RD() { sTMSH(); sTDIH(); sTDORD(); }
static void TMSH_TDIL_RD() { sTMSH(); sTDIL(); sTDORD(); }

static void ClrTCLK() {
  if (tclkSaved) sTMSLDH(); else sTMSL();
  DIO_L();
  sTDIL(); sTDO();
  tclkSaved = 0;
}
static void SetTCLK() {
  if (tclkSaved) sTMSLDH(); else sTMSL();
  DIO_H();
  sTDIH(); sTDO();
  tclkSaved = 1;
}

#define F_BYTE 8
#define F_WORD 16

static uint16_t Shift(uint8_t format, uint16_t data) {
  uint16_t out = 0;
  uint16_t msb = (format == F_WORD) ? 0x8000 : 0x80;
  for (uint8_t i = format; i > 0; i--) {
    if (i == 1) { (data & msb) ? TMSH_TDIH_RD() : TMSH_TDIL_RD(); }
    else        { (data & msb) ? TMSL_TDIH_RD() : TMSL_TDIL_RD(); }
    data <<= 1;
    if (tdoBit) out++;
    if (i > 1) out <<= 1;
  }
  TMSH_TDIH();                               // Update
  if (tclkSaved) TMSL_TDIH(); else TMSL_TDIL();
  return out;
}

static uint16_t DR_Shift16(uint16_t d) {
  if (tclkSaved) TMSH_TDIH(); else TMSH_TDIL();   // Select DR-Scan
  TMSL_TDIH();                                    // Capture-DR
  TMSL_TDIH();                                    // Shift-DR
  return Shift(F_WORD, d);
}

static uint16_t IR_Shift(uint8_t ins) {
  if (tclkSaved) TMSH_TDIH(); else TMSH_TDIL();   // Select DR-Scan
  TMSH_TDIH();                                    // Select IR-Scan
  TMSL_TDIH();                                    // Capture-IR
  TMSL_TDIH();                                    // Shift-IR
  return Shift(F_BYTE, ins);
}

// Codici istruzione JTAG (gia' invertiti come in JTAGfunc430.h)
#define IR_CNTRL_SIG_16BIT   0xC8
#define IR_CNTRL_SIG_CAPTURE 0x28
#define IR_CNTRL_SIG_RELEASE 0xA8
#define IR_DATA_16BIT        0x82
#define IR_ADDR_16BIT        0xC1
#define IR_ADDR_CAPTURE      0x21
#define IR_DATA_TO_ADDR      0xA1
#define IR_BYPASS            0xFF
#define JTAG_ID              0x89

static void ResetTAP() {
  for (int i = 0; i < 6; i++) TMSH_TDIH();   // Test-Logic-Reset
  TMSL_TDIH();                               // Run-Test/Idle
  TMSH_TDIH(); TMSL_TDIH(); TMSH_TDIH(); TMSL_TDIH(); TMSH_TDIH();   // fuse check
  TMSH_TDIH(); TMSL_TDIH();                  // di nuovo Run-Test/Idle
}
static void CheckJtagFuse_SBW() {
  TMSL_TDIH();
  TMSH_TDIH(); TMSL_TDIH(); TMSH_TDIH(); TMSL_TDIH(); TMSH_TDIH();
  TMSH_TDIH(); TMSL_TDIH();
}

static void EntrySequences_RstHigh_SBW() {
  TCK_L(); delay(4);
  DIO_H();
  TCK_H(); delay(20);
  DIO_H(); delayMicroseconds(60);
  noInterrupts();
  TCK_L();
  cyc(cyc400 * 5 / 2);        // 1 us
  TCK_H();
  interrupts();
  delayMicroseconds(60);
  delay(5);
}

static void releasePins() {
  REG_WRITE(GPIO_ENABLE_W1TC_REG, (1UL << PIN_DIO) | (1UL << PIN_TCK));
}

static uint16_t StartJtag() {
  pinMode(PIN_TCK, OUTPUT);
  gpio_set_direction((gpio_num_t)PIN_DIO, GPIO_MODE_INPUT_OUTPUT);
  DIO_OUT();
  delay(10);
  EntrySequences_RstHigh_SBW();
  tclkSaved = 1;
  noInterrupts();
  ResetTAP();
  CheckJtagFuse_SBW();
  uint16_t id = IR_Shift(IR_BYPASS);
  interrupts();
  return id;
}

static bool SetInstrFetch() {
  IR_Shift(IR_CNTRL_SIG_CAPTURE);
  for (int i = 50; i > 0; i--) {
    if (DR_Shift16(0x0000) & 0x0080) return true;
    ClrTCLK(); SetTCLK();
  }
  return false;
}
static void HaltCPU() {
  SetInstrFetch();
  IR_Shift(IR_DATA_16BIT);
  DR_Shift16(0x3FFF);                 // JMP $
  ClrTCLK();
  IR_Shift(IR_CNTRL_SIG_16BIT);
  DR_Shift16(0x2409);                 // JTAG_HALT
  SetTCLK();
}
static void ReleaseCPU() {
  ClrTCLK();
  IR_Shift(IR_CNTRL_SIG_16BIT);
  DR_Shift16(0x2401);
  IR_Shift(IR_ADDR_CAPTURE);
  SetTCLK();
}
static uint16_t ReadMem(uint16_t addr) {
  HaltCPU();
  ClrTCLK();
  IR_Shift(IR_CNTRL_SIG_16BIT);
  DR_Shift16(0x2409);                 // lettura word
  IR_Shift(IR_ADDR_16BIT);
  DR_Shift16(addr);
  IR_Shift(IR_DATA_TO_ADDR);
  SetTCLK();
  ClrTCLK();
  uint16_t w = DR_Shift16(0x0000);
  ReleaseCPU();
  return w;
}
static void WriteMemRAMreg(uint16_t addr, uint16_t data) {   // solo per il watchdog
  HaltCPU();
  ClrTCLK();
  IR_Shift(IR_CNTRL_SIG_16BIT);
  DR_Shift16(0x2408);
  IR_Shift(IR_ADDR_16BIT);
  DR_Shift16(addr);
  IR_Shift(IR_DATA_TO_ADDR);
  DR_Shift16(data);
  SetTCLK();
  ReleaseCPU();
}
static bool ExecutePOR() {
  IR_Shift(IR_CNTRL_SIG_16BIT);
  DR_Shift16(0x2C01);
  DR_Shift16(0x2401);
  ClrTCLK(); SetTCLK(); ClrTCLK(); SetTCLK(); ClrTCLK();
  uint16_t v = IR_Shift(IR_ADDR_CAPTURE);
  SetTCLK();
  WriteMemRAMreg(0x0120, 0x5A80);     // ferma il watchdog del bersaglio
  return v == JTAG_ID;
}
static bool IsFuseBlown() {
  for (int i = 0; i < 3; i++) {
    IR_Shift(IR_CNTRL_SIG_CAPTURE);
    if (DR_Shift16(0xAAAA) == 0x5555) return true;
  }
  return false;
}

static uint16_t deviceId = 0;

static bool GetDevice() {
  uint16_t id = 0;
  for (int t = 0; t < 3; t++) {
    releasePins(); delay(10);
    id = StartJtag();
    if (id == JTAG_ID) break;
  }
  Serial.printf("JTAG ID: 0x%02X\n", id);
  if (id != JTAG_ID) return false;

  noInterrupts();
  bool blown = IsFuseBlown();
  interrupts();
  if (blown) { Serial.println("Fusibile bruciato"); return false; }

  noInterrupts();
  IR_Shift(IR_CNTRL_SIG_16BIT);
  DR_Shift16(0x2401);
  uint16_t c = IR_Shift(IR_CNTRL_SIG_CAPTURE);
  interrupts();
  if (c != JTAG_ID) { Serial.println("Errore CNTRL_SIG"); return false; }

  bool ok = false;
  for (int i = 50; i > 0 && !ok; i--) {
    noInterrupts();
    if (DR_Shift16(0x0000) & 0x0200) {
      uint16_t d = ReadMem(0x0FF0);
      deviceId = (d << 8) | (d >> 8);
      ok = true;
    }
    interrupts();
  }
  if (!ok) { Serial.println("CPU non sincronizzata"); return false; }

  noInterrupts();
  bool por = ExecutePOR();
  interrupts();
  if (!por) { Serial.println("POR fallito"); return false; }
  return true;
}

static void ReleaseDevice() {
  noInterrupts();
  IR_Shift(IR_CNTRL_SIG_16BIT);
  DR_Shift16(0x2C01);
  DR_Shift16(0x2401);
  IR_Shift(IR_CNTRL_SIG_RELEASE);
  interrupts();
  TCK_L(); delay(1);        // esce da SBW, il chip riparte da solo
  releasePins();
}

static uint16_t rd(uint16_t a) {
  noInterrupts(); uint16_t w = ReadMem(a); interrupts();
  return w;
}

// Aree: info (0x1000-0x10FF) e flash principale (0x8000-0xFFFF)
static uint8_t infoMem[0x100];
static uint8_t mainMem[0x8000];
static WebServer server(80);

static void leggiTutto(uint8_t *buf, uint16_t base, uint32_t len) {
  for (uint32_t i = 0; i < len; i += 2) {
    uint16_t w = rd(base + i);
    buf[i] = w & 0xFF; buf[i + 1] = w >> 8;
    if ((i & 0x7FF) == 0) Serial.printf("  0x%04X...\n", base + i);
    if ((i & 0xFF) == 0) yield();
  }
}
// Invia la memoria in formato TI-TXT a pezzi (il file supera i 64 KB)
static void inviaTiTxt(const uint8_t *buf, uint16_t base, uint32_t len) {
  String chunk; chunk.reserve(3200);
  char t[8];
  sprintf(t, "@%04X\n", base); chunk += t;
  for (uint32_t i = 0; i < len; i++) {
    sprintf(t, "%02X", buf[i]); chunk += t;
    chunk += ((i & 15) == 15) ? "\n" : " ";
    if (chunk.length() > 3000) { server.sendContent(chunk); chunk = ""; }
  }
  if (chunk.length()) server.sendContent(chunk);
}

static uint32_t somma(const uint8_t *b, uint32_t n) {
  uint32_t s = 0; for (uint32_t i = 0; i < n; i++) s += b[i]; return s;
}

void setup() {
  setCpuFrequencyMhz(240);
  Serial.begin(115200);
  delay(1500);
  cyc400 = getCpuFrequencyMhz() * 4 / 10;
  Serial.printf("CPU: %u MHz\n", getCpuFrequencyMhz());

  if (!GetDevice()) { Serial.println("ERRORE di collegamento. Premi RST per riprovare."); releasePins(); return; }
  Serial.printf("Device ID: 0x%04X\n", deviceId);

  uint16_t v1 = rd(0xFFFE), v2 = rd(0xFFFE);
  Serial.printf("Vettore di reset: 0x%04X / 0x%04X\n", v1, v2);
  if (v1 != v2 || v1 == 0x0000) {
    Serial.println("LETTURA NON VALIDA: fermo tutto, mandami queste righe.");
    ReleaseDevice(); return;
  }

  Serial.println("Leggo memoria info...");
  leggiTutto(infoMem, 0x1000, sizeof(infoMem));
  Serial.println("Leggo flash principale...");
  leggiTutto(mainMem, 0x8000, sizeof(mainMem));

  Serial.println("Verifica (seconda lettura)...");
  uint32_t diff = 0;
  for (uint32_t i = 0; i < sizeof(mainMem); i += 2) {
    uint16_t w = rd(0x8000 + i);
    if ((w & 0xFF) != mainMem[i] || (w >> 8) != mainMem[i + 1]) diff++;
    if ((i & 0xFF) == 0) yield();
  }
  ReleaseDevice();
  Serial.printf("Differenze tra le due letture: %u\n", diff);
  Serial.printf("Somma info: %u  Somma flash: %u\n", somma(infoMem, sizeof(infoMem)), somma(mainMem, sizeof(mainMem)));

  WiFi.softAP("MSP430_DUMP", "12345678");
  server.on("/", []() {
    server.sendHeader("Content-Disposition", "attachment; filename=dump.txt");
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "text/plain", "");
    inviaTiTxt(infoMem, 0x1000, sizeof(infoMem));
    inviaTiTxt(mainMem, 0x8000, sizeof(mainMem));
    server.sendContent("q\n");
    server.sendContent("");
  });
  server.begin();
  Serial.println("FATTO. Collegati alla rete WiFi MSP430_DUMP (password 12345678)");
  Serial.println("e apri http://192.168.4.1 per scaricare dump.txt");
}

void loop() { server.handleClient(); }
