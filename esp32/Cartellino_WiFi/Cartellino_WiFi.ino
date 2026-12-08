// Cartellino_WiFi - ESP32-S3 mini collegato al cartellino Hanshow (MSP430G2755)
// L'S3 crea la rete WiFi "Cartellino" (e si collega fino a 5 reti salvate).
// Dal telefono apri http://192.168.4.1 (o cartellino.local sulla rete di casa),
// componi l'immagine: l'S3 la scrive nella flash dell'MSP430
// (via Spy-Bi-Wire, sugli stessi 4 fili) e lo fa ripartire: lo schermo la mostra.
// Installa da solo il firmware v3 sull'MSP430 se manca. L'MSP430 ridisegna solo
// quando riceve un'immagine nuova (flag a 0xEFA0), non a ogni accensione.
//
// Collegamenti (pile TOLTE, MAI 5V):
//   S3 3V3 -> VCC   S3 GND -> GND   S3 GPIO1 -> TEST   S3 GPIO2 -> NRST

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include "driver/gpio.h"
#include "soc/gpio_reg.h"
#include "fw3_image.h"
#include "default_img.h"

#define PIN_TCK 1   // pad TEST  (SBWTCK)
#define PIN_DIO 2   // pad NRST  (SBWTDIO)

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


// TCLK a ~350 kHz per il generatore di temporizzazione della flash
// (SLAU320: TCLKstrobes, 350 kHz +/- 100 kHz). Periodo calcolato dal clock reale.
static uint32_t cycHalf = 343;   // 1.43 us a 240 MHz
static void TCLKstrobes(uint16_t n) {
  if (tclkSaved) sTMSLDH(); else sTMSL();
  for (uint16_t i = 0; i < n; i++) {
    DIO_L(); cyc(cycHalf);
    DIO_H(); cyc(cycHalf);
  }
  sTDIH(); sTDO();
  tclkSaved = 1;
}

#define ERASE_MAIN 0xA504
#define FCTL3_KEY  0xA500   // non tocca LOCKA: Info A (calibrazione) resta bloccata

static void EraseMain() {
  HaltCPU();
  ClrTCLK();
  IR_Shift(IR_CNTRL_SIG_16BIT); DR_Shift16(0x2408);
  IR_Shift(IR_ADDR_16BIT);      DR_Shift16(0x0128);
  IR_Shift(IR_DATA_TO_ADDR);    DR_Shift16(ERASE_MAIN);
  SetTCLK();
  ClrTCLK();
  IR_Shift(IR_ADDR_16BIT);      DR_Shift16(0x012A);
  IR_Shift(IR_DATA_TO_ADDR);    DR_Shift16(0xA540);
  SetTCLK();
  ClrTCLK();
  IR_Shift(IR_ADDR_16BIT);      DR_Shift16(0x012C);
  IR_Shift(IR_DATA_TO_ADDR);    DR_Shift16(FCTL3_KEY);
  SetTCLK();
  ClrTCLK();
  IR_Shift(IR_ADDR_16BIT);      DR_Shift16(0xFE00);      // indirizzo nella flash principale
  IR_Shift(IR_DATA_TO_ADDR);    DR_Shift16(0x55AA);      // scrittura fittizia: parte la cancellazione
  SetTCLK();
  ClrTCLK();
  IR_Shift(IR_CNTRL_SIG_16BIT); DR_Shift16(0x2409);
  TCLKstrobes(10600);                                     // FastFlash: 10600 impulsi
  IR_Shift(IR_CNTRL_SIG_16BIT); DR_Shift16(0x2408);
  IR_Shift(IR_ADDR_16BIT);      DR_Shift16(0x0128);
  IR_Shift(IR_DATA_TO_ADDR);    DR_Shift16(0xA500);
  SetTCLK();
  ClrTCLK();
  IR_Shift(IR_ADDR_16BIT);      DR_Shift16(0x012C);
  IR_Shift(IR_DATA_TO_ADDR);    DR_Shift16(FCTL3_KEY | 0x0010);   // LOCK di nuovo
  SetTCLK();
  ReleaseCPU();
}

static void WriteFlash(uint16_t addr, uint16_t len, const uint16_t *data) {
  HaltCPU();
  ClrTCLK();
  IR_Shift(IR_CNTRL_SIG_16BIT); DR_Shift16(0x2408);
  IR_Shift(IR_ADDR_16BIT);      DR_Shift16(0x0128);
  IR_Shift(IR_DATA_TO_ADDR);    DR_Shift16(0xA540);      // WRT
  SetTCLK();
  ClrTCLK();
  IR_Shift(IR_ADDR_16BIT);      DR_Shift16(0x012A);
  IR_Shift(IR_DATA_TO_ADDR);    DR_Shift16(0xA540);
  SetTCLK();
  ClrTCLK();
  IR_Shift(IR_ADDR_16BIT);      DR_Shift16(0x012C);
  IR_Shift(IR_DATA_TO_ADDR);    DR_Shift16(FCTL3_KEY);
  SetTCLK();
  ClrTCLK();
  IR_Shift(IR_CNTRL_SIG_16BIT);
  for (uint16_t i = 0; i < len; i++, addr += 2) {
    DR_Shift16(0x2408);
    IR_Shift(IR_ADDR_16BIT);   DR_Shift16(addr);
    IR_Shift(IR_DATA_TO_ADDR); DR_Shift16(data[i]);
    SetTCLK();
    ClrTCLK();
    IR_Shift(IR_CNTRL_SIG_16BIT);
    DR_Shift16(0x2409);
    TCLKstrobes(35);
  }
  IR_Shift(IR_CNTRL_SIG_16BIT); DR_Shift16(0x2408);
  IR_Shift(IR_ADDR_16BIT);      DR_Shift16(0x0128);
  IR_Shift(IR_DATA_TO_ADDR);    DR_Shift16(0xA500);
  SetTCLK();
  ClrTCLK();
  IR_Shift(IR_ADDR_16BIT);      DR_Shift16(0x012C);
  IR_Shift(IR_DATA_TO_ADDR);    DR_Shift16(FCTL3_KEY | 0x0010);
  SetTCLK();
  ReleaseCPU();
}

static uint16_t rd(uint16_t a) { noInterrupts(); uint16_t w = ReadMem(a); interrupts(); return w; }


#define ERASE_SGMT 0xA502
#define IMG_ADDR   0xE000
#define FLAG_ADDR  0xEFA0
static const uint16_t FLAG_NUOVA = 0xA55A;   // "immagine nuova da mostrare"

static void EraseSegment(uint16_t addr) {   // SLAU320 EraseFLASH(ERASE_SGMT), 4820 impulsi
  HaltCPU();
  ClrTCLK();
  IR_Shift(IR_CNTRL_SIG_16BIT); DR_Shift16(0x2408);
  IR_Shift(IR_ADDR_16BIT);      DR_Shift16(0x0128);
  IR_Shift(IR_DATA_TO_ADDR);    DR_Shift16(ERASE_SGMT);
  SetTCLK();
  ClrTCLK();
  IR_Shift(IR_ADDR_16BIT);      DR_Shift16(0x012A);
  IR_Shift(IR_DATA_TO_ADDR);    DR_Shift16(0xA540);
  SetTCLK();
  ClrTCLK();
  IR_Shift(IR_ADDR_16BIT);      DR_Shift16(0x012C);
  IR_Shift(IR_DATA_TO_ADDR);    DR_Shift16(FCTL3_KEY);
  SetTCLK();
  ClrTCLK();
  IR_Shift(IR_ADDR_16BIT);      DR_Shift16(addr);
  IR_Shift(IR_DATA_TO_ADDR);    DR_Shift16(0x55AA);
  SetTCLK();
  ClrTCLK();
  IR_Shift(IR_CNTRL_SIG_16BIT); DR_Shift16(0x2409);
  TCLKstrobes(4820);
  IR_Shift(IR_CNTRL_SIG_16BIT); DR_Shift16(0x2408);
  IR_Shift(IR_ADDR_16BIT);      DR_Shift16(0x0128);
  IR_Shift(IR_DATA_TO_ADDR);    DR_Shift16(0xA500);
  SetTCLK();
  ClrTCLK();
  IR_Shift(IR_ADDR_16BIT);      DR_Shift16(0x012C);
  IR_Shift(IR_DATA_TO_ADDR);    DR_Shift16(FCTL3_KEY | 0x0010);
  SetTCLK();
  ReleaseCPU();
}

static void scriviBlocchi(uint16_t addr, uint16_t len, const uint16_t *data) {
  for (uint16_t i = 0; i < len; i += 64) {
    uint16_t n = min<uint16_t>(64, len - i);
    noInterrupts(); WriteFlash(addr + 2 * i, n, data + i); interrupts();
    yield();
  }
}
static uint32_t verifica(uint16_t addr, uint16_t len, const uint16_t *data) {
  uint32_t err = 0;
  for (uint16_t i = 0; i < len; i++) {
    if (rd(addr + 2 * i) != data[i]) err++;
    if ((i & 0xFF) == 0) yield();
  }
  return err;
}

// Scrive un'immagine (2000 parole) a 0xE000. Chiamare con il chip gia' collegato.
static uint32_t scriviImmagine(const uint16_t *w) {
  for (uint16_t a = IMG_ADDR; a < IMG_ADDR + 4096; a += 512) { noInterrupts(); EraseSegment(a); interrupts(); yield(); }
  scriviBlocchi(IMG_ADDR, 2000, w);
  scriviBlocchi(FLAG_ADDR, 1, &FLAG_NUOVA);
  return verifica(IMG_ADDR, 2000, w) + verifica(FLAG_ADDR, 1, &FLAG_NUOVA);
}

static bool installaSeServe() {
  if (!GetDevice()) { Serial.println("MSP430 non risponde: controlla i fili."); releasePins(); return false; }
  if (deviceId != 0x2955) { Serial.printf("Chip inatteso 0x%04X\n", deviceId); ReleaseDevice(); return false; }
  bool uguale = true;
  for (int s = 0; s < FW_NSEG && uguale; s++)
    if (verifica(fwsegs[s].addr, fwsegs[s].len, fwsegs[s].data)) uguale = false;
  if (uguale) { Serial.println("Firmware v3 gia' presente."); ReleaseDevice(); return true; }

  Serial.println("Installo il firmware v3 sull'MSP430...");
  noInterrupts(); EraseMain(); interrupts();
  for (int s = 0; s < FW_NSEG; s++) scriviBlocchi(fwsegs[s].addr, fwsegs[s].len, fwsegs[s].data);
  scriviBlocchi(IMG_ADDR, 2000, defaultImg);
  scriviBlocchi(FLAG_ADDR, 1, &FLAG_NUOVA);
  uint32_t err = verifica(IMG_ADDR, 2000, defaultImg) + verifica(FLAG_ADDR, 1, &FLAG_NUOVA);
  for (int s = 0; s < FW_NSEG; s++) err += verifica(fwsegs[s].addr, fwsegs[s].len, fwsegs[s].data);
  Serial.printf("Installazione: errori %u\n", err);
  ReleaseDevice();
  return err == 0;
}

static WebServer server(80);
static uint16_t nuovaImg[2000];

static const char PAGINA[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="it"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Cartellino</title>
<style>
*{box-sizing:border-box}
body{margin:0;font-family:system-ui,sans-serif;background:linear-gradient(160deg,#2b1055,#7597de);min-height:100vh;color:#222}
header{padding:14px;text-align:center;color:#fff;font-size:24px;font-weight:800;letter-spacing:1px;text-shadow:0 2px 6px #0006}
.tabs{display:flex;gap:6px;padding:0 10px}
.tab{flex:1;padding:12px;border:0;border-radius:14px 14px 0 0;font-size:17px;font-weight:700;background:#ffffff55;color:#fff}
.tab.on{background:#fff;color:#5b2bb5}
.card{background:#fff;margin:0 10px 14px;border-radius:0 0 16px 16px;padding:12px;box-shadow:0 6px 20px #0004}
.box{background:#f3f0ff;border-radius:12px;padding:10px;margin:10px 0}
h3{margin:4px 0 8px;color:#5b2bb5;font-size:16px}
.tag{background:#e9e9e9;border-radius:14px;padding:14px 14px 18px;box-shadow:inset 0 0 0 3px #d4d4d4,0 4px 10px #0003;margin:auto}
.tag.vert{width:62%}
canvas#v{display:block;width:100%;background:#fff;border:2px solid #555;touch-action:none;image-rendering:pixelated}
button{font-size:16px;padding:10px 12px;border:0;border-radius:10px;background:#ece6ff;color:#3d1d86;font-weight:700;margin:3px}
button.big{width:100%;padding:16px;font-size:20px;background:linear-gradient(90deg,#ff4f8b,#ff9a3c);color:#fff;margin-top:10px}
button.sel{background:#5b2bb5;color:#fff}
textarea,input[type=text],input[type=password]{width:100%;font-size:18px;padding:8px;border:2px solid #c9b8ff;border-radius:10px}
.row{display:flex;flex-wrap:wrap;align-items:center;gap:4px}
.emo{font-size:26px;padding:6px 8px;background:#fff}
label{font-size:15px}
input[type=range]{width:100%}
#st{margin-top:10px;font-weight:800;text-align:center;font-size:17px}
.rete{display:flex;justify-content:space-between;align-items:center;padding:10px;border-bottom:1px solid #ddd;font-size:17px}
.hid{display:none}
small{color:#666}
</style></head><body>
<header>📟 Cartellino</header>
<div class="tabs"><button class="tab on" id="tE" onclick="tab('E')">🎨 Editor</button><button class="tab" id="tW" onclick="tab('W')">📶 WiFi</button></div>

<div class="card" id="pE">
 <div class="row" style="justify-content:center">
  <button id="mS" class="sel" onclick="setMode('sposta')">✋ Sposta</button>
  <button id="mD" onclick="setMode('disegna')">✏️ Disegna</button>
  <button id="mG" onclick="setMode('gomma')">🧽 Gomma</button>
 </div>
 <div class="tag" id="tg"><canvas id="v" width="250" height="122"></canvas></div>
 <small>Tocca un elemento per selezionarlo. Un dito: sposta. Due dita: ingrandisci e ruota.</small>

 <div class="box" id="selBox">
  <h3>Elemento selezionato</h3>
  <div class="row">
   <button onclick="rot(-90)">⟲ 90°</button><button onclick="rot(90)">⟳ 90°</button>
   <button onclick="scl(1/1.15)">➖</button><button onclick="scl(1.15)">➕</button>
   <button onclick="front()">⬆️ Avanti</button><button onclick="del()">🗑️ Elimina</button>
  </div>
 </div>

 <div class="box">
  <h3>✍️ Testo</h3>
  <textarea id="t" rows="2" placeholder="Scrivi qui (Invio = a capo)"></textarea>
  <div class="row"><label><input type="checkbox" id="b" checked> grassetto</label>
   <button onclick="addText()">➕ Aggiungi testo</button></div>
  <small>Se è selezionato un testo, quello che scrivi lo modifica.</small>
 </div>

 <div class="box">
  <h3>😀 Faccine</h3>
  <div class="row" id="emo"></div>
 </div>

 <div class="box">
  <h3>🖼️ Foto</h3>
  <input type="file" id="f" accept="image/*">
  <label>Luminosità <input type="range" id="lu" min="-80" max="80" value="0"></label>
  <label>Contrasto <input type="range" id="co" min="-80" max="120" value="0"></label>
  <label><input type="checkbox" id="di" checked> retinatura (sfumature a puntini)</label>
 </div>

 <div class="box">
  <h3>✏️ Penna</h3>
  <label>Spessore <input type="range" id="pw" min="1" max="12" value="3"></label>
  <button onclick="clearDraw()">Cancella disegni</button>
 </div>

 <div class="box">
  <h3>⚙️ Schermo</h3>
  <div class="row">
   <button id="oO" class="sel" onclick="setOr(false)">▭ Orizzontale</button>
   <button id="oV" onclick="setOr(true)">▯ Verticale</button>
  </div>
  <label><input type="checkbox" id="fl"> capovolgi (180°)</label><br>
  <label><input type="checkbox" id="inv"> inverti colori</label><br>
  <button onclick="nuovo()">🧹 Pulisci tutto</button>
 </div>

 <button class="big" onclick="invia()">🚀 Invia al cartellino</button>
 <div id="st"></div>
</div>

<div class="card hid" id="pW">
 <div class="box"><h3>Stato</h3><div id="ws">...</div></div>
 <div class="box"><h3>Reti salvate (max 5)</h3><div id="sv"></div></div>
 <div class="box"><h3>Reti trovate</h3>
  <button onclick="scan()">🔍 Cerca reti</button><div id="sc"></div>
  <div id="pf" class="hid"><p>Password per <b id="pn"></b>:</p>
   <input type="password" id="pp"><button class="big" onclick="salva()">💾 Salva e collega</button></div>
 </div>
 <small>La rete "Cartellino" resta sempre accesa: puoi sempre tornare su 192.168.4.1.</small>
</div>

<script>
const $=id=>document.getElementById(id);
const view=$('v'),vx=view.getContext('2d');
const work=document.createElement('canvas'),wx=work.getContext('2d',{willReadFrequently:true});
let draw=document.createElement('canvas'),dx=draw.getContext('2d');
let PORT=false,W=250,H=122,objs=[],sel=-1,mode='sposta',bw=null;
const EMO=['😀','😂','😍','🥰','😘','😎','🤗','😢','😡','😴','👍','👋','❤️','💕','⭐','☀️','🌙','🌈','🎉','🔥','🍕','☕','🎵','🐱','🐶','🌸','🎁','💤'];

function tab(t){$('pE').classList.toggle('hid',t!='E');$('pW').classList.toggle('hid',t!='W');
 $('tE').classList.toggle('on',t=='E');$('tW').classList.toggle('on',t=='W');if(t=='W')stato();}
function setMode(m){mode=m;$('mS').classList.toggle('sel',m=='sposta');$('mD').classList.toggle('sel',m=='disegna');$('mG').classList.toggle('sel',m=='gomma');render();}
function setDims(){W=PORT?122:250;H=PORT?250:122;view.width=work.width=W;view.height=work.height=H;
 const nd=document.createElement('canvas');nd.width=W;nd.height=H;draw=nd;dx=nd.getContext('2d');
 $('tg').classList.toggle('vert',PORT);}
function setOr(p){if(p==PORT)return;if((objs.length||hasDraw)&&!confirm('Cambiando orientamento si cancella tutto. Continuo?'))return;
 PORT=p;$('oO').classList.toggle('sel',!p);$('oV').classList.toggle('sel',p);objs=[];sel=-1;hasDraw=false;setDims();render();}
function nuovo(){if(!confirm('Cancello tutto?'))return;objs=[];sel=-1;clearDraw();}
let hasDraw=false;
function clearDraw(){dx.clearRect(0,0,W,H);hasDraw=false;render();}

function fontOf(o){return (o.bold?'bold ':'')+o.size+'px sans-serif';}
function measure(o){if(o.type=='img')return;wx.font=fontOf(o);const L=o.text.split('\n');
 o.w=Math.max(4,...L.map(l=>wx.measureText(l).width));o.h=L.length*o.size*1.15;}
function drawObj(c,o){c.save();c.translate(o.x,o.y);c.rotate(o.r);c.scale(o.s,o.s);
 if(o.type=='img'){c.filter='brightness('+(100+ +$('lu').value)+'%) contrast('+(100+ +$('co').value)+'%)';
  c.drawImage(o.img,-o.w/2,-o.h/2,o.w,o.h);c.filter='none';}
 else{c.font=fontOf(o);c.fillStyle='#000';c.textAlign='center';c.textBaseline='middle';
  const L=o.text.split('\n'),lh=o.size*1.15;L.forEach((l,i)=>c.fillText(l,0,(i-(L.length-1)/2)*lh));}
 c.restore();}

function render(){
 wx.fillStyle='#fff';wx.fillRect(0,0,W,H);objs.forEach(o=>drawObj(wx,o));wx.drawImage(draw,0,0);
 const d=wx.getImageData(0,0,W,H),p=d.data,g=new Float32Array(W*H),dith=$('di').checked&&objs.some(o=>o.type=='img');
 for(let i=0;i<g.length;i++)g[i]=0.3*p[4*i]+0.59*p[4*i+1]+0.11*p[4*i+2];
 bw=new Uint8Array(W*H);
 for(let y=0;y<H;y++)for(let x=0;x<W;x++){const i=y*W+x,v=g[i]<128?0:255,e=g[i]-v;bw[i]=v?0:1;
  if(dith){if(x<W-1)g[i+1]+=e*7/16;if(y<H-1){if(x>0)g[i+W-1]+=e*3/16;g[i+W]+=e*5/16;if(x<W-1)g[i+W+1]+=e/16;}}}
 if($('inv').checked)for(let i=0;i<bw.length;i++)bw[i]^=1;
 for(let i=0;i<bw.length;i++){const v=bw[i]?0:255;p[4*i]=p[4*i+1]=p[4*i+2]=v;p[4*i+3]=255;}
 vx.putImageData(d,0,0);
 if(sel>=0&&mode=='sposta'){const o=objs[sel];vx.save();vx.translate(o.x,o.y);vx.rotate(o.r);vx.scale(o.s,o.s);
  vx.strokeStyle='#ff2d7a';vx.lineWidth=1.5/o.s;vx.setLineDash([4/o.s,3/o.s]);vx.strokeRect(-o.w/2-2,-o.h/2-2,o.w+4,o.h+4);vx.restore();}
 $('selBox').style.opacity=sel>=0?1:.4;
}

function addObj(o){objs.push(o);sel=objs.length-1;setMode('sposta');}
function addText(){const t=$('t').value.trim();if(!t)return;const o={type:'text',text:t,size:30,bold:$('b').checked,x:W/2,y:H/2,s:1,r:0};
 measure(o);const k=Math.min(1,(W-10)/o.w,(H-6)/o.h);o.s=k;addObj(o);$('t').value='';render();}
function addEmoji(e){const o={type:'text',text:e,size:40,bold:false,x:W/2,y:H/2,s:1,r:0};measure(o);addObj(o);render();}
EMO.forEach(e=>{const b=document.createElement('button');b.className='emo';b.textContent=e;b.onclick=()=>addEmoji(e);$('emo').appendChild(b);});
$('f').onchange=e=>{const fl=e.target.files[0];if(!fl)return;const im=new Image();
 im.onload=()=>{const k=Math.min(W/im.width,H/im.height);addObj({type:'img',img:im,w:im.width*k,h:im.height*k,x:W/2,y:H/2,s:1,r:0});
  objs.unshift(objs.pop());sel=0;render();};im.src=URL.createObjectURL(fl);e.target.value='';};
$('t').oninput=()=>{if(sel>=0&&objs[sel].type=='text'&&$('t').value){const o=objs[sel];o.text=$('t').value;o.bold=$('b').checked;measure(o);render();}};
$('b').onchange=()=>{if(sel>=0&&objs[sel].type=='text'){objs[sel].bold=$('b').checked;measure(objs[sel]);render();}};
['lu','co','di','inv'].forEach(id=>$(id).oninput=render);
function rot(a){if(sel<0)return;objs[sel].r+=a*Math.PI/180;render();}
function scl(k){if(sel<0)return;objs[sel].s*=k;render();}
function del(){if(sel<0)return;objs.splice(sel,1);sel=-1;render();}
function front(){if(sel<0)return;objs.push(objs.splice(sel,1)[0]);sel=objs.length-1;render();}

function hit(px,py){for(let i=objs.length-1;i>=0;i--){const o=objs[i];let dxp=px-o.x,dyp=py-o.y;
 const c=Math.cos(-o.r),s=Math.sin(-o.r);const lx=(dxp*c-dyp*s)/o.s,ly=(dxp*s+dyp*c)/o.s;
 if(Math.abs(lx)<=o.w/2+6/o.s&&Math.abs(ly)<=o.h/2+6/o.s)return i;}return -1;}
function pos(e){const r=view.getBoundingClientRect();return [(e.clientX-r.left)*W/r.width,(e.clientY-r.top)*H/r.height];}
const P=new Map();let g0=null,last=null;
view.onpointerdown=e=>{view.setPointerCapture(e.pointerId);const p=pos(e);P.set(e.pointerId,p);
 if(mode!='sposta'){last=p;stroke(p,p);return;}
 if(P.size==1){sel=hit(p[0],p[1]);if(sel>=0){const o=objs[sel];g0={dx:o.x-p[0],dy:o.y-p[1]};
   if(o.type=='text'){$('t').value=o.text;$('b').checked=o.bold;}}else g0=null;render();}
 if(P.size==2&&sel>=0){const [a,b]=[...P.values()],o=objs[sel];
  g0={d:Math.hypot(b[0]-a[0],b[1]-a[1]),a:Math.atan2(b[1]-a[1],b[0]-a[0]),s:o.s,r:o.r};}};
view.onpointermove=e=>{if(!P.has(e.pointerId))return;const p=pos(e);P.set(e.pointerId,p);
 if(mode!='sposta'){stroke(last,p);last=p;return;}
 if(sel<0||!g0)return;const o=objs[sel];
 if(P.size==1&&g0.dx!==undefined){o.x=p[0]+g0.dx;o.y=p[1]+g0.dy;}
 else if(P.size==2&&g0.d){const [a,b]=[...P.values()];o.s=g0.s*Math.hypot(b[0]-a[0],b[1]-a[1])/g0.d;
  o.r=g0.r+Math.atan2(b[1]-a[1],b[0]-a[0])-g0.a;}
 render();};
view.onpointerup=view.onpointercancel=e=>{P.delete(e.pointerId);g0=null;
 if(P.size==1&&sel>=0&&mode=='sposta'){const p=[...P.values()][0],o=objs[sel];g0={dx:o.x-p[0],dy:o.y-p[1]};}};
view.onwheel=e=>{if(sel<0)return;e.preventDefault();scl(e.deltaY<0?1.08:1/1.08);};
function stroke(a,b){dx.lineCap='round';dx.lineWidth=+$('pw').value*(mode=='gomma'?2.5:1);
 dx.strokeStyle=mode=='gomma'?'#fff':'#000';dx.beginPath();dx.moveTo(a[0],a[1]);dx.lineTo(b[0],b[1]);dx.stroke();hasDraw=true;render();}

function invia(){sel=-1;render();
 const L=new Uint8Array(250*122);   // immagine orizzontale finale, indice r*250+c, 1 = nero
 for(let c=0;c<250;c++)for(let r=0;r<122;r++){let v;
  if(PORT){v=bw[c*W+(121-r)];}else v=bw[r*250+c];
  let cc=c,rr=r;if($('fl').checked){cc=249-c;rr=121-r;}L[rr*250+cc]=v;}
 let h='';for(let y=0;y<250;y++){const col=249-y;for(let xb=0;xb<16;xb++){let b=0;
  for(let k=0;k<8;k++){const r=xb*8+k;b=(b<<1)|(r<122&&L[r*250+col]?1:0);}h+=(b<16?'0':'')+b.toString(16);}}
 const st=$('st');st.textContent='⏳ Invio... (qualche secondo)';
 fetch('/img',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'d='+h})
 .then(r=>r.text()).then(t=>st.textContent='✅ '+t).catch(()=>st.textContent='❌ Errore di rete');}

// ---- WiFi ----
function esc(s){return s.replace(/[&<>"]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));}
function stato(){fetch('/stato').then(r=>r.json()).then(j=>{
 $('ws').innerHTML=j.connesso?('✅ Collegato a <b>'+esc(j.ssid)+'</b><br>Indirizzo: <b>'+j.ip+'</b> oppure <b>cartellino.local</b>'):'⚪ Non collegato a nessuna rete di casa';
 $('sv').innerHTML=j.salvate.length?j.salvate.map(s=>'<div class="rete"><span>'+esc(s)+'</span><button onclick="elimina(\''+encodeURIComponent(s)+'\')">🗑️</button></div>').join(''):'<small>Nessuna</small>';});}
function scan(){$('sc').innerHTML='⏳ Cerco...';fetch('/scan').then(r=>r.json()).then(l=>{
 $('sc').innerHTML=l.map(n=>'<div class="rete"><span>'+(n.lock?'🔒 ':'')+esc(n.ssid)+' <small>'+n.rssi+' dBm</small>'+(n.salvata?' ⭐':'')+'</span><button onclick="scegli(\''+encodeURIComponent(n.ssid)+'\')">Usa</button></div>').join('')||'<small>Nessuna rete</small>';});}
let scelta='';
function scegli(s){scelta=decodeURIComponent(s);$('pn').textContent=scelta;$('pp').value='';$('pf').classList.remove('hid');}
function salva(){fetch('/salva',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},
 body:'ssid='+encodeURIComponent(scelta)+'&pass='+encodeURIComponent($('pp').value)}).then(r=>r.text()).then(t=>{alert(t);$('pf').classList.add('hid');setTimeout(stato,6000);stato();});}
function elimina(s){if(!confirm('Elimino questa rete?'))return;fetch('/elimina',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},
 body:'ssid='+s}).then(()=>stato());}

setDims();render();
</script></body></html>
)HTML";

static int hexv(char ch) { return ch <= '9' ? ch - '0' : (ch | 0x20) - 'a' + 10; }

static void gestisciImg() {
  String d = server.arg("d");
  if (d.length() != 8000) { server.send(400, "text/plain", "Dati non validi"); return; }
  for (int i = 0; i < 2000; i++) {
    uint8_t lo = hexv(d[4 * i]) * 16 + hexv(d[4 * i + 1]);
    uint8_t hi = hexv(d[4 * i + 2]) * 16 + hexv(d[4 * i + 3]);
    nuovaImg[i] = lo | (hi << 8);
  }
  if (!GetDevice()) { releasePins(); server.send(500, "text/plain", "MSP430 non risponde"); return; }
  uint32_t err = scriviImmagine(nuovaImg);
  ReleaseDevice();                      // l'MSP430 riparte e ridisegna lo schermo
  Serial.printf("Nuova immagine: errori %u\n", err);
  server.send(200, "text/plain", err ? "Errore di scrittura" : "Fatto! Lo schermo si aggiorna in pochi secondi.");
}


// ---------------- Reti WiFi salvate (max 5) ----------------
static Preferences prefs;
static String rSsid[5], rPass[5];
static uint32_t ultimoTentativo = 0;

static void caricaReti() {
  prefs.begin("wifi", true);
  for (int i = 0; i < 5; i++) {
    rSsid[i] = prefs.getString(("s" + String(i)).c_str(), "");
    rPass[i] = prefs.getString(("p" + String(i)).c_str(), "");
  }
  prefs.end();
}
static void salvaReti() {
  prefs.begin("wifi", false);
  for (int i = 0; i < 5; i++) {
    prefs.putString(("s" + String(i)).c_str(), rSsid[i]);
    prefs.putString(("p" + String(i)).c_str(), rPass[i]);
  }
  prefs.end();
}
static int quanteReti() { int n = 0; for (int i = 0; i < 5; i++) if (rSsid[i].length()) n++; return n; }

static String jsonEsc(const String &s) {
  String o;
  for (unsigned i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if ((uint8_t)c < 0x20) o += ' ';
    else o += c;
  }
  return o;
}

// Cerca le reti e si collega alla salvata con il segnale migliore
static void collegaMigliore() {
  if (!quanteReti()) return;
  int n = WiFi.scanNetworks();
  int best = -1, bestRssi = -1000;
  for (int j = 0; j < n; j++)
    for (int i = 0; i < 5; i++)
      if (rSsid[i].length() && WiFi.SSID(j) == rSsid[i] && WiFi.RSSI(j) > bestRssi) { best = i; bestRssi = WiFi.RSSI(j); }
  WiFi.scanDelete();
  if (best >= 0) {
    Serial.printf("Mi collego a %s\n", rSsid[best].c_str());
    WiFi.begin(rSsid[best].c_str(), rPass[best].c_str());
  }
}

static void gestisciStato() {
  bool on = WiFi.status() == WL_CONNECTED;
  String j = "{\"connesso\":" + String(on ? "true" : "false");
  j += ",\"ssid\":\"" + jsonEsc(on ? WiFi.SSID() : String("")) + "\"";
  j += ",\"ip\":\"" + (on ? WiFi.localIP().toString() : String("")) + "\",\"salvate\":[";
  bool primo = true;
  for (int i = 0; i < 5; i++) if (rSsid[i].length()) { if (!primo) j += ","; j += "\"" + jsonEsc(rSsid[i]) + "\""; primo = false; }
  j += "]}";
  server.send(200, "application/json", j);
}

static void gestisciScan() {
  int n = WiFi.scanNetworks();
  String j = "[";
  for (int k = 0; k < n; k++) {
    if (WiFi.SSID(k).length() == 0) continue;
    bool salvata = false;
    for (int i = 0; i < 5; i++) if (rSsid[i] == WiFi.SSID(k)) salvata = true;
    if (j.length() > 1) j += ",";
    j += "{\"ssid\":\"" + jsonEsc(WiFi.SSID(k)) + "\",\"rssi\":" + String(WiFi.RSSI(k)) +
         ",\"lock\":" + String(WiFi.encryptionType(k) == WIFI_AUTH_OPEN ? "false" : "true") +
         ",\"salvata\":" + String(salvata ? "true" : "false") + "}";
  }
  WiFi.scanDelete();
  j += "]";
  server.send(200, "application/json", j);
}

static void gestisciSalva() {
  String s = server.arg("ssid"), p = server.arg("pass");
  if (!s.length()) { server.send(400, "text/plain", "Nome rete mancante"); return; }
  int slot = -1;
  for (int i = 0; i < 5; i++) if (rSsid[i] == s) slot = i;
  if (slot < 0) for (int i = 0; i < 5; i++) if (!rSsid[i].length()) { slot = i; break; }
  if (slot < 0) { server.send(200, "text/plain", "Hai gia' 5 reti salvate: eliminane una."); return; }
  rSsid[slot] = s; rPass[slot] = p;
  salvaReti();
  server.send(200, "text/plain", "Salvata! Provo a collegarmi a " + s + "...");
  delay(100);
  WiFi.disconnect();
  WiFi.begin(s.c_str(), p.c_str());
  ultimoTentativo = millis();
}

static void gestisciElimina() {
  String s = server.arg("ssid");
  for (int i = 0; i < 5; i++) if (rSsid[i] == s) { rSsid[i] = ""; rPass[i] = ""; }
  salvaReti();
  if (WiFi.status() == WL_CONNECTED && WiFi.SSID() == s) WiFi.disconnect();
  server.send(200, "text/plain", "Eliminata");
}

void setup() {
  setCpuFrequencyMhz(160);
  Serial.begin(115200);
  delay(1500);
  cyc400 = getCpuFrequencyMhz() * 4 / 10;
  cycHalf = getCpuFrequencyMhz() * 143 / 100;
  installaSeServe();

  caricaReti();
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP("Cartellino", "12345678");
  collegaMigliore();
  ultimoTentativo = millis();
  MDNS.begin("cartellino");

  server.on("/", []() { server.send_P(200, "text/html", PAGINA); });
  server.on("/img", HTTP_POST, gestisciImg);
  server.on("/stato", gestisciStato);
  server.on("/scan", gestisciScan);
  server.on("/salva", HTTP_POST, gestisciSalva);
  server.on("/elimina", HTTP_POST, gestisciElimina);
  server.begin();
  Serial.println("Rete WiFi: Cartellino (password 12345678) -> http://192.168.4.1");
}

void loop() {
  server.handleClient();
  // se non e' collegato a nessuna rete di casa, riprova ogni 60 secondi
  if (WiFi.status() != WL_CONNECTED && quanteReti() && millis() - ultimoTentativo > 60000) {
    ultimoTentativo = millis();
    collegaMigliore();
  }
}
