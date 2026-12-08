// SBW_test - ESP32-S3 mini
// Legge via Spy-Bi-Wire il JTAG ID dell'MSP430 e controlla se il
// "fusibile" di protezione e' bruciato. SOLO LETTURA: non cancella nulla.
// Basato sulle routine SBW di TI SLAU320 (Replicator430).
//
// Collegamenti (pile TOLTE dal cartellino, MAI 5V):
//   ESP32 3V3    -> pad VCC
//   ESP32 GND    -> pad GND
//   ESP32 GPIO4  -> pad TEST  (SBWTCK)
//   ESP32 GPIO5  -> pad NRST  (SBWTDIO)
//
// Monitor seriale a 115200. Premi INVIO per ripetere la lettura.

#include <Arduino.h>
#include "driver/gpio.h"
#include "soc/gpio_reg.h"

#define PIN_TCK 4
#define PIN_DIO 5

#define TCK_H()    REG_WRITE(GPIO_OUT_W1TS_REG, 1UL << PIN_TCK)
#define TCK_L()    REG_WRITE(GPIO_OUT_W1TC_REG, 1UL << PIN_TCK)
#define DIO_H()    REG_WRITE(GPIO_OUT_W1TS_REG, 1UL << PIN_DIO)
#define DIO_L()    REG_WRITE(GPIO_OUT_W1TC_REG, 1UL << PIN_DIO)
#define DIO_OUT()  REG_WRITE(GPIO_ENABLE_W1TS_REG, 1UL << PIN_DIO)
#define DIO_IN()   REG_WRITE(GPIO_ENABLE_W1TC_REG, 1UL << PIN_DIO)
#define DIO_READ() ((REG_READ(GPIO_IN_REG) >> PIN_DIO) & 1)

// Ritardo in cicli CPU, calcolato dal clock reale (letto in setup)
static inline void cyc(uint32_t n) {
  uint32_t s = ESP.getCycleCount();
  while (ESP.getCycleCount() - s < n) {}
}
static uint32_t C100ns = 24;   // cicli per 100 ns
#define D() cyc(C100ns)

static bool tclk = true;   // stato salvato di TCLK
static uint8_t tdo = 0;

// Uno "slot" SBW: dato su SBWTDIO, poi impulso basso su SBWTCK
static inline void slotOut(bool v) {
  if (v) DIO_H(); else DIO_L();
  D(); TCK_L(); D(); TCK_H(); D();
}
static inline void slotTDO(bool rd) {
  DIO_IN(); D(); TCK_L(); D();
  if (rd) tdo = DIO_READ();
  TCK_H(); D(); DIO_OUT();
}
// Un ciclo JTAG = slot TMS + slot TDI + slot TDO
static inline void jclk(bool tms, bool tdi, bool rd = false) {
  slotOut(tms); slotOut(tdi); slotTDO(rd);
}

static uint32_t allShifts(uint8_t bits, uint32_t data) {
  uint32_t msb = 1UL << (bits - 1), out = 0;
  for (uint8_t i = bits; i > 0; i--) {
    jclk(i == 1, (data & msb) != 0, true);   // ultimo bit con TMS=1
    data <<= 1;
    out = (out << 1) | tdo;
  }
  jclk(true, true);       // Update-IR/DR
  jclk(false, tclk);      // torna in Run-Test/Idle mantenendo TCLK
  return out;
}

static uint8_t irShift(uint8_t ins) {
  jclk(true, tclk);       // Select DR-Scan
  jclk(true, true);       // Select IR-Scan
  jclk(false, true);      // Capture-IR
  jclk(false, true);      // Shift-IR
  return (uint8_t)allShifts(8, ins);
}

static uint16_t drShift16(uint16_t d) {
  jclk(true, tclk);       // Select DR-Scan
  jclk(false, true);      // Capture-DR
  jclk(false, true);      // Shift-DR
  return (uint16_t)allShifts(16, d);
}

static void resetTAP() {
  for (int i = 0; i < 6; i++) jclk(true, true);   // Test-Logic-Reset
  jclk(false, true);                              // Run-Test/Idle
  // sequenza di controllo fusibile (SLAU320)
  jclk(false, true); jclk(true, true);
  jclk(false, true); jclk(true, true);
  jclk(false, true); jclk(true, true);
  jclk(true, true);  jclk(false, true);           // di nuovo in Run-Test/Idle
}

// Sequenza di ingresso SBW con RST alto (SLAU320, EntrySequences_RstHigh_SBW)
static void entrySBW() {
  pinMode(PIN_TCK, OUTPUT);
  gpio_set_direction((gpio_num_t)PIN_DIO, GPIO_MODE_INPUT_OUTPUT);
  TCK_L(); delay(4);
  DIO_H(); TCK_H(); delay(20);
  DIO_H(); delayMicroseconds(40);
  noInterrupts();
  TCK_L(); cyc(C100ns * 10);   // 1 us
  TCK_H();
  interrupts();
  delayMicroseconds(40); delay(5);
  tclk = true;
}

// Rilascia i pin: l'MSP430 riparte da solo, senza staccare fili
static void releaseSBW() {
  TCK_L(); delay(1);          // TEST basso: esce da SBW
  DIO_L(); delay(1);          // impulso di reset
  DIO_IN();
  pinMode(PIN_DIO, INPUT);
  pinMode(PIN_TCK, INPUT);
}

#define IR_CNTRL_SIG_16BIT   0xC8
#define IR_CNTRL_SIG_CAPTURE 0x28

static void leggi() {
  Serial.println("\n--- Lettura SBW ---");
  uint8_t id = 0;
  for (int t = 0; t < 3 && id != 0x89 && id != 0x91; t++) {
    entrySBW();
    noInterrupts();
    resetTAP();
    id = irShift(IR_CNTRL_SIG_16BIT);
    interrupts();
  }
  Serial.printf("JTAG ID: 0x%02X\n", id);
  if (id != 0x89 && id != 0x91) {
    Serial.println("NESSUNA RISPOSTA: controlla i 4 fili e che le pile siano tolte.");
    releaseSBW();
    return;
  }
  Serial.println("L'MSP430 risponde!");

  bool bruciato = false;
  noInterrupts();
  for (int i = 0; i < 3; i++) {
    irShift(IR_CNTRL_SIG_CAPTURE);
    if (drShift16(0xAAAA) == 0x5555) { bruciato = true; break; }
  }
  interrupts();
  Serial.println(bruciato ? "FUSIBILE BRUCIATO: SBW bloccato."
                          : "FUSIBILE INTEGRO: si puo' riprogrammare via SBW.");
  releaseSBW();
}

void setup() {
  setCpuFrequencyMhz(240);
  Serial.begin(115200);
  delay(500);
  C100ns = getCpuFrequencyMhz() / 10;
  Serial.printf("CPU: %u MHz\n", getCpuFrequencyMhz());
  leggi();
}

void loop() {
  if (Serial.available()) {
    while (Serial.available()) Serial.read();
    leggi();
  }
}
