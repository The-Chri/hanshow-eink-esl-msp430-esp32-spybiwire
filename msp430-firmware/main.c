// Firmware v3 (ridisegna solo se c'e' un'immagine nuova) per il cartellino Hanshow EL5102 (MSP430G2755)
// Pin ricavati dal firmware originale:
//  CK=P2.3 DA=P2.4 CS=P3.7 DC=P3.6 RST=P4.7 EPD_BUSY=P4.6 POW=P4.5 (basso=acceso) P4.4=alto
#include <msp430.h>
#include <stdint.h>
// Immagine in flash a 0xE000: 4000 byte gia' nel formato della RAM dello schermo
// (la scrive l'ESP32-S3 via Spy-Bi-Wire). Bit 1 = nero.
#define IMG ((const uint8_t *)0xE000)
// Flag scritto dall'S3 insieme a una nuova immagine: 0xA55A = da mostrare.
// Dopo averla mostrata l'MSP430 lo azzera, cosi' alle riaccensioni non ridisegna.
#define FLAG (*(volatile uint16_t *)0xEFA0)
#define FLAG_NUOVA 0xA55A

static void azzeraFlag(void) {          // scrittura di una parola nella propria flash
  __disable_interrupt();
  FCTL2 = FWKEY | FSSEL_1 | FN1;        // MCLK/3 = ~333 kHz (range 257-476 kHz)
  FCTL3 = FWKEY;                        // sblocca (LOCKA non viene toccato)
  FCTL1 = FWKEY | WRT;
  FLAG = 0x0000;
  FCTL1 = FWKEY;
  FCTL3 = FWKEY | LOCK;
}

#define CK   BIT3   // P2
#define DA   BIT4   // P2
#define CS   BIT7   // P3
#define DC   BIT6   // P3
#define RST  BIT7   // P4
#define EPD_BUSY BIT6   // P4
#define POW  BIT5   // P4
#define P44  BIT4   // P4

// LUT completa copiata dal firmware originale (indirizzo 0x82BB)
static const uint8_t lut_full[30] = {
  0x66,0x66,0x55,0xAA,0xAA,0x55,0x11,0x88,0x11,0x88,0x00,0x00,0x00,0x00,0x00,
  0x00,0x14,0x14,0x32,0x12,0x5E,0x1E,0x1B,0x19,0x0D,0x0F,0x00,0x00,0x00,0x66 };

static void delay_ms(unsigned int ms) { while (ms--) __delay_cycles(1000); }  // MCLK = 1 MHz

static void spi(uint8_t b) {
  for (uint8_t i = 0; i < 8; i++) {
    P2OUT &= ~CK;
    if (b & 0x80) P2OUT |= DA; else P2OUT &= ~DA;
    b <<= 1;
    __no_operation(); __no_operation();
    P2OUT |= CK;
  }
}
static void cmd(uint8_t c) { P3OUT &= ~(CS | DC); spi(c); P3OUT |= CS; }
static void dat(uint8_t d) { P3OUT &= ~CS; P3OUT |= DC; spi(d); P3OUT |= CS; }

static void wait_busy(void) {
  unsigned int t = 0;
  while ((P4IN & EPD_BUSY) && t < 20000) { delay_ms(1); t++; }   // massimo 20 s
}

int main(void) {
  WDTCTL = WDTPW | WDTHOLD;
  if (CALBC1_1MHZ != 0xFF) { DCOCTL = 0; BCSCTL1 = CALBC1_1MHZ; DCOCTL = CALDCO_1MHZ; }

  if (FLAG != FLAG_NUOVA) {             // niente di nuovo: schermo spento e a dormire
    P4DIR |= POW; P4OUT |= POW;
    for (;;) __bis_SR_register(LPM4_bits);
  }

  // stessi pin e stessi livelli del firmware originale (routine 0xDB54)
  P4DIR |= RST | POW | P44;
  P4OUT &= ~(RST | POW);       // schermo alimentato (POW basso)
  P4OUT |= P44;
  P4DIR &= ~EPD_BUSY; P4REN &= ~EPD_BUSY;
  P3DIR |= CS | DC; P3OUT |= CS;
  P2DIR |= CK | DA; P2OUT &= ~CK;
  delay_ms(20);

  // reset del controller: alto, basso, alto (routine 0xE4F6)
  P4OUT |= RST;  delay_ms(20);
  P4OUT &= ~RST; delay_ms(20);
  P4OUT |= RST;  delay_ms(20);

  cmd(0x12); delay_ms(10); wait_busy();      // reset software

  // inizializzazione identica all'originale (routine 0xD438)
  cmd(0x01); dat(0xF9); dat(0x00);
  cmd(0x3A); dat(0x06);
  cmd(0x3B); dat(0x0B);
  cmd(0x11); dat(0x03);
  cmd(0x44); dat(0x00); dat(0x0F);
  cmd(0x45); dat(0x00); dat(0xF9);
  cmd(0x2C); dat(0x79);
  cmd(0x3C); dat(0x33);
  cmd(0x32); for (uint8_t i = 0; i < 30; i++) dat(lut_full[i]);
  cmd(0x21); dat(0x83);

  // scrittura immagine
  cmd(0x4E); dat(0x00);
  cmd(0x4F); dat(0x00);
  cmd(0x24);
  for (unsigned int i = 0; i < 4000; i++) dat(IMG[i]);

  // aggiornamento schermo
  cmd(0x22); dat(0xC7);
  cmd(0x20);
  delay_ms(10);
  wait_busy();

  cmd(0x10); dat(0x01);        // deep sleep del controller
  delay_ms(10);
  P4OUT |= POW;                // spegne l'alimentazione dello schermo
  azzeraFlag();

  for (;;) __bis_SR_register(LPM4_bits);   // dorme per sempre
}
