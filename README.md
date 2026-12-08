# Hanshow e-ink price tag hack: reprogram the MSP430G2755 with an ESP32 over Spy-Bi-Wire (no LaunchPad) and send images over WiFi

Reuse a **Hanshow Stellar** supermarket electronic shelf label (ESL) — board **HS_EL5102-0_V2-4**, **2.13" 250×122 e-paper (HINK-E0213A04)**, **MSP430G2755** MCU, **A7106** radio — as a personal WiFi e-ink display.

There is **no TI LaunchPad / MSP-FET**. An **ESP32-S3 Super Mini** bit-bangs TI's **Spy-Bi-Wire (SBW)** protocol over 2 wires to read, erase and write the MSP430 flash. It stays attached to the tag and serves a phone web page where you draw or upload an image, which it then writes onto the e-paper.

> 🇮🇹 Versione italiana in fondo alla pagina.

**Keywords:** Hanshow ESL hack, electronic shelf label reuse, e-paper price tag custom firmware, MSP430 Spy-Bi-Wire ESP32, program MSP430 without LaunchPad, SBW bit-bang ESP32-S3, MSP430G2755 flash dump, SLAU320 Replicator430 port, IL3895 / SSD1608 2.13" e-ink.

![ESP32-S3 mounted on the tag](images/esp32s3_mounted.jpg)

---

## What works

- ✅ Reading the MSP430 JTAG ID (0x89) and fuse state over SBW from an ESP32-S3
- ✅ Full flash dump (backup of the original Hanshow firmware)
- ✅ Mass erase plus writing our own MSP430 firmware, keeping the **Info A DCO calibration**
- ✅ Custom MSP430 firmware that drives the e-paper (black text on white, not mirrored)
- ✅ The ESP32-S3 serves a WiFi website: simulated screen; move, resize and rotate images and text with touch; emoji; freehand drawing and eraser; photo brightness and contrast with dithering; portrait mode; up to 5 saved WiFi networks
- ✅ No screen redraw when the ESP32 powers up. The panel refreshes only when a new image is sent.

## Wiring (only 4 wires)

| ESP32-S3 Super Mini | Tag test pad | MSP430 function |
|---|---|---|
| 3V3 | VCC | power. Remove the coin cells, **never 5 V** |
| GND | GND | ground |
| GPIO1 | TEST | SBWTCK |
| GPIO2 | NRST | SBWTDIO (RST/NMI, **QFN pin 5**) |

On the ESP32-S3, use GPIOs **below 32** (the fast `GPIO_OUT_W1TS_REG` registers only cover 0–31) and avoid GPIO26 and higher, which connect to flash and PSRAM.

![Back pads of HS_EL5102](images/back_pads_EL5102.jpg)

> ⚠️ **Lesson learned (I destroyed one tag this way):** the NRST test pad is tiny and lifts off easily. **Fix every wire with hot glue right after soldering**, so cable movement never pulls on a pad. If the pad tears off, the only other access to RST is the trace or **pin 5 of the QFN-40 chip**. See [`images/msp430_pin5_rst.jpg`](images/msp430_pin5_rst.jpg). Pin 4 is DVSS (ground), which is a quick way to check that you are counting the pins correctly.

## Board pinout (EL5102, found by disassembling the original firmware)

| Signal | MSP430 pin | Notes |
|---|---|---|
| EPD SPI clock | P2.3 | bit-banged |
| EPD SPI data | P2.4 | |
| EPD CS | P3.7 | |
| EPD D/C | P3.6 | high = data |
| EPD RST | P4.7 | pulse high-low-high |
| EPD BUSY | P4.6 | active **high** |
| EPD power | P4.5 | **low = on** |
| (unknown) | P4.4 | set high at init |

The original firmware has a bootloader at 0xF000, app vectors at 0xEFE0 and the reset vector at 0xF212. The `CK/DA/CS` pads on the back are **not** the e-paper bus.

## Spy-Bi-Wire from an ESP32: the details that matter

The SBW code is a port of TI **SLAU320 "Replicator430"** (SBW version). Things that cost hours:

- **Correct JTAG IR codes** (the bit-reversed values seen in some code produced an all-zero dump):

  | Instruction | Code |
  |---|---|
  | CNTRL_SIG_16BIT | 0xC8 |
  | CNTRL_SIG_CAPTURE | 0x28 |
  | CNTRL_SIG_RELEASE | 0xA8 |
  | DATA_16BIT | 0x82 |
  | ADDR_16BIT | 0xC1 |
  | ADDR_CAPTURE | 0x21 |
  | DATA_TO_ADDR | 0xA1 |
  | BYPASS | 0xFF |

- **Timing:** SBW_DELAY is about 400 ns, computed from the real CPU clock with `ESP.getCycleCount()` rather than estimated. The SBWTCK low phase must stay **under 7 µs**, or the chip leaves SBW mode, so interrupts are disabled per chunk.
- **Entry sequence:** use the reference sequence faithfully, including the fuse-check sequence and the 60 µs delays.
- **Flash timing:** TCLK strobes at about 350 kHz.

  | Operation | Value |
  |---|---|
  | Mass erase | `ERASE_MAIN` 0xA504, 10600 strobes |
  | Segment erase | 0xA502, 4820 strobes |
  | Word write | 35 strobes |
  | FCTL3 | `0xA500`, keeps Info A locked |

- **Chip IDs:** JTAG ID 0x89 and Device ID 0x2955. The CPU is a plain 430 (not 430X). Main flash spans 0x8000–0xFFFF and info memory 0x1000–0x10FF. **Never erase Info A**: CALBC1_1MHZ is at 0x10FF and CALDCO_1MHZ at 0x10FE.
- **Big HTTP downloads:** the Arduino `WebServer` String breaks at about 65 KB. Stream with `setContentLength(CONTENT_LENGTH_UNKNOWN)` and `sendContent()`.

## E-paper (IL3895 / SSD1608-like, same as GxEPD2 2.13")

Init sequence:

```
01 F9 00 · 3A 06 · 3B 0B · 11 03 · 44 00 0F · 45 00 F9 · 2C 79 · 3C 33 · 32 <30-byte LUT> · 21 83
```

To draw, send `4E 00`, `4F 00`, then `24` followed by 4000 bytes. To refresh, send `22 C7` and then `20`, and wait for BUSY. Deep sleep is `10 01`.

**Image format:** 250 RAM rows × 16 bytes. Landscape column `c` maps to RAM row `y` through `c = 249 − y`. Each byte holds 8 of the 122 rows, MSB first. **Bit 1 = black.** Get this wrong and you see the first result in [`images/first_test_mirrored.jpg`](images/first_test_mirrored.jpg): inverted and mirrored.

## How the final system works

1. The ESP32-S3 checks the Device ID (0x2955). If our MSP430 firmware is not present, it installs it with a mass erase and write, then verifies.
2. When you send an image from the web page, the ESP32 erases segments 0xE000–0xEFFF, writes the 4000-byte image plus a flag word `0xA55A` at 0xEFA0, verifies, and releases the chip.
3. The MSP430 boots. If the flag is set, it draws the image, deep-sleeps the panel, clears the flag in its own flash, and enters LPM4. If the flag is not set, it goes straight to LPM4. Plugging in the ESP32 therefore does not redraw the screen.

## Repository contents

| Path | What it is |
|---|---|
| `esp32/SBW_test/` | First step: read the JTAG ID and fuse over SBW (read-only) |
| `esp32/MSP430_dump/` | Full flash dump over SBW, downloaded via WiFi (read-only) |
| `esp32/MSP430_flash/` | Erase and flash the test firmware. Asks for "SI" before erasing |
| `esp32/Cartellino_WiFi/` | **Final sketch:** WiFi web editor + SBW image writer + auto-install of the MSP430 firmware |
| `msp430-firmware/main.c` | MSP430 firmware (msp430-gcc), ~670 bytes |
| `msp430-firmware/fw.hex` | Prebuilt firmware |
| `tools/dis430.py` | Tiny MSP430 disassembler used to find the pins |

The original Hanshow firmware dump is **not** included, because it is proprietary. Make your own backup with `MSP430_dump` before erasing anything.

Build the MSP430 firmware with TI msp430-gcc:

```
msp430-elf-gcc -mmcu=msp430g2755 -Os -o fw.elf main.c
```

Note that the old `MSP430_dump` and `SBW_test` sketches use GPIO4/5, while the final one uses GPIO1/2.

## Next steps / ideas

- Battery operation. The plan is a 602025 LiPo with protection, a TP4056 charger, an SS14 diode into the 5V pin, and the ESP32 in deep sleep woken by a **magnet on the tag's reed switch**. On wake it checks **Telegram**, updates the screen, and reports the battery % from a 2×1 MΩ divider.
- An ESP32-C3 or C6 would work just as well and is cheaper.
- A 3D-printed slim case with a honeycomb back.

## Credits and license

- SBW routines are ported from TI SLAU320 Replicator430 (BSD-3-Clause, © Texas Instruments). The RP2040 port in terjeio/GRBL_MPG_DRO_BoosterPack served as reference.
- E-paper init and LUT are the same as the well-known GxEPD2 2.13" panels.
- The rest of the code is MIT. Use it at your own risk: flashing erases the original firmware **permanently**.

---

## 🇮🇹 In italiano

Come riutilizzare un **cartellino elettronico Hanshow** (etichetta e-ink da supermercato, scheda HS_EL5102, MSP430G2755) **senza LaunchPad**. Un **ESP32-S3 Super Mini** programma l'MSP430 via **Spy-Bi-Wire** con soli 4 fili (3V3→VCC, GND→GND, GPIO1→TEST, GPIO2→NRST). Poi resta attaccato e crea un sito WiFi dove disegni o carichi un'immagine, che compare sullo schermo e-ink.

**Consiglio più importante:** il pad NRST è minuscolo e si stacca facilmente. Blocca ogni filo con la **colla a caldo** subito dopo averlo saldato. Io così ho perso un cartellino: si è staccato il pad, poi la pista, e alla fine il piedino 5 del chip.

Tutti i dettagli tecnici (codici JTAG corretti, tempi SBW, piedinatura della scheda, sequenza di init dello schermo, formato dell'immagine) sono nella parte inglese qui sopra.
