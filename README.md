# NoSBand

**Receive-only, modemless CCSDS 131.0-B-4 S-Band spacecraft telemetry receiver on a bare ESP32-S3.**

Using the ESP32-S3's raw Wi-Fi ADC (`esp_sdr`) and alternate 5/6 LO divider (`1842–2651 MHz` tuning range), **NoSBand** tunes directly across **2200–2290 MHz** (Earth-Exploration / CubeSat / NASA DSN S-Band) and **2400–2450 MHz** (Amateur Satellite S-Band) with zero external SDR hardware and zero transmit code linked (`no_tx.cmake` post-build symbol guard).

## Standard Compliance (CCSDS 131.0-B-4 Blue Book)

- **Attached Sync Marker (ASM):** `0x1ACFFC1D` (tolerates up to 3 bit errors + handles 180° BPSK ambiguity).
- **Pseudo-Randomizer (§10):** 255-byte periodic LFSR `x^8 + x^7 + x^5 + x^3 + 1`, seed `0xFF` (verified against golden prefix `FF 48 0E C0 9A 0D 70 BC`).
- **Convolutional FEC (§3):** 64-state soft-decision **`r=1/2, K=7` Viterbi** (`G1 = 171_8`, `G2 = 133_8` inverted), probing both G1/G2 alignments and both 180° polarities.
- **Carrier/Timing Recovery:** 2nd-order BPSK Costas loop + 4-phase quarter-symbol timing sweep.
- **Framing & Integrity:** TM Transfer Frame primary header (`ver`, `SCID`, `VCID`, `OCF`, `MCFC`, `VCFC`) + CRC-16-CCITT FECF (`0x1021`, init `0xFFFF`).
- **Note on link budget:** A bare ESP32-S3 PCB antenna will not close a live orbital link; pair with a directional S-Band dish/helix + LNA (no mixer/downconverter needed!).

## Architecture (Zero Heap, Zero `.bss`, `608 B` Max Stack)

- `main/ccsds/ccsds_tables.{h,c}`: CCSDS PN generator/derandomizer, CRC-16-CCITT, TM header parser, 7-bit parity.
- `main/ccsds/ccsds_phy.{h,c}`: Costas BPSK demodulator, 64-state soft Viterbi decoder, ASM matcher, host-only RF synthesizer (`#ifndef CCSDS_RX_ONLY`).
- Workspace (`ccsds_ws_t`): `22,783 B`.

## Verification Results

### Host Test Suite (`cc -std=c11 -O2 -Wall -Wextra -Werror`)
- Unit tests: **PASS** (exact golden PN bytes `FF 48 0E C0 9A 0D 70 BC`, CRC-16, TM header unpack).
- RF E2E (16 MS/s 11-bit signed int IQ):
  - Uncoded BPSK 1 Msps (+8 kHz CFO, 166° phase flip): **PASS** (`inv=1`, `scid=0x2b4`, `cfo=7454 Hz`, `snr=27.2 dB`).
  - Viterbi `r=1/2 K=7` 1 Msps (+10 kHz CFO, +2 MHz IF): **PASS** (`vit=1`, `scid=0x2b4`, `asm_err=0`, `snr=16.3 dB`).
  - Low-SNR FEC rescue (`sigma=340`): **Uncoded `0/10` → Soft Viterbi `10/10`**.
- Delta #27 fault injections: **5/5 PASS**.

### Xtensa ESP32-S3 Audit (`-Os -DCCSDS_RX_ONLY -Wall -Wextra -Werror -fstack-usage`)
- Max stack frame: **`608 B`** (`ccsds_viterbi_decode`), `288 B` (`ccsds_derandomize`), `144 B` (`ccsds_rx_decode_16m`).
- Forbidden symbols (`synth` / `malloc` / `calloc` / `free`): **NONE**.
- Standalone ESP-IDF v6.1.1 build: `nosband.bin` **`0x341b0` (`213,424 B`)**, `95%` free in 4 MB app partition, `no_tx.cmake` **PASS** (zero TX symbols).

## Build & Run

```bash
source /path/to/esp-idf-v6.1.1/export.sh
idf.py set-target esp32s3
idf.py build
```

Serial CLI commands: `sband`, `amsat`, `freq <1842..2651> [sym_hz] [len] [0|1]`, `status`, `help`.

## License

AGPL-3.0-or-later (matching `esp_sdr` / `NoDroneID`).
