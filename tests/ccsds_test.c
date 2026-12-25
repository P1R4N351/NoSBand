#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <assert.h>

#include "../main/ccsds/ccsds_tables.h"
#include "../main/ccsds/ccsds_phy.h"

static ccsds_ws_t g_ws;
static int16_t g_iq[2U * 16380U];

static uint32_t t_rng(uint32_t *st) {
    uint32_t x = *st;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    *st = x;
    return x;
}

static float t_randn(uint32_t *st) {
    float u1 = ((float)(t_rng(st) & 0xFFFFFFU) + 1.0f) / 16777217.0f;
    float u2 = ((float)(t_rng(st) & 0xFFFFFFU) + 1.0f) / 16777217.0f;
    return sqrtf(-2.0f * logf(u1)) * cosf(6.283185307f * u2);
}

static void make_tm_frame(uint8_t *out, uint16_t len_with_crc, uint16_t scid, uint8_t vcid, uint8_t mcfc) {
    memset(out, 0, len_with_crc);
    out[0] = (uint8_t)((scid >> 4) & 0x3FU); /* ver=0 */
    out[1] = (uint8_t)(((scid & 0x0FU) << 4) | ((vcid & 0x07U) << 1) | 1U);
    out[2] = mcfc;
    out[3] = (uint8_t)(mcfc + 1U);
    const char *msg = "PIRANESI-CCSDS-SBAND";
    size_t ml = strlen(msg);
    if (ml + 8U < len_with_crc) {
        memcpy(out + 6U, msg, ml);
    }
    uint16_t crc = ccsds_crc16(out, (size_t)(len_with_crc - 2U));
    out[len_with_crc - 2U] = (uint8_t)(crc >> 8);
    out[len_with_crc - 1U] = (uint8_t)(crc & 0xFFU);
}

static void test_units(void) {
    /* CCSDS 131.0-B-4 Sec 10 golden pseudo-randomizer bytes */
    uint8_t pn[CCSDS_PN_PERIOD];
    ccsds_pn_generate(pn);
    const uint8_t golden[8] = { 0xFFU, 0x48U, 0x0EU, 0xC0U, 0x9AU, 0x0DU, 0x70U, 0xBCU };
    assert(memcmp(pn, golden, 8U) == 0);

    uint8_t frame[40];
    make_tm_frame(frame, 40U, 0x1A5U, 3U, 77U);
    ccsds_frame_t f;
    assert(ccsds_parse_tm_frame(frame, 40U, &f));
    assert(f.tf_version == 0U && f.scid == 0x1A5U && f.vcid == 3U && f.ocf_flag && f.mcfc == 77U);
    frame[10] ^= 0x80U;
    assert(!ccsds_parse_tm_frame(frame, 40U, &f));

    printf("[PASS] unit tests (sizeof(ccsds_ws_t) = %zu B, PN golden OK)\n", sizeof(ccsds_ws_t));
}

static void test_rf_e2e(void) {
    uint8_t frame[40];
    make_tm_frame(frame, 40U, 0x2B4U, 2U, 42U);
    ccsds_frame_t res;

    /* 1. Uncoded BPSK 1 Msps, randomized, phase=2.9 rad (near 180 deg flip!), CFO +8 kHz */
    size_t n = ccsds_synth_16m(frame, 40U, 1000000U, false, true,
                               400U, 0.0f, 8000.0f, 2.9f, 200.0f, 30.0f, 0x11U, g_iq, 16380U);
    ccsds_cfg_t cfg = { .if_hz = 0.0f, .sym_rate_hz = 1000000U, .frame_len_bytes = 40U,
                        .conv_encoded = false, .randomized = true };
    bool ok = ccsds_rx_decode_16m(g_iq, n, &cfg, &g_ws, &res);
    printf("  Uncoded BPSK 1Msps (+8kHz, 166deg): ok=%d inv=%d scid=0x%03x cfo=%.0fHz snr=%.1fdB\n",
           ok, res.inverted_phase, res.scid, res.cfo_hz, res.snr_db);
    assert(ok && res.scid == 0x2B4U && res.vcid == 2U && res.mcfc == 42U);

    /* 2. CCSDS r=1/2 K=7 Viterbi BPSK 1 Msps, randomized, CFO +10 kHz, off-DC +2 MHz IF */
    n = ccsds_synth_16m(frame, 40U, 1000000U, true, true,
                        320U, 2.0e6f, 10000.0f, 0.7f, 200.0f, 120.0f, 0x22U, g_iq, 16380U);
    cfg.if_hz = 2.0e6f; cfg.conv_encoded = true;
    ok = ccsds_rx_decode_16m(g_iq, n, &cfg, &g_ws, &res);
    printf("  Viterbi r=1/2 K=7 1Msps (+2MHz IF): ok=%d vit=%d scid=0x%03x cfo=%.0fHz snr=%.1fdB asm_err=%d\n",
           ok, res.viterbi_used, res.scid, res.cfo_hz, res.snr_db, res.bit_errors_asm);
    assert(ok && res.viterbi_used && res.scid == 0x2B4U && res.mcfc == 42U);

    /* 3. Viterbi FEC rescue under heavy AWGN (sigma=340 -> uncoded fails, Viterbi rescues!) */
    int uncod_ok = 0, vit_ok = 0;
    for (int trial = 0; trial < 10; trial++) {
        size_t nu = ccsds_synth_16m(frame, 40U, 1000000U, false, true,
                                    320U, 0.0f, 3000.0f, 0.3f, 140.0f, 340.0f, (uint32_t)(0x500 + trial), g_iq, 16380U);
        ccsds_cfg_t cu = { .if_hz = 0.0f, .sym_rate_hz = 1000000U, .frame_len_bytes = 40U,
                           .conv_encoded = false, .randomized = true };
        if (ccsds_rx_decode_16m(g_iq, nu, &cu, &g_ws, &res)) uncod_ok++;

        size_t nv = ccsds_synth_16m(frame, 40U, 1000000U, true, true,
                                    320U, 0.0f, 3000.0f, 0.3f, 140.0f, 340.0f, (uint32_t)(0x500 + trial), g_iq, 16380U);
        ccsds_cfg_t cv = { .if_hz = 0.0f, .sym_rate_hz = 1000000U, .frame_len_bytes = 40U,
                           .conv_encoded = true, .randomized = true };
        if (ccsds_rx_decode_16m(g_iq, nv, &cv, &g_ws, &res)) vit_ok++;
    }
    printf("  Low-SNR FEC rescue (sigma=340):     Uncoded=%d/10  Viterbi=%d/10\n", uncod_ok, vit_ok);
    assert(vit_ok > uncod_ok);
    printf("[PASS] CCSDS S-Band RF E2E + Viterbi FEC gain tests\n");
}

static void test_fault_injections(void) {
    ccsds_cfg_t cfg = { .if_hz = 0.0f, .sym_rate_hz = 1000000U, .frame_len_bytes = 40U,
                        .conv_encoded = true, .randomized = true };
    ccsds_frame_t res;
    /* 1. NULL / short */
    assert(!ccsds_rx_decode_16m(NULL, 16380U, &cfg, &g_ws, &res));
    assert(!ccsds_rx_decode_16m(g_iq, 100U, &cfg, &g_ws, &res));
    /* 2. All zeros */
    memset(g_iq, 0, sizeof(g_iq));
    assert(!ccsds_rx_decode_16m(g_iq, 16380U, &cfg, &g_ws, &res));
    /* 3. Pure noise */
    uint32_t rng = 0xDEADBEEFU;
    for (size_t k = 0U; k < 2U * 16380U; k++) g_iq[k] = (int16_t)(180.0f * t_randn(&rng));
    assert(!ccsds_rx_decode_16m(g_iq, 16380U, &cfg, &g_ws, &res));
    /* 4. Invalid frame len */
    cfg.frame_len_bytes = 4U;
    assert(!ccsds_rx_decode_16m(g_iq, 16380U, &cfg, &g_ws, &res));
    /* 5. Corrupt FECF */
    uint8_t frame[40];
    make_tm_frame(frame, 40U, 0x111U, 0U, 1U);
    frame[39] ^= 0xFFU;
    assert(!ccsds_parse_tm_frame(frame, 40U, &res));
    printf("[PASS] 5/5 Delta #27 fault injections\n");
}

int main(void) {
    printf("=== NoSBand (CCSDS 131.0-B-4) Host Verification Suite ===\n");
    test_units();
    test_rf_e2e();
    test_fault_injections();
    printf("ALL CCSDS TESTS PASSED\n");
    return 0;
}
