/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* NoSBand: standalone ESP-IDF receive-only CCSDS 131.0-B-4 S-Band spacecraft
 * telemetry receiver on bare ESP32-S3 (2200-2290 MHz & 2400-2450 MHz). */
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_sdr/esp_sdr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "ccsds_phy.h"
#include "ccsds_tables.h"

#define NSB_CMD_MAX   96U
#define NSB_WIN_SAMPS 16380U

static ccsds_ws_t *g_ws;
static int16_t *g_iq;
static uint32_t g_captures;
static uint32_t g_hits;

static bool alloc_buffers(void)
{
    g_ws = (ccsds_ws_t *)heap_caps_malloc(sizeof(*g_ws), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!g_ws) {
        g_ws = (ccsds_ws_t *)heap_caps_malloc(sizeof(*g_ws), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    g_iq = (int16_t *)heap_caps_malloc((size_t)NSB_WIN_SAMPS * 2U * sizeof(int16_t),
                                       MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!g_iq) {
        g_iq = (int16_t *)heap_caps_malloc((size_t)NSB_WIN_SAMPS * 2U * sizeof(int16_t),
                                           MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    return (g_ws != NULL && g_iq != NULL);
}

static size_t capture_unpack(void)
{
    struct esp_sdr_rx_burst burst = {0};
    if (esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, NSB_WIN_SAMPS, &burst, 0U, 0U, NULL) != 0 ||
        !burst.words || burst.count < 1024U) {
        return 0U;
    }
    g_captures++;
    size_t n = (burst.count < NSB_WIN_SAMPS) ? burst.count : NSB_WIN_SAMPS;
    for (size_t i = 0U; i < n; i++) {
        uint32_t w = burst.words[i];
        g_iq[2U * i]      = esp_sdr_rx_i(w);
        g_iq[2U * i + 1U] = esp_sdr_rx_q(w);
    }
    return n;
}

static void print_frame(uint32_t lo_mhz, const ccsds_frame_t *f)
{
    printf("{\"type\":\"ccsds_tm\",\"freq_mhz\":%.2f,\"scid\":%u,\"vcid\":%u"
           ",\"ver\":%u,\"mcfc\":%u,\"vcfc\":%u,\"ocf\":%d,\"vit\":%d"
           ",\"inv\":%d,\"asm_err\":%ld,\"cfo_hz\":%.0f,\"snr_db\":%.1f,\"len\":%u,\"hex\":\"",
           (double)lo_mhz + (double)f->if_hz * 1e-6,
           (unsigned)f->scid, (unsigned)f->vcid, (unsigned)f->tf_version,
           (unsigned)f->mcfc, (unsigned)f->vcfc, f->ocf_flag ? 1 : 0,
           f->viterbi_used ? 1 : 0, f->inverted_phase ? 1 : 0,
           (long)f->bit_errors_asm, (double)f->cfo_hz, (double)f->snr_db,
           (unsigned)f->frame_len);
    for (uint16_t i = 0U; i < f->frame_len && i < 64U; i++) {
        printf("%02x", f->frame[i]);
    }
    printf("\"}\n");
    g_hits++;
}

static void scan_range(uint32_t start_mhz, uint32_t end_mhz, uint32_t step_mhz,
                       uint32_t sym_rate_hz, uint16_t frame_len, bool conv, bool rand_en)
{
    const float if_grid[3] = { 0.0f, -2.0e6f, 2.0e6f };
    ccsds_frame_t f;
    int64_t t0 = esp_timer_get_time();
    uint32_t hits = 0U;
    printf("[CCSDS] Sweeping %" PRIu32 "..%" PRIu32 " MHz (sym=%" PRIu32 " Hz, vit=%d, len=%u)...\n",
           start_mhz, end_mhz, sym_rate_hz, conv ? 1 : 0, (unsigned)frame_len);
    for (uint32_t mhz = start_mhz; mhz <= end_mhz; mhz += step_mhz) {
        if (esp_sdr_set_freq(mhz) != 0) {
            continue;
        }
        size_t n = capture_unpack();
        if (n < 1024U) {
            continue;
        }
        for (size_t g = 0U; g < 3U; g++) {
            ccsds_cfg_t cfg = {
                .if_hz = if_grid[g],
                .sym_rate_hz = sym_rate_hz,
                .frame_len_bytes = frame_len,
                .conv_encoded = conv,
                .randomized = rand_en
            };
            if (ccsds_rx_decode_16m(g_iq, n, &cfg, g_ws, &f)) {
                print_frame(mhz, &f);
                hits++;
                break;
            }
        }
        vTaskDelay(1);
    }
    int64_t ms = (esp_timer_get_time() - t0) / 1000LL;
    printf("[CCSDS] Sweep done: %" PRIu32 " hit(s) in %" PRId64 " ms\n", hits, ms);
}

static void dispatch_cmd(char *line)
{
    while (*line == ' ') line++;
    if (*line == '\0' || strcmp(line, "help") == 0) {
        printf("commands: sband | amsat | freq <MHz> [sym_hz] [len] [vit 0|1] | status | help\n");
    } else if (strcmp(line, "sband") == 0) {
        scan_range(2200U, 2290U, 6U, 1000000U, 40U, true, true);
    } else if (strcmp(line, "amsat") == 0) {
        scan_range(2400U, 2450U, 6U, 1000000U, 40U, true, true);
    } else if (strncmp(line, "freq ", 5U) == 0) {
        uint32_t mhz = 2245U, sym = 1000000U;
        unsigned len = 40U, vit = 1U;
        if (sscanf(line + 5, "%" PRIu32 " %" PRIu32 " %u %u", &mhz, &sym, &len, &vit) >= 1 &&
            mhz >= 1842U && mhz <= 2651U && len >= 8U && len <= CCSDS_MAX_FRAME_LEN) {
            scan_range(mhz, mhz, 1U, sym, (uint16_t)len, vit != 0U, true);
        } else {
            printf("usage: freq <1842..2651> [sym_hz] [8..255] [0|1]\n");
        }
    } else if (strcmp(line, "status") == 0) {
        printf("[STATUS] ready=%d freq=%" PRIu32 " MHz ws=%u B caps=%" PRIu32 " hits=%" PRIu32 "\n",
               esp_sdr_ready ? 1 : 0, esp_sdr_get_freq(),
               (unsigned)sizeof(*g_ws), g_captures, g_hits);
    } else {
        printf("unknown command: %s\n", line);
    }
}

void app_main(void)
{
    printf("\n=== NoSBand (RX-Only CCSDS 131.0-B-4 S-Band Telemetry, 1842-2651 MHz) ===\n");
    if (!alloc_buffers()) {
        printf("[ERR] buffer allocation failed\n");
        return;
    }
    int rc = esp_sdr_init();
    if (rc != 0) {
        printf("[ERR] esp_sdr_init failed: %d\n", rc);
        return;
    }
    esp_sdr_rx_set_gain(ESP_SDR_RX_GAIN_AUTO);
    esp_sdr_rx_set_lpf(ESP_SDR_RX_LPF_AUTO);
    printf("commands: sband | amsat | freq <MHz> [sym_hz] [len] [vit 0|1] | status | help\n> ");
    fflush(stdout);

    char cmd[NSB_CMD_MAX];
    size_t pos = 0U;
    for (;;) {
        int ch = getchar();
        if (ch == EOF) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            if (pos > 0U) {
                cmd[pos] = '\0';
                putchar('\n');
                dispatch_cmd(cmd);
                pos = 0U;
            }
            printf("> ");
            fflush(stdout);
        } else if (pos + 1U < NSB_CMD_MAX) {
            cmd[pos++] = (char)ch;
        }
    }
}
