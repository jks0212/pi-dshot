/*
 * MIT License
 *
 * Copyright (c) 2026 ksjo
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#include <stddef.h>
#include "dshot_telem.h"

static const uint8_t s_gcr_enc[16] = {
    0x19, 0x1B, 0x12, 0x13, 0x1D, 0x15, 0x16, 0x17,
    0x1A, 0x09, 0x0A, 0x0B, 0x1E, 0x0D, 0x0E, 0x0F,
};

/* 5-bit code -> nibble, 0xFF = not a code */
static const uint8_t s_gcr_dec[32] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0x09, 0x0A, 0x0B, 0xFF, 0x0D, 0x0E, 0x0F,
    0xFF, 0xFF, 0x02, 0x03, 0xFF, 0x05, 0x06, 0x07,
    0xFF, 0x00, 0x08, 0x01, 0xFF, 0x04, 0x0C, 0xFF,
};

uint16_t dshot_frame_bidir(uint16_t value, bool telemetry_request)
{
    uint16_t packet = (uint16_t)(((value & 0x7FF) << 1) | (telemetry_request ? 1 : 0));
    uint16_t crc    = (uint16_t)((~(packet ^ (packet >> 4) ^ (packet >> 8))) & 0x0F);
    return (uint16_t)((packet << 4) | crc);
}

uint16_t dshot_telem_word(uint16_t data12)
{
    data12 &= 0xFFF;
    uint16_t crc = (uint16_t)((~(data12 ^ (data12 >> 4) ^ (data12 >> 8))) & 0x0F);
    return (uint16_t)((data12 << 4) | crc);
}

/* Nibble i (from the low end) becomes 5-bit group i (from the low end). */
uint32_t dshot_telem_gcr(uint16_t word)
{
    uint32_t g = 0;
    for (int i = 0; i < 4; i++)
        g |= (uint32_t)s_gcr_enc[(word >> (4 * i)) & 0xF] << (5 * i);
    return g;
}

/*
 * On the wire the reply is a 21-bit pattern v whose 1s mark the bit slots
 * that begin with a level change: slot 20 is the start bit (idle high ->
 * low, always a change) and slots 19-0 are the GCR code itself. Checked
 * against Bluejay 0.21 on 2026-11-30: a stopped motor answers with runs of
 * 2,1,1,1,2,1,1,1,2,1,1,1,1,1,3,1 bits, which is GCR 0x7BDF9 = 0xFFF0.
 */
uint32_t dshot_telem_levels(uint32_t gcr20)
{
    uint32_t v = (1u << 20) | (gcr20 & 0xFFFFFu);
    uint32_t level = 1, out = 0;
    for (int i = 20; i >= 0; i--) {
        if ((v >> i) & 1u) level ^= 1u;
        out |= level << i;
    }
    return out;
}

int dshot_telem_decode_gcr(uint32_t gcr20, DshotTelem *out)
{
    uint16_t word = 0;
    for (int i = 0; i < 4; i++) {
        uint8_t nib = s_gcr_dec[(gcr20 >> (5 * i)) & 0x1F];
        if (nib == 0xFF) return DSHOT_TELEM_BAD_GCR;
        word |= (uint16_t)nib << (4 * i);
    }

    uint16_t sum = (uint16_t)(word ^ (word >> 8));
    sum ^= sum >> 4;
    if ((sum & 0xF) != 0xF) return DSHOT_TELEM_BAD_CRC;

    uint16_t d = word >> 4;
    DshotTelem t = { 0 };
    t.data12 = d;
    if ((d & 0x100) == 0 && (d >> 9) != 0) {
        t.kind      = DSHOT_TELEM_EDT;
        t.edt_type  = d >> 8;
        t.edt_value = d & 0xFF;
    } else {
        t.kind = DSHOT_TELEM_ERPM;
        if (d != 0xFFF) {
            t.period_us = (uint32_t)(d & 0x1FF) << (d >> 9);
            if (t.period_us) t.erpm = 60000000u / t.period_us;
        }
    }
    if (out) *out = t;
    return DSHOT_TELEM_OK;
}

/* Run lengths in bits from edge positions, with a given bit time. Returns
 * the 21-bit edge pattern, or 0 when the edges do not add up to a reply. */
static uint32_t s_pattern(const int *edge, int n_edge, double sample_ns,
                          double bit_ns)
{
    uint32_t v    = 0;
    int      bits = 0;
    for (int k = 1; k < n_edge; k++) {
        double len_bits = (edge[k] - edge[k - 1]) * sample_ns / bit_ns;
        int    len      = (int)(len_bits + 0.5);
        if (len < 1) len = 1;
        bits += len;
        if (bits > DSHOT_TELEM_BITS) return 0;
        v = (v << len) | (1u << (len - 1));
    }
    /* A reply that ends low closes with the edge back to idle, which then
     * makes up the 21 bits. One that ends high has no closing edge: the last
     * run is whatever is left. */
    int rest = DSHOT_TELEM_BITS - bits;
    if (rest == 0) return v;
    if (rest < 1) return 0;
    v = (v << rest) | (1u << (rest - 1));
    return v;
}

#define MAX_EDGES  (DSHOT_TELEM_BITS + 2)

int dshot_telem_decode_samples(const uint8_t *level, int n, double sample_ns,
                               double bit_ns, DshotTelem *out)
{
    if (!level || n < 2 || sample_ns <= 0 || bit_ns <= 0)
        return DSHOT_TELEM_NO_REPLY;

    int i0 = -1;
    for (int i = 1; i < n; i++) {
        if (level[i - 1] && !level[i]) { i0 = i; break; }
    }
    if (i0 < 0) return DSHOT_TELEM_NO_REPLY;

    /* Edges inside one reply: 21 bits and the edge back to idle, with room
     * for an ESC clock a few percent slow. */
    int edge[MAX_EDGES];
    int n_edge = 0;
    edge[n_edge++] = i0;
    int end = i0 + (int)((DSHOT_TELEM_BITS + 2.0) * bit_ns / sample_ns + 0.5);
    if (end > n) end = n;
    for (int i = i0 + 1; i < end; i++) {
        if (level[i] != level[i - 1]) {
            if (n_edge == MAX_EDGES) return DSHOT_TELEM_BAD_LENGTH;
            edge[n_edge++] = i;
        }
    }
    if (n_edge < 2) return DSHOT_TELEM_BAD_LENGTH;

    /* The ESC clock runs a few percent off, and over a 3-bit run that can
     * round to the wrong length. Try the nominal bit time first, then a
     * little slower and faster; GCR and CRC reject a wrong guess. */
    static const double scale[] = { 1.0, 1.03, 0.97, 1.05, 0.95 };
    int rc = DSHOT_TELEM_BAD_LENGTH;
    for (unsigned s = 0; s < sizeof(scale) / sizeof(scale[0]); s++) {
        uint32_t v = s_pattern(edge, n_edge, sample_ns, bit_ns * scale[s]);
        if (!v) { rc = DSHOT_TELEM_BAD_LENGTH; continue; }
        uint32_t gcr = v & 0xFFFFFu;
        rc = dshot_telem_decode_gcr(gcr, out);
        if (rc == DSHOT_TELEM_OK) return rc;
    }
    return rc;
}
