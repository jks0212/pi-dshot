/*
 * dshot_bidir_bench — bench test of bidirectional DShot on the SMI.
 *
 * Sends inverted DShot frames at a fixed rate through dshot.h directly, lets
 * the DMA chain sample the ESC replies after each one, and decodes them.
 * Without an ESC it checks the plumbing instead: the frame on the pads (read
 * back through GPLEV), the pins resting high between frames, and the reply
 * window coming back on time.
 *
 *   sudo ./dshot_bidir_bench [options]
 *     -p 12,13,17,23   motor GPIOs (SMI data pins, GPIO 8-25)
 *     -k 300           DShot speed
 *     -r 4000          frames per second
 *     -n 8000          frames to send
 *     -t VALUE         DShot value to send (default 0 = MOTOR_STOP); the
 *                      run ends with a tenth of a second of MOTOR_STOP
 *     -c CH            DMA channel (default DSHOT_BIDIR_DMA_CHANNEL)
 *     -w US            let collect wait this long for a cycle still running
 *                      (DshotConfig.wait_ns; default 0)
 *     -X               print the first frame read back off the pads
 *     -a SEC           send MOTOR_STOP this long first, so the ESC arms and
 *                      switches to bidirectional before -t (default 2)
 *     -v               print every decoded reply of the first motors
 *     -R N             dump the raw reply window of motor 0 for N frames
 *     -D GPIO          pull this motor pin down instead of up (Pi 4 only), to
 *                      check that the reply window reads the pads
 *
 * ! -t above 47 spins the motors. Props off.
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sched.h>
#include <unistd.h>
#include <sys/mman.h>
#include <fcntl.h>
#include "dshot.h"
#include "dshot_telem.h"

#define READBACK_MAX 4096

static int64_t now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000000000LL + t.tv_nsec;
}

static void sleep_until(int64_t t_ns)
{
    struct timespec ts = { .tv_sec = t_ns / 1000000000LL, .tv_nsec = t_ns % 1000000000LL };
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
}

/* Read the frame back off the pads: poll GPLEV while it goes out, then
 * decode one pin from its low pulses (inverted DShot: a bit is a low pulse,
 * long for 1). The frame leaves during dshot_send(), so polling starts with
 * the first bit under way: its pulse is then cut short or already over, and
 * only the last 15 bits are known. *nbits says how many were read (15 or
 * 16). Returns the bits read, or -1. */
static int readback_frame(int gpio, int64_t bit_ns, uint32_t *lv, int64_t *ts, int n_max,
                          int *npolls, int *nbits)
{
    int n = 0;
    int64_t t0 = now_ns();
    while (n < n_max) {
        int64_t t = now_ns();
        lv[n] = dshot_read_pins();
        ts[n] = t;
        n++;
        if (t - t0 > 26 * bit_ns) break;
    }
    *npolls = n;
    *nbits  = 0;
    uint32_t mask = 1u << gpio;
    int bits = 0, frame = 0, i = 1;
    if (!(lv[0] & mask)) {                     /* first bit already low */
        while (i < n && !(lv[i] & mask)) i++;
    }
    int max_bits = (i > 1) ? 15 : 16;
    for (; i < n && bits < max_bits; i++) {
        if ((lv[i - 1] & mask) && !(lv[i] & mask)) {          /* falling */
            int j = i;
            while (j < n && !(lv[j] & mask)) j++;
            if (j >= n) return -1;
            int64_t low = ts[j] - ts[i];
            frame = (frame << 1) | (low * 2 > bit_ns ? 1 : 0);
            bits++;
            i = j;
        }
    }
    *nbits = bits;
    return bits >= 15 ? frame : -1;
}

int main(int argc, char **argv)
{
    int gpios[DSHOT_MAX_MOTORS] = { 12, 13, 17, 23 };
    int count = 4, kbit = 300, rate = 4000, frames = 8000, value = 0, verbose = 0, pulldown = -1, rawdump = 0;
    double arm_s = 2.0;
    int dma_ch = 0, show_rb = 0, wait_us = 0;
    char okmap[4][241];
    memset(okmap, 0, sizeof(okmap));
    int opt;
    while ((opt = getopt(argc, argv, "p:k:r:n:t:vD:R:a:c:w:X")) != -1) {
        switch (opt) {
        case 'p': {
            count = 0;
            for (char *s = strtok(optarg, ","); s && count < DSHOT_MAX_MOTORS; s = strtok(NULL, ","))
                gpios[count++] = atoi(s);
            break;
        }
        case 'k': kbit = atoi(optarg); break;
        case 'r': rate = atoi(optarg); break;
        case 'n': frames = atoi(optarg); break;
        case 't': value = atoi(optarg); break;
        case 'v': verbose = 1; break;
        case 'D': pulldown = atoi(optarg); break;
        case 'R': rawdump = atoi(optarg); break;
        case 'a': arm_s = atof(optarg); break;
        case 'c': dma_ch = atoi(optarg); break;
        case 'w': wait_us = atoi(optarg); break;
        case 'X': show_rb = 1; break;
        default:
            fprintf(stderr, "usage: %s [-p gpios] [-k kbit] [-r rate] [-n frames] [-t value] [-w us] [-v]\n", argv[0]);
            return 2;
        }
    }
    if (value < 0 || value > 2047) { fprintf(stderr, "value 0-2047\n"); return 2; }
    if (wait_us < 0) { fprintf(stderr, "-w takes microseconds\n"); return 2; }

    struct sched_param sp = { .sched_priority = 80 };
    if (sched_setscheduler(0, SCHED_FIFO, &sp) < 0) perror("sched_setscheduler");
    mlockall(MCL_CURRENT | MCL_FUTURE);

    DshotConfig cfg = { .kbit = kbit, .bidir = true, .dma_channel = dma_ch,
                        .wait_ns = wait_us * 1000 };
    if (dshot_init(gpios, count, &cfg) < 0) return 1;
    DshotInfo info;
    dshot_get_info(&info);
    if (1000000000LL / rate + wait_us * 1000LL < (int64_t)info.cycle_ns)
        printf("! %d/s is quicker than the %.1f us cycle: expect skipped frames\n",
               rate, info.cycle_ns / 1000.0);

    if (pulldown >= 0) {
        /* BCM2711 GPIO_PUP_PDN_CNTRL: 2 bits per pin, 10 = down */
        int fd = open("/dev/mem", O_RDWR | O_SYNC);
        volatile uint32_t *g = (fd < 0) ? MAP_FAILED :
            mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, fd, info.periph_base + 0x200000);
        if (g == MAP_FAILED) { perror("map gpio"); return 1; }
        int r = 0xE4 / 4 + pulldown / 16, sh = (pulldown % 16) * 2;
        g[r] = (g[r] & ~(3u << sh)) | (2u << sh);
        printf("GPIO%d pulled down\n", pulldown);
    }

    uint32_t pin_mask = 0;
    for (int m = 0; m < count; m++) pin_mask |= 1u << gpios[m];

    uint32_t lv0 = dshot_read_pins();
    printf("pins after init: %s (GPLEV 0x%08X)\n",
           (lv0 & pin_mask) == pin_mask ? "all high" : "NOT all high", (unsigned)(lv0 & pin_mask));

    static uint8_t level[DSHOT_MAX_MOTORS][DSHOT_REPLY_MAX];
    static uint32_t rb_lv[READBACK_MAX];
    static int64_t  rb_ts[READBACK_MAX];
    double sample_ns = info.reply_sample_ps / 1000.0;
    double bit_ns    = dshot_telem_bit_ns(kbit);

    int ok[DSHOT_MAX_MOTORS] = { 0 }, noreply[DSHOT_MAX_MOTORS] = { 0 }, bad[DSHOT_MAX_MOTORS] = { 0 };
    int edt[DSHOT_MAX_MOTORS] = { 0 };
    long low_samples[DSHOT_MAX_MOTORS] = { 0 }, all_samples = 0;
    int first_edge_min[DSHOT_MAX_MOTORS], first_edge_max[DSHOT_MAX_MOTORS];
    int last_edge_max[DSHOT_MAX_MOTORS];
    uint32_t erpm_last[DSHOT_MAX_MOTORS] = { 0 };
    for (int m = 0; m < count; m++) {
        first_edge_min[m] = 1 << 30; first_edge_max[m] = -1; last_edge_max[m] = -1;
    }
    int rest_not_high = 0, ta_fail = 0, coll_fail = 0, short_win = 0;
    int rb_tries = 0, rb_ok = 0, rb_bad = 0, rb_bad_gap = 0;
    int64_t rb_gap_max = 0;
    int64_t ta_max = 0, ta_sum = 0, coll_max = 0;
    int ta_n = 0;
    uint16_t want = dshot_frame_bidir((uint16_t)value, false);

    int64_t period = 1000000000LL / rate;
    int64_t t_next = now_ns() + 1000000LL;
    uint16_t vals[DSHOT_MAX_MOTORS];
    int arm_frames = (int)(arm_s * rate);
    double spin_sum[DSHOT_MAX_MOTORS] = { 0 };
    uint32_t spin_min[DSHOT_MAX_MOTORS], spin_max[DSHOT_MAX_MOTORS] = { 0 };
    int spin_n[DSHOT_MAX_MOTORS] = { 0 };
    for (int m = 0; m < count; m++) spin_min[m] = 0xFFFFFFFFu;

    for (int f = 0; f < frames; f++) {
        sleep_until(t_next);
        t_next += period;

        int64_t tc0 = now_ns();
        int n = dshot_bidir_collect(level);
        int64_t tc1 = now_ns();
        if (tc1 - tc0 > coll_max) coll_max = tc1 - tc0;
        if (f > 0) {
            if (n < 0) coll_fail++;
            else if (n > 0 && n < info.reply_samples) short_win++;
        }
        uint32_t rest = dshot_read_pins();
        if (f > 0 && (rest & pin_mask) != pin_mask) {
            rest_not_high++;
            if (rest_not_high <= 2) {
                int64_t tp0 = now_ns();
                uint32_t lv2 = rest;
                while (((lv2 = dshot_read_pins()) & pin_mask) != pin_mask && now_ns() - tp0 < 400000)
                    ;
                printf("  low lasted %.1f us more (GPLEV now 0x%08X)\n",
                       (now_ns() - tp0) / 1000.0, (unsigned)lv2);
                dshot_dump();
            }
            if (rest_not_high <= 3)
                printf("  pins not high at frame %d: GPLEV 0x%08X, collect %d, %.1f us after the wake\n",
                       f, (unsigned)rest, n, (now_ns() - (t_next - period)) / 1000.0);
        }

        if (n > 0) all_samples += n;
        if (n > 0 && rawdump > 0 && f > 100 && (f % 97) == 0 && memchr(level[0], 0, n)) {
            rawdump--;
            printf("raw f%d:", f);
            for (int m = 0; m < count; m++) {
                printf(" m%d[", m);
                int st = 0;
                for (int i = 1; i <= n; i++)
                    if (i == n || level[m][i] != level[m][st]) { printf("%d:%d ", level[m][st], i - st); st = i; }
                printf("]");
            }
            printf("\n");
        }
        for (int m = 0; m < count && n > 0; m++) {
            for (int i = 0; i < n; i++) low_samples[m] += !level[m][i];
            int fe = -1;
            for (int i = 1; i < n; i++) if (level[m][i - 1] && !level[m][i]) { fe = i; break; }
            if (fe >= 0) {
                if (fe < first_edge_min[m]) first_edge_min[m] = fe;
                if (fe > first_edge_max[m]) first_edge_max[m] = fe;
                int le = fe;
                for (int i = fe + 1; i < n; i++) if (level[m][i] != level[m][i - 1]) le = i;
                if (le > last_edge_max[m]) last_edge_max[m] = le;
            }
            DshotTelem t;
            int rc = dshot_telem_decode_samples(level[m], n, sample_ns, bit_ns, &t);
            int om = f - (arm_frames + rate);
            if (m < 4 && om >= 0 && om < 240) okmap[m][om] = (rc == DSHOT_TELEM_OK) ? '1' : '.';
            if (rc == DSHOT_TELEM_OK) {
                ok[m]++;
                if (t.kind == DSHOT_TELEM_EDT) edt[m]++;
                else {
                    erpm_last[m] = t.erpm;
                    if (value > 0 && f > arm_frames + rate) {
                        spin_sum[m] += t.erpm; spin_n[m]++;
                        if (t.erpm < spin_min[m]) spin_min[m] = t.erpm;
                        if (t.erpm > spin_max[m]) spin_max[m] = t.erpm;
                    }
                }
                if (verbose && m < 2 && (f % (rate / 4)) == 0)
                    printf("  f%6d m%d %s data 0x%03X erpm %u edt %d/%d\n", f, m,
                           t.kind == DSHOT_TELEM_EDT ? "EDT " : "ERPM", t.data12, t.erpm,
                           t.edt_type, t.edt_value);
            } else if (rc == DSHOT_TELEM_NO_REPLY) noreply[m]++;
            else bad[m]++;
        }

        for (int m = 0; m < count; m++) vals[m] = (uint16_t)(f < arm_frames ? 0 : value);
        if (verbose && f > 0 && (f % (rate / 2)) == 0) {
            printf("  t %5.2f s  sent %4d  eRPM", (double)f / rate, vals[0]);
            for (int m = 0; m < count; m++) printf(" %6u", erpm_last[m]);
            printf("\n");
        }
        int64_t ts0 = now_ns();
        int src = dshot_send(vals);
        int64_t ts1 = now_ns();
        if (src != 0) { ta_fail++; continue; }
        if (ts1 - ts0 > ta_max) ta_max = ts1 - ts0;
        ta_sum += ts1 - ts0;
        ta_n++;

        /* every 50th frame: read it back off the pads */
        int readback = (f % 50 == 25);
        if (readback) {
            rb_tries++;
            int nb = 0, nn = 0;
            int fr = readback_frame(gpios[0], info.bit_ns, rb_lv, rb_ts, READBACK_MAX, &nn, &nb);
            uint16_t sent = dshot_frame_bidir(vals[0], false);
            int match = (fr >= 0 && fr == (sent & ((1 << nb) - 1)));
            int64_t gap = 0;
            for (int i = 1; i < nn; i++)
                if (rb_ts[i] - rb_ts[i - 1] > gap) gap = rb_ts[i] - rb_ts[i - 1];
            if (gap > rb_gap_max) rb_gap_max = gap;
            if (match) rb_ok++;
            else {
                rb_bad++;
                if (gap * 2 > (int64_t)info.t1h_ns - (int64_t)info.t0h_ns) rb_bad_gap++;
            }
            if (!match || (show_rb && rb_tries == 1)) {
                if ((!match && rb_bad == 1) || (show_rb && rb_tries == 1)) {
                    uint32_t mk = 1u << gpios[0];
                    printf("  readback of GPIO%d: %d polls over %.1f us, longest gap %.1f us, runs (level:ns):",
                           gpios[0], nn, (rb_ts[nn - 1] - rb_ts[0]) / 1000.0, gap / 1000.0);
                    int st = 0;
                    for (int i = 1; i <= nn; i++) {
                        if (i == nn || ((rb_lv[i] ^ rb_lv[st]) & mk)) {
                            printf(" %d:%lld", (rb_lv[st] & mk) ? 1 : 0, (long long)(rb_ts[i < nn ? i : nn - 1] - rb_ts[st]));
                            st = i;
                        }
                    }
                    printf("\n");
                }
                if (!match && rb_bad <= 3) printf("  readback frame 0x%04X, sent 0x%04X\n", fr & 0xFFFF, sent);
            }
        }
    }

    dshot_get_info(&info);

    /* A spinning motor gets a tenth of a second of MOTOR_STOP before the
     * pins are let go, instead of being left to time out. */
    if (value > 0) {
        for (int m = 0; m < count; m++) vals[m] = 0;
        for (int f = 0; f < rate / 10; f++) {
            sleep_until(t_next);
            t_next += period;
            dshot_bidir_collect(level);
            dshot_send(vals);
        }
    }

    printf("\n%d frames at %d/s, value %d (frame 0x%04X)\n", frames, rate, value, want);
    printf("send: mean %.1f us, max %.1f us (frame %u ns)  | collect max %.1f us  "
           "| cycle %.1f us (timed at init)\n",
           ta_sum / 1000.0 / (ta_n > 0 ? ta_n : 1), ta_max / 1000.0,
           (unsigned)info.frame_ns, coll_max / 1000.0, info.cycle_ns / 1000.0);
    printf("pins not high between frames: %d   send failures: %d   collect errors: %d   short windows: %d\n",
           rest_not_high, ta_fail, coll_fail, short_win);
    printf("readback of the inverted frame: %d/%d match (%d of the misses had a gap between "
           "polls long enough to flip a bit; longest gap %.1f us)\n",
           rb_ok, rb_tries, rb_bad_gap, rb_gap_max / 1000.0);
    printf("counters: sends %u busy_skips %u fifo_err %u stall %u collects %u dropped %u dma_err %u "
           "waits %u (longest %.1f us) early_turns %u (turn after %d reads)\n",
           (unsigned)info.sends, (unsigned)info.busy_skips, (unsigned)info.fifo_errors,
           (unsigned)info.stall_recover, (unsigned)info.collects, (unsigned)info.reply_dropped,
           (unsigned)info.dma_errors, (unsigned)info.waits, info.wait_max_ns / 1000.0,
           (unsigned)info.early_turns, info.turn_reads);
    for (int m = 0; m < count; m++) {
        printf("motor %d (GPIO%d): replies ok %d (EDT %d)  no reply %d  bad %d", m, gpios[m],
               ok[m], edt[m], noreply[m], bad[m]);
        if (first_edge_max[m] >= 0)
            printf("  first edge %.1f-%.1f us, last edge up to %.1f us into the %.1f us window",
                   first_edge_min[m] * sample_ns / 1000.0, first_edge_max[m] * sample_ns / 1000.0,
                   last_edge_max[m] * sample_ns / 1000.0, info.reply_samples * sample_ns / 1000.0);
        if (ok[m] - edt[m] > 0) printf("  last eRPM %u", erpm_last[m]);
        printf("  low samples %.1f %%", all_samples ? 100.0 * low_samples[m] / all_samples : 0.0);
        if (spin_n[m] > 0)
            printf("\n    spinning (from 1 s after -t): eRPM mean %.0f min %u max %u (%d replies)",
                   spin_sum[m] / spin_n[m], spin_min[m], spin_max[m], spin_n[m]);
        printf("\n");
    }

    for (int m = 0; m < count && m < 4; m++)
        if (okmap[m][0]) printf("replies m%d (240 frames, 1 = ok): %s\n", m, okmap[m]);
    dshot_exit();
    return 0;
}
