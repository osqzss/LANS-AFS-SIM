// uhdplayer: transmit LANS AFS I/Q samples from afs_sim with a USRP B210
// (or a B210 clone) at the S-band AFS frequency.
//
//   afs_sim -t 90 - 2>/dev/null | uhdplayer -
//
// Input: interleaved int16 I/Q, scaled for a 12-bit DAC (+-2047), as
// afs_sim writes it with the default 16-bit output. uhdplayer scales it by
// 16 to the full sc16 range.
//
// -n (dry run) runs the same input path without opening a device: samples
// are consumed in real time and late blocks are counted as underflows.

#define _GNU_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <uhd.h>

#define TX_FREQUENCY      2492028000.0 // LANS AFS S-band carrier
#define TX_SAMPLERATE     12000000.0   // afs_sim default
#define TX_GAIN           0.0          // dB above the device minimum
#define TX_CHANNEL        0
#define TX_ANTENNA        "TX/RX"
#define DEFAULT_DEVARGS   "type=b200"
#define DEFAULT_FPGA      "~/uhd-images/b210-xc7a75t/usrp_b210_fpga.bin"

#define SBAND_MIN_FREQ    2.0e9  // S-band only: refuse e.g. GNSS L-band
#define SBAND_MAX_FREQ    4.0e9

#define TX_FREQ_TOLERANCE 1.0    // Hz, max |actual - requested| frequency
#define TX_RATE_TOLERANCE 0.01   // sps, max |actual - requested| rate
#define LO_LOCK_TIMEOUT_S 1.0

#define INPUT_SCALE       16     // 12-bit input (+-2047) to sc16 (+-32767)
#define BLOCK_SAMPLES     65536  // I/Q samples per ring block
#define RING_SECONDS      1.0    // ring buffer length
#define PREFILL_SECONDS   0.3    // buffered before the first send
#define SEND_TIMEOUT_S    1.0
#define WAIT_TIMEOUT_MS   100

#define ERRBUF_LEN        512

static volatile sig_atomic_t stop_requested = 0;

typedef struct {
    int16_t *buf;          // nblocks * block_samples I/Q pairs
    size_t *len;           // samples held by each block
    size_t nblocks;
    size_t block_samples;
    size_t head;           // next block to fill
    size_t tail;           // next block to send
    size_t count;          // filled blocks
    bool eof;              // reader finished (end of input, error or stop)
    bool read_error;
    uint64_t bytes_in;
    uint64_t clipped;      // sample values saturated by the scaling
    pthread_mutex_t lock;
    pthread_cond_t not_empty;
    pthread_cond_t not_full;
} ring_t;

typedef struct {
    ring_t ring;
    int fd;
    bool dry_run;
    double rate;

    uhd_usrp_handle usrp;
    uhd_tx_streamer_handle streamer;
    uhd_tx_metadata_handle md_sob;
    uhd_tx_metadata_handle md_cont;
    uhd_tx_metadata_handle md_eob;
    uhd_async_metadata_handle async_md;

    atomic_bool tx_done;
    atomic_uint_fast64_t underflows;
    atomic_uint_fast64_t seq_errors;
    uint64_t samples_sent;

    double t_start;
    double t_last_status;
    uint64_t last_bytes_in;
} player_t;

typedef struct {
    double rate;
    double freq;
    double gain;
    double bandwidth;      // 0: same as the sample rate
    const char *devargs;
    const char *fpga;
    size_t channel;
    const char *antenna;
} options_t;

////////////////////////////////////////////////////////////
// Helpers
////////////////////////////////////////////////////////////

static void signal_handler(int sig)
{
    (void)sig;
    stop_requested = 1;
}

static int install_signal_handlers(void)
{
    struct sigaction sa;

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = signal_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0; // no SA_RESTART

    if (sigaction(SIGINT, &sa, NULL) != 0)
        return -1;
    if (sigaction(SIGTERM, &sa, NULL) != 0)
        return -1;

    return 0;
}

// Start a thread with SIGINT and SIGTERM blocked, so that the signals are
// delivered to the main thread.
static int start_thread(pthread_t *t, void *(*fn)(void *), void *arg)
{
    sigset_t set, old;
    int status;

    sigemptyset(&set);
    sigaddset(&set, SIGINT);
    sigaddset(&set, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &set, &old);
    status = pthread_create(t, NULL, fn, arg);
    pthread_sigmask(SIG_SETMASK, &old, NULL);

    return status;
}

static void print_uhd_error(const char *what)
{
    char errbuf[ERRBUF_LEN];

    errbuf[0] = 0;
    uhd_get_last_error(errbuf, sizeof(errbuf));
    fprintf(stderr, "ERROR: %s: %s\n", what, errbuf);
}

static double now_sec(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + ts.tv_nsec * 1e-9;
}

static void sec_to_timespec(double t, struct timespec *ts)
{
    ts->tv_sec = (time_t)floor(t);
    ts->tv_nsec = (long)((t - floor(t)) * 1e9);
    if (ts->tv_nsec >= 1000000000L) {
        ts->tv_sec += 1;
        ts->tv_nsec -= 1000000000L;
    }
}

// Absolute CLOCK_MONOTONIC deadline for the ring's condition variables.
static void deadline_after(struct timespec *ts, double sec)
{
    sec_to_timespec(now_sec() + sec, ts);
}

static void sleep_until(double t)
{
    struct timespec ts;

    sec_to_timespec(t, &ts);
    while (!stop_requested &&
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR)
        ;
}

static void sleep_ms(long ms)
{
    struct timespec ts;

    ts.tv_sec = ms / 1000;
    ts.tv_nsec = (ms % 1000) * 1000000L;
    nanosleep(&ts, NULL);
}

static int parse_double(const char *s, double *out)
{
    char *end;

    errno = 0;
    *out = strtod(s, &end);
    if (errno != 0 || end == s || *end != '\0' || !isfinite(*out))
        return -1;
    return 0;
}

////////////////////////////////////////////////////////////
// Ring buffer
////////////////////////////////////////////////////////////

static int ring_init(ring_t *rb, size_t nblocks, size_t block_samples)
{
    pthread_condattr_t ca;

    memset(rb, 0, sizeof(*rb));
    rb->buf = malloc(nblocks * block_samples * 2 * sizeof(int16_t));
    rb->len = calloc(nblocks, sizeof(size_t));
    if (rb->buf == NULL || rb->len == NULL) {
        free(rb->buf);
        free(rb->len);
        return -1;
    }
    rb->nblocks = nblocks;
    rb->block_samples = block_samples;

    pthread_mutex_init(&rb->lock, NULL);
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_cond_init(&rb->not_empty, &ca);
    pthread_cond_init(&rb->not_full, &ca);
    pthread_condattr_destroy(&ca);

    return 0;
}

static void ring_destroy(ring_t *rb)
{
    pthread_mutex_destroy(&rb->lock);
    pthread_cond_destroy(&rb->not_empty);
    pthread_cond_destroy(&rb->not_full);
    free(rb->buf);
    free(rb->len);
}

// Scale 12-bit samples to sc16 in place. Returns the number of saturated
// values.
static uint64_t scale_samples(int16_t *s, size_t n)
{
    uint64_t clipped = 0;
    size_t i;
    int32_t v;

    for (i = 0; i < n; i++) {
        v = (int32_t)s[i] * INPUT_SCALE;
        if (v > INT16_MAX) {
            v = INT16_MAX;
            clipped++;
        }
        else if (v < INT16_MIN) {
            v = INT16_MIN;
            clipped++;
        }
        s[i] = (int16_t)v;
    }

    return clipped;
}

// Producer: read the input into ring blocks. Pipes return partial reads,
// so each block is filled until it is full or the input ends.
static void *reader_task(void *arg)
{
    player_t *pl = (player_t *)arg;
    ring_t *rb = &pl->ring;
    const size_t block_bytes = rb->block_samples * 2 * sizeof(int16_t);
    bool eof = false;
    bool err = false;
    struct timespec ts;

    while (!eof && !err && !stop_requested) {
        unsigned char *p;
        size_t blk, got = 0, nsamps;
        uint64_t clipped;

        pthread_mutex_lock(&rb->lock);
        while (rb->count == rb->nblocks && !stop_requested) {
            deadline_after(&ts, WAIT_TIMEOUT_MS / 1000.0);
            pthread_cond_timedwait(&rb->not_full, &rb->lock, &ts);
        }
        blk = rb->head;
        pthread_mutex_unlock(&rb->lock);

        if (stop_requested)
            break;

        p = (unsigned char *)(rb->buf + blk * rb->block_samples * 2);

        while (got < block_bytes && !stop_requested) {
            struct pollfd pfd;
            ssize_t n;
            int pr;

            // poll() with a timeout so that a stalled input cannot keep
            // this thread from seeing a stop request.
            pfd.fd = pl->fd;
            pfd.events = POLLIN;
            pfd.revents = 0;
            pr = poll(&pfd, 1, WAIT_TIMEOUT_MS);
            if (pr < 0) {
                if (errno == EINTR)
                    continue;
                fprintf(stderr, "ERROR: Failed to wait for input: %s\n", strerror(errno));
                err = true;
                break;
            }
            if (pr == 0)
                continue;

            n = read(pl->fd, p + got, block_bytes - got);
            if (n < 0) {
                if (errno == EINTR || errno == EAGAIN)
                    continue;
                fprintf(stderr, "ERROR: Failed to read input: %s\n", strerror(errno));
                err = true;
                break;
            }
            if (n == 0) {
                eof = true;
                break;
            }
            got += (size_t)n;
        }

        if (stop_requested)
            break;

        nsamps = got / (2 * sizeof(int16_t));
        if (eof && got % (2 * sizeof(int16_t)) != 0)
            fprintf(stderr, "WARNING: Input ends inside an I/Q sample; "
                "the last %zu bytes are dropped.\n", got % (2 * sizeof(int16_t)));

        clipped = scale_samples((int16_t *)p, 2 * nsamps);

        pthread_mutex_lock(&rb->lock);
        if (nsamps > 0) {
            rb->len[blk] = nsamps;
            rb->head = (rb->head + 1) % rb->nblocks;
            rb->count++;
        }
        rb->bytes_in += got;
        rb->clipped += clipped;
        pthread_cond_signal(&rb->not_empty);
        pthread_mutex_unlock(&rb->lock);
    }

    pthread_mutex_lock(&rb->lock);
    rb->eof = true;
    rb->read_error = err;
    pthread_cond_broadcast(&rb->not_empty);
    pthread_mutex_unlock(&rb->lock);

    return NULL;
}

// Print the status line once a second. Call with the ring lock held.
static void status_line(player_t *pl, double now)
{
    ring_t *rb = &pl->ring;
    double dt = now - pl->t_last_status;
    int elapsed;

    if (dt < 1.0)
        return;

    elapsed = (int)(now - pl->t_start);
    fprintf(stderr, "%02d:%02d:%02d  sent %7.1f s  ring %3.0f%%  in %5.1f MB/s"
        "  underflows %llu  clipped %llu\n",
        elapsed / 3600, (elapsed % 3600) / 60, elapsed % 60,
        (double)pl->samples_sent / pl->rate,
        100.0 * (double)rb->count / (double)rb->nblocks,
        (double)(rb->bytes_in - pl->last_bytes_in) / dt / 1e6,
        (unsigned long long)atomic_load(&pl->underflows),
        (unsigned long long)rb->clipped);

    pl->t_last_status = now;
    pl->last_bytes_in = rb->bytes_in;
}

// Wait for the prefill, the end of input or a stop request.
static void wait_prefill(player_t *pl, size_t blocks)
{
    ring_t *rb = &pl->ring;
    struct timespec ts;

    pthread_mutex_lock(&rb->lock);
    while (rb->count < blocks && !rb->eof && !stop_requested) {
        deadline_after(&ts, WAIT_TIMEOUT_MS / 1000.0);
        pthread_cond_timedwait(&rb->not_empty, &rb->lock, &ts);
    }
    pthread_mutex_unlock(&rb->lock);
}

// Wait for the next filled block and return its length in samples, or 0
// when the input has ended or a stop was requested.
//
// In dry run, t_due is the time the block must be ready, as the DAC would
// need it. A block that is not ready by then counts as one underflow, and
// *t_due moves to the time it arrives (the stream restarts, as after a
// real underflow). With a device, t_due is NULL: UHD reports underflows.
static size_t next_block(player_t *pl, double *t_due, int16_t **blk)
{
    ring_t *rb = &pl->ring;
    struct timespec ts;
    bool late = false;
    size_t n = 0;
    double now, wait;

    pthread_mutex_lock(&rb->lock);
    while (rb->count == 0 && !rb->eof && !stop_requested) {
        now = now_sec();
        status_line(pl, now);

        if (t_due != NULL && !late && now >= *t_due) {
            late = true;
            atomic_fetch_add(&pl->underflows, 1);
            fputc('U', stderr);
        }

        wait = WAIT_TIMEOUT_MS / 1000.0;
        if (t_due != NULL && !late && *t_due - now < wait)
            wait = *t_due - now;
        sec_to_timespec(now + wait, &ts);
        pthread_cond_timedwait(&rb->not_empty, &rb->lock, &ts);
    }

    if (rb->count > 0 && !stop_requested) {
        *blk = rb->buf + rb->tail * rb->block_samples * 2;
        n = rb->len[rb->tail];
        if (late)
            *t_due = now_sec();
    }
    pthread_mutex_unlock(&rb->lock);

    return n;
}

static void release_block(player_t *pl)
{
    ring_t *rb = &pl->ring;

    pthread_mutex_lock(&rb->lock);
    rb->tail = (rb->tail + 1) % rb->nblocks;
    rb->count--;
    pthread_cond_signal(&rb->not_full);
    status_line(pl, now_sec());
    pthread_mutex_unlock(&rb->lock);
}

////////////////////////////////////////////////////////////
// Device
////////////////////////////////////////////////////////////

// Set *found if the TX sensor list of chan contains name.
// Returns 0 on success, -1 on a UHD error.
static int has_tx_sensor(uhd_usrp_handle usrp, size_t chan, const char *name, bool *found)
{
    uhd_string_vector_handle names = NULL;
    size_t n, i;
    char buf[256];
    int status = -1;

    *found = false;

    if (uhd_string_vector_make(&names) != UHD_ERROR_NONE)
        return -1;

    if (uhd_usrp_get_tx_sensor_names(usrp, chan, &names) != UHD_ERROR_NONE)
        goto done;
    if (uhd_string_vector_size(names, &n) != UHD_ERROR_NONE)
        goto done;

    for (i = 0; i < n; i++) {
        if (uhd_string_vector_at(names, i, buf, sizeof(buf)) != UHD_ERROR_NONE)
            goto done;
        if (strcmp(buf, name) == 0) {
            *found = true;
            break;
        }
    }
    status = 0;

done:
    uhd_string_vector_free(&names);
    return status;
}

// Wait for the TX LO to lock. Returns 0 if locked or if the device has no
// lo_locked sensor, -1 on error or timeout.
static int wait_lo_locked(uhd_usrp_handle usrp, size_t chan)
{
    uhd_sensor_value_handle value = NULL;
    bool found;
    bool locked = false;
    int polls;
    int max_polls = (int)(LO_LOCK_TIMEOUT_S * 100.0); // 10 ms per poll
    int status = -1;

    if (has_tx_sensor(usrp, chan, "lo_locked", &found) != 0) {
        print_uhd_error("Failed to get TX sensor names");
        return -1;
    }

    if (!found) {
        fprintf(stderr, "Note: no lo_locked sensor on this device; LO lock not checked.\n");
        return 0;
    }

    if (uhd_sensor_value_make(&value) != UHD_ERROR_NONE) {
        print_uhd_error("Failed to create sensor value");
        return -1;
    }

    for (polls = 0; polls <= max_polls; polls++) {
        if (uhd_usrp_get_tx_sensor(usrp, "lo_locked", chan, &value) != UHD_ERROR_NONE ||
            uhd_sensor_value_to_bool(value, &locked) != UHD_ERROR_NONE) {
            print_uhd_error("Failed to read lo_locked sensor");
            goto done;
        }
        if (locked)
            break;
        sleep_ms(10);
    }

    if (locked) {
        fprintf(stderr, "TX LO locked.\n");
        status = 0;
    }
    else
        fprintf(stderr, "ERROR: TX LO did not lock within %.1f s.\n", LO_LOCK_TIMEOUT_S);

done:
    uhd_sensor_value_free(&value);
    return status;
}

// Device args with fpga=<absolute path> appended, unless the args already
// name an image or fpga is "none". Returns a malloc'd string or NULL.
static char *build_devargs(const char *devargs, const char *fpga)
{
    char path[PATH_MAX];
    char resolved[PATH_MAX];
    const char *home;
    char *out;
    size_t len;

    if (strstr(devargs, "fpga=") != NULL || strcmp(fpga, "none") == 0)
        return strdup(devargs);

    if (strncmp(fpga, "~/", 2) == 0) {
        home = getenv("HOME");
        if (home == NULL) {
            fprintf(stderr, "ERROR: HOME is not set; cannot expand %s\n", fpga);
            return NULL;
        }
        snprintf(path, sizeof(path), "%s/%s", home, fpga + 2);
    }
    else
        snprintf(path, sizeof(path), "%s", fpga);

    if (realpath(path, resolved) == NULL || access(resolved, R_OK) != 0) {
        fprintf(stderr, "ERROR: Cannot read the FPGA image %s: %s\n"
            "       Give the clone image with -F, or -F none for an Ettus B210.\n",
            path, strerror(errno));
        return NULL;
    }

    len = strlen(devargs) + strlen(resolved) + 8;
    out = malloc(len);
    if (out == NULL)
        return NULL;
    snprintf(out, len, "%s%sfpga=%s", devargs, devargs[0] ? "," : "", resolved);

    return out;
}

static int setup_device(player_t *pl, const options_t *o)
{
    uhd_meta_range_handle gain_range = NULL;
    uhd_tune_request_t tune_request;
    uhd_tune_result_t tune_result;
    uhd_stream_args_t stream_args;
    size_t channel = o->channel;
    size_t nchan;
    double actual_rate, actual_freq, actual_bw, actual_gain;
    double min_gain, max_gain, overall_gain;
    double bw = (o->bandwidth > 0.0) ? o->bandwidth : o->rate;
    char strbuf[512];
    char *devargs;
    int rc = -1;

    devargs = build_devargs(o->devargs, o->fpga);
    if (devargs == NULL)
        return -1;

    fprintf(stderr, "Opening device: %s\n", devargs);

    // 1. Device
    if (uhd_usrp_make(&pl->usrp, devargs) != UHD_ERROR_NONE) {
        pl->usrp = NULL;
        print_uhd_error("Failed to open device");
        goto out;
    }
    if (stop_requested)
        goto out;

    if (uhd_usrp_get_mboard_name(pl->usrp, 0, strbuf, sizeof(strbuf)) != UHD_ERROR_NONE) {
        print_uhd_error("Failed to get board name");
        goto out;
    }
    fprintf(stderr, "Board: %s\n", strbuf);

    if (uhd_usrp_get_tx_num_channels(pl->usrp, &nchan) != UHD_ERROR_NONE) {
        print_uhd_error("Failed to get number of TX channels");
        goto out;
    }
    if (channel >= nchan) {
        fprintf(stderr, "ERROR: TX channel %zu requested; the device has %zu.\n",
            channel, nchan);
        goto out;
    }

    // 2. Sample rate
    if (uhd_usrp_set_tx_rate(pl->usrp, o->rate, channel) != UHD_ERROR_NONE ||
        uhd_usrp_get_tx_rate(pl->usrp, channel, &actual_rate) != UHD_ERROR_NONE) {
        print_uhd_error("Failed to set TX sample rate");
        goto out;
    }
    if (fabs(actual_rate - o->rate) > TX_RATE_TOLERANCE) {
        fprintf(stderr, "ERROR: TX sample rate %.3f sps requested, %.3f sps actual.\n",
            o->rate, actual_rate);
        goto out;
    }
    fprintf(stderr, "TX sample rate: %.3f sps\n", actual_rate);

    // 3. Frequency
    memset(&tune_request, 0, sizeof(tune_request));
    tune_request.target_freq = o->freq;
    tune_request.rf_freq_policy = UHD_TUNE_REQUEST_POLICY_AUTO;
    tune_request.dsp_freq_policy = UHD_TUNE_REQUEST_POLICY_AUTO;
    tune_request.args = "";

    if (uhd_usrp_set_tx_freq(pl->usrp, &tune_request, channel, &tune_result) != UHD_ERROR_NONE ||
        uhd_usrp_get_tx_freq(pl->usrp, channel, &actual_freq) != UHD_ERROR_NONE) {
        print_uhd_error("Failed to set TX frequency");
        goto out;
    }
    if (fabs(actual_freq - o->freq) > TX_FREQ_TOLERANCE) {
        fprintf(stderr, "ERROR: TX frequency %.3f Hz requested, %.3f Hz actual.\n",
            o->freq, actual_freq);
        goto out;
    }
    fprintf(stderr, "TX frequency: %.3f Hz\n", actual_freq);

    // 4. LO lock
    if (wait_lo_locked(pl->usrp, channel) != 0)
        goto out;

    // 5. Bandwidth
    if (uhd_usrp_set_tx_bandwidth(pl->usrp, bw, channel) != UHD_ERROR_NONE ||
        uhd_usrp_get_tx_bandwidth(pl->usrp, channel, &actual_bw) != UHD_ERROR_NONE) {
        print_uhd_error("Failed to set TX bandwidth");
        goto out;
    }
    fprintf(stderr, "TX bandwidth: %.3f Hz\n", actual_bw);

    // 6. Gain, relative to the device minimum
    if (uhd_meta_range_make(&gain_range) != UHD_ERROR_NONE) {
        gain_range = NULL;
        print_uhd_error("Failed to create gain range");
        goto out;
    }
    if (uhd_usrp_get_tx_gain_range(pl->usrp, "", channel, gain_range) != UHD_ERROR_NONE ||
        uhd_meta_range_start(gain_range, &min_gain) != UHD_ERROR_NONE ||
        uhd_meta_range_stop(gain_range, &max_gain) != UHD_ERROR_NONE) {
        print_uhd_error("Failed to check gain range");
        goto out;
    }
    fprintf(stderr, "TX gain range: [%g dB, %g dB]\n", min_gain, max_gain);

    overall_gain = min_gain + o->gain;
    if (overall_gain > max_gain) {
        overall_gain = max_gain;
        fprintf(stderr, "WARNING: TX gain limited to %g dB on this device.\n",
            overall_gain - min_gain);
    }
    if (uhd_usrp_set_tx_gain(pl->usrp, overall_gain, channel, "") != UHD_ERROR_NONE ||
        uhd_usrp_get_tx_gain(pl->usrp, channel, "", &actual_gain) != UHD_ERROR_NONE) {
        print_uhd_error("Failed to set gain");
        goto out;
    }
    fprintf(stderr, "TX gain: +%g dB above minimum (overall %g dB)\n",
        actual_gain - min_gain, actual_gain);

    // 7. Antenna
    if (uhd_usrp_set_tx_antenna(pl->usrp, o->antenna, channel) != UHD_ERROR_NONE ||
        uhd_usrp_get_tx_antenna(pl->usrp, channel, strbuf, sizeof(strbuf)) != UHD_ERROR_NONE) {
        print_uhd_error("Failed to set TX antenna");
        goto out;
    }
    fprintf(stderr, "TX antenna: %s\n", strbuf);

    // 8. TX streamer and metadata
    memset(&stream_args, 0, sizeof(stream_args));
    stream_args.cpu_format = "sc16";
    stream_args.otw_format = "sc16";
    stream_args.args = "";
    stream_args.channel_list = &channel;
    stream_args.n_channels = 1;

    if (uhd_tx_streamer_make(&pl->streamer) != UHD_ERROR_NONE) {
        pl->streamer = NULL;
        print_uhd_error("Failed to create TX streamer");
        goto out;
    }
    if (uhd_usrp_get_tx_stream(pl->usrp, &stream_args, pl->streamer) != UHD_ERROR_NONE) {
        print_uhd_error("Failed to set up TX stream");
        goto out;
    }

    if (uhd_tx_metadata_make(&pl->md_sob, false, 0, 0.0, true, false) != UHD_ERROR_NONE) {
        pl->md_sob = NULL;
        print_uhd_error("Failed to create TX metadata");
        goto out;
    }
    if (uhd_tx_metadata_make(&pl->md_cont, false, 0, 0.0, false, false) != UHD_ERROR_NONE) {
        pl->md_cont = NULL;
        print_uhd_error("Failed to create TX metadata");
        goto out;
    }
    if (uhd_tx_metadata_make(&pl->md_eob, false, 0, 0.0, false, true) != UHD_ERROR_NONE) {
        pl->md_eob = NULL;
        print_uhd_error("Failed to create TX metadata");
        goto out;
    }
    if (uhd_async_metadata_make(&pl->async_md) != UHD_ERROR_NONE) {
        pl->async_md = NULL;
        print_uhd_error("Failed to create async metadata");
        goto out;
    }

    rc = 0;

out:
    if (gain_range != NULL)
        uhd_meta_range_free(&gain_range);
    free(devargs);
    return rc;
}

static void close_device(player_t *pl)
{
    if (pl->async_md != NULL)
        uhd_async_metadata_free(&pl->async_md);
    if (pl->md_eob != NULL)
        uhd_tx_metadata_free(&pl->md_eob);
    if (pl->md_cont != NULL)
        uhd_tx_metadata_free(&pl->md_cont);
    if (pl->md_sob != NULL)
        uhd_tx_metadata_free(&pl->md_sob);
    if (pl->streamer != NULL)
        uhd_tx_streamer_free(&pl->streamer);
    if (pl->usrp != NULL)
        uhd_usrp_free(&pl->usrp);
}

// Count underflows and sequence errors from the device. UHD prints its own
// 'U' and 'S' for these, so nothing is printed here.
static void *async_task(void *arg)
{
    player_t *pl = (player_t *)arg;
    uhd_async_metadata_event_code_t code;
    bool valid;

    while (!atomic_load(&pl->tx_done)) {
        valid = false;
        if (uhd_tx_streamer_recv_async_msg(pl->streamer, &pl->async_md,
            0.1, &valid) != UHD_ERROR_NONE) {
            print_uhd_error("Failed to receive async message");
            break;
        }
        if (!valid)
            continue;
        if (uhd_async_metadata_event_code(pl->async_md, &code) != UHD_ERROR_NONE)
            continue;

        switch (code) {
        case UHD_ASYNC_METADATA_EVENT_CODE_UNDERFLOW:
        case UHD_ASYNC_METADATA_EVENT_CODE_UNDERFLOW_IN_PACKET:
            atomic_fetch_add(&pl->underflows, 1);
            break;
        case UHD_ASYNC_METADATA_EVENT_CODE_SEQ_ERROR:
        case UHD_ASYNC_METADATA_EVENT_CODE_SEQ_ERROR_IN_BURST:
            atomic_fetch_add(&pl->seq_errors, 1);
            break;
        default:
            break;
        }
    }

    return NULL;
}

// Send nsamps samples, looping until the streamer has accepted all of
// them. *md becomes md_cont once anything is sent. Returns 0 or -1.
static int send_samples(player_t *pl, const int16_t *buf, size_t nsamps,
    uhd_tx_metadata_handle **md)
{
    const void *buffs[1];
    size_t sent;

    while (nsamps > 0) {
        buffs[0] = buf;
        sent = 0;
        if (uhd_tx_streamer_send(pl->streamer, buffs, nsamps, *md,
            SEND_TIMEOUT_S, &sent) != UHD_ERROR_NONE) {
            print_uhd_error("TX send failed");
            return -1;
        }
        if (sent == 0) {
            fprintf(stderr, "ERROR: TX send timed out.\n");
            return -1;
        }
        *md = &pl->md_cont;
        buf += 2 * sent;
        nsamps -= sent;
    }

    return 0;
}

////////////////////////////////////////////////////////////
// Main
////////////////////////////////////////////////////////////

static void usage(const char *progname)
{
    fprintf(stderr,
        "Usage: %s [options] file | -\n"
        "Transmit LANS AFS I/Q samples (int16, from afs_sim) with a USRP B210.\n"
        "  -s <rate>   sample rate in Hz; values below 1e6 are MHz (default 12000000)\n"
        "  -f <freq>   TX frequency in Hz, S-band only (default %.0f)\n"
        "  -g <gain>   TX gain in dB above the device minimum (default %g)\n"
        "  -b <bw>     analog TX bandwidth in Hz (default: the sample rate)\n"
        "  -d <args>   UHD device args, e.g. \"serial=XXXX\" (default \"%s\")\n"
        "  -F <image>  FPGA image for the B210 clone, or \"none\" for an Ettus B210\n"
        "              (default %s)\n"
        "  -c <chan>   TX channel (default %d)\n"
        "  -A <ant>    TX antenna (default \"%s\")\n"
        "  -n          dry run: no device, no RF; consume samples in real time\n"
        "              and count late blocks as underflows\n"
        "  -h          show this help\n"
        "Example: afs_sim -t 90 - 2>/dev/null | %s -\n",
        progname, TX_FREQUENCY, TX_GAIN, DEFAULT_DEVARGS, DEFAULT_FPGA,
        TX_CHANNEL, TX_ANTENNA, progname);
}

int main(int argc, char *argv[])
{
    options_t o;
    player_t pl;
    const char *input = NULL;
    bool dry_run = false;
    pthread_t reader, async;
    bool reader_started = false, async_started = false;
    bool sent_any = false, tx_failed = false;
    size_t nblocks, prefill;
    int16_t *blk;
    size_t n;
    double v;
    int i;
    int rc = 0;

    o.rate = TX_SAMPLERATE;
    o.freq = TX_FREQUENCY;
    o.gain = TX_GAIN;
    o.bandwidth = 0.0;
    o.devargs = DEFAULT_DEVARGS;
    o.fpga = DEFAULT_FPGA;
    o.channel = TX_CHANNEL;
    o.antenna = TX_ANTENNA;

    for (i = 1; i < argc; i++) {
        const char *a = argv[i];
        bool has_val = (i + 1 < argc);

        if (!strcmp(a, "-s") && has_val) {
            if (parse_double(argv[++i], &v) != 0 || v <= 0.0)
                goto bad_value;
            o.rate = (v < 1.0e6) ? v * 1.0e6 : v;
        }
        else if (!strcmp(a, "-f") && has_val) {
            if (parse_double(argv[++i], &o.freq) != 0)
                goto bad_value;
        }
        else if (!strcmp(a, "-g") && has_val) {
            if (parse_double(argv[++i], &o.gain) != 0 || o.gain < 0.0)
                goto bad_value;
        }
        else if (!strcmp(a, "-b") && has_val) {
            if (parse_double(argv[++i], &o.bandwidth) != 0 || o.bandwidth <= 0.0)
                goto bad_value;
        }
        else if (!strcmp(a, "-d") && has_val)
            o.devargs = argv[++i];
        else if (!strcmp(a, "-F") && has_val)
            o.fpga = argv[++i];
        else if (!strcmp(a, "-c") && has_val) {
            if (parse_double(argv[++i], &v) != 0 || v < 0.0 || v != floor(v))
                goto bad_value;
            o.channel = (size_t)v;
        }
        else if (!strcmp(a, "-A") && has_val)
            o.antenna = argv[++i];
        else if (!strcmp(a, "-n"))
            dry_run = true;
        else if (!strcmp(a, "-h")) {
            usage(argv[0]);
            return 0;
        }
        else if (a[0] == '-' && a[1] != '\0') {
            fprintf(stderr, "ERROR: Unknown option or missing value: %s\n", a);
            usage(argv[0]);
            return 1;
        }
        else if (input != NULL) {
            fprintf(stderr, "ERROR: More than one input given.\n");
            return 1;
        }
        else
            input = a;
        continue;

    bad_value:
        fprintf(stderr, "ERROR: Invalid value for %s: %s\n", a, argv[i]);
        return 1;
    }

    if (input == NULL) {
        usage(argv[0]);
        return 1;
    }

    if (o.freq < SBAND_MIN_FREQ || o.freq > SBAND_MAX_FREQ) {
        fprintf(stderr, "ERROR: %.0f Hz is outside the S-band (%.0f to %.0f Hz).\n"
            "       uhdplayer transmits the S-band AFS signal only.\n",
            o.freq, SBAND_MIN_FREQ, SBAND_MAX_FREQ);
        return 1;
    }

    // Input
    memset(&pl, 0, sizeof(pl));
    pl.dry_run = dry_run;
    pl.rate = o.rate;
    atomic_init(&pl.tx_done, false);
    atomic_init(&pl.underflows, 0);
    atomic_init(&pl.seq_errors, 0);

    if (!strcmp(input, "-"))
        pl.fd = STDIN_FILENO;
    else {
        pl.fd = open(input, O_RDONLY);
        if (pl.fd < 0) {
            fprintf(stderr, "ERROR: Failed to open %s: %s\n", input, strerror(errno));
            return 1;
        }
    }
    if (isatty(pl.fd)) {
        fprintf(stderr, "ERROR: The input is a terminal. Pipe afs_sim into uhdplayer:\n"
            "       afs_sim -t 90 - 2>/dev/null | uhdplayer -\n");
        return 1;
    }

    if (install_signal_handlers() != 0) {
        fprintf(stderr, "ERROR: Failed to install signal handlers.\n");
        return 1;
    }

    nblocks = (size_t)ceil(RING_SECONDS * o.rate / BLOCK_SAMPLES);
    prefill = (size_t)ceil(PREFILL_SECONDS * o.rate / BLOCK_SAMPLES);
    if (nblocks < prefill + 2)
        nblocks = prefill + 2;
    if (ring_init(&pl.ring, nblocks, BLOCK_SAMPLES) != 0) {
        fprintf(stderr, "ERROR: Failed to allocate the ring buffer.\n");
        return 1;
    }

    // Device
    if (dry_run)
        fprintf(stderr, "Dry run: no device is opened and nothing is transmitted.\n");
    else if (setup_device(&pl, &o) != 0) {
        rc = 1;
        goto out;
    }
    if (stop_requested)
        goto out;

    // Threads
    if (start_thread(&reader, reader_task, &pl) != 0) {
        fprintf(stderr, "ERROR: Failed to start the reader thread.\n");
        rc = 1;
        goto out;
    }
    reader_started = true;

    if (!dry_run) {
        if (start_thread(&async, async_task, &pl) != 0) {
            fprintf(stderr, "ERROR: Failed to start the async message thread.\n");
            rc = 1;
            goto out;
        }
        async_started = true;
    }

    fprintf(stderr, "Buffering %.1f s of input ...\n", PREFILL_SECONDS);
    wait_prefill(&pl, prefill);

    pthread_mutex_lock(&pl.ring.lock);
    pl.t_start = now_sec();
    pl.t_last_status = pl.t_start;
    pl.last_bytes_in = pl.ring.bytes_in;
    pthread_mutex_unlock(&pl.ring.lock);
    fprintf(stderr, "%s at %.3f MHz, %.3f Msps. Press Ctrl-C to stop.\n",
        dry_run ? "Dry run" : "Transmitting", o.freq / 1e6, o.rate / 1e6);

    if (dry_run) {
        double t_due = now_sec();

        while ((n = next_block(&pl, &t_due, &blk)) > 0) {
            sleep_until(t_due); // the DAC would start this block now
            if (stop_requested)
                break;
            t_due += (double)n / o.rate;
            pl.samples_sent += n;
            release_block(&pl);
        }
    }
    else {
        uhd_tx_metadata_handle *md = &pl.md_sob;

        // This thread sends to the device. afs_sim keeps every core busy
        // in bursts, so ask for realtime priority; it needs rtprio, e.g.
        // membership of the usrp group from UHD's limits.d/uhd.conf.
        if (uhd_set_thread_priority(0.5f, true) == UHD_ERROR_NONE)
            fprintf(stderr, "TX thread: realtime priority.\n");
        else
            fprintf(stderr, "Note: no realtime priority for the TX thread "
                "(see README, \"Underflows\").\n");

        while ((n = next_block(&pl, NULL, &blk)) > 0) {
            if (send_samples(&pl, blk, n, &md) != 0) {
                tx_failed = true;
                rc = 1;
                break;
            }
            sent_any = true;
            pl.samples_sent += n;
            release_block(&pl);
        }

        if (sent_any && !tx_failed) {
            const void *buffs[1];
            size_t sent = 0;

            buffs[0] = pl.ring.buf;
            if (uhd_tx_streamer_send(pl.streamer, buffs, 0, &pl.md_eob,
                SEND_TIMEOUT_S, &sent) != UHD_ERROR_NONE)
                print_uhd_error("Failed to send end of burst");
        }
    }

    if (stop_requested)
        fprintf(stderr, "\nStopped by signal.\n");

out:
    // Make the reader stop too if the TX loop ended early.
    stop_requested = 1;
    atomic_store(&pl.tx_done, true);
    if (async_started)
        pthread_join(async, NULL);
    if (reader_started)
        pthread_join(reader, NULL);

    if (reader_started) {
        unsigned long long uf = (unsigned long long)atomic_load(&pl.underflows);

        fprintf(stderr, "%s %.1f s of samples (%llu); underflows %llu; "
            "sequence errors %llu; clipped values %llu\n",
            dry_run ? "Consumed" : "Sent",
            (double)pl.samples_sent / o.rate,
            (unsigned long long)pl.samples_sent, uf,
            (unsigned long long)atomic_load(&pl.seq_errors),
            (unsigned long long)pl.ring.clipped);

        if (pl.ring.read_error)
            rc = 1;
        else if (pl.ring.bytes_in == 0) {
            fprintf(stderr, "ERROR: No I/Q samples were read from the input. "
                "Check afs_sim's messages (run it without 2>/dev/null).\n");
            rc = 1;
        }
        else if (rc == 0 && dry_run && uf > 0)
            rc = 2;
    }

    close_device(&pl);
    ring_destroy(&pl.ring);
    if (pl.fd != STDIN_FILENO)
        close(pl.fd);

    return rc;
}
