// bladeplayer - transmit LANS AFS I/Q samples from afs_sim with a bladeRF
// (bladeRF x40/x115 or bladeRF 2.0 micro), using libbladeRF.
//
//   afs_sim -t 90 - 2>/dev/null | bladeplayer -
//
// Input: interleaved int16 I/Q (I, Q, I, Q, ...) scaled for a 12-bit DAC
// (+-2047), as afs_sim writes it by default. libbladeRF's SC16_Q11 format
// has the same range, so the samples are sent without scaling.
//
// Builds on Linux and Windows (C++17).

#ifdef _WIN32
    #ifndef NOMINMAX
        #define NOMINMAX
    #endif
    #define WIN32_LEAN_AND_MEAN
    #include <windows.h>
    #include <fcntl.h>
    #include <io.h>
#else
    #include <fcntl.h>
    #include <poll.h>
    #include <pthread.h>
    #include <sched.h>
    #include <unistd.h>
#endif

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include <libbladeRF.h>

using Clock = std::chrono::steady_clock;

namespace {

constexpr double DEFAULT_RATE = 12.0e6;
constexpr double DEFAULT_FREQ = 2492.028e6; // LANS AFS, S-band
constexpr double L1_FREQ = 1575.42e6; // afs_sim built with DEMO_L1
constexpr double DEFAULT_GAIN = 0.0; // dB above the board minimum

constexpr int16_t DAC_MAX = 2047; // SC16_Q11 range is [-2048, 2047]
constexpr int16_t DAC_MIN = -2048;

constexpr size_t BLOCK_SAMPLES = 65536; // I/Q samples per ring block
constexpr double RING_SECONDS = 1.0; // ring buffer length
constexpr double PREFILL_SECONDS = 0.3; // buffered before the stream starts
constexpr int WAIT_TIMEOUT_MS = 100;

// libbladeRF sync interface, as bladeGPS
constexpr unsigned NUM_BUFFERS = 32;
constexpr unsigned SAMPLES_PER_BUFFER = 32 * 1024;
constexpr unsigned NUM_TRANSFERS = 16;
constexpr unsigned TIMEOUT_MS = 1000;
constexpr size_t END_ZEROS = 16; // >= 3 zeros hold the DAC at 0 after the burst
constexpr int DRAIN_MARGIN_MS = 100;

constexpr double USB2_MAX_RATE = 8.0e6; // SC16 over USB 2 (about 32 MB/s)

// Underflow detection (see checkDevice)
// The deficit measured at full-queue moments varies by about one USB buffer
// (SAMPLES_PER_BUFFER, 2.7 ms at 12 MS/s; measured on a bladeRF x115), so a
// gap counts only when it is longer than 1.5 buffers.
constexpr double GAP_THRESHOLD_BUFFERS = 1.5;
constexpr double WARMUP_S = 1.0; // the baseline is the highest deficit seen in this time
constexpr double CLOCK_CHECK_S = 0.1; // read the device clock at most this often
constexpr double FULL_QUEUE_WAIT = 0.25; // send blocked this fraction of a block: queue full

std::atomic<bool> g_stop{ false };
bool g_verbose = false;

void signalHandler(int)
{
    g_stop.store(true);
}

double secondsSince(Clock::time_point t0)
{
    return std::chrono::duration<double>(Clock::now() - t0).count();
}

std::string toLower(std::string s)
{
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

bool parseDouble(const char* s, double& out)
{
    char* end = nullptr;
    errno = 0;
    out = std::strtod(s, &end);
    return errno == 0 && end != s && *end == '\0' && std::isfinite(out);
}

bool parseIndex(const char* s, int& out)
{
    double v;
    if (!parseDouble(s, v) || v < 0.0 || v != std::floor(v) || v > 255.0)
        return false;
    out = static_cast<int>(v);
    return true;
}

////////////////////////////////////////////////////////////
// Options
////////////////////////////////////////////////////////////

struct Options {
    double rate = DEFAULT_RATE;
    double freq = DEFAULT_FREQ;
    double gain = DEFAULT_GAIN; // dB above the board minimum
    double bandwidth = 0.0; // 0: the sample rate
    int channel = 0;
    std::string device; // serial (or its start) or libbladeRF device string
    int deviceIndex = -1;
    std::string fpga;
    bool list = false;
    bool dryRun = false;
    bool verbose = false;
    std::string input;
};

void usage(const char* prog)
{
    std::fprintf(stderr,
        "Usage: %s [options] file | -\n"
        "Transmit LANS AFS I/Q samples (int16, from afs_sim) with a bladeRF.\n"
        "  -s <rate>    sample rate in Hz; values below 1e6 are MHz (default %.0f)\n"
        "  -f <freq>    TX frequency in Hz; values below 1e4 are MHz (default %.0f)\n"
        "               use -f 1575.42 with afs_sim built with DEMO_L1\n"
        "  -g <gain>    TX gain in dB above the board minimum (default %.0f)\n"
        "  -c <chan>    TX channel 0 or 1 (default 0; 1 only on the bladeRF 2.0)\n"
        "  -b <bw>      analog TX bandwidth in Hz; values below 1e6 are MHz\n"
        "               (default: the sample rate)\n"
        "  -d <dev>     select a device by serial number (or its start), or by a\n"
        "               libbladeRF device string such as \"*:serial=...\"\n"
        "  -i <index>   select a device by its index in the list\n"
        "  -F <fpga>    load this FPGA image first\n"
        "  -l, --list   list devices, then exit\n"
        "  -n           dry run: no device, no RF; consume samples in real time\n"
        "               and count late blocks as underflows\n"
        "  -v           verbose: libbladeRF messages and device clock\n"
        "  -h, --help   show this help\n"
        "Example: afs_sim -t 90 - 2>/dev/null | %s -\n",
        prog,
        DEFAULT_RATE,
        DEFAULT_FREQ,
        DEFAULT_GAIN,
        prog);
}

// Returns -1 to go on, otherwise the exit code.
int parseArgs(int argc, char* argv[], Options& o)
{
    for (int i = 1; i < argc; ++i)
    {
        const std::string a = argv[i];
        const bool hasVal = i + 1 < argc;
        const char* val = hasVal ? argv[i + 1] : nullptr;
        double v = 0.0;
        bool ok = true;

        if (a == "-h" || a == "--help")
        {
            usage(argv[0]);
            return 0;
        }
        else if (a == "-l" || a == "--list")
            o.list = true;
        else if (a == "-n")
            o.dryRun = true;
        else if (a == "-v")
            o.verbose = true;
        else if (a == "-s" && hasVal)
        {
            ok = parseDouble(val, v) && v > 0.0;
            o.rate = v < 1.0e6 ? v * 1.0e6 : v;
            ++i;
        }
        else if (a == "-f" && hasVal)
        {
            ok = parseDouble(val, v) && v > 0.0;
            o.freq = v < 1.0e4 ? v * 1.0e6 : v;
            ++i;
        }
        else if (a == "-g" && hasVal)
        {
            ok = parseDouble(val, v) && v >= 0.0;
            o.gain = v;
            ++i;
        }
        else if (a == "-b" && hasVal)
        {
            ok = parseDouble(val, v) && v > 0.0;
            o.bandwidth = v < 1.0e6 ? v * 1.0e6 : v;
            ++i;
        }
        else if (a == "-c" && hasVal)
        {
            ok = parseIndex(val, o.channel) && o.channel <= 1;
            ++i;
        }
        else if (a == "-d" && hasVal)
        {
            o.device = val;
            ++i;
        }
        else if (a == "-i" && hasVal)
        {
            ok = parseIndex(val, o.deviceIndex);
            ++i;
        }
        else if (a == "-F" && hasVal)
        {
            o.fpga = val;
            ++i;
        }
        else if (a.size() > 1 && a[0] == '-')
        {
            std::fprintf(stderr, "ERROR: Unknown option or missing value: %s\n", a.c_str());
            usage(argv[0]);
            return 1;
        }
        else if (!o.input.empty())
        {
            std::fprintf(stderr, "ERROR: More than one input given.\n");
            return 1;
        }
        else
            o.input = a;

        if (!ok)
        {
            std::fprintf(stderr, "ERROR: Invalid value for %s: %s\n", a.c_str(), val);
            return 1;
        }
    }

    if (!o.device.empty() && o.deviceIndex >= 0)
    {
        std::fprintf(stderr, "ERROR: Give either -d or -i, not both.\n");
        return 1;
    }
    if (o.rate != std::floor(o.rate))
    {
        std::fprintf(stderr, "ERROR: The sample rate must be a whole number of Hz.\n");
        return 1;
    }
    if (!o.list && o.input.empty())
    {
        usage(argv[0]);
        return 1;
    }
    return -1;
}

////////////////////////////////////////////////////////////
// Input
////////////////////////////////////////////////////////////

class Input
{
  public:
    ~Input()
    {
        if (fd_ >= 0 && !isStdin_)
#ifdef _WIN32
            _close(fd_);
#else
            ::close(fd_);
#endif
    }

    bool open(const std::string& name)
    {
        if (name == "-")
        {
            isStdin_ = true;
#ifdef _WIN32
            fd_ = _fileno(stdin);
            _setmode(fd_, _O_BINARY);
#else
            fd_ = STDIN_FILENO;
#endif
        }
        else
        {
#ifdef _WIN32
            fd_ = _open(name.c_str(), _O_RDONLY | _O_BINARY);
#else
            fd_ = ::open(name.c_str(), O_RDONLY);
#endif
            if (fd_ < 0)
            {
                std::fprintf(stderr, "ERROR: Failed to open %s: %s\n", name.c_str(), std::strerror(errno));
                return false;
            }
        }
#ifdef _WIN32
        const bool tty = _isatty(fd_) != 0;
#else
        const bool tty = isatty(fd_) != 0;
#endif
        if (tty)
        {
            std::fprintf(stderr,
                "ERROR: The input is a terminal. Pipe afs_sim into bladeplayer:\n"
                "       afs_sim -t 90 - 2>/dev/null | bladeplayer -\n");
            return false;
        }
        return true;
    }

    // Read up to n bytes. Returns the byte count, 0 at the end of input or
    // when no data came within the timeout (check eof), -1 on an error.
    long read(void* buf, size_t n, bool& eof)
    {
        eof = false;
#ifdef _WIN32
        // Blocking read. Ctrl-C ends afs_sim too, which closes the pipe.
        const int r = _read(fd_, buf, static_cast<unsigned>(std::min<size_t>(n, 1u << 30)));
        if (r < 0)
        {
            std::fprintf(stderr, "ERROR: Failed to read input: %s\n", std::strerror(errno));
            return -1;
        }
        eof = (r == 0);
        return r;
#else
        // poll() with a timeout, so that a stalled input cannot keep the
        // reader from seeing a stop request.
        pollfd pfd{};
        pfd.fd = fd_;
        pfd.events = POLLIN;
        const int pr = poll(&pfd, 1, WAIT_TIMEOUT_MS);
        if (pr < 0)
        {
            if (errno == EINTR)
                return 0;
            std::fprintf(stderr, "ERROR: Failed to wait for input: %s\n", std::strerror(errno));
            return -1;
        }
        if (pr == 0)
            return 0;
        const ssize_t r = ::read(fd_, buf, n);
        if (r < 0)
        {
            if (errno == EINTR || errno == EAGAIN)
                return 0;
            std::fprintf(stderr, "ERROR: Failed to read input: %s\n", std::strerror(errno));
            return -1;
        }
        eof = (r == 0);
        return static_cast<long>(r);
#endif
    }

  private:
    int fd_ = -1;
    bool isStdin_ = false;
};

////////////////////////////////////////////////////////////
// Ring buffer
////////////////////////////////////////////////////////////

struct Ring {
    std::vector<int16_t> buf; // nblocks * blockSamples I/Q pairs
    std::vector<size_t> len; // samples held by each block
    size_t nblocks = 0;
    size_t blockSamples = 0;
    size_t head = 0; // next block to fill
    size_t tail = 0; // next block to send
    size_t count = 0; // filled blocks
    bool eof = false; // reader finished (end of input, error or stop)
    bool readError = false;
    uint64_t bytesIn = 0;
    uint64_t clipped = 0; // values beyond the 12-bit range
    std::mutex lock;
    std::condition_variable notEmpty;
    std::condition_variable notFull;

    void init(size_t blocks, size_t samples)
    {
        nblocks = blocks;
        blockSamples = samples;
        buf.assign(blocks * samples * 2, 0);
        len.assign(blocks, 0);
    }

    int16_t* block(size_t i) { return buf.data() + i * blockSamples * 2; }
};

// Saturate to the 12-bit range. Returns the number of saturated values.
uint64_t clipSamples(int16_t* s, size_t n)
{
    uint64_t clipped = 0;
    for (size_t i = 0; i < n; ++i)
    {
        if (s[i] > DAC_MAX)
        {
            s[i] = DAC_MAX;
            ++clipped;
        }
        else if (s[i] < DAC_MIN)
        {
            s[i] = DAC_MIN;
            ++clipped;
        }
    }
    return clipped;
}

// Producer: read the input into ring blocks. Pipes return partial reads, so
// each block is filled until it is full or the input ends.
void readerTask(Input& in, Ring& rb)
{
    const size_t blockBytes = rb.blockSamples * 2 * sizeof(int16_t);
    bool eof = false;
    bool err = false;

    while (!eof && !err && !g_stop.load())
    {
        size_t blk;
        {
            std::unique_lock<std::mutex> lk(rb.lock);
            while (rb.count == rb.nblocks && !g_stop.load())
                rb.notFull.wait_for(lk, std::chrono::milliseconds(WAIT_TIMEOUT_MS));
            blk = rb.head;
        }
        if (g_stop.load())
            break;

        unsigned char* p = reinterpret_cast<unsigned char*>(rb.block(blk));
        size_t got = 0;
        while (got < blockBytes && !g_stop.load())
        {
            const long n = in.read(p + got, blockBytes - got, eof);
            if (n < 0)
            {
                err = true;
                break;
            }
            if (eof)
                break;
            got += static_cast<size_t>(n);
        }
        if (g_stop.load())
            break;

        const size_t nsamps = got / (2 * sizeof(int16_t));
        if (eof && got % (2 * sizeof(int16_t)) != 0)
            std::fprintf(stderr,
                "WARNING: Input ends inside an I/Q sample; the last %zu bytes are dropped.\n",
                got % (2 * sizeof(int16_t)));

        const uint64_t clipped = clipSamples(reinterpret_cast<int16_t*>(p), 2 * nsamps);

        {
            std::lock_guard<std::mutex> lk(rb.lock);
            if (nsamps > 0)
            {
                rb.len[blk] = nsamps;
                rb.head = (rb.head + 1) % rb.nblocks;
                ++rb.count;
            }
            rb.bytesIn += got;
            rb.clipped += clipped;
        }
        rb.notEmpty.notify_one();
    }

    {
        std::lock_guard<std::mutex> lk(rb.lock);
        rb.eof = true;
        rb.readError = err;
    }
    rb.notEmpty.notify_all();
}

////////////////////////////////////////////////////////////
// bladeRF device
////////////////////////////////////////////////////////////

double rangeMin(const bladerf_range* r)
{
    return static_cast<double>(r->min) * r->scale;
}

double rangeMax(const bladerf_range* r)
{
    return static_cast<double>(r->max) * r->scale;
}

const char* speedName(bladerf_dev_speed s)
{
    switch (s)
    {
    case BLADERF_DEVICE_SPEED_SUPER:
        return "USB 3 (SuperSpeed)";
    case BLADERF_DEVICE_SPEED_HIGH:
        return "USB 2 (HighSpeed)";
    default:
        return "unknown";
    }
}

void printDevinfo(FILE* f, size_t i, const bladerf_devinfo& d)
{
    std::fprintf(f,
        "    [%zu] serial %s, %s, USB bus %u address %u\n",
        i,
        d.serial,
        bladerf_backend_str(d.backend),
        static_cast<unsigned>(d.usb_bus),
        static_cast<unsigned>(d.usb_addr));
}

// Print what a device reports about itself and its TX ranges.
void printDevice(FILE* f, bladerf* dev, bladerf_channel ch)
{
    struct bladerf_version fw{}, fpga{};
    char serial[BLADERF_SERIAL_LENGTH] = { 0 };
    bladerf_fpga_size size = BLADERF_FPGA_UNKNOWN;
    const bladerf_range* r = nullptr;

    bladerf_get_serial(dev, serial);
    bladerf_get_fpga_size(dev, &size);
    std::fprintf(f, "Device: %s, serial %s, FPGA %d kLE, %s\n", bladerf_get_board_name(dev), serial, static_cast<int>(size), speedName(bladerf_device_speed(dev)));
    if (bladerf_fw_version(dev, &fw) == 0)
        std::fprintf(f, "    firmware %s", fw.describe);
    const int configured = bladerf_is_fpga_configured(dev);
    if (configured > 0 && bladerf_fpga_version(dev, &fpga) == 0)
        std::fprintf(f, ", FPGA %s\n", fpga.describe);
    else
        std::fprintf(f, ", FPGA not loaded\n");
    if (configured <= 0)
        return;

    std::fprintf(f, "    TX channels: %zu\n", bladerf_get_channel_count(dev, BLADERF_TX));
    if (bladerf_get_frequency_range(dev, ch, &r) == 0)
        std::fprintf(f, "    TX frequency range: %.3f - %.3f MHz\n", rangeMin(r) / 1e6, rangeMax(r) / 1e6);
    if (bladerf_get_sample_rate_range(dev, ch, &r) == 0)
        std::fprintf(f, "    TX sample rate range: %.3f - %.3f MS/s\n", rangeMin(r) / 1e6, rangeMax(r) / 1e6);
    if (bladerf_get_bandwidth_range(dev, ch, &r) == 0)
        std::fprintf(f, "    TX bandwidth range: %.3f - %.3f MHz\n", rangeMin(r) / 1e6, rangeMax(r) / 1e6);
    if (bladerf_get_gain_range(dev, ch, &r) == 0)
        std::fprintf(f, "    TX gain range: %.2f - %.2f dB\n", rangeMin(r), rangeMax(r));
}

int listDevices()
{
    bladerf_devinfo* list = nullptr;
    const int n = bladerf_get_device_list(&list);
    if (n <= 0)
    {
        std::printf("No devices found.\n");
        return 1;
    }
    for (int i = 0; i < n; ++i)
    {
        std::printf("Device %d:\n", i);
        printDevinfo(stdout, static_cast<size_t>(i), list[i]);
        bladerf* dev = nullptr;
        const int st = bladerf_open_with_devinfo(&dev, &list[i]);
        if (st != 0)
        {
            std::printf("    (could not open: %s)\n", bladerf_strerror(st));
            continue;
        }
        printDevice(stdout, dev, BLADERF_CHANNEL_TX(0));
        bladerf_close(dev);
    }
    bladerf_free_device_list(list);
    return 0;
}

class BladeTx
{
  public:
    ~BladeTx() { close(); }

    bool open(const Options& o);
    bool start();
    // Send n samples (blocking). Returns false on an error.
    bool send(const int16_t* iq, unsigned n);
    // End the burst and wait for the queued samples to go out.
    void finish();
    // Read the TX sample clock. Returns false if it cannot be read.
    bool timestamp(uint64_t& ts);
    void close();

  private:
    bladerf* dev_ = nullptr;
    bladerf_channel ch_ = BLADERF_CHANNEL_TX(0);
    double rate_ = 0.0;
    bool enabled_ = false;
    bool inBurst_ = false;
};

bool BladeTx::open(const Options& o)
{
    ch_ = BLADERF_CHANNEL_TX(o.channel);
    rate_ = o.rate;
    int st;

    // Select the device
    bladerf_devinfo* list = nullptr;
    const int n = bladerf_get_device_list(&list);
    if (n <= 0)
    {
        std::fprintf(stderr, "ERROR: No bladeRF device found.\n");
        return false;
    }

    if (o.device.find(':') != std::string::npos)
        st = bladerf_open(&dev_, o.device.c_str()); // libbladeRF device string
    else
    {
        std::vector<int> matches;
        for (int i = 0; i < n; ++i)
        {
            if (o.deviceIndex >= 0 ? i == o.deviceIndex
                                   : toLower(list[i].serial).rfind(toLower(o.device), 0) == 0)
                matches.push_back(i);
        }
        if (matches.size() != 1)
        {
            if (matches.empty() && o.deviceIndex >= 0)
                std::fprintf(stderr, "ERROR: No device with index %d. Found:\n", o.deviceIndex);
            else if (matches.empty())
                std::fprintf(stderr, "ERROR: No device with serial \"%s\". Found:\n", o.device.c_str());
            else
                std::fprintf(stderr, "ERROR: %s; select one with -d or -i:\n",
                    o.device.empty() ? "More than one device found" : "Serial is ambiguous");
            for (int i = 0; i < n; ++i)
                printDevinfo(stderr, static_cast<size_t>(i), list[i]);
            bladerf_free_device_list(list);
            return false;
        }
        st = bladerf_open_with_devinfo(&dev_, &list[matches[0]]);
    }
    bladerf_free_device_list(list);
    if (st != 0)
    {
        dev_ = nullptr;
        std::fprintf(stderr, "ERROR: Failed to open device: %s\n", bladerf_strerror(st));
        return false;
    }

    // FPGA
    if (!o.fpga.empty())
    {
        std::fprintf(stderr, "Loading FPGA image %s ...\n", o.fpga.c_str());
        st = bladerf_load_fpga(dev_, o.fpga.c_str());
        if (st != 0)
        {
            std::fprintf(stderr, "ERROR: Failed to load the FPGA image: %s\n", bladerf_strerror(st));
            return false;
        }
    }
    st = bladerf_is_fpga_configured(dev_);
    if (st <= 0)
    {
        std::fprintf(stderr,
            "ERROR: The FPGA of the %s is not loaded. Put its image (bladeRF: hostedx40.rbf or\n"
            "       hostedx115.rbf; bladeRF 2.0: hostedxA4.rbf or hostedxA9.rbf) into\n"
            "       ~/.config/Nuand/bladeRF/, or give it with -F (see README).\n",
            bladerf_get_board_name(dev_));
        return false;
    }
    printDevice(stderr, dev_, ch_);

    // Check the settings against the board.
    const size_t nch = bladerf_get_channel_count(dev_, BLADERF_TX);
    if (static_cast<size_t>(o.channel) >= nch)
    {
        std::fprintf(stderr, "ERROR: TX channel %d not available (device has %zu).\n", o.channel, nch);
        return false;
    }
    const bladerf_range* r = nullptr;
    if ((st = bladerf_get_frequency_range(dev_, ch_, &r)) != 0 || o.freq < rangeMin(r) || o.freq > rangeMax(r))
    {
        if (st == 0)
            std::fprintf(stderr, "ERROR: Frequency %.3f MHz out of range [%.3f, %.3f] MHz.\n", o.freq / 1e6, rangeMin(r) / 1e6, rangeMax(r) / 1e6);
        else
            std::fprintf(stderr, "ERROR: Failed to get the frequency range: %s\n", bladerf_strerror(st));
        return false;
    }
    if ((st = bladerf_get_sample_rate_range(dev_, ch_, &r)) != 0 || o.rate < rangeMin(r) || o.rate > rangeMax(r))
    {
        if (st == 0)
            std::fprintf(stderr, "ERROR: Sample rate %.3f MS/s out of range [%.3f, %.3f] MS/s.\n", o.rate / 1e6, rangeMin(r) / 1e6, rangeMax(r) / 1e6);
        else
            std::fprintf(stderr, "ERROR: Failed to get the sample rate range: %s\n", bladerf_strerror(st));
        return false;
    }
    const double bw = o.bandwidth > 0.0 ? o.bandwidth : o.rate;
    if ((st = bladerf_get_bandwidth_range(dev_, ch_, &r)) != 0 || bw < rangeMin(r) || bw > rangeMax(r))
    {
        if (st == 0)
            std::fprintf(stderr, "ERROR: Bandwidth %.3f MHz out of range [%.3f, %.3f] MHz.\n", bw / 1e6, rangeMin(r) / 1e6, rangeMax(r) / 1e6);
        else
            std::fprintf(stderr, "ERROR: Failed to get the bandwidth range: %s\n", bladerf_strerror(st));
        return false;
    }
    if ((st = bladerf_get_gain_range(dev_, ch_, &r)) != 0)
    {
        std::fprintf(stderr, "ERROR: Failed to get the gain range: %s\n", bladerf_strerror(st));
        return false;
    }
    const double gmin = rangeMin(r), gmax = rangeMax(r);
    if (o.gain > gmax - gmin)
    {
        std::fprintf(stderr, "ERROR: Gain %.2f dB above the minimum is out of range (at most %.2f dB).\n", o.gain, gmax - gmin);
        return false;
    }
    // bladerf_set_gain() takes whole dB; round up from the minimum so that
    // -g 0 stays inside the range on the bladeRF 2.0 (minimum -23.75 dB).
    const int gainSet = static_cast<int>(std::min(std::ceil(gmin + o.gain - 1e-9), std::floor(gmax)));

    if (bladerf_device_speed(dev_) != BLADERF_DEVICE_SPEED_SUPER && o.rate > USB2_MAX_RATE)
        std::fprintf(stderr,
            "WARNING: The bladeRF is not on USB 3; %.1f MS/s will likely underflow. Use USB 3 or at most %.0f MS/s.\n",
            o.rate / 1e6,
            USB2_MAX_RATE / 1e6);

    // Configure: sample rate, bandwidth, frequency, gain
    bladerf_sample_rate rateAct = 0;
    if ((st = bladerf_set_sample_rate(dev_, ch_, static_cast<bladerf_sample_rate>(o.rate), &rateAct)) != 0)
    {
        std::fprintf(stderr, "ERROR: Failed to set the sample rate: %s\n", bladerf_strerror(st));
        return false;
    }
    if (std::fabs(static_cast<double>(rateAct) - o.rate) > 1.0)
    {
        std::fprintf(stderr, "ERROR: The device runs at %u S/s instead of %.0f S/s.\n", rateAct, o.rate);
        return false;
    }
    bladerf_bandwidth bwAct = 0;
    if ((st = bladerf_set_bandwidth(dev_, ch_, static_cast<bladerf_bandwidth>(bw), &bwAct)) != 0)
    {
        std::fprintf(stderr, "ERROR: Failed to set the bandwidth: %s\n", bladerf_strerror(st));
        return false;
    }
    if ((st = bladerf_set_frequency(dev_, ch_, static_cast<bladerf_frequency>(std::llround(o.freq)))) != 0)
    {
        std::fprintf(stderr, "ERROR: Failed to set the frequency: %s\n", bladerf_strerror(st));
        return false;
    }
    if ((st = bladerf_set_gain(dev_, ch_, gainSet)) != 0)
    {
        std::fprintf(stderr, "ERROR: Failed to set the gain: %s\n", bladerf_strerror(st));
        return false;
    }

    // Read back
    bladerf_frequency freqAct = 0;
    bladerf_gain gainAct = 0;
    bladerf_get_frequency(dev_, ch_, &freqAct);
    const bool gainOk = bladerf_get_gain(dev_, ch_, &gainAct) == 0;
    std::fprintf(stderr,
        "TX%d: %.6f MHz, %.3f MS/s, bandwidth %.3f MHz, gain ",
        o.channel + 1,
        static_cast<double>(freqAct) / 1e6,
        rateAct / 1e6,
        bwAct / 1e6);
    if (gainOk)
        std::fprintf(stderr, "%d dB (%.2f dB above the minimum %.2f dB)\n", gainAct, gainAct - gmin, gmin);
    else
        std::fprintf(stderr, "n/a\n");
    if (std::fabs(static_cast<double>(freqAct) - o.freq) > 1.0)
        std::fprintf(stderr, "NOTE: The frequency is %.0f Hz off the requested one (tuning step).\n", static_cast<double>(freqAct) - o.freq);

    // Metadata format: the FPGA's TX timestamp counter, used to detect
    // underflows, only runs with metadata enabled.
    st = bladerf_sync_config(dev_, BLADERF_TX_X1, BLADERF_FORMAT_SC16_Q11_META, NUM_BUFFERS, SAMPLES_PER_BUFFER, NUM_TRANSFERS, TIMEOUT_MS);
    if (st != 0)
    {
        std::fprintf(stderr, "ERROR: Failed to configure the TX stream: %s\n", bladerf_strerror(st));
        return false;
    }
    return true;
}

bool BladeTx::start()
{
    // The module must be enabled after bladerf_sync_config().
    const int st = bladerf_enable_module(dev_, ch_, true);
    if (st != 0)
    {
        std::fprintf(stderr, "ERROR: Failed to enable TX: %s\n", bladerf_strerror(st));
        return false;
    }
    enabled_ = true;
    return true;
}

bool BladeTx::send(const int16_t* iq, unsigned n)
{
    bladerf_metadata meta{};
    // One burst for the whole run. TX_NOW marks every message "now": the
    // FPGA sends each as soon as it has it, and never drops late ones.
    meta.flags = inBurst_ ? 0 : (BLADERF_META_FLAG_TX_BURST_START | BLADERF_META_FLAG_TX_NOW);
    const int st = bladerf_sync_tx(dev_, iq, n, &meta, TIMEOUT_MS);
    if (st != 0)
    {
        std::fprintf(stderr, "\nERROR: TX send failed: %s\n", bladerf_strerror(st));
        return false;
    }
    inBurst_ = true;
    return true;
}

void BladeTx::finish()
{
    if (!inBurst_)
        return;
    const int16_t zeros[2 * END_ZEROS] = {};
    bladerf_metadata meta{};
    meta.flags = BLADERF_META_FLAG_TX_BURST_END;
    const int st = bladerf_sync_tx(dev_, zeros, END_ZEROS, &meta, TIMEOUT_MS);
    inBurst_ = false;
    if (st != 0)
    {
        std::fprintf(stderr, "ERROR: Failed to end the burst: %s\n", bladerf_strerror(st));
        return;
    }
    // Let the queued buffers go out before TX is disabled.
    const double queued = static_cast<double>(NUM_BUFFERS) * SAMPLES_PER_BUFFER / rate_;
    std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(queued * 1000.0) + DRAIN_MARGIN_MS));
}

bool BladeTx::timestamp(uint64_t& ts)
{
    bladerf_timestamp t = 0;
    if (bladerf_get_timestamp(dev_, BLADERF_TX, &t) != 0)
        return false;
    ts = t;
    return true;
}

void BladeTx::close()
{
    if (dev_)
    {
        if (enabled_)
            bladerf_enable_module(dev_, ch_, false);
        enabled_ = false;
        bladerf_close(dev_);
        dev_ = nullptr;
    }
}

////////////////////////////////////////////////////////////
// Player
////////////////////////////////////////////////////////////

// Underflow detection with a device.
//
// libbladeRF does not report TX underflows. The FPGA's TX timestamp counts
// the device's samples whether it has data or not, so
//   deficit = (samples clocked since start) - (samples sent)
//           = (DAC idle samples) + constant - (samples queued for the device).
// After a send that had to wait for a free buffer, the queue is full and the
// queued amount is constant too, so a rise of the deficit measured at those
// moments is time the DAC had no samples. The baseline is the highest
// deficit in the first second, because the measurement varies by about one
// USB buffer with where the send falls in the buffer cycle.
struct GapMeter {
    bool ok = false; // the device clock can be read
    uint64_t t0 = 0; // device clock when the stream started
    bool haveBase = false;
    int64_t base = 0; // highest deficit in the warm-up time
    int64_t lost = 0; // highest rise of the deficit above base
    Clock::time_point lastCheck;
    Clock::time_point hostStart; // for the device clock rate (-v)
    uint64_t lastClocked = 0; // device samples at the last check
    int64_t lastDeficit = 0;
};

struct Player {
    Ring ring;
    double rate = DEFAULT_RATE;
    bool dryRun = false;
    BladeTx* tx = nullptr;
    GapMeter gap;
    uint64_t samplesSent = 0;
    uint64_t underflows = 0; // dry run: late blocks; device: gap events
    Clock::time_point tStart;
    Clock::time_point tLastStatus;
    uint64_t lastBytesIn = 0;
};

void noteUnderflow(Player& pl)
{
    ++pl.underflows;
    std::fputc('U', stderr);
    std::fflush(stderr);
}

// Device: check for DAC gaps after a send that waited sendTime seconds for
// n samples.
void checkDevice(Player& pl, double sendTime, size_t n)
{
    GapMeter& g = pl.gap;
    if (!g.ok)
        return;
    const bool queueFull = sendTime > FULL_QUEUE_WAIT * static_cast<double>(n) / pl.rate;
    if (!queueFull || secondsSince(g.lastCheck) < CLOCK_CHECK_S)
        return;
    g.lastCheck = Clock::now();

    uint64_t ts;
    if (!pl.tx->timestamp(ts))
    {
        g.ok = false;
        std::fprintf(stderr, "\nNOTE: Cannot read the device clock; underflows are not counted.\n");
        return;
    }
    g.lastClocked = ts - g.t0;
    const int64_t deficit = static_cast<int64_t>(ts - g.t0) - static_cast<int64_t>(pl.samplesSent);
    g.lastDeficit = deficit;
    const int64_t threshold = static_cast<int64_t>(GAP_THRESHOLD_BUFFERS * SAMPLES_PER_BUFFER);
    if (secondsSince(g.hostStart) < WARMUP_S)
    {
        if (!g.haveBase || deficit > g.base)
            g.base = deficit;
        g.haveBase = true;
        return;
    }
    if (!g.haveBase)
    {
        g.base = deficit;
        g.haveBase = true;
        return;
    }
    if (deficit - g.base > g.lost + threshold)
    {
        g.lost = deficit - g.base;
        noteUnderflow(pl);
    }
}

// Status line once a second. Call with the ring lock held.
void statusLine(Player& pl)
{
    const Clock::time_point now = Clock::now();
    const double dt = std::chrono::duration<double>(now - pl.tLastStatus).count();
    if (dt < 1.0)
        return;
    const int elapsed = static_cast<int>(std::chrono::duration<double>(now - pl.tStart).count());
    const Ring& rb = pl.ring;

    std::fprintf(stderr,
        "%02d:%02d:%02d  sent %7.1f s  ring %3.0f%%  in %5.1f MB/s  underflows ",
        elapsed / 3600,
        (elapsed % 3600) / 60,
        elapsed % 60,
        static_cast<double>(pl.samplesSent) / pl.rate,
        100.0 * static_cast<double>(rb.count) / static_cast<double>(rb.nblocks),
        static_cast<double>(rb.bytesIn - pl.lastBytesIn) / dt / 1e6);
    if (pl.dryRun)
        std::fprintf(stderr, "%" PRIu64, pl.underflows);
    else if (pl.gap.ok)
        std::fprintf(stderr, "%" PRIu64 " (%.1f ms)", pl.underflows, 1e3 * static_cast<double>(pl.gap.lost) / pl.rate);
    else
        std::fprintf(stderr, "n/a");
    std::fprintf(stderr, "  clipped %" PRIu64 "\n", rb.clipped);

    if (g_verbose && !pl.dryRun && pl.gap.ok && pl.gap.lastClocked > 0)
    {
        const double host = std::chrono::duration<double>(pl.gap.lastCheck - pl.gap.hostStart).count();
        std::fprintf(stderr,
            "          device clock %.4f MS/s (host time), queue %.1f ms, deficit above baseline %+.1f ms\n",
            static_cast<double>(pl.gap.lastClocked) / host / 1e6,
            -1e3 * static_cast<double>(pl.gap.base) / pl.rate,
            1e3 * static_cast<double>(pl.gap.lastDeficit - pl.gap.base) / pl.rate);
    }

    pl.tLastStatus = now;
    pl.lastBytesIn = rb.bytesIn;
}

// Wait for the prefill, the end of input or a stop request.
void waitPrefill(Player& pl, size_t blocks)
{
    std::unique_lock<std::mutex> lk(pl.ring.lock);
    while (pl.ring.count < blocks && !pl.ring.eof && !g_stop.load())
        pl.ring.notEmpty.wait_for(lk, std::chrono::milliseconds(WAIT_TIMEOUT_MS));
}

// Wait for the next filled block and return its length in samples, or 0
// when the input has ended or a stop was requested.
//
// In a dry run, tDue is the time the block must be ready, as the DAC would
// need it. A block that is not ready by then counts as one underflow, and
// *tDue moves to the time it arrives. With a device, tDue is null.
size_t nextBlock(Player& pl, Clock::time_point* tDue, int16_t** blk)
{
    Ring& rb = pl.ring;
    bool late = false;
    size_t n = 0;

    std::unique_lock<std::mutex> lk(rb.lock);
    while (rb.count == 0 && !rb.eof && !g_stop.load())
    {
        const Clock::time_point now = Clock::now();
        statusLine(pl);
        if (tDue && !late && now >= *tDue)
        {
            late = true;
            noteUnderflow(pl);
        }
        Clock::time_point until = now + std::chrono::milliseconds(WAIT_TIMEOUT_MS);
        if (tDue && !late && *tDue < until)
            until = *tDue;
        rb.notEmpty.wait_until(lk, until);
    }
    if (rb.count > 0 && !g_stop.load())
    {
        *blk = rb.block(rb.tail);
        n = rb.len[rb.tail];
        if (late)
            *tDue = Clock::now();
    }
    return n;
}

void releaseBlock(Player& pl)
{
    {
        std::lock_guard<std::mutex> lk(pl.ring.lock);
        pl.ring.tail = (pl.ring.tail + 1) % pl.ring.nblocks;
        --pl.ring.count;
        statusLine(pl);
    }
    pl.ring.notFull.notify_one();
}

// Ask for realtime priority for the calling (TX) thread.
bool setRealtimePriority()
{
#ifdef _WIN32
    return SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL) != 0;
#else
    sched_param sp{};
    sp.sched_priority = sched_get_priority_min(SCHED_FIFO) +
                        (sched_get_priority_max(SCHED_FIFO) - sched_get_priority_min(SCHED_FIFO)) / 2;
    return pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) == 0;
#endif
}

} // namespace

int main(int argc, char* argv[])
{
    Options o;
    const int prc = parseArgs(argc, argv, o);
    if (prc >= 0)
        return prc;

    g_verbose = o.verbose;
    bladerf_log_set_verbosity(o.verbose ? BLADERF_LOG_LEVEL_INFO : BLADERF_LOG_LEVEL_WARNING);

    if (o.list)
        return listDevices();

    Input in;
    if (!in.open(o.input))
        return 1;

    std::signal(SIGINT, signalHandler);
#ifdef SIGTERM
    std::signal(SIGTERM, signalHandler);
#endif

    if (std::fabs(o.freq - DEFAULT_FREQ) < 1.0)
        std::fprintf(stderr, "Note: S-band; afs_sim must be built without DEMO_L1.\n");
    else if (std::fabs(o.freq - L1_FREQ) < 1.0)
        std::fprintf(stderr, "Note: L1; afs_sim must be built with DEMO_L1 (its default).\n");
    else
        std::fprintf(stderr, "Note: %.6f MHz is neither the AFS S-band nor the L1 test frequency.\n", o.freq / 1e6);

    Player pl;
    pl.rate = o.rate;
    pl.dryRun = o.dryRun;

    size_t nblocks = static_cast<size_t>(std::ceil(RING_SECONDS * o.rate / BLOCK_SAMPLES));
    const size_t prefill = static_cast<size_t>(std::ceil(PREFILL_SECONDS * o.rate / BLOCK_SAMPLES));
    nblocks = std::max(nblocks, prefill + 2);
    try
    {
        pl.ring.init(nblocks, BLOCK_SAMPLES);
    } catch (const std::bad_alloc&)
    {
        std::fprintf(stderr, "ERROR: Failed to allocate the ring buffer.\n");
        return 1;
    }

    BladeTx tx;
    pl.tx = &tx;
    int rc = 0;

    if (o.dryRun)
        std::fprintf(stderr, "Dry run: no device is opened and nothing is transmitted.\n");
    else if (!tx.open(o))
        return 1;
    if (g_stop.load())
        return 0;

    std::thread reader;
    try
    {
        reader = std::thread(readerTask, std::ref(in), std::ref(pl.ring));
    } catch (const std::system_error&)
    {
        std::fprintf(stderr, "ERROR: Failed to start the reader thread.\n");
        return 1;
    }

    std::fprintf(stderr, "Buffering %.1f s of input ...\n", PREFILL_SECONDS);
    waitPrefill(pl, prefill);

    bool started = false;
    if (!g_stop.load())
    {
        bool haveInput;
        {
            std::lock_guard<std::mutex> lk(pl.ring.lock);
            haveInput = pl.ring.count > 0;
        }
        if (!haveInput)
            ; // empty input, reported below
        else if (o.dryRun)
            started = true;
        else if (tx.start())
            started = true;
        else
            rc = 1;
    }

    if (started)
    {
        {
            std::lock_guard<std::mutex> lk(pl.ring.lock);
            pl.tStart = Clock::now();
            pl.tLastStatus = pl.tStart;
            pl.lastBytesIn = pl.ring.bytesIn;
        }
        std::fprintf(stderr,
            "%s at %.6f MHz, %.3f MS/s. Press Ctrl-C to stop.\n",
            o.dryRun ? "Dry run" : "Transmitting",
            o.freq / 1e6,
            o.rate / 1e6);

        int16_t* blk = nullptr;
        size_t n;
        if (o.dryRun)
        {
            Clock::time_point tDue = Clock::now();
            while ((n = nextBlock(pl, &tDue, &blk)) > 0)
            {
                // The DAC would start this block now.
                while (!g_stop.load() && Clock::now() < tDue)
                    std::this_thread::sleep_until(std::min(tDue, Clock::now() + std::chrono::milliseconds(WAIT_TIMEOUT_MS)));
                if (g_stop.load())
                    break;
                tDue += std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(n / o.rate));
                pl.samplesSent += n;
                releaseBlock(pl);
            }
        }
        else
        {
            // afs_sim keeps every core busy in bursts, so ask for realtime
            // priority for the thread that feeds the device.
            if (setRealtimePriority())
                std::fprintf(stderr, "TX thread: realtime priority.\n");
            else
                std::fprintf(stderr, "Note: no realtime priority for the TX thread (see README, \"Underflows\").\n");

            pl.gap.ok = tx.timestamp(pl.gap.t0);
            pl.gap.hostStart = Clock::now();
            pl.gap.lastCheck = pl.gap.hostStart;
            if (!pl.gap.ok)
                std::fprintf(stderr, "NOTE: Cannot read the device clock; underflows are not counted.\n");

            while ((n = nextBlock(pl, nullptr, &blk)) > 0)
            {
                const Clock::time_point t = Clock::now();
                if (!tx.send(blk, static_cast<unsigned>(n)))
                {
                    rc = 1;
                    break;
                }
                const double sendTime = secondsSince(t);
                pl.samplesSent += n;
                checkDevice(pl, sendTime, n);
                releaseBlock(pl);
            }
            if (rc == 0 && !g_stop.load())
                std::fprintf(stderr, "End of input; waiting for the device to send the last samples ...\n");
            if (rc == 0)
                tx.finish();
        }
    }

    if (g_stop.load())
        std::fprintf(stderr, "\nStopped by signal.\n");

    // Make the reader stop too if the TX loop ended early.
    g_stop.store(true);
    pl.ring.notFull.notify_all();
    if (reader.joinable())
        reader.join();

    tx.close();

    std::fprintf(stderr,
        "%s %.1f s of samples (%" PRIu64 "); underflows ",
        o.dryRun ? "Consumed" : "Sent",
        static_cast<double>(pl.samplesSent) / o.rate,
        pl.samplesSent);
    if (o.dryRun)
        std::fprintf(stderr, "%" PRIu64, pl.underflows);
    else if (pl.gap.ok)
        std::fprintf(stderr, "%" PRIu64 " (device idle %.1f ms)", pl.underflows, 1e3 * static_cast<double>(pl.gap.lost) / o.rate);
    else
        std::fprintf(stderr, "n/a");
    std::fprintf(stderr, "; clipped values %" PRIu64 "\n", pl.ring.clipped);

    if (pl.ring.readError)
        rc = 1;
    else if (pl.ring.bytesIn == 0)
    {
        std::fprintf(stderr,
            "ERROR: No I/Q samples were read from the input. "
            "Check afs_sim's messages (run it without 2>/dev/null).\n");
        rc = 1;
    }
    else if (rc == 0 && o.dryRun && pl.underflows > 0)
        rc = 2;

    return rc;
}
