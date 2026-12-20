// limengplayer - transmit LANS AFS I/Q samples from afs_sim with a LimeSDR,
// using the native C++ API of LimeSuiteNG.
//
//   afs_sim -t 90 - 2>/dev/null | limengplayer -
//
// Input: interleaved int16 I/Q (I, Q, I, Q, ...) scaled for a 12-bit DAC
// (+-2047), as afs_sim writes it by default. It is sent to the device as
// LimeSuiteNG I12 samples without scaling.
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
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <system_error>
#include <thread>
#include <type_traits>
#include <vector> // limesuiteng/StreamConfig.h uses std::vector without including it

#include <limesuiteng/DeviceHandle.h>
#include <limesuiteng/DeviceRegistry.h>
#include <limesuiteng/Logger.h>
#include <limesuiteng/RFStream.h>
#include <limesuiteng/SDRConfig.h>
#include <limesuiteng/SDRDescriptor.h>
#include <limesuiteng/SDRDevice.h>
#include <limesuiteng/StreamConfig.h>
#include <limesuiteng/complex.h>

// LimeSuiteNG after v25.1.0 replaced RFStream::StreamTx(..., StreamMeta*,
// timeout) with RFStream::Transmit(..., StreamTxMeta*) declared in
// StreamMeta.h. Use whichever is installed.
#if __has_include(<limesuiteng/StreamMeta.h>)
    #include <limesuiteng/StreamMeta.h>
    #define LIMENG_TX_API_TRANSMIT 1
#else
    #define LIMENG_TX_API_TRANSMIT 0
#endif

using lime::eGainTypes;
using lime::OpStatus;
using lime::TRXDir;
using Clock = std::chrono::steady_clock;

static_assert(sizeof(lime::complex12_t) == 2 * sizeof(int16_t), "complex12_t must be two int16 values");
static_assert(std::is_standard_layout<lime::complex12_t>::value, "complex12_t must be standard layout");

namespace {

constexpr double DEFAULT_RATE = 12.0e6;
constexpr double DEFAULT_FREQ = 2492.028e6; // LANS AFS, S-band
constexpr double L1_FREQ = 1575.42e6; // afs_sim built with DEMO_L1
constexpr double DEFAULT_GAIN = 0.4; // normalized, as limeplayer
constexpr double PATH_SPLIT_FREQ = 2.0e9; // low / high TX band

constexpr int16_t DAC_MAX = 2047; // I12 range is [-2048, 2047]
constexpr int16_t DAC_MIN = -2048;

// I/Q samples per ring block and per TX call. LimeSuiteNG v25.1.0 copies
// samples into a packet with a 16-bit count (SamplesPacket::push), so a call
// with 65536 samples copies none and StreamTx spins forever. 43520 =
// 32 x 1360 = 170 x 256 is a whole number of TX packets on both gateware
// types (4096-byte FT601 packets, or 256-sample packets), so no call leaves
// a partial packet behind. limegpsng uses the same size.
constexpr size_t BLOCK_SAMPLES = 43520;
constexpr uint32_t MAX_SAMPLES_PER_CALL = 43520; // keep each TX call below 65536
constexpr double RING_SECONDS = 1.0; // ring buffer length
constexpr double PREFILL_SECONDS = 0.3; // buffered before the stream starts
constexpr int WAIT_TIMEOUT_MS = 100;
constexpr double SEND_TIMEOUT_S = 2.0; // no progress in StreamTx for this long: error
constexpr double DRAIN_TIMEOUT_S = 2.0; // wait for the TX FIFO at the end
constexpr int DRAIN_TAIL_MS = 50; // DMA buffers in flight after the FIFO is empty
constexpr double GAP_THRESHOLD_S = 0.001; // DAC idle time counted as an underflow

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

std::string joinNames(const std::vector<std::string>& names, size_t first = 0)
{
    std::string out;
    for (size_t i = first; i < names.size(); ++i)
    {
        if (!out.empty())
            out += ", ";
        out += names[i];
    }
    return out;
}

////////////////////////////////////////////////////////////
// Options
////////////////////////////////////////////////////////////

struct Options {
    double rate = DEFAULT_RATE;
    double freq = DEFAULT_FREQ;
    double gainNorm = DEFAULT_GAIN;
    std::optional<double> gainDb;
    std::optional<double> lpf; // default: the sample rate
    int channel = 0;
    std::string path; // name or index; empty = board default
    std::string deviceFilter;
    int deviceIndex = -1;
    bool list = false;
    bool dryRun = false;
    bool verbose = false;
    std::string input;
};

void usage(const char* prog)
{
    std::fprintf(stderr,
        "Usage: %s [options] file | -\n"
        "Transmit LANS AFS I/Q samples (int16, from afs_sim) with a LimeSDR (LimeSuiteNG).\n"
        "  -s <rate>       sample rate in Hz; values below 1e6 are MHz (default %.0f)\n"
        "  -f <freq>       TX frequency in Hz; values below 1e4 are MHz (default %.0f)\n"
        "                  use -f 1575.42 with afs_sim built with DEMO_L1\n"
        "  -g <gain>       normalized TX gain 0.0 .. 1.0 (default %.1f)\n"
        "  --gain-db <dB>  TX gain in dB (overrides -g)\n"
        "  -c <chan>       TX channel 0 or 1 (default 0)\n"
        "  -a <path>       TX path by name (Band1, Band2) or index 1, 2\n"
        "                  (default: by board and frequency, see README)\n"
        "  -b <bw>         TX LPF bandwidth in Hz; values below 1e6 are MHz\n"
        "                  (default: the sample rate, at least the device minimum)\n"
        "  -d <filter>     select a device by name, serial or handle string\n"
        "  -i <index>      select a device by its index in the list\n"
        "  -l, --list      list devices, TX paths, gain and LPF ranges, then exit\n"
        "  -n              dry run: no device, no RF; consume samples in real time\n"
        "                  and count late blocks as underflows\n"
        "  -v              verbose: LimeSuiteNG messages and stream statistics\n"
        "  -h, --help      show this help\n"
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
            ok = parseDouble(val, v) && v >= 0.0 && v <= 1.0;
            o.gainNorm = v;
            ++i;
        }
        else if (a == "--gain-db" && hasVal)
        {
            ok = parseDouble(val, v);
            o.gainDb = v;
            ++i;
        }
        else if (a == "-b" && hasVal)
        {
            ok = parseDouble(val, v) && v > 0.0;
            o.lpf = v < 1.0e6 ? v * 1.0e6 : v;
            ++i;
        }
        else if (a == "-c" && hasVal)
        {
            ok = parseIndex(val, o.channel);
            ++i;
        }
        else if (a == "-a" && hasVal)
        {
            o.path = val;
            ++i;
        }
        else if (a == "-d" && hasVal)
        {
            o.deviceFilter = val;
            ++i;
        }
        else if (a == "-i" && hasVal)
        {
            ok = parseIndex(val, o.deviceIndex);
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

    if (!o.deviceFilter.empty() && o.deviceIndex >= 0)
    {
        std::fprintf(stderr, "ERROR: Give either -d or -i, not both.\n");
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
                "ERROR: The input is a terminal. Pipe afs_sim into limengplayer:\n"
                "       afs_sim -t 90 - 2>/dev/null | limengplayer -\n");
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

// Saturate to the I12 range. Returns the number of saturated values.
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
// LimeSuiteNG device
////////////////////////////////////////////////////////////

const char* levelName(lime::LogLevel lvl)
{
    switch (lvl)
    {
    case lime::LogLevel::Critical:
        return "CRITICAL";
    case lime::LogLevel::Error:
        return "ERROR";
    case lime::LogLevel::Warning:
        return "WARNING";
    case lime::LogLevel::Info:
        return "INFO";
    case lime::LogLevel::Verbose:
        return "VERBOSE";
    case lime::LogLevel::Debug:
        return "DEBUG";
    }
    return "?";
}

void logHandler(const lime::LogLevel lvl, const std::string& msg)
{
    if (lvl > (g_verbose ? lime::LogLevel::Info : lime::LogLevel::Warning))
        return;
    // LimeSuiteNG logs per-second stream statistics, as a warning when its
    // counters change. The RX side always runs (for timestamps) and its host
    // FIFO overflows when only TX is used, and the TX underrun counter only
    // counts timestamped packets, which limengplayer does not send. The
    // player's status line reports the TX state instead.
    if (!g_verbose && msg.find("MB/s | TS:") != std::string::npos)
        return;
    std::fprintf(stderr, "[LimeSuiteNG %s] %s\n", levelName(lvl), msg.c_str());
}

bool handleMatches(const lime::DeviceHandle& h, const std::string& filter)
{
    if (h.IsEqualIgnoringEmpty(lime::DeviceHandle(filter)))
        return true;
    const std::string f = toLower(filter);
    for (const std::string& field : { h.name, h.serial, h.addr, h.media, h.Serialize() })
    {
        if (!field.empty() && toLower(field).find(f) != std::string::npos)
            return true;
    }
    return false;
}

// Default TX path by board and frequency. The LMS7002M has two TX outputs
// and the boards connect them to different RF parts, so the path ranges in
// the LimeSuiteNG descriptor (Band1 below 1.9 GHz, Band2 2-2.6 GHz) do not
// hold for every board. See README for which entries were measured.
std::string defaultTxPath(const std::string& board, double freq)
{
    const bool high = freq >= PATH_SPLIT_FREQ;
    if (board == "LimeSDR-Mini_v2")
        return high ? "Band1" : "Band2";
    if (board == "LimeSDR-USB")
        return high ? "Band2" : "Band1";
    return std::string();
}

void printSoc(const lime::RFSOCDescriptor& soc)
{
    std::printf("    RF chip: %s, channels: %u\n", soc.name.c_str(), static_cast<unsigned>(soc.channelCount));
    std::printf("    Frequency range: %.3f - %.3f MHz\n", soc.frequencyRange.min / 1e6, soc.frequencyRange.max / 1e6);
    std::printf("    Sample rate range: %.3f - %.3f MS/s\n", soc.samplingRateRange.min / 1e6, soc.samplingRateRange.max / 1e6);

    auto pn = soc.pathNames.find(TRXDir::Tx);
    if (pn != soc.pathNames.end())
    {
        std::printf("    TX paths:\n");
        for (size_t i = 0; i < pn->second.size(); ++i)
            std::printf("      [%zu] %s\n", i, pn->second[i].c_str());
    }
    auto gr = soc.gainRange.find(TRXDir::Tx);
    if (gr != soc.gainRange.end())
    {
        auto g = gr->second.find(eGainTypes::GENERIC);
        if (g != gr->second.end())
            std::printf("    TX gain range: %.1f - %.1f dB\n", g->second.min, g->second.max);
    }
    auto lr = soc.lowPassFilterRange.find(TRXDir::Tx);
    if (lr != soc.lowPassFilterRange.end())
        std::printf("    TX LPF range: %.3f - %.3f MHz\n", lr->second.min / 1e6, lr->second.max / 1e6);
}

int listDevices()
{
    const std::vector<lime::DeviceHandle> handles = lime::DeviceRegistry::enumerate();
    if (handles.empty())
    {
        std::printf("No devices found.\n");
        return 1;
    }
    for (size_t i = 0; i < handles.size(); ++i)
    {
        const lime::DeviceHandle& h = handles[i];
        std::printf("Device %zu: %s\n", i, h.Serialize().c_str());
        lime::SDRDevice* dev = lime::DeviceRegistry::makeDevice(h);
        if (!dev)
        {
            std::printf("    (could not open: %s)\n", lime::GetLastErrorMessageCString());
            continue;
        }
        const lime::SDRDescriptor& d = dev->GetDescriptor();
        std::printf("    Name: %s, serial: 0x%llx\n", d.name.c_str(), static_cast<unsigned long long>(d.serialNumber));
        std::printf("    HW %s, FW %s, GW %s.%s\n",
            d.hardwareVersion.c_str(),
            d.firmwareVersion.c_str(),
            d.gatewareVersion.c_str(),
            d.gatewareRevision.c_str());
        for (const lime::RFSOCDescriptor& soc : d.rfSOC)
            printSoc(soc);
        const std::string lo = defaultTxPath(d.name, L1_FREQ);
        const std::string hi = defaultTxPath(d.name, DEFAULT_FREQ);
        if (lo.empty())
            std::printf("    limengplayer default TX path: none, select one with -a\n");
        else
            std::printf("    limengplayer default TX path: %s below 2 GHz, %s above\n", lo.c_str(), hi.c_str());
        lime::DeviceRegistry::freeDevice(dev);
    }
    return 0;
}

class LimeTx
{
  public:
    ~LimeTx() { close(); }

    bool open(const Options& o);
    bool start();
    // Send n samples, retrying until all are accepted. False on an error.
    bool send(const int16_t* iq, uint32_t n);
    // Push the last partial packet and wait for the TX FIFO to empty.
    void finish();
    void stats(lime::StreamStats& tx) { stream_->StreamStatus(nullptr, &tx); }
    uint64_t hardwareTimestamp() const { return stream_->GetHardwareTimestamp(); }
    void close();

  private:
    uint32_t sendOnce(const int16_t* iq, uint32_t n, bool flush);

    lime::SDRDevice* dev_ = nullptr;
    std::unique_ptr<lime::RFStream> stream_;
    bool streaming_ = false;
    uint8_t channel_ = 0;
    double rate_ = 0.0;
    uint64_t timestamp_ = 0; // samples sent, for StreamMeta continuity
};

bool LimeTx::open(const Options& o)
{
    channel_ = static_cast<uint8_t>(o.channel);
    rate_ = o.rate;

    const std::vector<lime::DeviceHandle> handles = lime::DeviceRegistry::enumerate();
    if (handles.empty())
    {
        std::fprintf(stderr, "ERROR: No LimeSDR device found.\n");
        return false;
    }

    lime::DeviceHandle handle;
    if (o.deviceIndex >= 0)
    {
        if (static_cast<size_t>(o.deviceIndex) >= handles.size())
        {
            std::fprintf(stderr, "ERROR: No device with index %d. Found:\n", o.deviceIndex);
            for (size_t i = 0; i < handles.size(); ++i)
                std::fprintf(stderr, "    [%zu] %s\n", i, handles[i].Serialize().c_str());
            return false;
        }
        handle = handles[o.deviceIndex];
    }
    else
    {
        std::vector<lime::DeviceHandle> matches;
        for (const lime::DeviceHandle& h : handles)
        {
            if (o.deviceFilter.empty() || handleMatches(h, o.deviceFilter))
                matches.push_back(h);
        }
        if (matches.empty())
        {
            std::fprintf(stderr, "ERROR: No device matches \"%s\". Found:\n", o.deviceFilter.c_str());
            for (const lime::DeviceHandle& h : handles)
                std::fprintf(stderr, "    %s\n", h.Serialize().c_str());
            return false;
        }
        if (matches.size() > 1)
        {
            std::fprintf(stderr,
                "ERROR: %s; select one with -d or -i:\n",
                o.deviceFilter.empty() ? "More than one device found" : "Device filter is ambiguous");
            for (size_t i = 0; i < handles.size(); ++i)
                std::fprintf(stderr, "    [%zu] %s\n", i, handles[i].Serialize().c_str());
            return false;
        }
        handle = matches[0];
    }

    std::fprintf(stderr, "Opening device: %s\n", handle.Serialize().c_str());
    dev_ = lime::DeviceRegistry::makeDevice(handle);
    if (!dev_)
    {
        std::fprintf(stderr, "ERROR: Failed to open device: %s\n", lime::GetLastErrorMessageCString());
        return false;
    }
    dev_->SetMessageLogCallback(logHandler);

    const lime::SDRDescriptor& d = dev_->GetDescriptor();
    std::fprintf(stderr,
        "Device: %s, serial 0x%llx, FW %s, GW %s.%s\n",
        d.name.c_str(),
        static_cast<unsigned long long>(d.serialNumber),
        d.firmwareVersion.c_str(),
        d.gatewareVersion.c_str(),
        d.gatewareRevision.c_str());

    if (dev_->Init() != OpStatus::Success)
    {
        std::fprintf(stderr, "ERROR: Device Init failed: %s\n", lime::GetLastErrorMessageCString());
        return false;
    }
    if (d.rfSOC.empty())
    {
        std::fprintf(stderr, "ERROR: Device reports no RF chip.\n");
        return false;
    }
    const lime::RFSOCDescriptor& soc = d.rfSOC[0];

    // Check the settings against the descriptor.
    if (o.channel >= soc.channelCount)
    {
        std::fprintf(stderr,
            "ERROR: TX channel %d not available (device has %u).\n",
            o.channel,
            static_cast<unsigned>(soc.channelCount));
        return false;
    }
    if (o.freq < soc.frequencyRange.min || o.freq > soc.frequencyRange.max)
    {
        std::fprintf(stderr,
            "ERROR: Frequency %.3f MHz out of range [%.3f, %.3f] MHz.\n",
            o.freq / 1e6,
            soc.frequencyRange.min / 1e6,
            soc.frequencyRange.max / 1e6);
        return false;
    }
    if (o.rate < soc.samplingRateRange.min || o.rate > soc.samplingRateRange.max)
    {
        std::fprintf(stderr,
            "ERROR: Sample rate %.3f MS/s out of range [%.3f, %.3f] MS/s.\n",
            o.rate / 1e6,
            soc.samplingRateRange.min / 1e6,
            soc.samplingRateRange.max / 1e6);
        return false;
    }

    // TX path
    const std::vector<std::string>& paths = soc.pathNames.at(TRXDir::Tx);
    std::string pathArg = o.path;
    if (pathArg.empty())
    {
        pathArg = defaultTxPath(d.name, o.freq);
        if (pathArg.empty())
        {
            std::fprintf(stderr,
                "ERROR: No default TX path for \"%s\"; select one with -a (%s).\n",
                d.name.c_str(),
                joinNames(paths, 1).c_str());
            return false;
        }
    }
    int pathIdx = -1;
    int idx;
    if (parseIndex(pathArg.c_str(), idx))
        pathIdx = idx < static_cast<int>(paths.size()) ? idx : -1;
    else
    {
        for (size_t i = 0; i < paths.size(); ++i)
        {
            if (toLower(paths[i]) == toLower(pathArg))
                pathIdx = static_cast<int>(i);
        }
    }
    if (pathIdx <= 0) // index 0 is "None"
    {
        std::fprintf(stderr, "ERROR: Unknown TX path \"%s\". Available: %s\n", pathArg.c_str(), joinNames(paths, 1).c_str());
        return false;
    }

    // Gain
    const lime::Range<double> gr = soc.gainRange.at(TRXDir::Tx).at(eGainTypes::GENERIC);
    double gainDb = gr.min + o.gainNorm * (gr.max - gr.min);
    if (o.gainDb)
    {
        gainDb = *o.gainDb;
        if (gainDb < gr.min || gainDb > gr.max)
        {
            std::fprintf(stderr, "ERROR: TX gain %.1f dB out of range [%.1f, %.1f] dB.\n", gainDb, gr.min, gr.max);
            return false;
        }
    }

    // LPF
    const lime::Range<double> lr = soc.lowPassFilterRange.at(TRXDir::Tx);
    double lpf;
    if (o.lpf)
    {
        lpf = *o.lpf;
        if (lpf < lr.min || lpf > lr.max)
        {
            std::fprintf(stderr, "ERROR: TX LPF %.3f MHz out of range [%.3f, %.3f] MHz.\n", lpf / 1e6, lr.min / 1e6, lr.max / 1e6);
            return false;
        }
    }
    else
        lpf = std::clamp(o.rate, lr.min, lr.max);

    lime::SDRConfig sc;
    lime::ChannelConfig& ch = sc.channel[channel_];
    ch.rx.enabled = false;
    // Some boards (LimeSDR Mini) set the sample rate from the RX settings,
    // even for a TX-only configuration.
    ch.rx.sampleRate = o.rate;
    ch.tx.enabled = true;
    ch.tx.centerFrequency = o.freq;
    ch.tx.sampleRate = o.rate;
    ch.tx.lpf = lpf;
    ch.tx.gain[eGainTypes::GENERIC] = gainDb;
    ch.tx.path = static_cast<uint8_t>(pathIdx);
    ch.tx.calibrate = lime::CalibrationFlag::DCIQ;

    std::fprintf(stderr,
        "Configuring TX: channel %d, %.6f MHz, %.3f MS/s, path %s, gain %.1f dB, LPF %.3f MHz\n",
        o.channel,
        o.freq / 1e6,
        o.rate / 1e6,
        paths[pathIdx].c_str(),
        gainDb,
        lpf / 1e6);

    OpStatus st;
    try
    {
        st = dev_->Configure(sc, 0);
    } catch (const std::exception& e)
    {
        std::fprintf(stderr, "ERROR: Configure failed: %s\n", e.what());
        return false;
    }
    if (st != OpStatus::Success)
    {
        std::fprintf(stderr, "ERROR: Configure failed: %s\n", lime::GetLastErrorMessageCString());
        return false;
    }

    // Read back
    uint32_t rfRate = 0;
    const double hostRate = dev_->GetSampleRate(0, TRXDir::Tx, channel_, &rfRate);
    const double lo = dev_->GetFrequency(0, TRXDir::Tx, channel_);
    double gainRb = 0.0;
    const bool gainOk = dev_->GetGain(0, TRXDir::Tx, channel_, eGainTypes::GENERIC, gainRb) == OpStatus::Success;
    const uint8_t ant = dev_->GetAntenna(0, TRXDir::Tx, channel_);

    std::fprintf(stderr, "Actual: sample rate %.6f MS/s (RF %.3f MS/s), LO %.6f MHz, gain ", hostRate / 1e6, rfRate / 1e6, lo / 1e6);
    if (gainOk)
        std::fprintf(stderr, "%.1f dB", gainRb);
    else
        std::fprintf(stderr, "n/a");
    std::fprintf(stderr, ", path %s\n", ant < paths.size() ? paths[ant].c_str() : "?");

    if (std::fabs(hostRate - o.rate) > 1.0)
    {
        std::fprintf(stderr,
            "ERROR: The device runs at %.6f MS/s instead of %.6f MS/s; the signal would be distorted.\n",
            hostRate / 1e6,
            o.rate / 1e6);
        return false;
    }
    return true;
}

bool LimeTx::start()
{
    lime::StreamConfig sc;
    sc.channels[TRXDir::Tx] = { channel_ };
    sc.format = lime::DataFormat::I12;
    sc.linkFormat = lime::DataFormat::I12;
    sc.hintSampleRate = static_cast<float>(rate_);

    stream_ = dev_->StreamCreate(sc, 0);
    if (!stream_)
    {
        std::fprintf(stderr, "ERROR: StreamCreate failed: %s\n", lime::GetLastErrorMessageCString());
        return false;
    }
    if (stream_->Start() != OpStatus::Success)
    {
        std::fprintf(stderr, "ERROR: Stream start failed: %s\n", lime::GetLastErrorMessageCString());
        stream_.reset();
        return false;
    }
    streaming_ = true;
    timestamp_ = 0;
    return true;
}

uint32_t LimeTx::sendOnce(const int16_t* iq, uint32_t n, bool flush)
{
    n = std::min(n, MAX_SAMPLES_PER_CALL); // see BLOCK_SAMPLES; send() loops for the rest
    const lime::complex12_t* bufs[1] = { reinterpret_cast<const lime::complex12_t*>(iq) };
#if LIMENG_TX_API_TRANSMIT
    lime::StreamTxMeta meta{};
    meta.hasTimestamp = false;
    meta.flags = flush ? lime::StreamTxMeta::EndOfBurst : 0;
    const uint32_t sent = stream_->Transmit(bufs, n, &meta);
#else
    // v25.1.0 StreamTx dereferences meta when a partial packet is pending,
    // so always pass one, with a contiguous timestamp. waitForTimestamp is
    // off: the samples go out as soon as the device can take them.
    lime::StreamMeta meta{};
    meta.timestamp = timestamp_;
    meta.waitForTimestamp = false;
    meta.flushPartialPacket = flush;
    const uint32_t sent = stream_->StreamTx(bufs, n, &meta);
#endif
    timestamp_ += sent;
    return sent;
}

bool LimeTx::send(const int16_t* iq, uint32_t n)
{
    Clock::time_point lastProgress = Clock::now();
    while (n > 0)
    {
        const uint32_t sent = sendOnce(iq, n, false);
        if (sent > 0)
        {
            iq += 2 * sent;
            n -= sent;
            lastProgress = Clock::now();
        }
        else if (g_stop.load())
            return true;
        else if (secondsSince(lastProgress) > SEND_TIMEOUT_S)
        {
            std::fprintf(stderr, "\nERROR: TX send timed out.\n");
            return false;
        }
    }
    return true;
}

void LimeTx::finish()
{
    if (!stream_)
        return;
    // A send with an empty buffer does not push the pending partial packet,
    // so flush with one zero sample after the last block.
    const int16_t zero[2] = { 0, 0 };
    sendOnce(zero, 1, true);

    const Clock::time_point t0 = Clock::now();
    lime::StreamStats tx;
    do
    {
        stats(tx);
        if (tx.FIFO.usedCount == 0)
            break;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    } while (secondsSince(t0) < DRAIN_TIMEOUT_S && !g_stop.load());
    std::this_thread::sleep_for(std::chrono::milliseconds(DRAIN_TAIL_MS));
}

void LimeTx::close()
{
    if (stream_)
    {
        if (streaming_)
            stream_->Stop();
        streaming_ = false;
        stream_.reset();
    }
    if (dev_)
    {
        dev_->EnableChannel(0, TRXDir::Tx, channel_, false);
        lime::DeviceRegistry::freeDevice(dev_);
        dev_ = nullptr;
    }
}

////////////////////////////////////////////////////////////
// Player
////////////////////////////////////////////////////////////

// Underflow detection with a device.
//
// Without TX timestamps, LimeSuiteNG does not report when the device runs
// out of samples. The device sample clock (the hardware timestamp, kept by
// the RX side of the stream) runs on regardless, so
//   deficit = (samples clocked since start) - (samples pushed)
//           = (DAC idle samples) + constant - (samples queued on the host).
// When the host TX FIFO is full, the queued amount is at its maximum and
// constant too, so a rise of the deficit measured at those moments is time
// the DAC had no samples.
struct GapMeter {
    bool haveBase = false;
    int64_t base = 0; // deficit at the first full-FIFO moment
    int64_t lost = 0; // highest rise of the deficit above base
    uint64_t hw0 = 0; // hardware timestamp at stream start
    uint64_t events = 0;
};

struct Player {
    Ring ring;
    double rate = DEFAULT_RATE;
    bool dryRun = false;
    LimeTx* tx = nullptr;
    GapMeter gap;
    uint64_t samplesSent = 0;
    uint64_t underflows = 0; // dry run: late blocks; device: gap events
    Clock::time_point tStart;
    Clock::time_point tLastStatus;
    uint64_t lastBytesIn = 0;
    bool sawFifo = false;
    float fifoRatio = 0.0f;
};

void noteUnderflow(Player& pl)
{
    ++pl.underflows;
    std::fputc('U', stderr);
    std::fflush(stderr);
}

// Device: check for DAC gaps. Called from the TX thread after each send.
void checkDevice(Player& pl)
{
    lime::StreamStats tx;
    pl.tx->stats(tx);
    if (tx.FIFO.totalCount == 0)
        return;
    pl.sawFifo = true;
    pl.fifoRatio = tx.FIFO.ratio();
    if (tx.FIFO.usedCount + 2 < tx.FIFO.totalCount)
        return; // not full: the queued amount is unknown

    const int64_t clocked = static_cast<int64_t>(pl.tx->hardwareTimestamp() - pl.gap.hw0);
    const int64_t deficit = clocked - static_cast<int64_t>(pl.samplesSent);
    const int64_t threshold = static_cast<int64_t>(GAP_THRESHOLD_S * pl.rate);
    GapMeter& g = pl.gap;
    if (!g.haveBase)
    {
        g.base = deficit;
        g.haveBase = true;
        return;
    }
    if (deficit < g.base && g.lost == 0)
    {
        g.base = deficit; // the first measurement was early; no gap yet
        return;
    }
    if (deficit - g.base > g.lost + threshold)
    {
        g.lost = deficit - g.base;
        ++g.events;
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
        "%02d:%02d:%02d  sent %7.1f s  ring %3.0f%%  in %5.1f MB/s",
        elapsed / 3600,
        (elapsed % 3600) / 60,
        elapsed % 60,
        static_cast<double>(pl.samplesSent) / pl.rate,
        100.0 * static_cast<double>(rb.count) / static_cast<double>(rb.nblocks),
        static_cast<double>(rb.bytesIn - pl.lastBytesIn) / dt / 1e6);
    if (!pl.dryRun && pl.sawFifo)
        std::fprintf(stderr, "  fifo %3.0f%%", 100.0 * pl.fifoRatio);
    std::fprintf(stderr, "  underflows %" PRIu64, pl.underflows);
    if (!pl.dryRun)
        std::fprintf(stderr, " (%.1f ms)", 1e3 * static_cast<double>(pl.gap.lost) / pl.rate);
    std::fprintf(stderr, "  clipped %" PRIu64 "\n", rb.clipped);

    if (g_verbose && !pl.dryRun)
    {
        lime::StreamStats tx;
        pl.tx->stats(tx);
        std::fprintf(stderr,
            "          LimeSuiteNG TX: %.2f MB/s, packets %" PRId64 ", underrun %u, loss %u, late %u\n",
            tx.dataRate_Bps / 1e6,
            static_cast<int64_t>(tx.packets),
            tx.underrun,
            tx.loss,
            tx.late);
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
    lime::registerLogHandler(lime::LogHandler(logHandler));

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

    LimeTx tx;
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
        {
            started = true;
            pl.gap.hw0 = tx.hardwareTimestamp();
        }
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

            while ((n = nextBlock(pl, nullptr, &blk)) > 0)
            {
                if (!tx.send(blk, static_cast<uint32_t>(n)))
                {
                    rc = 1;
                    break;
                }
                if (g_stop.load())
                    break;
                pl.samplesSent += n;
                checkDevice(pl);
                releaseBlock(pl);
            }
            if (rc == 0 && !g_stop.load())
            {
                std::fprintf(stderr, "End of input; waiting for the device to send the last samples ...\n");
                tx.finish();
            }
        }
    }

    if (g_stop.load())
        std::fprintf(stderr, "\nStopped by signal.\n");

    // Make the reader stop too if the TX loop ended early.
    g_stop.store(true);
    pl.ring.notFull.notify_all();
    if (reader.joinable())
        reader.join();

    if (started && !o.dryRun)
    {
        lime::StreamStats st;
        tx.stats(st);
        std::fprintf(stderr,
            "LimeSuiteNG TX: packets %" PRId64 ", underrun %u, loss %u, late %u\n",
            static_cast<int64_t>(st.packets),
            st.underrun,
            st.loss,
            st.late);
    }
    tx.close();

    std::fprintf(stderr,
        "%s %.1f s of samples (%" PRIu64 "); underflows %" PRIu64,
        o.dryRun ? "Consumed" : "Sent",
        static_cast<double>(pl.samplesSent) / o.rate,
        pl.samplesSent,
        pl.underflows);
    if (!o.dryRun)
        std::fprintf(stderr, " (device idle %.1f ms)", 1e3 * static_cast<double>(pl.gap.lost) / o.rate);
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
