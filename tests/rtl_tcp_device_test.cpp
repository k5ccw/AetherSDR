// Socket-free: rtl_tcp framing, control and the read loop over an injected link.
#include "core/backends/rtl/RtlTcpDevice.h"

#include <QCoreApplication>
#include <algorithm>
#include <cstdio>
#include <deque>
#include <memory>
#include <vector>

using namespace AetherSDR;
using T = rtl::RtlCaptureTransaction;
using rtl::RtlTcpDevice;
namespace tcp = rtl::tcp;

namespace {
int failures = 0;
void check(bool ok, const char* claim)
{
    if (!ok) { ++failures; std::fprintf(stderr, "FAIL: %s\n", claim); }
}

struct Wire {
    std::vector<std::vector<std::uint8_t>> commands;
    std::deque<std::uint8_t> incoming;
    std::size_t largestRead = 16384;
    bool gone = false;
    bool refuseWrites = false;
};

class FakeLink final : public rtl::RtlTcpLink {
public:
    explicit FakeLink(std::shared_ptr<Wire> wire) : m_wire(std::move(wire)) {}
    void attach(QThread*) override {}
    bool write(const std::uint8_t* bytes, std::size_t size) override
    {
        if (m_wire->refuseWrites) { return false; }
        m_wire->commands.emplace_back(bytes, bytes + size);
        return true;
    }
    qint64 read(std::uint8_t* bytes, std::size_t size) override
    {
        const std::size_t count = std::min({size, m_wire->largestRead, m_wire->incoming.size()});
        if (count == 0) { return m_wire->gone ? -1 : 0; }
        std::copy_n(m_wire->incoming.begin(), count, bytes);
        m_wire->incoming.erase(m_wire->incoming.begin(), m_wire->incoming.begin() + qsizetype(count));
        return qint64(count);
    }
    void waitReadable(int) override {}
private:
    std::shared_ptr<Wire> m_wire;
};

std::unique_ptr<RtlTcpDevice> makeDevice(const std::shared_ptr<Wire>& wire, tcp::Tuner tuner,
                                         int stallMs = 20)
{
    return std::make_unique<RtlTcpDevice>(std::make_unique<FakeLink>(wire),
        tcp::Greeting{std::uint32_t(tuner), 29}, stallMs);
}

bool sentCommand(const Wire& wire, std::uint8_t code)
{
    return std::ranges::any_of(wire.commands, [code](const auto& c) { return c[0] == code; });
}

bool applyAll(RtlTcpDevice& device, const T::Hardware& hw)
{
    return device.set(T::Control::DirectSampling, hw.directSampling)
        && device.set(T::Control::SampleRate, hw.sampleRateHz)
        && device.set(T::Control::Ppm, hw.ppm)
        && device.set(T::Control::OffsetTuning, hw.offsetTuning)
        && device.set(T::Control::Center, hw.centerHz)
        && device.set(T::Control::Gain, hw.gainTenths);
}

void framing()
{
    const std::vector<std::uint8_t> good{'R', 'T', 'L', '0', 0, 0, 0, 5, 0, 0, 0, 29};
    const auto greeting = tcp::parseGreeting(good);
    check(greeting && greeting->tuner == 5 && greeting->gainCount == 29, "greeting is big-endian");
    check(!tcp::parseGreeting(std::span(good).first(11)), "a short greeting is refused");
    auto wrong = good; wrong[3] = '1';
    check(!tcp::parseGreeting(wrong), "another protocol's greeting is refused");

    using Bytes = std::array<std::uint8_t, 5>;
    check(tcp::encodeCommand(tcp::Command::CenterHz, 146'520'000)
          == Bytes{0x01, 0x08, 0xbb, 0xb7, 0xc0}, "frequency command bytes");
    check(tcp::encodeCommand(tcp::Command::Ppm, -2) == Bytes{0x05, 0xff, 0xff, 0xff, 0xfe},
          "negative ppm travels as two's complement");

    check(tcp::tunerGainsTenths({5, 29}).size() == 29, "R820T gain steps");
    check(tcp::tunerGainsTenths({5, 7}).empty(), "a mismatched step count yields no invented steps");
    check(tcp::tunerGainsTenths({99, 0}).empty(), "an unknown tuner yields no steps");
}

void controls()
{
    const T::Hardware first{146'520'000, 2'400'000, 0, 0, 1, 297};
    auto wire = std::make_shared<Wire>();
    auto device = makeDevice(wire, tcp::Tuner::R820T);
    check(!device->read(), "nothing is reported before every control has been sent");
    check(applyAll(*device, first), "initial controls are delivered");
    check(device->read() == first, "reported hardware is what the server was told");
    check(sentCommand(*wire, 0x09) && sentCommand(*wire, 0x05),
          "initial values are sent even at defaults: another client may have changed them");
    check(!sentCommand(*wire, 0x0a), "an R82xx server never receives the bias-tee alias");
    check(!device->set(T::Control::OffsetTuning, 1) && !sentCommand(*wire, 0x0a),
          "offset tuning is refused on R82xx without reaching the server");

    wire->commands.clear();
    device->set(T::Control::OffsetTuning, 0);
    T::Hardware moved = first; moved.centerHz = 147'000'000;
    check(applyAll(*device, moved) && wire->commands.size() == 1 && wire->commands[0][0] == 0x01,
          "a retune sends the frequency alone");

    wire->commands.clear();
    T::Hardware direct = moved; direct.directSampling = 2;
    check(applyAll(*device, direct) && sentCommand(*wire, 0x09) && sentCommand(*wire, 0x01),
          "changing direct sampling resends the frequency");

    wire->refuseWrites = true;
    check(!device->set(T::Control::Center, 100'000'000) && !device->read(),
          "an undelivered control is neither applied nor reported");

    auto e4kWire = std::make_shared<Wire>();
    auto e4k = makeDevice(e4kWire, tcp::Tuner::E4000);
    check(e4k->set(T::Control::OffsetTuning, 1) && sentCommand(*e4kWire, 0x0a),
          "offset tuning still reaches a tuner that supports it");
}

struct Sink {
    RtlTcpDevice* device = nullptr;
    std::vector<std::uint8_t> bytes;
    int blocks = 0;
    int stopAfter = 1;
};
void collect(unsigned char* data, std::uint32_t size, void* context)
{
    auto* sink = static_cast<Sink*>(context);
    sink->bytes.insert(sink->bytes.end(), data, data + size);
    if (++sink->blocks >= sink->stopAfter) { sink->device->cancelAsync(); }
}

// Virtual time: transfers arrive in lumps, blocks must leave evenly.
void pacing()
{
    constexpr std::int64_t kMs = 1'000'000;
    for (const std::uint32_t rate : {250'000u, 1'000'000u, 2'400'000u}) {
        for (const double drift : {0.9998, 1.0, 1.0002}) {
            rtl::RtlTcpPacer pacer;
            pacer.configure(rate);
            const double lumpNs = 1e9 * rtl::RtlTcpPacer::kTransferBytes / (rate * 2.0 * drift);
            const std::int64_t nominal = std::int64_t(rtl::RtlTcpPacer::kBlockBytes * 1e9 / (rate * 2.0));
            std::size_t backlog = 0, peak = 0;
            std::int64_t last = -1, longest = 0;
            int lumps = 0, dry = 0;
            for (std::int64_t now = 0; now < 120'000 * kMs; now += kMs / 2) {
                // Every seventh lump is 120 ms late, like a Wi-Fi retry.
                while (now >= std::int64_t(lumps * lumpNs) + (lumps % 7 == 6 ? 120 * kMs : 0)) {
                    backlog += rtl::RtlTcpPacer::kTransferBytes; ++lumps;
                }
                peak = std::max(peak, backlog);
                std::int64_t wait = 0;
                while ((wait = pacer.waitNs(backlog, now)) == 0) {
                    if (last >= 0) { longest = std::max(longest, now - last); }
                    last = now;
                    backlog -= rtl::RtlTcpPacer::kBlockBytes;
                    pacer.released(backlog, now);
                }
                dry += wait < 0 && last >= 0;
            }
            check(dry == 0, "late lumps never empty the backlog");
            check(longest <= nominal + nominal / 50 + kMs, "blocks leave at an even pace");
            check(peak < std::size_t(rate) * 2 * 2, "clock drift does not grow the backlog");
        }
    }
    rtl::RtlTcpPacer pacer;
    pacer.configure(1'000'000);
    check(pacer.waitNs(pacer.startBytes() - 1, 0) < 0, "playback waits for a full reserve");
    check(pacer.waitNs(pacer.startBytes(), 0) == 0, "playback starts at the reserve");
    check(pacer.waitNs(100, 1) < 0 && pacer.waitNs(pacer.startBytes() - 1, 2) < 0,
          "after running dry the reserve is rebuilt");
}

void stream()
{
    auto wire = std::make_shared<Wire>();
    auto device = makeDevice(wire, tcp::Tuner::R820T);
    applyAll(*device, {146'520'000, 2'400'000, 0, 0, 0, 297});
    // I bytes are even and Q bytes odd, so any slip in pairing is visible.
    const auto feed = [&wire](std::size_t from, std::size_t to) {
        for (std::size_t i = from; i < to; ++i) { wire->incoming.push_back(i % 2 ? 1 : 2); }
    };
    wire->largestRead = 1447;   // odd, like a TCP segment boundary
    const std::size_t block = rtl::RtlTcpPacer::kBlockBytes;
    const std::size_t settle = 2'400'000 * 2 * 60 / 1000 / block + 1;
    rtl::RtlTcpPacer pacer;
    pacer.configure(2'400'000);
    const std::size_t enough = (settle + 1) * block + pacer.startBytes();

    check(device->resetBuffer(), "buffer reset on a live link");
    for (std::size_t i = 0; i < settle * block; ++i) { wire->incoming.push_back(9); }
    feed(0, enough);
    Sink sink{device.get()};
    check(device->readAsync(collect, &sink) == RtlTcpDevice::Cancelled && sink.blocks == 1,
          "a cancelled read is not an error");
    check(std::ranges::count(sink.bytes, std::uint8_t{9}) == 0,
          "in-flight samples are discarded after a control change");

    // End a read partway through a block, then resume after a retune.
    device->resetBuffer();
    wire->incoming.clear();
    feed(0, 1001);
    Sink partial{device.get()};
    check(device->readAsync(collect, &partial) == RtlTcpDevice::Stalled && partial.blocks == 0,
          "a silent server is reported as stalled");
    device->resetBuffer();
    feed(1001, enough + 1001);
    Sink resumed{device.get()};
    device->readAsync(collect, &resumed);
    bool paired = resumed.bytes.size() == block;
    for (std::size_t i = 0; i < resumed.bytes.size(); ++i) { paired &= resumed.bytes[i] == (i % 2 ? 1 : 2); }
    check(paired, "I and Q keep their places across an interrupted block");

    wire->incoming.clear(); wire->gone = true;
    Sink none{device.get()};
    const int ended = device->readAsync(collect, &none);
    check(ended == RtlTcpDevice::ServerGone, "a closed connection ends the read");
    check(device->readErrorText(ended) != device->readErrorText(RtlTcpDevice::Stalled),
          "closed and stalled servers read differently to the operator");
    device->releaseReader();
    check(!device->set(T::Control::Center, 1) && !device->resetBuffer(), "a released device refuses work");
}
}

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    framing();
    controls();
    pacing();
    stream();
    std::printf("rtl_tcp device: %d failures\n", failures);
    return failures ? 1 : 0;
}
