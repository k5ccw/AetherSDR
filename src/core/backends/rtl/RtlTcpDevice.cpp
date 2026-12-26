#include "core/backends/rtl/RtlTcpDevice.h"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QNetworkProxy>
#include <QTcpSocket>
#include <QThread>

#include <algorithm>
#include <utility>

namespace AetherSDR::rtl {

namespace tcp {

const char* tunerName(std::uint32_t tuner)
{
    static constexpr std::array<const char*, 7> kNames{
        "unknown tuner", "E4000", "FC0012", "FC0013", "FC2580", "R820T", "R828D"};
    return kNames[tuner < kNames.size() ? tuner : 0];
}

std::vector<int> tunerGainsTenths(const Greeting& greeting)
{
    // librtlsdr rtlsdr_get_tuner_gains(), rtl-sdr-blog aed0ea19.
    std::vector<int> gains;
    switch (static_cast<Tuner>(greeting.tuner)) {
    case Tuner::E4000:
        gains = {-10, 15, 40, 65, 90, 115, 140, 165, 190, 215, 240, 290, 340, 420};
        break;
    case Tuner::Fc0012:
        gains = {-99, -40, 71, 179, 192};
        break;
    case Tuner::Fc0013:
        gains = {-99, -73, -65, -63, -60, -58, -54, 58, 61, 63, 65, 67, 68, 70, 71,
                 179, 181, 182, 184, 186, 188, 191, 197};
        break;
    case Tuner::R820T:
    case Tuner::R828D:
        gains = {0, 9, 14, 27, 37, 77, 87, 125, 144, 157, 166, 197, 207, 229, 254, 280,
                 297, 328, 338, 364, 372, 386, 402, 421, 434, 439, 445, 480, 496};
        break;
    case Tuner::Fc2580:
    case Tuner::Unknown:
        break;
    }
    if (gains.size() != greeting.gainCount) { gains.clear(); }
    return gains;
}

} // namespace tcp

namespace {

class SocketLink final : public RtlTcpLink {
public:
    explicit SocketLink(std::unique_ptr<QTcpSocket> socket) : m_socket(std::move(socket)) {}

    void attach(QThread* reader) override { m_socket->moveToThread(reader); }

    bool write(const std::uint8_t* bytes, std::size_t size) override
    {
        if (m_socket->write(reinterpret_cast<const char*>(bytes), qint64(size)) != qint64(size)) {
            return false;
        }
        m_socket->flush();
        while (m_socket->bytesToWrite() > 0) {
            if (!m_socket->waitForBytesWritten(1000)) { return false; }
        }
        return m_socket->state() == QAbstractSocket::ConnectedState;
    }

    qint64 read(std::uint8_t* bytes, std::size_t size) override
    {
        const qint64 count = m_socket->read(reinterpret_cast<char*>(bytes), qint64(size));
        if (count > 0) { return count; }
        return m_socket->state() == QAbstractSocket::ConnectedState ? 0 : -1;
    }

    void waitReadable(int timeoutMs) override
    {
        m_socket->waitForReadyRead(timeoutMs);
    }

private:
    std::unique_ptr<QTcpSocket> m_socket;
};

} // namespace

RtlTcpDevice::RtlTcpDevice(std::unique_ptr<RtlTcpLink> link, const tcp::Greeting& greeting,
                           int stallTimeoutMs)
    : m_link(std::move(link)), m_greeting(greeting), m_stallTimeoutMs(stallTimeoutMs)
{
}

void RtlTcpDevice::attachReader(QThread* reader)
{
    if (m_link) { m_link->attach(reader); }
}

bool RtlTcpDevice::send(tcp::Command command, std::int64_t value)
{
    const auto bytes = tcp::encodeCommand(command, value);
    return m_link && m_link->write(bytes.data(), bytes.size());
}

bool RtlTcpDevice::set(T::Control control, std::int64_t value)
{
    std::optional<std::int64_t>& sent = m_sent[std::size_t(control)];
    if (sent == value) { return m_link != nullptr; }
    bool delivered = false;
    switch (control) {
    case T::Control::DirectSampling:
        delivered = send(tcp::Command::DirectSampling, value);
        // Leaving or entering direct sampling makes librtlsdr retune.
        m_sent[std::size_t(T::Control::Center)].reset();
        break;
    case T::Control::SampleRate:
        delivered = send(tcp::Command::SampleRateHz, value);
        break;
    case T::Control::Ppm:
        delivered = send(tcp::Command::Ppm, value);
        break;
    case T::Control::OffsetTuning:
        // On an R82xx tuner the RTL-SDR Blog driver implements this command as
        // the antenna bias tee, so it must never reach such a server.
        if (tcp::isR82xx(m_greeting.tuner)) {
            if (value != 0) { return false; }
            delivered = m_link != nullptr;
        } else {
            delivered = send(tcp::Command::OffsetTuning, value);
        }
        break;
    case T::Control::Center:
        delivered = send(tcp::Command::CenterHz, value);
        break;
    case T::Control::Gain:
        delivered = send(tcp::Command::ManualGain, 1)
            && send(tcp::Command::GainTenths, value) && send(tcp::Command::Agc, 0);
        break;
    }
    if (delivered) { sent = value; } else { sent.reset(); }
    return delivered;
}

std::optional<RtlCaptureTransaction::Hardware> RtlTcpDevice::read()
{
    if (!m_link || !std::ranges::all_of(m_sent, [](const auto& value) { return value.has_value(); })) {
        return {};
    }
    const auto value = [this](T::Control control) { return *m_sent[std::size_t(control)]; };
    return T::Hardware{std::uint32_t(value(T::Control::Center)),
        std::uint32_t(value(T::Control::SampleRate)), int(value(T::Control::DirectSampling)),
        int(value(T::Control::OffsetTuning)), int(value(T::Control::Ppm)),
        int(value(T::Control::Gain))};
}

bool RtlTcpDevice::resetBuffer()
{
    if (!m_link) { return false; }
    constexpr std::size_t kBlock = RtlTcpPacer::kBlockBytes;
    const std::int64_t rate = m_sent[std::size_t(T::Control::SampleRate)].value_or(0);
    // Everything received so far carries the old tuning; keep only the partial
    // block, which holds the I/Q pairing.
    while (m_backlog >= kBlock) { dropFrontBlock(); }
    std::vector<std::uint8_t> ring((std::size_t(rate) * 2 * kRingSeconds / kBlock + 2) * kBlock);
    std::copy_n(m_ring.begin() + std::ptrdiff_t(m_front), m_backlog, ring.begin());
    m_ring = std::move(ring);
    m_front = 0;
    m_pacer.configure(std::uint32_t(rate));
    m_discardBlocks = std::size_t(rate * 2 * kSettleMs / 1000 / std::int64_t(kBlock)) + 1;
    return true;
}

void RtlTcpDevice::dropFrontBlock()
{
    m_front = (m_front + RtlTcpPacer::kBlockBytes) % m_ring.size();
    m_backlog -= RtlTcpPacer::kBlockBytes;
}

bool RtlTcpDevice::receive()
{
    // A full ring leaves the rest with TCP, which makes the server drop.
    while (m_backlog < m_ring.size()) {
        const std::size_t back = (m_front + m_backlog) % m_ring.size();
        const std::size_t room = std::min(m_ring.size() - back, m_ring.size() - m_backlog);
        const qint64 count = m_link->read(m_ring.data() + back, room);
        if (count < 0) { return false; }
        if (count == 0) { break; }
        m_backlog += std::size_t(count);
    }
    return true;
}

int RtlTcpDevice::readAsync(Callback callback, void* context)
{
    // A cancel that lands before this point is not lost: the worker repeats it
    // until the read ends, and its callback checks for pending work.
    m_cancel.store(false, std::memory_order_release);
    if (m_ring.empty()) { return ServerGone; }
    m_pacer.restart();
    QElapsedTimer clock;
    clock.start();
    std::int64_t lastArrivalNs = 0;
    while (!m_cancel.load(std::memory_order_acquire)) {
        const std::size_t before = m_backlog;
        if (!m_link || !receive()) { return ServerGone; }
        const std::int64_t now = clock.nsecsElapsed();
        if (m_backlog != before) { lastArrivalNs = now; }
        while (m_discardBlocks > 0 && m_backlog >= RtlTcpPacer::kBlockBytes) {
            dropFrontBlock();
            --m_discardBlocks;
        }
        const std::int64_t waitNs = m_pacer.waitNs(m_backlog, now);
        if (waitNs == 0) {
            callback(m_ring.data() + m_front, std::uint32_t(RtlTcpPacer::kBlockBytes), context);
            dropFrontBlock();
            m_pacer.released(m_backlog, now);
            continue;
        }
        if (now - lastArrivalNs > std::int64_t(m_stallTimeoutMs) * 1'000'000) { return Stalled; }
        m_link->waitReadable(waitNs < 0 ? 20 : int(std::min<std::int64_t>(20, waitNs / 1'000'000 + 1)));
    }
    return Cancelled;
}

QString RtlTcpDevice::readErrorText(int result) const
{
    return result == Stalled
        ? QCoreApplication::translate("RtlTcpDevice", "The RTL-SDR server stopped sending samples")
        : QCoreApplication::translate("RtlTcpDevice", "The RTL-SDR server closed the connection");
}

RtlTcpDial::RtlTcpDial(QObject* parent) : QObject(parent)
{
    m_timeout.setSingleShot(true);
    connect(&m_timeout, &QTimer::timeout, this, [this] {
        // rtl_tcp serves one client. A second one is accepted by the server's
        // operating system but never greeted.
        fail(m_socket && m_socket->state() == QAbstractSocket::ConnectedState
            ? tr("%1 accepted the connection but did not answer as an RTL-SDR server. It may be in use by another program.").arg(m_target)
            : tr("No RTL-SDR server answered at %1.").arg(m_target));
    });
}

RtlTcpDial::~RtlTcpDial() { cancel(); }

void RtlTcpDial::start(const QString& host, quint16 port, bool requireBind,
                       const QHostAddress& bindAddress)
{
    cancel();
    m_target = QStringLiteral("%1 port %2").arg(host).arg(port);
    m_socket = std::make_unique<QTcpSocket>();
    m_socket->setProxy(QNetworkProxy::NoProxy);
    m_socket->setReadBufferSize(1 << 20);
    connect(m_socket.get(), &QTcpSocket::readyRead, this, &RtlTcpDial::readGreeting);
    connect(m_socket.get(), &QTcpSocket::errorOccurred, this, [this] {
        fail(tr("Could not reach the RTL-SDR server at %1: %2").arg(m_target, m_socket->errorString()));
    });
    if (requireBind && (bindAddress.isNull() || !m_socket->bind(bindAddress, 0))) {
        // Queued so a caller never re-enters itself from start().
        QTimer::singleShot(0, this, [this, attempt = m_attempt] {
            if (attempt == m_attempt) {
                fail(tr("The selected source path cannot be used to reach the RTL-SDR server."));
            }
        });
        return;
    }
    m_timeout.start(kDialTimeoutMs);
    m_socket->connectToHost(host, port);
}

void RtlTcpDial::cancel()
{
    ++m_attempt;
    m_timeout.stop();
    if (!m_socket) { return; }
    m_socket->disconnect(this);
    m_socket->abort();
    // May run inside one of the socket's own signals.
    m_socket.release()->deleteLater();
}

void RtlTcpDial::fail(const QString& message)
{
    cancel();
    emit failed(message);
}

void RtlTcpDial::readGreeting()
{
    if (!m_socket || m_socket->bytesAvailable() < qint64(tcp::kGreetingSize)) { return; }
    std::array<std::uint8_t, tcp::kGreetingSize> bytes{};
    m_socket->read(reinterpret_cast<char*>(bytes.data()), qint64(bytes.size()));
    const auto greeting = tcp::parseGreeting(bytes);
    if (!greeting) {
        fail(tr("%1 answered, but it is not an RTL-SDR (rtl_tcp) server.").arg(m_target));
        return;
    }
    m_greeting = *greeting;
    m_timeout.stop();
    m_socket->disconnect(this);
    m_socket->setSocketOption(QAbstractSocket::LowDelayOption, 1);
    // The receiver of ready() moves the socket to the capture thread, which is
    // only safe once the socket has left its own readyRead() handler.
    QTimer::singleShot(0, this, [this, attempt = m_attempt] {
        if (attempt == m_attempt) { emit ready(); }
    });
}

std::unique_ptr<RtlTcpLink> RtlTcpDial::takeLink()
{
    return m_socket ? std::make_unique<SocketLink>(std::move(m_socket)) : nullptr;
}

} // namespace AetherSDR::rtl
