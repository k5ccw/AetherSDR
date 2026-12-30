#pragma once

#include <QString>

#include <algorithm>
#include <array>
#include <cstdlib>

namespace AetherSDR {

// A dongle shared over the network by an rtl_tcp server. The protocol reports
// no serial number, so the endpoint is the dongle's settings identity: the
// "tcp:" prefix keeps it apart from every USB-reported serial.
struct RtlTcpEndpoint {
    static constexpr quint16 kDefaultPort = 1234;
    // The stream costs 16 bits per sample, so a network dongle starts narrower
    // than a USB one: 16 Mbit/s instead of 38.
    static constexpr quint32 kDefaultSampleRateHz = 1'000'000;
    static constexpr std::array<quint32, 5> kSampleRatesHz{
        250'000, 1'000'000, 1'536'000, 2'000'000, 2'400'000};

    static QString identity(const QString& host, quint16 port)
    {
        return QStringLiteral("tcp:%1:%2").arg(host.toLower()).arg(port);
    }
    // Checks the whole form: a USB dongle's serial is free text and may start
    // with the same four characters.
    static bool isIdentity(const QString& serial)
    {
        const qsizetype colon = serial.lastIndexOf(QLatin1Char(':'));
        return serial.startsWith(QLatin1String("tcp:")) && colon > 4
            && serial.sliced(colon + 1).toUShort() > 0;
    }
    // Only offered rates go to a server: they are far enough apart for the
    // stream to show which one the dongle runs at.
    static quint32 nearestSampleRate(quint32 requestedHz)
    {
        return *std::ranges::min_element(kSampleRatesHz, {}, [requestedHz](quint32 rateHz) {
            return std::abs(qint64(rateHz) - qint64(requestedHz));
        });
    }
};

} // namespace AetherSDR
