#pragma once

#include <QString>

namespace AetherSDR {

// A dongle shared over the network by an rtl_tcp server. The protocol reports
// no serial number, so the endpoint is the dongle's settings identity: the
// "tcp:" prefix keeps it apart from every USB-reported serial.
struct RtlTcpEndpoint {
    static constexpr quint16 kDefaultPort = 1234;

    static QString identity(const QString& host, quint16 port)
    {
        return QStringLiteral("tcp:%1:%2").arg(host.toLower()).arg(port);
    }
};

} // namespace AetherSDR
