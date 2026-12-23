// Socket-free: choosing an rtl_tcp server on the Connect by IP page. Stops at
// the connect request, which is where the backend takes over.
#include "TestSettingsProfile.h"
#include "gui/ConnectionPanel.h"

#include <QApplication>
#include <QComboBox>
#include <QLineEdit>
#include <QSpinBox>
#include <cstdio>
#include <optional>

using namespace AetherSDR;

namespace {
int failures = 0;
void check(bool ok, const char* claim)
{
    std::printf("%s %s\n", ok ? "PASS" : "FAIL", claim);
    failures += !ok;
}
}

int main(int argc, char** argv)
{
    TestSettingsProfile profile(QStringLiteral("connection-panel-rtl-server"));
    if (!profile.isValid()) { return 1; }
    if (qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM")) { qputenv("QT_QPA_PLATFORM", "offscreen"); }
    QApplication app(argc, argv);

    ConnectionPanel panel;
    auto* type = panel.findChild<QComboBox*>(QStringLiteral("connectionManualRadioType"));
    auto* ip = panel.findChild<QLineEdit*>(QStringLiteral("connectionManualIp"));
    auto* port = panel.findChild<QSpinBox*>(QStringLiteral("connectionManualRtlPort"));
    if (!type || !ip || !port) {
        std::fprintf(stderr, "FAIL: connection panel controls not found\n");
        return 1;
    }
    std::optional<RadioInfo> requested;
    QObject::connect(&panel, &ConnectionPanel::connectRequested, &panel,
                     [&requested](const RadioInfo& info) { requested = info; });

    check(port->parentWidget()->isHidden(), "the port row is hidden for a FlexRadio");
    type->setCurrentIndex(type->findData(QStringLiteral("rtl")));
    check(!port->parentWidget()->isHidden() && port->value() == 1234,
          "choosing RTL-SDR shows the port row at the usual port");

    port->setValue(1235);
    QString error;
    check(panel.automationConnectByIp(QStringLiteral("192.0.2.40"), QString(), &error)
          && requested, "an RTL-SDR server is requested without a separate probe");
    if (requested) {
        check(requested->family == QLatin1String("rtl") && requested->port == 1235
              && requested->connectHost() == QLatin1String("192.0.2.40"), "host and port are carried");
        check(requested->serialIdentity.reportedSerial == QLatin1String("tcp:192.0.2.40:1235"),
              "the endpoint is the dongle's settings identity");
    }

    requested.reset();
    port->setValue(1234);
    check(panel.automationConnectByIp(QStringLiteral("Shack-Pi.local"), QString(), &error)
          && requested && requested->address.isNull()
          && requested->connectHost() == QLatin1String("Shack-Pi.local")
          && requested->serial == QLatin1String("tcp:shack-pi.local:1234"),
          "a host name is kept for reconnecting and folded to one identity");

    requested.reset();
    panel.probeRadio(QStringLiteral("192.0.2.40"), /*restoreSavedFamily=*/true);
    check(requested && requested->port == 1235, "startup restores the port saved with the address");

    requested.reset();
    check(panel.automationConnectByIp(QStringLiteral("not a host"), QString(), &error)
          && !requested, "an invalid address never becomes a connect request");

    std::printf("%s connection_panel_rtl_server_test\n", failures ? "FAIL" : "PASS");
    return failures ? 1 : 0;
}
