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
    auto* rate = panel.findChild<QComboBox*>(QStringLiteral("connectionManualRtlRate"));
    if (!type || !ip || !port || !rate) {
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

    check(!rate->parentWidget()->isHidden() && rate->currentData().toUInt() == 1'000'000,
          "a network dongle starts at a rate Wi-Fi can carry");

    port->setValue(1235);
    rate->setCurrentIndex(rate->findData(250'000u));
    QString error;
    check(panel.automationConnectByIp(QStringLiteral("192.0.2.40"), QString(), &error)
          && requested, "an RTL-SDR server is requested without a separate probe");
    if (requested) {
        check(requested->family == QLatin1String("rtl") && requested->port == 1235
              && requested->connectHost() == QLatin1String("192.0.2.40"), "host and port are carried");
        check(requested->requestedSampleRateHz == 250'000, "the chosen sample rate is carried");
        check(requested->serialIdentity.reportedSerial == QLatin1String("tcp:192.0.2.40:1235"),
              "the endpoint is the dongle's settings identity");
    }

    requested.reset();
    port->setValue(1234);
    rate->setCurrentIndex(rate->findData(2'400'000u));
    check(panel.automationConnectByIp(QStringLiteral("Shack-Pi.local"), QString(), &error)
          && requested && requested->address.isNull()
          && requested->connectHost() == QLatin1String("Shack-Pi.local")
          && requested->serial == QLatin1String("tcp:shack-pi.local:1234"),
          "a host name is kept for reconnecting and folded to one identity");

    requested.reset();
    panel.probeRadio(QStringLiteral("192.0.2.40"), /*restoreSavedFamily=*/true);
    check(requested && requested->port == 1235
          && requested->requestedSampleRateHz == 250'000,
          "startup restores the port and sample rate saved with the address");

    // The panel now shows the server on port 1235 at 250 kS/s.
    ip->setText(QStringLiteral("192.0.2.77"));
    check(rate->currentData().toUInt() == 1'000'000, "a server never used before starts at the default rate");
    port->setValue(1234);
    ip->setText(QStringLiteral("192.0.2.40"));
    check(rate->currentData().toUInt() == 1'000'000, "another port on the same computer is another server");
    port->setValue(1235);
    check(rate->currentData().toUInt() == 250'000, "each server recalls the rate last used with it");
    rate->setCurrentIndex(rate->findData(2'000'000u));
    port->setValue(1236);
    check(rate->currentData().toUInt() == 2'000'000, "a rate the operator chose survives editing the port");

    requested.reset();
    check(panel.automationConnectFamilies().contains(QStringLiteral("rtl"))
          && panel.automationConnectByIp(QStringLiteral("192.0.2.40"), QStringLiteral("rtl"), &error)
          && requested && requested->port == 1235 && requested->requestedSampleRateHz == 250'000,
          "automation reaches a saved server by address and radio type");
    requested.reset();
    check(panel.automationConnectByIp(QStringLiteral("192.0.2.78"), QStringLiteral("rtl"), &error)
          && requested && requested->port == 1234 && requested->requestedSampleRateHz == 1'000'000,
          "automation starts a new server at the usual port and default rate");
    check(!panel.automationConnectByIp(QStringLiteral("192.0.2.40"), QStringLiteral("nosuch"), &error),
          "an unknown radio type is still refused");

    requested.reset();
    check(panel.automationConnectByIp(QStringLiteral("not a host"), QString(), &error)
          && !requested, "an invalid address never becomes a connect request");

    std::printf("%s connection_panel_rtl_server_test\n", failures ? "FAIL" : "PASS");
    return failures ? 1 : 0;
}
