#ifndef DIAGNOSTICS_ROBOT_SETTINGS_H2S_H
#define DIAGNOSTICS_ROBOT_SETTINGS_H2S_H

#include "../settings/settingsScreens.h"

/** The settings screens' Platform on the robot: SettingsStore (NVS), the Wi-Fi link, the gamepad, the Info screen's values */
class RobotSettings : public SettingsUi::Platform{
public:
    Settings::Values stored() override;
    bool save(const Settings::Values& values) override;
    void restartWifi() override;
    Link::Status linkStatus() override;
    void startScan() override;
    Link::ScanResults scanResults() override;
    PadLink::Status padStatus() override;
    void startPadScan() override;
    void stopPadScan() override;
    bool padInput(Pad::State& out) override;
    Pad::Bindings padBindings() override;
    bool setPadBindings(const Pad::Bindings& b) override;
    void resetPadBindings() override;
    PadLink::ScanResults padScanResults() override;
    void pairPad(const PadLink::Found& pad) override;
    PadLink::PairState padPairState() override;
    void forgetPad() override;
    int infoCount() override;
    void infoLine(int i, char* out, int size) override;
    /** The SD card answered at boot */
    void setSdAvailable(bool available){ sdAvailable = available; }

private:
    bool sdAvailable = false;
};

#endif
