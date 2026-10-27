#ifndef WEB_REMOTE_SETTINGS_H2S_H
#define WEB_REMOTE_SETTINGS_H2S_H

#include <stdint.h>
#include "../settings/settings.h"
#include "../control/channels.h"

/*
 * The settings from a remote (docs/firmware.md Protocol settings*): the requests come from Websocket (any task, they
 * need the client and the token), the web task answers them in poll() - the NVS writes and the Wi-Fi restart stay off
 * the AsyncTCP task. A change only in the menu or in walk mode lying down (not while the OLED's settings are open).
 * One request of a kind at a time: a newer one replaces a waiting one.
 */
namespace RemoteSettings {
    /** settingsGet. @param secrets the client holds the control token: the passwords too */
    void requestGet(uint32_t clientId, bool secrets);
    /** settingsSet, already parsed and valid (Remote::parseSettingsSet) - from the token holder */
    void requestSet(uint32_t clientId, const Settings::Values& values);
    /** wifiScan - from the token holder */
    void requestScan(uint32_t clientId);
    /** The web task: the waiting requests answered, a scan's results sent when it is done */
    void poll(Control::Channels& channels);
}

#endif
