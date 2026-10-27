#ifndef GAMEPAD_BLUETOOTH_PAD_H2S_H
#define GAMEPAD_BLUETOOTH_PAD_H2S_H

#include "padLink.h"

/*
 * The Bluetooth gamepad (docs/firmware.md Gamepad): NimBLE as a BLE central, the pad's HID-over-GATT input report
 * subscribed. Only in Settings > Connection > bluetooth - the Wi-Fi is off then, Bluetooth's memory kept at boot
 * (releaseMemory in the other modes). A task on core 0 waits for the paired pad (reconnects whenever it is switched
 * on), runs the pairing scan and the pairing the OLED asks for; the reports arrive on NimBLE's host task, the control
 * loop reads the latest.
 *
 * Safety: the connection's supervision timeout is short (~0.5 s, a longer one asked by the pad is refused) - a pad gone
 * silent = disconnected quickly, the commands stop and the robot's controller-lost handling takes over.
 */
namespace BluetoothPad {
    /**
     * setup(), not in bluetooth mode: the Bluetooth controller's memory (~30-60 KB) to the heap - the Wi-Fi needs it
     * (B31). Linking NimBLE keeps the Arduino core from doing it before setup(); after this Bluetooth can't start until
     * a restart (a change to / from bluetooth restarts the board)
     */
    void releaseMemory();
    /** setup(), bluetooth mode only: NimBLE and the pad task */
    void begin();
    bool isRunning();

    PadLink::Status status();

    /**
     * The pairing scan: the gamepads in pairing mode around, added to the results as they are found (in that order). It
     * runs until stopScan / pair, or ~3 s after the last scanResults (the list that showed it is gone)
     */
    void startScan();
    void stopScan();
    PadLink::ScanResults scanResults();

    /** Connect to and bond with one found by the scan; it becomes the paired pad when that works */
    void pair(const PadLink::Found& pad);
    PadLink::PairState pairState();

    /** The paired pad forgotten (its bond deleted, disconnected) */
    void forget();

    /**
     * The pad's latest input. @param connection out: a new number at every connection (the mapping's "buttons down
     * at connect"). @return true while connected and at least one report came
     */
    bool read(Pad::State& out, uint32_t& connection);
    /**
     * For showing it: the pad's latest input (all released before its first report - the Xbox pad reports only changes).
     * @return true while connected
     */
    bool peek(Pad::State& out);
}

#endif
