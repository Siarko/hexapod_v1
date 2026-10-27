#include "robotSettings.h"
#include <Arduino.h>
#include <stdio.h>
#include <firmwareRev.h>
#include "systemStats.h"
#include "../settings/settingsStore.h"
#include "../hardware/battery.h"
#include "../gamepad/bluetoothPad.h"
#include "../gamepad/padProfiles.h"

Settings::Values RobotSettings::stored(){
    return SettingsStore::get();
}

bool RobotSettings::save(const Settings::Values& values){
    return SettingsStore::set(values);
}

void RobotSettings::restartWifi(){
    Link::requestRestart();
}

Link::Status RobotSettings::linkStatus(){
    return Link::status();
}

void RobotSettings::startScan(){
    Link::requestScan();
}

Link::ScanResults RobotSettings::scanResults(){
    return Link::scanResults();
}

PadLink::Status RobotSettings::padStatus(){
    return BluetoothPad::status();
}

void RobotSettings::startPadScan(){
    BluetoothPad::startScan();
}

void RobotSettings::stopPadScan(){
    BluetoothPad::stopScan();
}

bool RobotSettings::padInput(Pad::State& out){
    return BluetoothPad::peek(out);
}

Pad::Bindings RobotSettings::padBindings(){
    PadProfiles::use(BluetoothPad::status().name);
    return PadProfiles::bindings();
}

bool RobotSettings::setPadBindings(const Pad::Bindings& b){
    PadProfiles::use(BluetoothPad::status().name);
    return PadProfiles::change(b);
}

void RobotSettings::resetPadBindings(){
    PadProfiles::use(BluetoothPad::status().name);
    PadProfiles::reset();
}

PadLink::ScanResults RobotSettings::padScanResults(){
    return BluetoothPad::scanResults();
}

void RobotSettings::pairPad(const PadLink::Found& pad){
    BluetoothPad::pair(pad);
}

PadLink::PairState RobotSettings::padPairState(){
    return BluetoothPad::pairState();
}

void RobotSettings::forgetPad(){
    BluetoothPad::forget();
}

/** The Info screen's lines - cheap values only (redrawn every frame) */
enum InfoLine { INFO_WIFI, INFO_NAME, INFO_IP, INFO_MAC, INFO_CLIENTS, INFO_FIRMWARE, INFO_BUILT, INFO_UPTIME, INFO_HEAP,
                INFO_BATTERY, INFO_SD, INFO_COUNT };

int RobotSettings::infoCount(){
    return INFO_COUNT;
}

void RobotSettings::infoLine(int i, char* out, int size){
    Link::Status link = Link::status();
    switch(i){
        case INFO_WIFI:
            if(BluetoothPad::isRunning()){
                snprintf(out, size, "Pad %s", PadLink::stateName(BluetoothPad::status().state));
            }else if(link.state == Link::CONNECTED){
                snprintf(out, size, "Wi-Fi %s %d dBm", Link::stateName(link.state), link.rssi);
            }else{
                snprintf(out, size, "Wi-Fi %s", Link::stateName(link.state));
            }
            break;
        case INFO_NAME: snprintf(out, size, "Name %s", link.name); break;
        case INFO_IP: snprintf(out, size, "IP %s", link.ip[0] != 0 ? link.ip : "-"); break;
        case INFO_MAC: snprintf(out, size, "MAC %s", link.mac[0] != 0 ? link.mac : "-"); break;
        case INFO_CLIENTS: snprintf(out, size, "Devices %d, clients %d", link.stations, link.clients); break;
        case INFO_FIRMWARE: snprintf(out, size, "FW %s", FIRMWARE_REV); break;
        case INFO_BUILT: snprintf(out, size, "Built %s", FIRMWARE_BUILT); break;
        case INFO_UPTIME: {
            uint32_t s = millis() / 1000;
            snprintf(out, size, "Up %luh %02lum %02lus", (unsigned long)(s / 3600), (unsigned long)(s / 60 % 60), (unsigned long)(s % 60));
            break;
        }
        case INFO_HEAP:
            snprintf(out, size, "Heap %lu KB, block %lu", (unsigned long)(SystemStats::heapFreeNow() / 1024),
                     (unsigned long)(SystemStats::heapLargestNow() / 1024));
            break;
        case INFO_BATTERY: {
            const Battery::Monitor& b = BatterySense::monitor();
            if(b.isValid()){
                snprintf(out, size, "Battery %.2f V %dS", b.getVolts(), b.getCells());
            }else{
                snprintf(out, size, "Battery - (%dS)", b.getCells());
            }
            break;
        }
        default:
            snprintf(out, size, "SD card %s", sdAvailable ? "ok" : "missing");
            break;
    }
}
