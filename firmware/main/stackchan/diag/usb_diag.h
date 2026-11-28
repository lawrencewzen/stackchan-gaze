/*
 * Copyright (c) 2026 Lawrence
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <atomic>
#include <cstddef>

namespace stackchan::diag {

struct DiagScratch;

/**
 * @brief Lightweight USB-Serial-JTAG Hardware-in-the-Loop (HIL) diagnostic runner.
 *        Reads line-delimited "SC_CMD <VERB>\n" commands from USB-Serial-JTAG RX FIFO
 *        and responds with single-line JSON "SC_RES {...}\n".
 *        Task stack is pinned in internal SRAM to remain SPI-flash/NVS safe.
 */
class UsbDiag {
public:
    static UsbDiag& getInstance();

    void start();

private:
    UsbDiag()  = default;
    ~UsbDiag() = default;

    UsbDiag(const UsbDiag&)            = delete;
    UsbDiag& operator=(const UsbDiag&) = delete;

    static void taskTrampoline(void* param);
    void taskLoop();

    void sendResponse(DiagScratch* scratch, const char* json);
    void handleLine(DiagScratch& scratch, const char* line);
    void handlePing(DiagScratch& scratch);
    void handleStatus(DiagScratch& scratch);
    void handleTestAvatar(DiagScratch& scratch);
    void handleTestCamera(DiagScratch& scratch);
    void handleSnapCam(DiagScratch& scratch, const char* args);
    void handleTestServosAndTracker(DiagScratch& scratch);
    void handleTestNvs(DiagScratch& scratch);
    void handleNetStatus(DiagScratch& scratch);
    void handleSetHub(DiagScratch& scratch, const char* args);
    void handleSetWifi(DiagScratch& scratch, const char* args);
    void handleWifiBssid(DiagScratch& scratch, const char* args);
    void handleChatToggle(DiagScratch& scratch);
    void handleReboot(DiagScratch& scratch);

    std::atomic<bool> _started{false};
};

}  // namespace stackchan::diag
