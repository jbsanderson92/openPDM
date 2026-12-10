# openPDM — 2003–2006 Saab 9-3 (9440) Passenger Door Module Protocol & Specification

[![Donate via PayPal](https://img.shields.io/badge/Donate-PayPal-00457C?style=for-the-badge&logo=paypal&logoColor=white)](https://www.paypal.com/donate/?business=KK8LANY5RT7ZC&no_recurring=0&item_name=to+support+more+3AM+projects&currency_code=USD)

Open-source, clean-room technical specification for the **Passenger Door Module (PDM)** on the **2003–2006 Saab 9-3 (9440)** (`SW Rev. 12772004 BA`, Sedan / SportCombi Wagon, Motorola/Freescale `MC68HC908AZ60A`), documented from bench diagnostics and observable I-Bus telemetry. Defines all 6 non-security I-Bus transmit handles, 18 receive handles (including DDM master switch arbitration `0x320` `@0x99EF`), passenger status broadcast (`0x330`), LHD/RHD auto-adaptation (`0x210 b5[7]`), and GMLAN `0xAE` (`DeviceControl`) CPID overrides (`@0x31E5`).

> [!CAUTION]
> **Safety & Bus Arbitration Note:** This specification is provided "as is" without warranty of any kind; use at your own risk. **Never spoof `0x320` on a live car to move the passenger window:** the DDM continuously owns `0x320` and will overwrite any spoofed payload back to idle, creating bus contention. Instead, command the PDM cleanly via **`0x248` `CPID 0x01`** (Virtual Door Switch Override), which preserves factory Hall-effect anti-pinch protection and normalized end-stops. Always pair hold frames with an immediate `02 AE 00` deadman release.

---

## Table of Contents

- [1. System Architecture & Node Identity](#1-system-architecture--node-identity)
- [2. MCU Architecture & Memory Map (`12772004 BA`)](#2-mcu-architecture--memory-map-12772004-ba)
- [3. CAN Protocol Specification (TX & RX Matrices)](#3-can-protocol-specification-tx--rx-matrices)
  - [3.1 Transmit Matrix — PDM → I-Bus (6 Handles)](#31-transmit-matrix--pdm--i-bus-6-handles)
  - [3.2 Receive Matrix — I-Bus → PDM (`0x3376`, 18 Handles)](#32-receive-matrix--i-bus--pdm-0x3376-18-handles)
- [4. Bit-Level Frame & Master/Local Switch Arbitration](#4-bit-level-frame--masterlocal-switch-arbitration)
  - [4.1 `0x330` — Passenger Door Status Broadcast (`DLC = 2`–`3`)](#41-0x330--passenger-door-status-broadcast-dlc--23)
  - [4.2 `0x320` Master Command Decoding (`@0x99EF`) vs. Live-Bus Contention](#42-0x320-master-command-decoding-0x99ef-vs-live-bus-contention)
  - [4.3 Curb-View Reverse Mirror Tilt (`0x230` + `0x470`) & LHD/RHD Geometry (`0x210 b5[7]`)](#43-curb-view-reverse-mirror-tilt-0x230--0x470--lhdrhd-geometry-0x210-b57)
- [5. GMLAN Diagnostics & `0xAE` DeviceControl (`0x248` → `0x648` / `0x548`)](#5-gmlan-diagnostics--0xae-devicecontrol-0x248--0x648--0x548)
  - [5.1 Supported GMLAN Services & Strict `0x3E` Formatting](#51-supported-gmlan-services--strict-0x3e-formatting)
  - [5.2 Complete 9-Entry `0xAE` CPID Table (`@0x31E5`)](#52-complete-9-entry-0xae-cpid-table-0x31e5)
  - [5.3 Fail-Safe Zero-DTC Passenger Window Actuation Recipe (`CPID 0x01`)](#53-fail-safe-zero-dtc-passenger-window-actuation-recipe-cpid-0x01)
- [6. Platform-Agnostic C99 Reference Implementation](#6-platform-agnostic-c99-reference-implementation)
- [7. Saab 9-3 (9440) Open-Source Ecosystem](#7-saab-9-3-9440-open-source-ecosystem)
- [8. Support, Legal Notice & Disclaimer](#8-support-legal-notice--disclaimer)

---

## 1. System Architecture & Node Identity

The PDM mounts inside the front passenger door on the **I-Bus** (`33.333 kbps` SWCAN with HVWU). While architecturally twin-hardware to the DDM (`MC68HC908AZ60A`), the PDM acts as a **subordinate actuator node** to the DDM's master `0x320` broadcasts (for driver-side passenger window control, mirror X/Y adjustments, and folding), while managing its own local passenger window switch (`$0393`–`$0395`), Hall-effect anti-pinch controller, central lock/deadlock motor, and passenger mirror curb-tilt memory.

| Parameter | Value |
| :--- | :--- |
| **Component Reference** | `702P` (PDM — Passenger Door Module) |
| **MCU** | **Motorola / Freescale `MC68HC908AZ60A`** (`68HC08AZ60`, 8-bit Big-Endian, integrated `MSCAN08`) |
| **Software Revision** | **`12772004 BA`** (Sedan / SportCombi Wagon) |
| **Physical Bus** | **I-Bus** (`33.333 kbps` GMLAN SWCAN + HVWU, 11-bit standard IDs) |
| **VNMF Node ID** | `0x08` (`0x628` heartbeat, `3000 ms` awake) |
| **Node-Alive ID** | `0x578` (`DLC = 1`, `0x20` healthy) |
| **GMLAN Diagnostics** | Physical RX **`0x248`** → USDT **`0x648`**, UUDT **`0x548`**; Functional **`0x101`** |

---

## 2. MCU Architecture & Memory Map (`12772004 BA`)

On the `MC68HC908AZ60A` (`VMA 0x0E00`–`0xDC05`), standard 11-bit CAN IDs are stored in split `HI[]` / `LO[]` `MSCAN08` identifier tables:

```text
CAN_ID = (HI[i] << 3) | (LO[i] >> 5)
```

| Address Range | Region & Purpose |
| :--- | :--- |
| `0x0050`–`0x00CC` | Direct-page RAM: `0x210` RX buffer (`$009F`–`$00A4`, `$00A4.7` = LHD/RHD) & `0x320` RX buffer (`$00A5`–`$00AA`) |
| `0x0186`–`0x0187` | Mirror X/Y & power-fold override registers (`CPID 0x04`) |
| `0x0393`–`0x0395` | Debounced local passenger door switch input registers (`bit 4` / `0x10` = `0xAE` virtual override latch) |
| `0x0BA9`–`0x0BB1` | `0xAE` output latches (`$0BA9`–`$0BAD` lock/LED/H-bridge controls; `$0BB1` switch illumination PWM) |
| `0x31E5` | 9-entry GMLAN `0xAE` (`DeviceControl`) CPID descriptor table |
| `0x3376` | CAN Receive table (split MSCAN08 IDs, RAM pointers, timeouts, callbacks) |
| `0x8104` | `TesterPresent` (`0x3E`) handler (`01 3E` → `01 7E` and resets S3 override timer) |
| `0x81BE`–`0x8446` | `0xAE` CPID handlers (`0x81BE` `0x01`, `0x821E` `0x04`, `0x82DD` `0x07`, `0x833C` `0x08`, `0x83FF` `0x0B`, `0x8446` `0x00`) |
| `0x99EF` | `0x320` RX callback — parses DDM master window, lockout, and passenger mirror commands |

---

## 3. CAN Protocol Specification (TX & RX Matrices)

### 3.1 Transmit Matrix — PDM → I-Bus (6 Handles)

| CAN ID | DLC | Role & Consumers | Example Payload (Hex) |
| :--- | :---: | :--- | :--- |
| `0x748` | 0–8 | **Engineering / Calibration Frame** | *(event)* |
| **`0x578`** | 1 | **PDM Node-Alive Monitor** (`b0[7:5]`, `0x20` healthy) | `20` |
| **`0x548`** | 8 | **GMLAN UUDT Diagnostic Stream** (DTCs & live DPIDs) | `81 00 00 00 7E 00 00 00` |
| **`0x330`** | 2–3 | **Passenger Door Status Broadcast** (ajar, lock/deadlock, window/anti-pinch & curb-tilt status) | `00 00` |
| **`0x648`** | 8 | **GMLAN USDT Diagnostic Response** (to `0x248`) | `01 7E 00 00 00 00 00 00` |
| **`0x628`** | 8 | **VNMF Network Management Heartbeat** — Node `0x08` (`3000 ms`) | `00 00 00 00 00 00 00 00` |

### 3.2 Receive Matrix — I-Bus → PDM (`0x3376`, 18 Handles)

| CAN ID | RAM Buffer / Handler | Source | Role & Signals Consumed |
| :--- | :---: | :--- | :--- |
| `0x520` | — | BCM | Master vehicle clock & date (freeze-frame timestamping) |
| `0x480` | — | DSM / Body | Driver seat memory / mirror coordination flags |
| `0x470` | — | CIM / BCM | Comfort / curb-view mirror tilt configuration & body flags |
| `0x460` | — | ICM2 | Interior dimmer & Night Panel illumination target for passenger switch LED |
| `0x445` | — | BCM | Ambient outside temperature (`b0`–`b1`) |
| `0x440` | — | Body | Comfort / vehicle body status coordination |
| `0x350` | — | RRDM | Rear-Right Door Module coordination flags |
| `0x340` | — | RLDM | Rear-Left Door Module coordination flags |
| **`0x320`** | `$00A5`–`$00AA` (`0x99EF`) | **DDM** | **Master Door Switch Broadcast** (`b1[3:1]` window cmd, `b1[0]` lockout, `b3` mirror cmd) |
| **`0x248`** | ISO-TP | Tester | **PDM Physical Diagnostic Request** (`$1A`, `$3E`, `$A9`, `$AE`, etc.) |
| `0x230` | — | TCM / CIM | Transmission gear / Reverse signal (triggers passenger mirror curb tilt when configured) |
| `0x220` | — | CIM | Remote keyfob lock/unlock/deadlock & global comfort window commands |
| **`0x210`** | `$009F`–`$00A4` | BCM / CIM | Body comfort settings & **LHD/RHD layout flag (`b5[7]` = `$00A4.7`)** |
| `0x160` | — | CIM | Powertrain, A/C & body coordination flags |
| `0x108` | — | CIM | Bridged RPM & vehicle speed |
| `0x101` | ISO-TP | Tester | Functional GMLAN diagnostic broadcast (`FE 01 28`, `FE 01 3E`, `FE 01 20`) |
| `0x090` | — | ISM | Ignition Switch Module position state *(distinct from `726 SLM`)* |
| **`0x060`** | — | CIM | **Master Ignition & Bus Sleep State** (`00 00` = Sleep) |

---

## 4. Bit-Level Frame & Master/Local Switch Arbitration

### 4.1 `0x330` — Passenger Door Status Broadcast (`DLC = 2`–`3`)

The PDM publishes **`0x330`** periodically while awake (`0x060 != 00 00`) and on state changes, feeding **DDM (`$00A3`)**, **BCM**, and **ICM2**:
- Reports passenger door ajar latch state (used by `ICM2` / `MIU` for open-door graphics and `BCM` interior courtesy dome lighting).
- Reports lock / unlock / deadlock verification and Hall-effect window travel / anti-pinch status.

### 4.2 `0x320` Master Command Decoding (`@0x99EF`) vs. Live-Bus Contention

Callback **`0x99EF`** unpacks DDM `0x320` from `$00A5`–`$00AA`:
- **`b1[3:1]` (`$00A6`):** Driver master switch command for the passenger window (idle / manual up/down / express).
- **`b1[0]` (`$00A6`):** Lockout flag from DDM.
- **`b3` (`$00A8`):** Driver master mirror X/Y directional adjustment and power-fold commands directed to the passenger mirror.
- **Arbitration & Why Not to Spoof `0x320`:** When the factory DDM is present on I-Bus, it periodically transmits `0x320` reflecting its real physical rocker switches (`idle`). Injecting forged `0x320` frames from a third-party node triggers rapid toggle/contention against the DDM's real `0x320` frames. Using GMLAN **`0x248` `CPID 0x01`** cleanly latches `$0393`–`$0395` `bit 4` (`0x10`) inside the PDM without fighting `0x320`.

### 4.3 Curb-View Reverse Mirror Tilt (`0x230` + `0x470`) & LHD/RHD Geometry (`0x210 b5[7]`)

- **Reverse Curb Tilt:** The PDM monitors gear selection (`0x230`), comfort settings (`0x470` / `0x210`), and memory mirror position to dip the passenger mirror glass toward the curb when Reverse is engaged and restore it when shifting back out or driving forward above speed threshold (`0x108`).
- **LHD vs. RHD Mirror & Switch Mapping (`$00A4.7`):** Just like DDM, `0x210` byte `5` bit `7` (`$00A4.7`) configures LHD (`0`) vs. RHD (`1`) layout inside PDM, shifting which nibble of `$0393` (`CPID 0x01`) maps to Passenger Window UP and DOWN.

---

## 5. GMLAN Diagnostics & `0xAE` DeviceControl (`0x248` → `0x648` / `0x548`)

### 5.1 Supported GMLAN Services & Strict `0x3E` Formatting

| SID | Service | Handler / Notes |
| :---: | :--- | :--- |
| `0x04` | `ClearDiagnosticInformation` | Clears stored PDM DTCs |
| `0x10` / `0x20` | `InitiateDiagnostic` / `ReturnToNormal` | `0x10` enables `sess=1` CPIDs (`0x08`); `0x20` clears all active `0xAE` overrides |
| `0x1A` / `0x3B` | `ReadDID` / `WriteDID` | Part number, software version, & configuration DIDs |
| `0x28` | `DisableNormalCommunication` | Mutes periodic `0x330`/`0x578`/`0x628` TX during diagnostics |
| **`0x3E`** | **`TesterPresent`** | **Strictly 1-byte payload (`01 3E`)** checked at `0x8104` → responds `01 7E`; `02 3E 00` is rejected. Resets S3 override timer |
| `0xA9` / `0xAA` | `ReadDTC` / `ReadDPID` | Streams DTCs and live DPIDs on UUDT `0x548` |
| **`0xAE`** | **`DeviceControl`** | 9-entry CPID table at **`0x31E5`** |

### 5.2 Complete 9-Entry `0xAE` CPID Table (`@0x31E5`)

| CPID | Min Session (`sess`) | Payload Bytes (`plen`) | Handler VA | Target RAM Latches | Function |
| :---: | :---: | :---: | :---: | :---: | :--- |
| **`0x00`** | `0` (Default) | `0` | `0x8446` | `$0BA9`–`$0BAD`, `$0393`–`$0395` `& 0xEF` | **`ReturnControlToECU`** — immediately clears all `0xAE` overrides |
| **`0x01`** | `0` (Default) | `4` | `0x81BE` | `$0393`–`$0395` | **Virtual Passenger Switch Input Override** (window up/down w/ anti-pinch intact) |
| **`0x04`** | `0` (Default) | `4` | `0x821E` | `$0186`–`$0187` | **Passenger Mirror X/Y & Power-Fold Servo Override** |
| **`0x07`** | `0` (Default) | `2` | `0x82DD` | `$0BA9` (`bits 0x70`) | **Passenger Door Lock, Deadlock & Puddle/LED Override** |
| **`0x08`** | `1` (Extended) | `2` | `0x833C` | Output / H-bridge latches (`0x64` PWM) | **Direct H-Bridge Motor & Lock Actuator Override** (`7:6` `0x80` UP / `0x40` DOWN @ 100% PWM; disables anti-pinch!) |
| **`0x0B`** | `0` (Default) | `1` | `0x83FF` | `$0BB1` | **Passenger Switch Illumination PWM Duty Override** |
| **`0x30`** | — | `5` | — | Window NVM | **Window End-Stop Normalization / Anti-Pinch Calibration** |
| **`0xEC`** | — | `1` | — | NVM | NVM / Configuration Control |
| **`0xEE`** | — | `1` | — | MCU | ECU Reset / Utility Control |

### 5.3 Fail-Safe Zero-DTC Passenger Window Actuation Recipe (`CPID 0x01`)

To actuate the **Passenger Window** cleanly on a live vehicle with **zero DTCs**, **anti-pinch safety enabled**, and **zero `0x320` contention**:

1. **Determine Chassis Side (`LHD` vs. `RHD`):** Track `0x210` byte `5` bit `7` (`(d[5] & 0x80) != 0`).
2. **Press / Start Motion (`0x248`):**
   - **LHD Passenger UP:** `06 AE 01 40 00 C0 00 00`
   - **LHD Passenger DOWN:** `06 AE 01 80 00 C0 00 00`
   - **RHD Passenger UP:** `06 AE 01 10 00 30 00 00`
   - **RHD Passenger DOWN:** `06 AE 01 20 00 30 00 00`
   *(Send a confirmation copy **`+20 ms`** later to align cleanly with PDM's 2-tick switch debounce.)*
3. **Hold & Keep-Alive:** Send **`01 3E 00 00 00 00 00 00`** (`TesterPresent`) every **`450 ms`** while the user actively holds the button. Enforce a local **`350 ms` deadman timeout** if hold heartbeats cease.
4. **Immediate Stop / Release (`ReturnControlToECU`):** On release, drag-off, screen exit, or deadman timeout, immediately transmit **`02 AE 00 00 00 00 00 00`** and transmit a **safety repeat `+25 ms` later** so the window never coasts or sticks moving.

---

## 6. Platform-Agnostic C99 Reference Implementation

```c
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

typedef enum {
    PDM_WIN_STOP = 0,
    PDM_WIN_UP   = 1,
    PDM_WIN_DOWN = 2
} pdm_win_dir_t;

typedef struct {
    bool     bus_awake;
    bool     comm_muted;
    bool     rhd_layout;       /* 0x210 b5.7 */
    bool     door_ajar;
    bool     locked;
    bool     deadlocked;
    bool     master_lockout;   /* 0x320 b1.0 */
    uint8_t  master_win_cmd;   /* 0x320 b1[3:1] from DDM */
    uint8_t  local_win_cmd;
    uint32_t last_060_ms;
    uint32_t last_500ms;
    uint32_t last_3000ms;
} openpdm_t;

extern void ibus_tx(uint16_t id, const uint8_t *data, uint8_t dlc);
extern void ibus_sleep(bool enable);
extern void pdm_apply_window(uint8_t effective_cmd);

/* Stock-PDM External Controller: fail-safe CPID 0x01 window actuation helper */
static inline void pdm_send_win_cmd(pdm_win_dir_t dir, bool rhd_layout) {
    if (dir == PDM_WIN_STOP) {
        const uint8_t stop_f[8] = { 0x02u, 0xAEu, 0x00u, 0, 0, 0, 0, 0 };
        ibus_tx(0x248u, stop_f, 8u);
        return;
    }
    uint8_t d1, m1;
    if (!rhd_layout) {
        d1 = (dir == PDM_WIN_UP) ? 0x40u : 0x80u;
        m1 = 0xC0u;
    } else {
        d1 = (dir == PDM_WIN_UP) ? 0x10u : 0x20u;
        m1 = 0x30u;
    }
    uint8_t f[8] = { 0x06u, 0xAEu, 0x01u, d1, 0x00u, m1, 0x00u, 0x00u };
    ibus_tx(0x248u, f, 8u);
}

/* Node Emulator RX handler */
static inline void openpdm_on_rx(openpdm_t *p, uint16_t id,
                                 const uint8_t *d, uint8_t dlc, uint32_t now_ms) {
    if (id == 0x060u && dlc >= 2u) {
        p->last_060_ms = now_ms;
        bool awake = (d[0] != 0x00u || d[1] != 0x00u);
        if (awake != p->bus_awake) {
            p->bus_awake = awake;
            ibus_sleep(!awake);
        }
    } else if (id == 0x210u && dlc >= 6u) {
        p->rhd_layout = (d[5] & 0x80u) != 0u;
    } else if (id == 0x320u && dlc >= 4u) {
        p->master_win_cmd = (d[1] >> 1) & 0x07u;
        p->master_lockout = (d[1] & 0x01u) != 0u;
        uint8_t effective = (p->local_win_cmd != 0u) ? p->local_win_cmd : p->master_win_cmd;
        pdm_apply_window(effective);
    } else if (id == 0x101u && dlc >= 3u && (d[0] == 0xFEu || d[0] == 0xA0u) && (d[1] & 0xF0u) == 0x00u) {
        if (d[2] == 0x28u) p->comm_muted = true;
        if (d[2] == 0x20u) p->comm_muted = false;
    } else if (id == 0x248u && dlc >= 2u) {
        if (d[0] == 0x01u && d[1] == 0x3Eu) {
            const uint8_t ok[8] = { 0x01u, 0x7Eu, 0, 0, 0, 0, 0, 0 };
            ibus_tx(0x648u, ok, 8u);
        } else if (d[1] == 0xA9u) {
            const uint8_t no_dtcs[5] = { 0x81u, 0x00u, 0x00u, 0x00u, 0x7Eu };
            ibus_tx(0x548u, no_dtcs, 5u);
        }
    }
}

/* Node Emulator TX tick */
static inline void openpdm_tick(openpdm_t *p, uint32_t now_ms) {
    if (p->bus_awake && (now_ms - p->last_060_ms) > 5000u) {
        p->bus_awake = false;
        ibus_sleep(true);
        return;
    }
    if (!p->bus_awake || p->comm_muted) return;

    if ((now_ms - p->last_500ms) >= 500u) {
        uint8_t b0 = (uint8_t)((p->door_ajar ? 0x01u : 0x00u) |
                               (p->locked    ? 0x02u : 0x00u) |
                               (p->deadlocked ? 0x04u : 0x00u));
        uint8_t f330[2] = { b0, 0x00u };
        ibus_tx(0x330u, f330, 2u);
        const uint8_t alive = 0x20u;
        ibus_tx(0x578u, &alive, 1u);
        p->last_500ms = now_ms;
    }
    if ((now_ms - p->last_3000ms) >= 3000u) {
        const uint8_t vnmf[8] = {0};
        ibus_tx(0x628u, vnmf, 8u);
        p->last_3000ms = now_ms;
    }
}
```

---

## 7. Saab 9-3 (9440) Open-Source Ecosystem

This specification is part of the **openLAN93ng** clean-room vehicle network documentation suite:

| Repository | Target Module / Tool | Bus(es) | Focus |
| :--- | :--- | :---: | :--- |
| **[`openLAN93ng`](https://github.com/jbsanderson92/openLAN93ng)** | **Master Vehicle Network & DIY Guide** | P + I + O + HPD | Topology, complete CAN ID directory & clean-room analysis / memory-map guide |
| **[`openICM2`](https://github.com/jbsanderson92/openICM2)** | Infotainment Control Module 2 (`12782531 AA`) | P + I + O + HPD | Dual-bus gateway, `SID-HPD` UART protocol & Virtual O-Bus emulation |
| **[`openCIM`](https://github.com/jbsanderson92/openCIM)** | Column Integration Module (`12842079 AA`) | P + I | P↔I gateway, `SAS` (`0x130`), stalks (`0x290`/`0x2B0`/`0x2F0`) & ignition (`0x060`) |
| **[`openECU`](https://github.com/jbsanderson92/openECU)** | Trionic 8 ECM (`55569581`) | P-Bus | Dual-`MC68332` architecture, powertrain telemetry & GMLAN diagnostics |
| **[`openTCM`](https://github.com/jbsanderson92/openTCM)** | Aisin `AW55-50SN` TCM (`55560822 AA`) | P-Bus | `SH7055` CAN tables, Sentronic `+/-` shifting & manual-swap emulation |
| **[`openBCM`](https://github.com/jbsanderson92/openBCM)** | Body Control Module (`12779988 AA`) | I-Bus | Exterior lights (`0x300`), blink master (`0x211`), chimes (`0x490`) & RTC (`0x520`) |
| **[`openMIU`](https://github.com/jbsanderson92/openMIU)** | Main Instrument Unit (`12763132 AA`) | I-Bus | Cluster gauges, odometer (`0x450`), telltales & `openmiu.h` reference |
| **[`openUEC`](https://github.com/jbsanderson92/openEUC)** | Underhood Electrical Center (`12783250 BE`) | I-Bus | Front lights (`0x370`), 4-stage `78K0` output pipeline & underhood relays |
| **[`openREC`](https://github.com/jbsanderson92/openREC)** | Rear Electrical Center (`12772126 AE`) | I-Bus | Rear lamps/brake (`0x380`), `PROFET` PWM banks & `0xAE` CPID bitmaps |
| **[`openACC`](https://github.com/jbsanderson92/openACC)** | Automatic Climate Control (`12758248 CA`) | I-Bus | Climate requests (`0x400`) & 63-entry `0xAE` CPID table |
| **[`openDDM`](https://github.com/jbsanderson92/openDDM)** | Driver Door Module (`12772005 BA`) | I-Bus | Master door switches (`0x320`), LHD/RHD adaptation & `CPID 0x01` window control |
| **[`openPDM`](https://github.com/jbsanderson92/openPDM)** | Passenger Door Module (`12772004 BA`) | I-Bus | *(This repository)* Passenger door (`0x330`), curb-tilt mirror & `CPID 0x01` window control |
| **[`Saab93miuPCemu`](https://github.com/jbsanderson92/Saab93miuPCemu)** | Standalone MIU Sim-Rig Controller | I-Bus | `ESP32-S3` + `TH8056` `SWCAN` bench wiring, Arduino `TWAI` & SimHub/Python |

---

## 8. Support, Legal Notice & Disclaimer

If you find this specification useful and want to fuel more 3AM clean-room builds, consider donating via PayPal:

[![Donate via PayPal](https://img.shields.io/badge/Donate-PayPal-00457C?style=for-the-badge&logo=paypal&logoColor=white)](https://www.paypal.com/donate/?business=KK8LANY5RT7ZC&no_recurring=0&item_name=to+support+more+3AM+projects&currency_code=USD)

### Legal Notice & Trademark Disclaimer
- **Independent Clean-Room Interoperability Specification:** Created solely for vehicle diagnostics, repair, education, bench testing, and aftermarket hardware interoperability (consistent with lawful interoperability analysis principles such as 17 U.S.C. § 1201(f) and right-to-repair).
- **No OEM Assets Distributed:** No OEM firmware images, calibration archives, copyrighted code, or proprietary diagnostic software tools are hosted, distributed, or linked in this repository.
- **Security Exclusion:** Anti-theft, vehicle security, key-authentication, and access-control protocols are intentionally excluded from this documentation.
- **Trademarks:** `Saab`, `General Motors`, `GMLAN`, `Tech 2`, `Trionic`, `Aisin`, `Valeo`, `Delphi`, `Freescale`/`NXP`, `Renesas`, `NEC`, `Motorola`, `ESP32`, and all referenced part numbers are trademarks or property of their respective owners and are used nominatively solely for compatibility identification. This project is independent and not affiliated with or endorsed by any manufacturer.
- **Warranty & Safety Disclaimer:** Provided strictly **"AS IS"** without warranty of any kind, express or implied. Users are solely responsible for verifying vehicle wiring, bus termination, fusing, safety interlocks, emissions compliance, lighting/odometer regulations, and off-road or bench validation before operation. Never disable Hall-effect anti-pinch protection on an unattended vehicle, and always enforce a fail-safe deadman release when actuating power windows.
