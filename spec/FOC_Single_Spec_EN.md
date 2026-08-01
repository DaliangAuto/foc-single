# Single‑Channel FOC Motor Driver — Specification

[中文](FOC_Single_Spec_CN.md) | English · PDF: [English](FOC_Single_Spec_EN.pdf) · [中文](FOC_Single_Spec_CN.pdf)

> **Where to buy** — China (Taobao): <https://item.taobao.com/item.htm?ft=t&id=1066132384249> · International: <https://shop.daliangauto.com/>

| Item | Content |
|------|------|
| Subtitle | Single‑channel three‑phase FOC BLDC/PMSM driver · Hardware Specification |
| Brand | Daliang Auto |
| Product | FOC_Single Single‑Channel FOC Motor Driver Board |
| Model | PF1‑400‑A |
| MCU | STM32G473RCT6 (ARM Cortex‑M4F, LQFP64) |
| Rev. | Rev. 2.0 |
| Applications | E‑bike / e‑scooter / LEV, go‑kart drive‑by‑wire, general Hall‑sensored BLDC / PMSM FOC drive, general FOC development |

> This document describes **hardware only** (electrical, power path, interfaces, pinout, connectors, mechanical and protection). Some power / gate‑drive / power‑stage / protection / interface parts are given by function; exact part numbers are not disclosed in this public document. Electrical figures are typical / recommended values — refer to the formal test report before mass production.

---

## 1. Product Overview

FOC_Single is a single‑channel, three‑phase FOC (Field‑Oriented Control) BLDC motor driver built around the **STM32G473RCT6**. The power path, current sensing, protection and DC‑bus sensing are all designed to a **100 V power class**; the board is factory‑calibrated for a **48 V platform**, covering 6S–13S Li‑ion.

**Main changes in Rev. 2.0 vs Rev. 1.1: added encoder interface (SPI absolute + ABZ incremental), added MOSFET temperature sensing (NTC), RC input now supports PWM/SBUS/CRSF/IBUS, and the external UART is now 5 V tolerant.** See §17 for the full revision history.

**Key features:**

- **MCU:** STM32G473RCT6, Cortex‑M4F @ 170 MHz, 256 KB Flash / 128 KB SRAM, hardware FPU + CORDIC, TIM1 advanced timer, 5×ADC, FDCAN.
- **Three‑phase FOC power stage:** integrated three‑phase gate driver (built‑in charge pump, 3× current‑sense amplifiers, SPI configuration, VDS hardware over‑current protection) + 6× **100 V power MOSFET** three‑phase half‑bridge.
- **Precision current sensing:** low‑side 3× **2 mΩ** shunts, **Kelvin (4‑wire) sensing** + integrated CSA (gain 10 V/V), full scale ±82.5 A.
- **Position feedback (dual channel):**
  - **Encoder interface (NEW)** — **SPI3 absolute angle + ABZ incremental quadrature**, 10P connector (U6), 3.3 V supply.
  - **Hall interface** — 5 V supply + RC filter + Schmitt buffer, TIM4 input capture.
- **MOSFET temperature sensing (NEW):** on‑board **10 kΩ / B3950 NTC** placed ≈2.6 mm from the power MOSFETs, into ADC3_IN12. Replaces the previous I²t‑only software estimate.
- **RC input (UPGRADED):** a single pin (PA3 / H3) behind a Schmitt buffer, firmware‑selectable **PWM / SBUS / CRSF (ExpressLRS) / IBUS**; **both 3.3 V and 5 V receivers connect directly**.
- **Wide‑range input:** DC **8–54.6 V** (6S–13S Li‑ion), on‑board **input fuse + TVS surge suppression**, DC‑bus voltage monitored via ADC.
- **On‑board power:** **100 V synchronous buck** to 5 V + linear regulator to 3.3 V, with 5 V power take‑off (behind a resettable fuse); the 5 V rail can also be fed from USB via a **Schottky diode**.
- **Communication:** 1×CAN (classic CAN ≤1 Mbps, dual 4P connectors for daisy‑chaining, switchable 120 Ω termination), USB Type‑C (USB‑UART + one‑key download), **5 V‑tolerant external TTL UART (UPGRADED)**.
- **Protection:** input fuse, TVS surge suppression, gate‑driver VDS over‑current, **NTC‑measured MOSFET temperature**, DC‑bus over/under‑voltage software monitoring, PPTC on the 5 V take‑off.
- **Dimensions:** 100 × 55 mm, 4‑layer PCB, 4 × Ø3.2 mm mounting holes (94 × 49 mm hole pitch).

---

## 2. System Block Diagram

```
        VIN 8–54.6V (6S–13S)
            │
   Input protection (fuse + TVS) ──► VBUS (DC bus) ──┬──► inverter decoupling
            │                                        │
   Bus voltage sense (divider → ADC4_IN3 / PB12)     │
            │                              3-phase half-bridge 6× 100V MOSFET
   100V synchronous buck (5V) ──► LDO (3.3V)          │  ▲ gate drive   ▲
            │                                         │  │           NTC (next to MOSFETs)
   ┌───────────────  STM32G473RCT6  ─────────────────┘  │           → ADC3_IN12 / PB0
   │ TIM1 ─ 3-phase complementary PWM (center-aligned) ──► 3-phase gate driver
   │ SPI1 ─ gate-driver config / fault (ENABLE / CAL / nFAULT)
   │ ADC1 ─ phase currents (low-side 2mΩ + CSA×10, Kelvin sensing)
   │ ADC2 ─ throttle (PC3)  ADC3 ─ NTC (PB0)  ADC4 ─ DC bus (PB12)  ADC5 ─ on-board trimpot
   │
   │ ┌── 74LVC14A hex INVERTING Schmitt buffer (U11, VCC=3.3V, 5.5V-tolerant inputs) ──┐
   │ │  ch1-3 ← Hall A/B/C (U15)        → TIM4_CH1/CH2/CH4                             │
   │ │  ch4   ← RC input (H3)           → PA3 (TIM2_CH4 / USART2)                      │
   │ │  ch5   ← External UART RX (CN36) → PB11 (USART3_RX)                             │
   │ └────────────────────────────────────────────────────────────────────────────────┘
   │
   │ SPI3 + TIM3 ─ Encoder (U6) ─ absolute angle (SPI) + incremental ABZ (quadrature)
   │ FDCAN1 ─ CAN transceiver (classic CAN, switchable 120Ω, dual 4P daisy-chain)
   │ USART1 ─ USB-UART ─ USB-C (one-key download)   USART3 ─ external UART (5V tolerant)
   │ GPIO ─ direction / mode / brake   PC13 user button   PC9 status LED   buzzer   SWD
   └────────────────────────────────────────────────────────────────────────────────────┘
            │
   Motor phases U/V/W · Hall 5P · Encoder 10P · RC 3P · Control 8P
```

---

## 3. MCU Specification

| Parameter | Specification |
|------|------|
| Part | STMicroelectronics **STM32G473RCT6** |
| Core | ARM Cortex‑M4 with FPU (single precision), DSP instructions, CORDIC accelerator |
| Clock | up to 170 MHz (on‑board 8 MHz crystal via PLL) |
| Flash / SRAM | 256 KB / 128 KB |
| Key peripherals | TIM1 advanced timer (complementary PWM + dead‑time + break input), 5×12‑bit ADC, FDCAN, multiple UART / SPI |
| Package | LQFP64 (10×10 mm, 0.5 mm pitch) |
| Supply | 3.3 V; VDDA fed through a 10 Ω + 1 µF + 100 nF π filter, VREF+ = VDDA |
| Clock source | 8 MHz crystal (18 pF load caps) |
| Operating temp. | -40 ℃ ~ +85 ℃ (per MCU spec; board figures subject to measurement) |

### 3.1 ⚠️ I/O Voltage Tolerance (mandatory reading before wiring)

STM32G4 I/Os fall into two classes, and **there is no positive‑injection path to VDD** (datasheet Table 15 note: *"Positive injection (when VIN > VDD) is not possible on these I/Os"*, `IINJ(PIN) = −5/0 mA`).

> **This means a series resistor cannot protect against over‑voltage.** With no clamp path, no current is diverted — the gate oxide sees the full applied voltage.

| I/O structure | Tolerance | Pins used on this board |
|---|---|---|
| **FT** (5 V tolerant) | 5.5 V | PC6 / PC7 / PC8 / PC9 / PC10 / PC11 / PC12 / PC13 / PA15 / PB6 / PB7 / PB9 |
| **TT_a** (3.6 V max) | **3.6 V** | PA0–PA8 / PB0 / PB1 / **PB10 / PB11** / PB12 / **PC3** / PC5 |

**Protection strategy per interface:**

| Interface | Pin structure | Protection |
|---|---|---|
| Hall | via 74LVC14A (5.5 V tolerant) | ✅ Buffer‑isolated |
| **RC input** | via 74LVC14A (5.5 V tolerant) | ✅ Buffer‑isolated — **3.3 V and 5 V receivers both safe** |
| **External UART RX** | via 74LVC14A (5.5 V tolerant) | ✅ Buffer‑isolated — **5 V TTL modules safe** |
| Direction / mode / brake | PC6/7/8 = **FT** | ✅ Pins are natively 5 V tolerant |
| Throttle (analog, PC3) | TT_a | ✅ 10 k / 20 k divider (0.667) |
| **Encoder ABZ (PA5/6/7)** | **TT_a, direct — no buffer** | ⚠️ **3.3 V encoders only** (U6 supplies 3V3; open‑drain / NPN encoders are also safe — the on‑board 2.2 kΩ pull‑up defines a 3.3 V high level) |
| **External UART TX (PB10)** | TT_a, output | ⚠️ Always wire TX↔RX, never TX↔TX |

---

## 4. Power System

### 4.1 Input and Protection

| Item | Implementation | Notes |
|------|------|------|
| Main input terminal | **U5** (5.08 mm screw terminal, 2P) | BAT+ / GND |
| Over‑current | Input fuse (SMD fuse holder + cartridge) | Final short‑circuit / over‑current fusing, in series with the input |
| Surge / clamp | TVS (60 V class, clamp < 100 V) | Clamping envelope aligned to the 100 V power devices |
| Reverse polarity | **None** | Keyed terminal + silkscreen polarity — **connect the battery the right way round** |
| DC‑bus sensing | Resistor divider + RC filter → **ADC4_IN3 (PB12)** | Ratio 21.0, full scale 69.3 V; **response time constant ≈0.5 ms** 〔improved from ≈5 ms in Rev. 2.0〕; software OV / UV monitoring |
| **5 V take‑off protection** | **Resettable fuse (PPTC)** | Protects the external 5 V / 3V3 take‑offs (CN36 / U6 etc.) against shorts |

> **Recommended input: DC 8–54.6 V (6S–13S Li‑ion), factory‑calibrated for a 48 V platform.** The lower limit is set by the buck UVLO.

**Power output reference (rated operation, DC‑bus continuous current):**

| Operating point (bus voltage / power) | DC‑bus continuous current |
|------|------|
| 24 V / 200 W | ≈ 8.3 A |
| 36 V / 350 W | ≈ 9.7 A |
| 48 V / 400 W | ≈ 8.3 A |

> The power stage uses **100 V power MOSFETs** (100 V / 100 A class). Device capability far exceeds the currents above; continuous capability is governed by shunt derating and thermal design — see §5 and §15.

### 4.2 Power Rails

| Rail | Specification | External interfaces |
|--------|------|----------|
| **+5 V** | **100 V synchronous buck**, ≈5.1 V; can also be fed from USB 5 V (VBUS) via a **Schottky diode** | H2 header, Hall U15, control U2, RC H3, external UART CN36 (via PPTC) |
| **+3.3 V** | Linear regulator, ≤600 mA (MCU / logic / comms) | **Encoder U6**, H2 header |
| **DC‑bus decoupling** | Input 470 µF/100 V + 1 µF + 100 nF; inverter 220 µF/100 V + film + 100 nF per phase (all ≥100 V) | — |

> With USB connected, the 5 V rail can be powered from USB (VBUS, via Schottky), so **the MCU / logic run without the main battery** (for flashing / debugging / configuration). Driving the motor still requires the main battery on the DC bus.

---

## 5. FOC Power Stage

### 5.1 Three‑Phase Half‑Bridge and Power Path

- **Three‑phase half‑bridge:** 6× **100 V power MOSFETs** (100 V / 100 A class). VBUS is poured continuously on the top layer to feed the high‑side drains; phase nodes go through multiple vias to wide inner‑layer copper out to the motor terminals.
- **Gate drive:** integrated **three‑phase gate driver** with charge pump, 3× current‑sense amplifiers (CSA), SPI configuration and **VDS over‑current protection** (SPI‑configurable threshold, asserts nFAULT). Each FET has a 10 Ω gate resistor (placed at the gate) + 10 kΩ gate‑source resistor.
- **PWM:** TIM1 center‑aligned complementary outputs (CH1/2/3 + CH1N/2N/3N); dead‑time from the TIM1 dead‑time generator; typical carrier 16–40 kHz (firmware, factory 20 kHz). nFAULT can drive TIM1_BKIN for hardware PWM shutdown.

### 5.2 Current Sensing

| Item | Implementation |
|------|------|
| Shunt | Low‑side 3× **2 mΩ**, **Kelvin (4‑wire) sensing** (high current through the outer pads; sense pair routed from the inner edge, away from switching nodes) |
| Amplification | Gate‑driver internal CSA, gain **10 V/V**, zero‑current bias 1.65 V (≈2048 counts) |
| Anti‑aliasing | SOx outputs through a 33 Ω + 1 nF RC (placed at the ADC pin) |
| ADC channels | ADC1_IN1 / IN2 / IN3 (PA0 / PA1 / PA2, SOA / SOB / SOC), injected group, TIM1_CH4 triggered |
| Current scale | ≈ **0.0403 A / count**, full scale **±82.5 A** |
| Continuous limit | ≈30 A RMS, set by 2 mΩ shunt derating; higher continuous current requires re‑selecting the shunt and widening phase copper |

---

## 6. Position Feedback

Two independent feedback channels are provided; they may be used alone or combined (encoder as primary, Hall as backup / start‑up alignment).

### 6.1 Encoder Interface (NEW in Rev. 2.0)

**Connector U6** (2.0 mm dual‑row, 10P):

| Pin | Signal | Pin | Signal |
|---|---|---|---|
| 1 | **+3.3 V** | 2 | GND |
| 3 | EN_SCK | 4 | EN_MISO |
| 5 | EN_MOSI | 6 | EN_CS |
| 7 | **A** | 8 | GND |
| 9 | **B** | 10 | **Z** |

**SPI3 — absolute angle:**

| Item | Implementation |
|------|------|
| Pins | SCK = **PC10** / MISO = **PC11** / MOSI = **PC12** / CS = **PA15** (software chip select) |
| Conditioning | 100 Ω in series on all four lines; CS pulled up **10 kΩ to 3V3** (MCU side, defined level during reset); MISO pulled up **2.2 kΩ to 3V3** (connector side, prevents floating when the cable is absent) |
| Independence | SPI3 is **fully independent** of the gate driver's SPI1 (PB3/4/5) — no bus contention |
| Decoupling | 100 nF at U6 pin 1 (≤3.3 mm) |

**ABZ — incremental quadrature:**

| Item | Implementation |
|------|------|
| Pins | A = **PA6** (TIM3_CH1) / B = **PA7** (TIM3_CH2) / Z = **PA5** (EXTI) |
| Decoding | TIM3 encoder mode (×4), Z on EXTI **rising edge** |
| Conditioning (each) | **100 Ω series (at U6 — entry current limiting / damping)** + **470 pF to GND (at the MCU — receiver‑end filtering)** + **2.2 kΩ pull‑up to 3V3** |
| **Polarity** | **NOT buffered, NOT inverted** (unlike Hall / RC / UART RX) |
| Edge (push‑pull encoder) | ≈103 ns (100 Ω × 470 pF) → usable to ≈2.4 MHz |
| Edge (open‑drain encoder) | ≈2.3 µs (2.2 kΩ × 470 pF) → usable to ≈110 kHz (covers 1000 PPR @ 6000 rpm) |

> ⚠️ **Encoder voltage limit: 3.3 V encoders only.**
> PA5/PA6/PA7 are `TT_a` (3.6 V max) **with no clamp diode**, and ABZ is not buffered. U6 supplies 3.3 V only, consistent with this limit.
> **Open‑drain / NPN encoders (externally powered at 5 V / 12 V / 24 V) are also safe** — they only pull low; the high level is defined by the on‑board 2.2 kΩ pull‑up to 3.3 V, which performs the level translation inherently (speed limit as above).

### 6.2 Hall Interface

| Item | Implementation | Notes |
|------|------|------|
| Connector | **U15** (2.0 mm, 5P: 5V / GND / HA / HB / HC) | 5 V supply, Hall‑sensored |
| Front end | 330 Ω series + 4.7 kΩ pull‑up + 10 nF RC + **74LVC14A Schmitt buffer** | Clean edges; **signal is inverted** |
| Capture | **TIM4_CH1 / CH2 / CH4** (PB6 / PB7 / PB9, independent input capture) | — |

> ⚠️ **The timer's hardware Hall interface (XOR / `TIMx_CR2.TI1S`) cannot be used.**
> That mode requires all three Hall lines on **CH1/CH2/CH3** of the same timer, but TIM4_CH3 = PB8 is taken by **BOOT0**, so Hall C must sit on CH4.
> Use **three independent input captures on TIM4_CH1/CH2/CH4** (hardware timestamps — no loss of speed‑measurement accuracy), or EXTI + a free‑running counter. The hardware XOR and automatic commutation (TIM1 COM) exist for **six‑step trapezoidal** drive and are **not needed for FOC**.

---

## 7. Temperature Sensing (NEW in Rev. 2.0)

| Item | Implementation |
|------|------|
| Sensor | **NTC 10 kΩ / B3950** (0603, placed **≈2.6 mm** from the power MOSFETs) |
| Circuit | `+3V3 → 4.7 kΩ → node (100 nF to GND) → NTC → GND` |
| ADC channel | **ADC3_IN12 (PB0)** |
| Layout | NTC ground pad sits on the GND pour (**not on a switching‑node pour**); the divider top resistor and filter cap are placed at the MCU |
| Source impedance | 4.7 k ∥ 10 k ≈ **3.2 kΩ** → **the ADC must use a long sampling time** (≥247.5 cycles) |

> **Replaces the "no NTC / I²t software estimate only" approach of Rev. 1.x.** Firmware should still run the I²t model in parallel and take the more conservative of the two — an open / unsoldered NTC reads falsely "cold".

---

## 8. Communication Interfaces

| Interface | Pins | Connector | Notes |
|------|------|--------|------|
| **CAN** | FDCAN1_TX = PA12 / RX = PA11 | **CN5 / CN40** (2.0 mm, 4P, CANH / CANL) | 3.3 V CAN transceiver; **classic CAN ≤1 Mbps**; **120 Ω termination switchable via a DIP switch**; dual connectors for daisy‑chaining |
| **USB (download / debug)** | USART1_TX = PA9 / RX = PA10 | **USB1** Type‑C | USB‑UART bridge; dual‑transistor **one‑key download** (auto NRST + BOOT0) |
| **External UART (UPGRADED)** | USART3_TX = **PB10** / RX = **PB11** | **CN36** (2.5 mm, 4P: GND / TX / RX / **+5V**) | **5 V‑tolerant TTL UART**, see below |

### 8.1 5 V Tolerance on the External UART (UPGRADED in Rev. 2.0)

CN36's power pin outputs **+5 V** (behind a PPTC). Attached modules (GPS / Bluetooth / LiDAR / MAX485 / USB‑TTL, etc.) therefore run at 5 V. Accordingly:

```
CN36.3 (RX) ──[100 Ω]──┬── 74LVC14A ch5 (5.5V-tolerant, Schmitt) ──► PB11 (USART3_RX)
                       ├── 10 kΩ ↑ +3V3   (holds UART idle level when unplugged)
                       └── 100 pF ↓ GND   (HF noise filtering)

CN36.2 (TX) ──[100 Ω]────────────────────────────────────────────► PB10 (USART3_TX)
```

| Item | Notes |
|---|---|
| **RX path** | Buffered — **both 3.3 V and 5 V modules are safe**. PB11 itself is `TT_a` (3.6 V) and would be destroyed by 5 V without the buffer |
| **RX polarity** | The buffer is inverting → **firmware must set `USART3 CR2.RXINV = 1`** |
| **TX path** | MCU drives 3.3 V directly. Virtually all UART modules have TTL input thresholds (VIH = 2.0 V), so 3.3 V drives them reliably; **do not set TXINV** |
| **Bonus** | The inverting buffer restores **SBUS** (an inverted UART) to a normal UART → CN36 can also serve as a second RC input (RXINV = 0) |

---

## 9. Control I/O

| Function | MCU pin | Connector | Notes |
|------|----------|--------|------|
| **RC / PWM input** | **PA3** (TIM2_CH4 / USART2_RX) | **H3** (2.54 mm, 3P) | Schmitt‑buffered, **four selectable protocols**, see §9.1 |
| Throttle (analog) | **ADC2_IN9 (PC3)** | **U2** (pin 3 = THR_ADC) | Divider **10 kΩ / 20 kΩ** (ratio **0.667**, full scale 4.95 V) + 100 nF filter |
| Direction input | IN_DIR (PC6, **FT**) | **U2** (pin 2 = DIR) | 100 Ω series + 10 nF + 10 kΩ pull‑up |
| Mode input | IN_MODE (PC7, **FT**) | **U2** (pin 4 = MODE) | Same |
| Brake input | IN_BRAKE (PC8, **FT**) | **U2** (pin 5 = BRAKE) | Same |
| On‑board trimpot | ADC5_IN1 (PA8) | — | On‑board 10 kΩ trimmer (not brought out) |

> **U2 (8P) pinout:** 1 = +5V, 2 = DIR, 3 = THR_ADC, 4 = MODE, 5 = BRAKE, 6 / 7 / 8 = GND.

### 9.1 RC Input H3 (UPGRADED in Rev. 2.0)

**H3 (2.54 mm, 3P) pinout: `1 = GND / 2 = +5V / 3 = SIG`** — **conforms to the RC servo standard (power in the middle)**, so a standard 3‑wire receiver lead plugs straight in.

```
H3.3 (SIG) ──[100 Ω]──┬── 74LVC14A ch4 (5.5V-tolerant, Schmitt) ──► PA3
                      ├── 100 pF ↓ GND
                      └── 10 kΩ ↓ GND   (holds a defined low when no receiver is plugged in)
```

**PA3 is both `TIM2_CH4` and `USART2_RX`** — one pin, four protocols:

| Mode | Peripheral | Configuration | Notes |
|---|---|---|---|
| **PWM RC** | TIM2_CH4 input capture, **inverted capture polarity** | 1–2 ms / 50 Hz | Legacy single‑channel PWM |
| **SBUS** (Futaba / FrSky) | USART2_RX, **100000, 8E2, `RXINV = 0`** | SBUS is an inverted UART — **the buffer restores it** |
| **CRSF** (ExpressLRS / Crossfire) | USART2_RX, **420000, 8N1, `RXINV = 1`** | Modern mainstream; telemetry, low latency |
| **IBUS** (FlySky) | USART2_RX, **115200, 8N1, `RXINV = 1`** | — |

> ✅ **Both 3.3 V and 5 V receivers connect directly** (buffer inputs tolerate 5.5 V, with no attenuation).
> ✅ With no receiver plugged in, PA3 sits high = **UART idle level** → no break / framing errors in SBUS mode.

---

## 10. Schmitt Buffer and Polarity Convention (KEY in Rev. 2.0)

A single **74LVC14A** (U11, hex **inverting** Schmitt trigger, VCC = 3.3 V, **5.5 V‑tolerant inputs**) handles level isolation and edge shaping for all external digital inputs:

| Channel | In | Out | Use |
|---|---|---|---|
| ch1 | 1A | 1Y | Hall A |
| ch2 | 2A | 2Y | Hall B |
| ch3 | 3A | 3Y | Hall C |
| **ch4** | 4A | 4Y | **RC input → PA3** |
| **ch5** | 5A | 5Y | **External UART RX → PB11** |
| ch6 | 6A (grounded) | 6Y (unconnected) | Spare |

100 nF decoupling at VCC (≤2.3 mm from the VCC pin).

### ⚠️ Board‑wide Polarity Table (firmware must read this)

| Path | Via 74LVC14A | Polarity | Firmware action |
|---|---|---|---|
| Hall A/B/C | ✅ | **Inverted** | Hall state table written for inverted signals |
| RC input (PA3) | ✅ | **Inverted** | Invert TIM2_CH4 capture polarity; SBUS → RXINV = 0, CRSF/IBUS → RXINV = 1 |
| External UART RX (PB11) | ✅ | **Inverted** | **`USART3 RXINV = 1`** |
| **Encoder ABZ (PA5/6/7)** | ❌ **Direct** | **NOT inverted** | TIM3 normal; **Z on EXTI rising edge** |

> **Encoder ABZ is the only external digital input that bypasses the buffer — its polarity is opposite to the other three paths.**

---

## 11. Indicators and HMI

| Item | Connection | Notes |
|------|------|------|
| **Active buzzer** | OUT_BUZZER (**PA4**) via an N‑MOS (100 Ω gate resistor + pull‑down) | High = sound; silent at power‑up |
| **Status LED** | **PC9** (1 kΩ series, active low) | User‑controllable status indicator (white) |
| **Power LED** | Lit from +3.3 V | Power indicator |
| **User button** | **PC13** (external 10 kΩ pull‑up + 100 nF debounce) | General input / enter calibration mode |
| **Reset button** | NRST | — |

---

## 12. Programming, Debug and Expansion Headers

| Method | Interface | Notes |
|------|------|------|
| **SWD (recommended)** | **H1** header (2.54 mm, 5P): 3V3 / SWDIO (PA13) / SWCLK (PA14) / GND / NRST | ST‑LINK / J‑Link in‑circuit debug and flashing |
| **USB ISP (one‑key download)** | **USB1** Type‑C | Dual‑transistor circuit drives BOOT0 + NRST automatically; button‑free USART1 flashing |
| **Power output header** | **H2** (2.54 mm, 3P): GND / 3V3 / 5V | External power take‑off |

> BOOT0 (PB8) has a 10 kΩ pull‑down. **One‑key download caveat:** if the serial tool asserts DTR + RTS low simultaneously at the reset instant, BOOT0 may be sampled high and the MCU enters DFU — this is inherent to the circuit. Do not run a tool holding the serial port while flashing / resetting via ST‑LINK.

---

## 13. Complete Pin Assignment (STM32G473RCT6 / LQFP64)

| Pin | I/O structure | Function | Use |
|------|---|------|------|
| PC0 | FT | TIM1_CH1 | 3‑phase PWM — phase A |
| PC1 | FT | TIM1_CH2 | 3‑phase PWM — phase B |
| PC2 | FT | TIM1_CH3 | 3‑phase PWM — phase C |
| PB13 | FT | TIM1_CH1N | Complementary PWM — phase A |
| PB14 | FT | TIM1_CH2N | Complementary PWM — phase B |
| PB15 | FT | TIM1_CH3N | Complementary PWM — phase C |
| PA0 | TT_a | ADC1_IN1 | Phase current SOA |
| PA1 | TT_a | ADC1_IN2 | Phase current SOB |
| PA2 | FT_a | ADC1_IN3 | Phase current SOC |
| **PB12** | TT_a | **ADC4_IN3** | DC‑bus voltage sense (ratio 21.0) |
| **PC3** | TT_a | **ADC2_IN9** | **Throttle (analog)**, divider 0.667 〔Rev. 2.0 — moved from PA6〕 |
| **PB0** | TT_a | **ADC3_IN12** | **NTC — MOSFET temperature** 〔Rev. 2.0 — new〕 |
| PA8 | FT_a | ADC5_IN1 | On‑board trimpot (not brought out) |
| **PA3** | TT_a | **TIM2_CH4 / USART2_RX** | **RC input (H3, via U11 ch4, inverted)** |
| **PA5** | TT_a | **GPIO / EXTI** | **Encoder Z** 〔Rev. 2.0 — new, direct, not inverted〕 |
| **PA6** | TT_a | **TIM3_CH1** | **Encoder A** 〔Rev. 2.0 — new, direct, not inverted〕 |
| **PA7** | TT_a | **TIM3_CH2** | **Encoder B** 〔Rev. 2.0 — new, direct, not inverted〕 |
| **PC10** | FT | **SPI3_SCK** | **Encoder SPI** 〔Rev. 2.0 — new〕 |
| **PC11** | FT_f | **SPI3_MISO** | **Encoder SPI** 〔Rev. 2.0 — new〕 |
| **PC12** | FT | **SPI3_MOSI** | **Encoder SPI** 〔Rev. 2.0 — new〕 |
| **PA15** | FT_f | **SPI3_CS (software)** | **Encoder SPI** 〔Rev. 2.0 — new〕 |
| PB3 | FT | SPI1_SCK | Gate‑driver config clock |
| PB4 | FT | SPI1_MISO | Gate‑driver data |
| PB5 | FT | SPI1_MOSI | Gate‑driver data |
| PD2 | FT | SPI1_CS (software) | Gate‑driver chip select |
| PC4 | FT_fa | ENABLE | Gate‑driver enable |
| PC5 | TT_a | CAL | Gate‑driver CSA calibration |
| PB1 | TT_a | nFAULT | Gate‑driver fault (active low) |
| PB6 | FT_c | TIM4_CH1 | Hall A input capture (via U11 ch1, inverted) |
| PB7 | FT_f | TIM4_CH2 | Hall B input capture (via U11 ch2, inverted) |
| PB9 | FT_f | TIM4_CH4 | Hall C input capture (via U11 ch3, inverted) |
| PA12 | FT | FDCAN1_TX | CAN |
| PA11 | FT | FDCAN1_RX | CAN |
| PA9 | FT | USART1_TX | USB download TX |
| PA10 | FT | USART1_RX | USB download RX |
| **PB10** | TT_a | **USART3_TX** | **External UART (CN36)** 〔Rev. 2.0 — moved from PC10〕 |
| **PB11** | TT_a | **USART3_RX** | **External UART (CN36, via U11 ch5, inverted → RXINV = 1)** 〔Rev. 2.0 — moved from PC11〕 |
| **PC13** | FT | User button | External pull‑up 〔Rev. 2.0 — moved from PC12〕 |
| **PC9** | FT_f | OUT_LED_STATUS | Status LED 〔Rev. 2.0 — new location〕 |
| PA4 | TT_a | OUT_BUZZER | Buzzer drive |
| PA13 | FT | SWDIO | Debug |
| PA14 | FT | SWCLK | Debug |
| PB8 | — | BOOT0 | Boot configuration (10 kΩ pull‑down); **occupies TIM4_CH3** |
| PC6 | FT_f | IN_DIR | Direction input (5 V tolerant) |
| PC7 | FT_f | IN_MODE | Mode input (5 V tolerant) |
| PC8 | FT_f | IN_BRAKE | Brake input (5 V tolerant) |
| PF0 / PF1 | — | OSC_IN / OSC_OUT | 8 MHz crystal |
| PB2 | TT_a | — | Unused (firmware should configure as analog) |

**Peripheral usage:** TIM1 (3‑phase PWM) · TIM2 (RC PWM capture) · TIM3 (encoder ABZ) · TIM4 (Hall capture) · ADC1/2/3/4/5 · SPI1 (gate driver) · SPI3 (encoder) · USART1 (USB) · USART2 (RC serial protocols, shares PA3 with TIM2) · USART3 (external UART) · FDCAN1

---

## 14. Connector Overview

| Ref | Pitch / type | Function |
|------|-------------|------|
| U5 | 5.08 mm screw terminal 2P | **Main power input** BAT+ / GND |
| P4 | 5.08 mm screw terminal 3P | **Motor phases** U / V / W |
| U15 | 2.0 mm wire‑to‑board 5P | **Hall** 5V / GND / HA / HB / HC |
| **U6** | **2.0 mm dual‑row 10P** | **Encoder (NEW)** 1 = +3V3 / 2 = GND / 3 = SCK / 4 = MISO / 5 = MOSI / 6 = CS / 7 = A / 8 = GND / 9 = B / 10 = Z |
| CN5 / CN40 | 2.0 mm wire‑to‑board 4P | **CAN ×2** (CANH / CANL), DIP switch for 120 Ω termination |
| U2 | 2.0 mm dual‑row 8P | **Control / throttle** (1 = +5V / 2 = DIR / 3 = THR_ADC / 4 = MODE / 5 = BRAKE / 6–8 = GND) |
| **H3** | 2.54 mm header 3P | **RC input** (**1 = GND / 2 = +5V / 3 = SIG**, RC servo standard) 〔Rev. 2.0 — pin order corrected〕 |
| CN36 | 2.5 mm wire‑to‑board 4P | **External UART** (1 = GND / 2 = TX / 3 = RX / 4 = +5V), **5 V tolerant** |
| H1 | 2.54 mm header 5P | **SWD debug** (3V3 / SWDIO / SWCLK / GND / NRST) |
| H2 | 2.54 mm header 3P | **Power output** (GND / 3V3 / 5V) |
| USB1 | USB Type‑C | **USB download / debug** (USART1 one‑key ISP); can supply the 5 V rail via Schottky |

### 14.1 Mating Connectors / Cabling

| Use | Board connector | Pitch | Mating part / cable |
|------|------------|------|----------------|
| Main power (U5) / motor phases (P4) | 5.08 mm pluggable / screw terminal | 5.08 mm | 5.08 mm terminal **plug**, screw clamp (phase wires ≥14 AWG recommended) |
| Hall (U15) | PH2.0 series (5P) | 2.0 mm | PH2.0 housing + crimp contacts (JST‑PH compatible) |
| **Encoder (U6)** | **PHB2.0 series (dual‑row 10P)** | **2.0 mm** | **PHB2.0 housing + crimp contacts (JST‑PHB compatible)** |
| Control / throttle (U2) | PHB2.0 series (dual‑row 8P) | 2.0 mm | PHB2.0 housing + crimp contacts |
| CAN (CN5 / CN40) | PHB2.0 series (4P) | 2.0 mm | PHB2.0 housing + crimp contacts |
| External UART (CN36) | XH series (4P) | 2.5 mm | XH 2.5 mm 4P housing + contacts (JST‑XH compatible) |
| SWD (H1) / power out (H2) | 2.54 mm header | 2.54 mm | 2.54 mm Dupont leads / IDC ribbon |
| **RC (H3)** | 2.54 mm header 3P | 2.54 mm | **Accepts a standard 3‑wire RC receiver lead** (GND / +5V / SIG) |
| USB1 | USB Type‑C | — | USB‑C data cable |

---

## 15. Electrical Characteristics (typical, Ta = 25 ℃)

| Parameter | Min | Typ | Max | Unit | Notes |
|------|------|------|------|------|------|
| Main input VIN | 8 | 24–48 | 54.6 | V | 6S–13S Li‑ion; lower limit set by buck UVLO |
| +5 V rail | — | 5.1 | — | V | On‑board 100 V synchronous buck |
| +3.3 V rail | — | 3.3 | — | V | ≤600 mA |
| Continuous phase current (RMS) | — | 8–15 | ≈30 | A | Upper limit set by 2 mΩ shunt derating and thermal design |
| Peak phase current (RMS) | — | — | 35–40 | A | Acceleration / start‑up, seconds‑scale |
| PWM carrier | 16 | 20 | 40 | kHz | Firmware |
| Phase current sense range | — | — | ±82.5 | A | 2 mΩ + CSA gain 10 V/V |
| DC‑bus sense range | — | — | 69.3 | V | Divider ratio 21.0 |
| **Throttle analog input range** | 0 | — | **4.95** | V | Divider 0.667; typical Hall throttle 0.8–4.2 V |
| **Encoder supply (U6)** | — | **3.3** | — | V | **3.3 V encoders only** |
| **RC receiver signal level (H3)** | — | 3.3 / 5 | 5.5 | V | Schmitt‑buffered; both accepted |
| **External UART signal level (CN36)** | — | 3.3 / 5 | 5.5 | V | RX buffered; TX is a 3.3 V output |
| Operating temperature | -20 | — | +85 | ℃ | Limited by the MCU; board figures subject to measurement |

> ⚠️ **Important:**
> 1. **STM32G4 I/Os have no positive‑injection path (no clamp diode to VDD) — a series resistor cannot prevent over‑voltage damage.** See the tolerance table in §3.1.
> 2. **The encoder interface (U6) supports 3.3 V only.** ABZ (PA5/6/7) is `TT_a` and unbuffered; connecting a 5 V push‑pull encoder will permanently damage the MCU. Open‑drain / NPN encoders are safe (see §6.1).
> 3. **No reverse‑polarity protection** — connect the battery the right way round, following the keyed terminal and silkscreen.
> 4. **The fuse cartridge is not included**: the input uses a fuse holder; source a 15 A / ≥58 V / high‑breaking cartridge of the matching size (not in the SMT BOM).
> 5. **Continuous phase current limit** is ≈30 A RMS (set by 2 mΩ shunt derating).

---

## 16. Mechanical

| Item | Specification |
|------|------|
| Board size | **100 × 55 mm** |
| Mounting holes | **4 × Ø3.2 mm, fully through**, pitch **94 × 49 mm** |
| Overall height (with components) | **26.59 mm** |
| Layers | 4 (L1 components + power copper + signal / L2 solid GND plane / L3 VBUS + phase power distribution / L4 power copper) |
| PCB thickness | 1.6 mm (typical) |
| Thermal | Dense vias under the exposed pads of MOSFETs / gate driver / buck to the inner and bottom layers |

<div class="fig">
  <img src="assets/foc_single_dimensions_plan.jpg" alt="Plan dimensions" style="max-width:100%;height:auto;border:1px solid #dfe5ea;border-radius:3px">
  <div class="cap" style="font-size:8.5pt;color:#667;margin-top:3px">Fig. 1 — Plan dimensions and mounting holes (mm)</div>
</div>

<div class="fig" style="margin-top:10px">
  <img src="assets/foc_single_dimensions_height.png" alt="Overall height" style="max-width:100%;height:auto;border:1px solid #dfe5ea;border-radius:3px">
  <div class="cap" style="font-size:8.5pt;color:#667;margin-top:3px">Fig. 2 — Side view, overall height (mm)</div>
</div>

---

## 17. Version Information

| Item | Content |
|------|------|
| Brand | Daliang Auto |
| Product | FOC_Single Single‑Channel FOC Motor Driver Board |
| Model | PF1‑400‑A |
| Document revision | Rev. 2.0 |
| MCU part | STM32G473RCT6 |

**Revision history:**

| Rev. | Date | Description |
|------|------|------|
| **Rev. 2.0** | **2026‑07‑14** | **① Added encoder interface U6 (SPI3 absolute angle on PC10/PC11/PC12/PA15 + ABZ incremental on PA6/PA7/PA5, 3.3 V). ② Added NTC MOSFET temperature sensing (PB0 / ADC3_IN12), replacing the I²t‑only estimate. ③ H3 pin order corrected to the RC servo standard GND/+5V/SIG. ④ RC input PA3 now Schmitt‑buffered — supports PWM/SBUS/CRSF/IBUS, with 3.3 V and 5 V receivers both accepted. ⑤ External UART USART3 moved to PB10/PB11; RX Schmitt‑buffered → **5 V tolerant** (firmware must set RXINV = 1). ⑥ Throttle moved from PA6 to PC3 (ADC2_IN9), divider ratio confirmed at 0.667. ⑦ User button PC12→PC13, status LED→PC9. ⑧ DC‑bus sense filter reduced to ≈0.5 ms response. ⑨ Added §3.1 I/O tolerance table and §10 polarity convention.** |
| Rev. 1.1 | 2026‑07‑08 | Mounting holes changed to Ø3.2 fully through; added H3 (PWM / RC receiver input); U2 pin order rearranged; USB can supply the 5 V rail (via Schottky); PC12 added as user button. |
| Rev. 1.0 | 2026‑06‑13 | First release. |

---

*This specification is derived from the FOC_Single hardware (schematic `Schematic1_2026‑07‑14` / Gerber `FOC_Single_M_2`). In case of conflict with the latest hardware / assembly files, the latter prevail.*
