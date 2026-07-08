# Single‑Channel FOC Motor Driver — Specification

[中文](FOC_Single_Spec_CN.md) | English · PDF: [English](FOC_Single_Spec_EN.pdf) · [中文](FOC_Single_Spec_CN.pdf)

> **Where to buy** — China (Taobao): <https://item.taobao.com/item.htm?ft=t&id=1063856776213> · International: <https://shop.daliangauto.com/>

| Item | Content |
|------|------|
| Subtitle | Single‑channel three‑phase FOC BLDC/PMSM driver · Hardware Specification |
| Brand | Daliang Auto |
| Product | FOC_Single Single‑Channel FOC Motor Driver Board |
| Model | PF1‑400‑A |
| MCU | STM32G473RCT6 (ARM Cortex‑M4F, LQFP64) |
| Rev. | Rev. 1.1 |
| Applications | E‑bike / e‑scooter / LEV, general Hall‑sensored BLDC / PMSM FOC drive |

> This document describes **hardware only** (electrical, power path, interfaces, pinout, connectors, mechanical and protection). Some power / gate‑drive / power‑stage / protection / interface parts are given by function; exact part numbers are not disclosed in this public document. Electrical figures are typical / recommended values — refer to the formal test report before mass production.

---

## 1. Product Overview

FOC_Single is a single‑channel, three‑phase FOC (Field‑Oriented Control) BLDC motor driver built around the **STM32G473RCT6**, targeting light‑vehicle traction (e‑bike / e‑scooter / LEV) and general BLDC / PMSM drive. The power path, current sensing, protection and DC‑bus sensing are all designed to a **100 V power class**; the board is factory‑calibrated for a **48 V platform**, covering 6S–13S Li‑ion.

**Key features:**

- **MCU:** STM32G473RCT6, Cortex‑M4F @ 170 MHz, 256 KB Flash / 128 KB SRAM, hardware FPU + CORDIC, TIM1 advanced timer, 5×ADC, FDCAN.
- **Three‑phase FOC power stage:** integrated three‑phase gate driver (built‑in charge pump, 3× current‑sense amplifiers, SPI configuration, VDS hardware over‑current protection) + 6× **100 V power MOSFET** three‑phase half‑bridge.
- **Precision current sensing:** low‑side 3× **2 mΩ** shunts, **Kelvin (4‑wire) sensing** + integrated CSA (gain 10 V/V), full scale ±82.5 A.
- **Wide‑range input:** DC **8–54.6 V** (6S–13S Li‑ion), on‑board **input fuse + TVS surge suppression**, DC‑bus voltage monitored via ADC.
- **On‑board power:** **100 V synchronous buck** to 5 V + linear regulator to 3.3 V, with 5 V power take‑off; the 5 V rail can also be fed from USB via a **Schottky diode**.
- **Communication:** 1×CAN (classic CAN ≤1 Mbps, dual 4P connectors for daisy‑chaining, switchable 120 Ω termination), USB Type‑C (USB‑UART + one‑key download, **supports USB 5 V supply**), external TTL UART.
- **Position feedback:** Hall (sensored) interface, 5 V supply + RC filter + Schmitt buffer, into TIM4 input capture.
- **Control I/O:** throttle (analog) + **PWM / RC‑receiver input (H3, 3P)**, direction / mode / brake inputs, user button, 2× status LEDs, active buzzer.
- **Protection:** input fuse, TVS surge suppression, gate‑driver VDS over‑current, gate‑driver / MOSFET thermal design, DC‑bus over/under‑voltage software monitoring.
- **Dimensions:** 100 × 55 mm, 4‑layer PCB, 4 × Ø3.2 mm mounting holes (94 × 49 mm hole pitch).

---

## 2. System Block Diagram

```
        VIN 8–54.6V (6S–13S)
            │
   Input protection (fuse + TVS surge) ──► VBUS (DC bus) ──┬──► inverter decoupling
            │                                              │
   Bus voltage sense (divider → ADC4_IN3)                  │
            │                                    3‑phase half‑bridge 6× 100V MOSFET
   100V synchronous buck (5V) ──► LDO (3.3V)                │  ▲ gate drive
            │                                               │  │
   ┌────────────────  STM32G473RCT6  ──────────────────────┘  │
   │ TIM1 ─ 3‑phase complementary PWM (center‑aligned) ──► 3‑phase gate driver
   │ SPI1 ─ gate‑driver config / fault (ENABLE / CAL / nFAULT)  (charge pump+CSA+VDS OCP)
   │ ADC1 ─ 3‑phase current (low‑side 2mΩ + CSA×10, Kelvin sense)
   │ ADC2 ─ throttle analog   ADC4 ─ bus voltage   ADC5 ─ aux
   │ TIM4 ─ Hall input capture (HA/HB/HC)
   │ TIM2 ─ PWM / RC input capture (PA3 → H3)
   │ FDCAN1 ─ CAN transceiver (classic CAN, switchable 120Ω term, dual 4P chain)
   │ USART1 ─ USB‑UART ─ USB‑C (one‑key download, USB 5V supply via Schottky)   USART3 ─ external UART
   │ GPIO ─ direction / mode / brake inputs   PC12 user button   2×LED / buzzer   SWD
   └─────────────────────────────────────────────────────────────────┘
            │
      Motor phases U / V / W  ·  Hall 5P  ·  PWM/RC input H3
```

---

## 3. MCU Specification

| Parameter | Specification |
|------|------|
| Part | STMicroelectronics **STM32G473RCT6** |
| Core | ARM Cortex‑M4 with FPU (single precision), DSP instructions, CORDIC accelerator |
| Clock | up to 170 MHz (on‑board 8 MHz crystal, PLL) |
| Flash / SRAM | 256 KB / 128 KB |
| Key peripherals | TIM1 advanced timer (complementary PWM + dead‑time + brake input), 5×12‑bit ADC, FDCAN, multiple UART / SPI |
| Package | LQFP64 (10×10 mm, 0.5 mm pitch) |
| Supply | 3.3 V; VDDA via 10 Ω + 1 µF + 100 nF π filter, VREF+ = VDDA |
| Clock source | 8 MHz crystal (18 pF load capacitors) |
| Operating temp | -40 ℃ ~ +85 ℃ (per MCU rating; board per measured results) |

---

## 4. Power System

### 4.1 Input and Protection

| Stage | Implementation | Notes |
|------|------|------|
| Main input terminal | **U5** (5.08 mm screw terminal, 2P) | BAT+ / GND, main power input |
| Over‑current | Input fuse (SMD fuse holder + cartridge) | Final short‑circuit / over‑current protection, in series with input |
| Surge / clamp | TVS transient suppressor (60 V‑class standoff, clamp < 100 V) | Suppresses input transients; clamp envelope aligned to 100 V power devices |
| Reverse protection | **None** | Terminal keying + silkscreen polarity; **connect battery correctly, do NOT reverse** |
| Bus voltage sense | Resistor divider + RC filter → **ADC4_IN3 (PB12)** | Divider ratio 21.0, full scale 69.3 V; software over/under‑voltage monitoring |

> **Recommended input: DC 8–54.6 V (6S–13S Li‑ion), factory‑calibrated for a 48 V platform.** Lower limit set by buck UVLO.

**Power output reference (rated operation, continuous bus current):**

| Condition (bus voltage / power) | Continuous bus current |
|------|------|
| 24 V / 200 W | ≈ 8.3 A |
| 36 V / 350 W | ≈ 9.7 A |
| 48 V / 400 W | ≈ 8.3 A |

> The power stage uses **100 V power MOSFETs** (100 V / 100 A class, three‑phase half‑bridge); device capability far exceeds the currents above. Continuous capability is set mainly by shunt derating and thermal design — see §5, §13.

### 4.2 Power Rails

| Rail | Specification | Take‑off |
|--------|------|----------|
| **+5 V** | **100 V synchronous buck DC‑DC**, ≈ 5.1 V; can also be fed from USB 5 V (VBUS) via a **Schottky diode** | H2 header, control / Hall / H3 connector take‑off |
| **+3.3 V** | Linear regulator, ≤600 mA (MCU / logic / comms) | — |
| **Bus decoupling** | Inlet 470 µF/100 V + 1 µF + 100 nF; inverter 220 µF/100 V + film + 100 nF per phase (all ≥100 V) | — |

> When USB is connected, the 5 V rail can be powered from USB (VBUS, via Schottky), so the **MCU / logic runs without the main battery** (convenient for flashing / debug / configuration); driving the motor still requires the main‑battery bus.

---

## 5. FOC Power Stage

### 5.1 Three‑Phase Half‑Bridge and Power Path

- **Three‑phase half‑bridge:** 6× **100 V power MOSFETs** (100 V / 100 A class). VBUS feeds the high‑side drains via continuous top‑layer copper; phase nodes drop to an inner layer through multiple vias and route wide copper to the motor terminals.
- **Gate drive:** integrated **three‑phase gate driver** with built‑in charge pump, 3× current‑sense amplifiers (CSA), SPI configuration and **VDS over‑current protection** (SPI‑configurable threshold, asserts nFAULT). 10 Ω series gate resistor per FET + 10 kΩ gate‑source resistor.
- **PWM:** TIM1 center‑aligned complementary outputs (CH1/2/3 + CH1N/2N/3N), dead‑time from the TIM1 dead‑time generator; typical carrier 16–40 kHz (firmware‑set, 20 kHz default). Gate‑driver nFAULT can drive TIM1_BKIN for hardware PWM shutdown.

### 5.2 Current Sensing

| Item | Implementation |
|------|------|
| Shunts | Low‑side 3× **2 mΩ**, **Kelvin (4‑wire) sensing** (high current on the outer pad ends; the sense pair taps the inner side, routed together, away from switch nodes) |
| Amplification | Integrated CSA, gain **10 V/V**, zero‑current bias 1.65 V (≈ 2048 counts) |
| Anti‑alias | SOx outputs via 33 Ω + 1 nF RC (at the ADC pins) into the MCU |
| ADC channels | ADC1_IN1 / IN2 / IN3 (PA0 / PA1 / PA2, SOA / SOB / SOC) injected group, triggered by TIM1_CH4 |
| Current scale | ≈ **0.0403 A / count**, full scale **±82.5 A** |
| Continuous limit | ≈ 30 A RMS continuous (2 mΩ shunt derating); higher continuous current needs a re‑selected shunt and wider phase copper |

---

## 6. Position Feedback and Sensing

| Item | Implementation | Notes |
|------|------|------|
| Hall interface | **U15** (2.0 mm, 5P: 5V / GND / HA / HB / HC) | 5 V supply, Hall‑sensored |
| Front‑end | 330 Ω series + 4.7 kΩ pull‑up + 10 nF RC filter + Schmitt‑trigger buffer | Clean edges, debounced |
| Capture channels | **TIM4_CH1 / CH2 / CH4** (PB6 / PB7 / PB9, input capture) | 3 independent input captures (standard FOC usage) |

> Hall uses 3 independent input captures, not the timer XOR hardware‑commutation mode (which requires CH1/2/3 and targets trapezoidal BLDC).

---

## 7. Communication Interfaces

| Interface | Pins | Connector | Notes |
|------|------|--------|------|
| **CAN** | FDCAN1_TX=PA12 / RX=PA11 | **CN5 / CN40** (2.0 mm, 4P, CANH / CANL) | 3.3 V CAN transceiver; **classic CAN ≤1 Mbps**; **120 Ω termination switchable via DIP switch**; dual connectors for daisy‑chaining |
| **USB (download / debug)** | USART1_TX=PA9 / RX=PA10 | **USB1** Type‑C | USB‑UART bridge; dual‑transistor **one‑key download** (auto NRST + BOOT0 control) |
| **External UART** | USART3_TX=PC10 / RX=PC11 | **CN36** (2.5 mm, 4P, with 5 V supply) | TTL serial breakout |

> **CAN rate:** transceiver is classic CAN (≤1 Mbps); CAN‑FD high speed is not supported without replacing the transceiver.

---

## 8. Control I/O

| Function | MCU pin | Connector | Notes |
|------|----------|--------|------|
| PWM / RC‑receiver input | TIM2_CH4 (PA3) | **H3** (2.54 mm, 3P: GND / PWM / 5V) | Input‑capture pulse‑width / duty; accepts a throttle‑PWM or RC‑receiver signal; 5 V can power the receiver |
| Throttle (analog) | ADC2_IN3 (PA6) | **U2** (pin 3 = THR_ADC) | Divider + filter; typical Hall throttle 0.8–4.2 V, software‑calibrated dead‑band / full scale |
| Direction input | IN_DIR (PC6) | **U2** (pin 2 = DIR) | 100 Ω series + 10 nF + 10 kΩ pull‑up |
| Mode input | IN_MODE (PC7) | **U2** (pin 4 = MODE) | as above |
| Brake input | IN_BRAKE (PC8) | **U2** (pin 5 = BRAKE) | as above |
| Aux analog sense | ADC5_IN1 (PA8) | — | Reserved auxiliary acquisition |

> **U2 (8P) pin order:** 1 = +5V, 2 = DIR, 3 = THR_ADC, 4 = MODE, 5 = BRAKE, 6 / 7 / 8 = GND. The 5 V pin powers the throttle Hall / peripherals.
> **H3 (3P, 2.54 mm)** is the PWM / RC‑receiver input (the former PA3 throttle‑PWM on U2 has moved here); pin order GND / PWM / 5V.

---

## 9. Indicators and HMI

| Device | Connection | Notes |
|------|------|------|
| **Active buzzer** | OUT_BUZZER (PA4) via transistor drive | Status prompts |
| **Status LEDs ×2** | GPIO, current‑limit resistor | Run / fault indication |
| **Power LED** | Lit on +3.3 V | Power indicator |
| **User button** | **PC12** (external pull‑up) | General input / calibration entry |
| **Reset button** | NRST | — |

---

## 10. Programming, Debug and Headers

| Method | Interface | Notes |
|------|------|------|
| **SWD (recommended)** | **H1** header (2.54 mm, 5P): 3V3 / SWDIO(PA13) / SWCLK(PA14) / GND / NRST | ST‑LINK / J‑Link in‑circuit debug and flashing |
| **USB ISP (one‑key)** | **USB1** Type‑C | Dual‑transistor circuit auto‑controls BOOT0 + NRST, button‑free USART1 flashing |
| **Power output header** | **H2** (2.54 mm, 3P): GND / 3V3 / 5V | External power take‑off |

> BOOT0 (PB8) has a factory 10 kΩ pull‑down. **One‑key download note:** if a serial tool pulls DTR + RTS low at the reset instant, BOOT0 may be sampled high and enter DFU — this is inherent to the circuit. Do not keep a port‑holding serial tool open during ST‑LINK flashing / reset.

---

## 11. Full Pin Assignment (STM32G473RCT6 / LQFP64)

| Pin | Function | Purpose |
|------|------|------|
| PC0 | TIM1_CH1 | 3‑phase PWM — phase A |
| PC1 | TIM1_CH2 | 3‑phase PWM — phase B |
| PC2 | TIM1_CH3 | 3‑phase PWM — phase C |
| PB13 | TIM1_CH1N | Complementary PWM — phase A |
| PB14 | TIM1_CH2N | Complementary PWM — phase B |
| PB15 | TIM1_CH3N | Complementary PWM — phase C |
| PA0 | ADC1_IN1 | Phase current sense SOA |
| PA1 | ADC1_IN2 | Phase current sense SOB |
| PA2 | ADC1_IN3 | Phase current sense SOC |
| PB12 | ADC4_IN3 | DC‑bus voltage sense |
| PA6 | ADC2_IN3 | Throttle analog input |
| PA3 | TIM2_CH4 | PWM / RC‑receiver input capture (H3) |
| PA8 | ADC5_IN1 | Auxiliary analog sense |
| PB3 | SPI1_SCK | Gate‑driver config clock |
| PB4 | SPI1_MISO | Gate‑driver data |
| PB5 | SPI1_MOSI | Gate‑driver data |
| PD2 | SPI1_CS (software) | Gate‑driver chip select |
| PC4 | ENABLE | Gate‑driver enable |
| PC5 | CAL | Gate‑driver CSA calibration |
| PB1 | nFAULT | Gate‑driver fault (active low) |
| PB6 | TIM4_CH1 | Hall A input capture |
| PB7 | TIM4_CH2 | Hall B input capture |
| PB9 | TIM4_CH4 | Hall C input capture |
| PA12 | FDCAN1_TX | CAN |
| PA11 | FDCAN1_RX | CAN |
| PA9 | USART1_TX | USB download TX |
| PA10 | USART1_RX | USB download RX |
| PC10 | USART3_TX | External UART (CN36) |
| PC11 | USART3_RX | External UART (CN36) |
| PC12 | User button | Function / calibration button (external pull‑up) |
| PA13 | SWDIO | Debug |
| PA14 | SWCLK | Debug |
| PB8 | BOOT0 | Boot config (10 kΩ pull‑down) |
| PC6 | IN_DIR | Direction input |
| PC7 | IN_MODE | Mode input |
| PC8 | IN_BRAKE | Brake input |
| PA4 | OUT_BUZZER | Buzzer drive |
| PF0 / PF1 | OSC_IN / OSC_OUT | 8 MHz crystal |

---

## 12. Connector Summary

| Ref | Pitch / type | Function |
|------|-------------|------|
| U5 | 5.08 mm screw terminal 2P | **Main power input** BAT+ / GND |
| P4 | 5.08 mm screw terminal 3P | **Motor phases** U / V / W |
| U15 | 2.0 mm wire‑to‑board 5P | **Hall** 5V / GND / HA / HB / HC |
| CN5 / CN40 | 2.0 mm wire‑to‑board 4P | **CAN ×2** (CANH / CANL), DIP switch 120 Ω termination |
| U2 | 2.0 mm wire‑to‑board 8P | **Control / throttle** (1=+5V / 2=DIR / 3=THR_ADC / 4=MODE / 5=BRAKE / 6–8=GND) |
| H3 | 2.54 mm header 3P | **PWM / RC‑receiver input** (GND / PWM / 5V) |
| CN36 | 2.5 mm wire‑to‑board 4P | **External UART** (GND / RX / TX / 5V) |
| H1 | 2.54 mm header 5P | **SWD debug** (3V3 / SWDIO / SWCLK / GND / NRST) |
| H2 | 2.54 mm header 3P | **Power output** (GND / 3V3 / 5V) |
| USB1 | USB Type‑C | **USB download / debug** (USART1 one‑key ISP); **can supply the board with USB 5 V** (via Schottky) |

### 12.1 Mating Connectors / Wiring

All board connectors are common commercial series; select mating housings or ready‑made cables per the table below:

| Use | Board connector | Pitch | Mating part / cable |
|------|------------|------|----------------|
| Main power input (U5) / motor phases (P4) | 5.08 mm pluggable / screw terminal | 5.08 mm | 5.08 mm terminal **plug**, screw clamp (phase wires ≥14 AWG recommended) |
| Hall (U15) | PH2.0 series (2.0 mm w2b, 5P) | 2.0 mm | PH2.0 housing + crimp terminals (JST‑PH compatible) or ready cable |
| Control / throttle (U2) | PHB2.0 series (2.0 mm dual‑row latched, 8P) | 2.0 mm | PHB2.0 housing + crimp terminals (JST‑PHB compatible) |
| CAN (CN5 / CN40) | PHB2.0 series (2.0 mm, 4P) | 2.0 mm | PHB2.0 housing + crimp terminals |
| External UART (CN36) | XH series (2.5 mm, 4P) | 2.5 mm | XH 2.5 mm 4P housing + terminals (JST‑XH compatible) |
| SWD (H1) / power output (H2) / PWM·RC input (H3) | 2.54 mm header | 2.54 mm | 2.54 mm Dupont sockets / IDC ribbon; H3 also accepts a standard 3‑wire RC‑receiver lead |
| USB1 | USB Type‑C | — | USB‑C data cable |

---

## 13. Electrical Characteristics (typical, Ta = 25 ℃)

| Parameter | Min | Typ | Max | Unit | Notes |
|------|------|------|------|------|------|
| Main input VIN | 8 | 24–48 | 54.6 | V | 6S–13S Li‑ion; lower limit set by buck UVLO |
| +5 V rail output | — | 5.1 | — | V | on‑board 100 V synchronous buck |
| +3.3 V rail output | — | 3.3 | — | V | ≤600 mA |
| Continuous phase current (RMS) | — | 8–15 | ≈30 | A | upper limit set by 2 mΩ shunt derating and thermal |
| Peak phase current (RMS) | — | — | 35–40 | A | acceleration / start‑up, seconds‑scale |
| PWM carrier frequency | 16 | 20 | 40 | kHz | firmware‑set |
| Phase current sense range | — | — | ±82.5 | A | 2 mΩ + CSA gain 10 V/V |
| Bus voltage sense range | — | — | 69.3 | V | divider ratio 21.0 |
| Digital IO level | — | 3.3 | — | V | **NOT 5 V tolerant** |
| Operating temp | -20 | — | +85 | ℃ | limited by MCU; board per measured results |

> ⚠️ **Important:**
> 1. STM32G473 GPIO / ADC are 3.3 V and **NOT 5 V tolerant**; route external 5 V signals through the on‑board divider or a level shifter.
> 2. **No reverse‑polarity protection** — connect the battery correctly, following terminal keying + silkscreen.
> 3. **Fuse cartridge supplied separately:** the input is a fuse holder; fit a 15 A / ≥58 V / high‑breaking cartridge of the matching size (not in the SMD BOM).
> 4. **Continuous phase current** is limited to ≈30 A RMS by 2 mΩ shunt derating; higher continuous current needs a re‑selected shunt and wider phase copper / more vias.

---

## 14. Mechanical

| Item | Specification |
|------|------|
| Board size | **100 × 55 mm** |
| Mounting holes | **4 × Ø3.2 mm through**, hole pitch **94 × 49 mm** |
| Overall height (with components) | **26.59 mm** |
| Layers | 4‑layer (L1 components + power copper + signal / L2 solid GND plane / L3 VBUS + phase power distribution / L4 power copper) |
| PCB thickness | 1.6 mm (typical) |
| Thermal | Dense via arrays under MOSFET / gate‑driver / buck exposed pads to inner / bottom layers |

<div class="fig">
  <img src="assets/foc_single_dimensions_plan.jpg" alt="Plan dimensions" style="max-width:100%;height:auto;border:1px solid #dfe5ea;border-radius:3px">
  <div class="cap" style="font-size:8.5pt;color:#667;margin-top:3px">Fig. 1 Plan dimensions and mounting holes (mm)</div>
</div>

<div class="fig" style="margin-top:10px">
  <img src="assets/foc_single_dimensions_height.png" alt="Overall height" style="max-width:100%;height:auto;border:1px solid #dfe5ea;border-radius:3px">
  <div class="cap" style="font-size:8.5pt;color:#667;margin-top:3px">Fig. 2 Side view, overall height (mm)</div>
</div>

---

## 15. Version Information

| Item | Content |
|------|------|
| Brand | Daliang Auto |
| Product | FOC_Single Single‑Channel FOC Motor Driver Board |
| Model | PF1‑400‑A |
| Rev. | Rev. 1.1 |
| MCU part | STM32G473RCT6 |

**Revision history:**

| Rev. | Date | Notes |
|------|------|------|
| Rev. 1.1 | 2026‑07‑08 | Mounting holes changed to Ø3.2 through; added H3 (PWM / RC‑receiver input; the former PA3 throttle‑PWM on U2 moved here); U2 re‑ordered (1=+5V / 2=DIR / 3=THR_ADC / 4=MODE / 5=BRAKE / 6–8=GND); USB 5 V supply supported (via Schottky); PC12 added as user button. |
| Rev. 1.0 | 2026‑06‑13 | Initial release. |

---

*Compiled from FOC_Single hardware. If in conflict with the latest hardware / assembly files, the latter prevails.*
