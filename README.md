# Low-Cost Dual-Phase Lock-In Optical Densitometer (STM32F401RE + AD630 + AD7175-8)

Open-source embedded firmware and Python host software for a low-cost (< \$500) dual-phase lock-in optical transmission and optical density (OD) measurement system. 

The system combines analog phase-sensitive detection (**2 × AD630** balanced modulators/demodulators), 24-bit Sigma-Delta digitization (**Analog Devices AD7175-8** / *ADC 4 Click*), real-time digital signal processing on an **STM32F401RE** microcontroller, and a **Python** GUI for live visualization, spectral analysis, and data logging.

---

## System Architecture

```text
10 MHz Crystal Oscillator
  │
  ▼
74HC4020 Frequency Divider ──► 74HC74 Quadrature Generator (0° & 90° @ ~305 Hz)
                                      │
          ┌───────────────────────────┴───────────────────────────┐
          ▼                                                       ▼
LED Constant-Current Driver (OP277 + IRF540)             2 × AD630 Lock-In Detectors
  │                                                       (In-Phase X & Quadrature Y)
  ▼                                                               ▲
Optical Sample ──► Photodiode ──► Selectable TIA (310 kΩ / 3 MΩ) ─┘
                                                                  │
                                                                  ▼
                                                 AD7175-8 (24-Bit ΣΔ ADC, 2 Diff. Ch.)
                                                                  │ (SPI + DRDY EXTI)
                                                                  ▼
                                                 STM32F401RE (CRC-8 + 4-Stage Cascaded LPF)
                                                                  │ (UART DMA @ 115200 baud)
                                                                  ▼
                                                 Python GUI (R, θ, X, Y, Live FFT, Histogram, CSV)
```

---

## Measured System Performance (3 MΩ TIA Gain)

Characterized using a calibrated photographic step-wedge standard across **OD 1.59 to OD 3.08**:

| Parameter | Measured Value |
| :--- | :--- |
| **Linearity ($R^2$)** | **`0.999959`** (log-linear response) |
| **Dynamic Range** | **`88.06 dB`** (`25,278.5`) |
| **Signal-to-Noise Ratio (SNR)** | **`571.8`** (at OD 3.08) to **`13,886.1`** (at OD 1.59) |
| **Dark Noise Floor ($R_{\text{noise}}$)** | **`1.03 × 10⁻⁵`** (`LOD = 3.09 × 10⁻⁵` at $3\sigma$) |
| **Phase Stability ($\bar{\theta} \pm \sigma_\theta$)** | **`3.5746° ± 0.0465°`** |
| **Optimal Integration Time ($\tau_{\text{opt}}$)** | **`~11 s`** (Allan deviation minimum, $\sigma_R(\tau) \approx 1.4 \times 10^{-6}$) |

---

## Firmware Architecture (`STM32F401RE`)

Developed in C using **STM32CubeIDE** and the **STM32 HAL** library:

* **Interrupt-Driven 24-Bit Acquisition:** The AD7175-8 operates in continuous conversion mode across 2 differential channels (`CH0`: In-Phase $X$, `CH1`: Quadrature $Y$). Falling edges on `DRDY` trigger an external interrupt (`EXTI`), signaling the main loop to fetch the conversion frame via SPI.
* **Frame Integrity & Fault Recovery:** Every SPI frame is validated using **CRC-8** checksum verification. Corrupted frames are discarded and tracked via diagnostic counters, with a remote software reset routine available to reinitialize the ADC without power-cycling.
* **4-Stage Cascaded Digital Low-Pass Filter:** Raw 24-bit samples are normalized and filtered independently on $X$ and $Y$ using a 4-stage cascaded single-pole IIR low-pass filter before computing signal magnitude $R = \sqrt{X^2 + Y^2}$ and phase $\theta = \arctan(Y/X)$.
* **Non-Blocking UART DMA Telemetry:** Formatted ASCII CSV records (`R, theta, X, Y`) are transmitted to the host PC at `115200 baud` via **UART DMA**, while incoming UART commands allow remote LED selection, ADC reset, and diagnostics.

---

## Python Host Application

A standalone Python GUI application for real-time instrument control and data analysis:

* **Live Multi-Channel Plotting:** Real-time scrolling plots for magnitude ($R$), phase angle ($\theta$), in-phase ($X$), and quadrature ($Y$) signals with automatic axis scaling.
* **Noise & Spectral Diagnostics:** Built-in **FFT spectrum analyzer** and **statistical histogram** views to monitor noise floor and interference sources.
* **Signal Averaging & Logging:** Configurable moving-average window and automated **CSV export** for post-processing in Python or MATLAB.

---

## Repository Contents

* `main.c`, `ad7175.c`, `ad7175.h` – STM32F401RE firmware and AD7175-8 SPI driver
* `*.py` – Python host GUI application for real-time acquisition, FFT/histogram analysis, and CSV logging

## License
Provided as-is under the **MIT License**.

