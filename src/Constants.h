#ifndef CONSTANTS_H
#define CONSTANTS_H

// ReSharper disable once CppUnusedIncludeDirective
#include <Arduino.h>

enum OpMode {
    RUN,
    HOLD,
    WARMUP
};

constexpr uint16_t DAC_MAX_VALUE       = 65535;
constexpr float DAC_VREF               = 5.0f; // REF5050 voltage reference for the DAC (V)
constexpr float ADC_VREF               = 1.1f; // ATmega4808 internal reference for the TIC ADC (V)
constexpr uint16_t WARMUP_TIME_DEFAULT = 600; // seconds
constexpr uint8_t PTERM_SMOOTHING_SAMPLES = 4;

// Best-guess EFC starting point for the next power-on, in DAC counts.
// Seeding close to the true on-frequency value avoids the multi-hour pull-in
// from mid-scale (32767) seen when the OCXO EFC setpoint is far from 2.5 V.
// Update this after each long settled run — use the iAccumulator value once
// the loop has been locked and stable for >1 hour (read from the log).
// Observed settled values (open-air, ~30.6 °C OCXO):
//   run9:  22787  (1.739 V)
//   run10: ~22980  (1.754 V)  — settled after 4356 s in RUN, 3592 s continuously locked
constexpr uint16_t DAC_INITIAL_VALUE = 22880; // midpoint of run9/run10 settled values

struct GpsData {
    bool isPositionValid = false;
    double latitude      = 0.0;
    double longitude     = 0.0;

    bool isSatellitesValid = false;
    uint32_t satellites    = 0;

    bool isDateValid = false;
    uint16_t year    = 0;
    uint8_t month    = 0;
    uint8_t day      = 0;

    bool isTimeValid    = false;
    uint8_t hour        = 0;
    uint8_t minute      = 0;
    uint8_t second      = 0;
    uint8_t centisecond = 0;
};

struct ControlState {
    bool isFirstTic = true; // true until the first PPS tick has been used to seed *Old snapshots

    uint16_t dacValue = DAC_INITIAL_VALUE;
    float dacVoltage  = static_cast<float>(DAC_INITIAL_VALUE) / static_cast<float>(DAC_MAX_VALUE) * DAC_VREF;
    int32_t holdValue = 0;

    int32_t timerCounterValueOld  = 0;
    int32_t timerCounterValueReal = 0;
    int32_t timerCounterError     = 0;

    int32_t time           = 0;
    int32_t timeOld        = 0;
    int32_t storeStateTime = 0;

    int32_t missedPpsCounter   = 0;
    int32_t timeSinceMissedPps = 0;

    int32_t ticValue                    = 0;
    int32_t ticValueOld                 = 0;
    double ticValueCorrection           = 0.0; // linearized tic (raw)
    double ticValueCorrectionOld        = 0.0;
    double ticValueCorrectionOffset     = 0.0; // linearized value at ticOffset (zero reference)
    double ticCorrectedNetValue         = 0.0; // ticValueCorrection - ticValueCorrectionOffset
    int32_t ticFilterConst              = 16; // s — FLL settle / lock qualification time and coarse-counter EMA constant
    double ticDelta                     = 0.0;

    // --- PI loop state ---
    double iAccumulator = DAC_INITIAL_VALUE; // integrator state (DAC counts); seeded from DAC_INITIAL_VALUE
    double iRemainder   = 0.0; // fractional carry-forward to avoid truncation drift
    int32_t timeConst   = 32; // loop time constant in seconds
    double gain         = 12.0; // DAC counts per linearised TIC count (EFC sensitivity)
    double damping      = 3.0; // PLL damping: ζ ≈ damping/2 when gain ≈ 1/EFC sensitivity
    double pTerm        = 0.0; // proportional term (DAC counts)

    // --- Phase tracking (FLL pull-in / PLL with unwrapped phase) ---
    double timerCounterErrorFiltered   = 0.0;   // EMA of sanity-limited timerCounterError (alias resolver)
    bool timerCounterErrorFilterSeeded = false;
    double ticDeltaUnwrapped           = 0.0;   // ticDelta with sawtooth wraps removed (TIC counts/s)
    bool ticWrapped                    = false; // true when this tick's ticDelta contained a wrap
    double ticDeltaHistory[PTERM_SMOOTHING_SAMPLES] = {};
    uint8_t ticDeltaHistoryIndex       = 0;
    uint8_t ticDeltaHistoryCount       = 0;
    double ticDeltaSmoothed            = 0.0;   // moving average of ticDeltaUnwrapped
    double ticPhaseUnwrapped           = 0.0;   // continuous phase error (PLL input), wrapped value while in FLL
    bool fllActive                     = true;  // true = frequency pull-in, false = phase tracking
    int32_t fllSettleCount             = 0;     // consecutive settled ticks towards FLL→PLL hand-over

    // --- DAC safety limits ---
    uint16_t dacMinValue = 0;
    uint16_t dacMaxValue = DAC_MAX_VALUE;

    // --- PPS Locked ---
    bool ppsLocked       = false;
    int32_t ppsLockCount = 0; // consecutive PLL seconds with |ticPhaseUnwrapped| < LOCK_THRESHOLD; lock at ticFilterConst

    double ticOffset = 460.0; // expected centre of TIC range (counts)
                              // Set to the midpoint of the actual hardware TIC sawtooth range.
                              // With C0G cap and 1N4148W diode, the sawtooth spans ~19–898
                              // hardware counts, giving a midpoint of ~460. The PLL settles the
                              // TIC here, leaving maximum headroom to either side before a wrap.
    // Polynomial coefficients for TIC linearization.
    // The polynomial is evaluated on a normalised input x = (tic - TIC_MIN) / (TIC_MAX - TIC_MIN) * 1000
    // using Horner form:  x*(a1 + x*(a2 + x*a3))
    // x1 is derived: x1 = 1 - x2*1000 - x3*100000  (ensures unity gain at full scale)
    // x2 and x3 are the quadratic and cubic correction terms.
    // Pre-scale x2 by 1/1000 and x3 by 1/100000 when storing so no runtime division is needed.
    //
    // C9 = C0G/NP0 1 nF (fitted 2026-04-10):
    //   With a C0G capacitor, voltage coefficient is near-zero so the polynomial
    //   correction is minimal. utils/fit_tic_poly.py on run1 log found that the
    //   current coefficients exactly reproduce the logged correction (RMS=0.003) —
    //   but the step-variance metric cannot distinguish options when the sawtooth
    //   is only 2–3 ticks long (200 ppb OCXO offset at boot).
    //   The X7R run3 analysis showed "no correction" (x2=0, x3=0) had better
    //   step-linearity (9.2) than the current polynomial (24.0), suggesting the
    //   original coefficients were fitted for a different capacitor/temperature.
    //   Set to zero for the C0G; re-fit from a slow-ramp log once the loop is
    //   locked and the OCXO is near on-frequency (run fit_tic_poly.py again).
    double x2Coefficient = 0.0; // quadratic term — zeroed for C0G cap (was 1.0e-4 for X7R)
    double x3Coefficient = 0.0; // cubic term    — zeroed for C0G cap (was 3.0e-7 for X7R)
};

struct EEPROMState {
    // Fields stored to EEPROM — keep this struct stable; bump kMagic version byte
    // in ExternalEEPROMController.h whenever the layout changes.
    uint16_t dacValue; // last settled DAC output value
    double iAccumulator; // integrator state (DAC counts)
};

// DEFAULT_EEPROM_STATE represents a cold-start fallback (no valid EEPROM bank found).
// dacValue and iAccumulator are both seeded from DAC_INITIAL_VALUE so the loop starts
// from the best-known EFC setpoint rather than 0 or mid-scale.
constexpr EEPROMState DEFAULT_EEPROM_STATE = {
    DAC_INITIAL_VALUE, // dacValue
    DAC_INITIAL_VALUE, // iAccumulator — cold-start seed, matches dacValue
};

constexpr int32_t COUNTS_PER_PPS = 5000000;
constexpr int32_t MODULO         = 50000;

constexpr double TIC_MIN = 12.0;
constexpr double TIC_MAX = 1012.0;

// Lock detection thresholds (linearised TIC counts, applied to ticPhaseUnwrapped).
// Lock requires PLL mode and ticFilterConst consecutive seconds below LOCK_THRESHOLD.
// Unlock occurs immediately when |phase| exceeds UNLOCK_THRESHOLD, or on FLL fallback.
constexpr double LOCK_THRESHOLD   = 80.0;
constexpr double UNLOCK_THRESHOLD = 200.0;

// --- FLL / PLL phase tracking ---
// Measured TIC sawtooth span (linearised counts) with the 1N4148W diode:
// 898 ± 14 (2026-12-18 run2), 891 ± 8 (run3). A wrap shifts ticDelta by this amount.
constexpr double TIC_WRAP_SPAN = 895.0;
// Linearised TIC counts per TCA0 count, measured as slope(ticDelta)/mean(timerCounterError)
// = 178.8 (corr 0.996, 2026-12-18 run3). Used to resolve TIC aliasing during pull-in.
constexpr double TIC_COUNTS_PER_TIMER_COUNT = 178.8;
// FLL→PLL hand-over: |smoothed slope| must stay below this (TIC counts/s) for
// ticFilterConst consecutive wrap-free seconds.
constexpr double FLL_EXIT_SLOPE = 20.0;
// PLL→FLL fallback when |smoothed slope| exceeds this (TIC counts/s).
constexpr double FLL_ENTER_SLOPE = 50.0;
// PLL→FLL fallback when the unwrapped phase drifts beyond this (two sawtooth spans).
constexpr double PHASE_UNWRAP_LIMIT = 2.0 * TIC_WRAP_SPAN;
// FLL integrator time constant (s): iAccumulator += gain × slope / FLL_TIME_CONST.
constexpr double FLL_TIME_CONST = 16.0;

// Maximum P-term contribution in DAC counts per tick, in both FLL and PLL mode.
// Safety net only — in normal operation the P-term stays well inside this.
constexpr double PTERM_MAX_COUNTS = 2000.0;

// Maximum plausible timerCounterError magnitude for the alias-resolver EMA.
// Normal operation: ±1–5 counts (±200–1000 ns/s).
// Values beyond this are glitches (GPS PPS gaps/jumps, spurious overflow counts)
// and are ignored — one poisoned tick would bias the EMA and mis-resolve wraps.
// 50 counts = 10 µs/s = 10 ppm — impossibly large for a disciplined OCXO;
// anything beyond this is unambiguously a glitch.
constexpr int32_t COARSE_ERROR_SANITY_LIMIT = 50;


using SetDacFn            = void(*)(uint16_t value);
using ReadTempFn          = float(*)();
using ReadOCXOTempFn      = float(*)();
using SaveStateFn         = void(*)(const EEPROMState& eepromState);
using ManuallySaveStateFn = void(*)();
#endif //CONSTANTS_H
