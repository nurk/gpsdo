#include <CalculationController.h>
#include <Arduino.h>

CalculationController::CalculationController(const SetDacFn setDac,
                                             const ReadTempFn readTemp,
                                             const ReadOCXOTempFn readOCXOTemp,
                                             const SaveStateFn saveState)
    : setDac_(setDac),
      readTemp_(readTemp),
      readOCXOTemp_(readOCXOTemp),
      saveState_(saveState) {
}

void CalculationController::calculate(const int32_t localTimerCounter,
                                      const int32_t localTicValue,
                                      const unsigned long lastOverflow,
                                      const OpMode opMode) {
    timeKeeping(lastOverflow);

    if (state_.isFirstTic) {
        state_.isFirstTic = false;
        updateSnapshots(localTimerCounter);
        return;
    }

    timerCounterNormalization(localTimerCounter, lastOverflow);
    ticLinearization(localTicValue);
    computeFrequencyError();
    phaseTracking(opMode);
    piLoop(opMode);
    lockDetection(opMode);
    storeState(opMode);

#ifdef DEBUG_CALCULATION
    Serial2.print(F("Time: "));
    Serial2.print(state_.time);
    Serial2.print(F(", Timer Counter Real: "));
    Serial2.print(state_.timerCounterValueReal);
    Serial2.print(F(", Timer Counter Error: "));
    Serial2.print(state_.timerCounterError);
    Serial2.print(F(", TIC Value: "));
    Serial2.print(state_.ticValue);
    Serial2.print(F(", TIC Correction: "));
    Serial2.print(state_.ticValueCorrection);
    Serial2.print(F(", TIC Correction Offset: "));
    Serial2.print(state_.ticValueCorrectionOffset);
    Serial2.print(F(", TIC Corrected Net Value: "));
    Serial2.print(state_.ticCorrectedNetValue);
    Serial2.print(F(", TIC delta: "));
    Serial2.print(state_.ticDelta, 4);
    Serial2.print(F(", TIC Delta Unwrapped: "));
    Serial2.print(state_.ticDeltaUnwrapped, 2);
    Serial2.print(F(", TIC Delta Smoothed: "));
    Serial2.print(state_.ticDeltaSmoothed, 2);
    Serial2.print(F(", TIC Phase Unwrapped: "));
    Serial2.print(state_.ticPhaseUnwrapped, 2);
    Serial2.print(F(", FLL: "));
    Serial2.print(state_.fllActive ? 1 : 0);
    Serial2.print(F(", I Accumulator: "));
    Serial2.print(state_.iAccumulator, 4);
    Serial2.print(F(", I Remainder: "));
    Serial2.print(state_.iRemainder, 4);
    Serial2.print(F(", P term: "));
    Serial2.print(state_.pTerm, 4);
    Serial2.print(F(", PPS Lock count: "));
    Serial2.print(state_.ppsLockCount);
    Serial2.print(F(", DAC Voltage: "));
    Serial2.print(state_.dacVoltage, 4);
    Serial2.print(F(", DAC Value: "));
    Serial2.print(state_.dacValue);
    Serial2.print(F(", Temp OCXO: "));
    Serial2.print(readOCXOTemp_(), 2);
    Serial2.print(F(", Temp Board: "));
    Serial2.print(readTemp_(), 2);
    Serial2.print(F(", Mode: "));
    Serial2.println(opMode);
#endif

    updateSnapshots(localTimerCounter);
}

void CalculationController::timeKeeping(const unsigned long lastOverflow) {
    state_.time = static_cast<int32_t>(state_.time + (lastOverflow + 50) / 100);

    if (state_.time - state_.timeOld > 1) {
        state_.missedPpsCounter++;
        state_.timeSinceMissedPps = 0;
    } else {
        state_.timeSinceMissedPps++;
    }
}

void CalculationController::timerCounterNormalization(const int32_t localTimerCounter,
                                                      const unsigned long lastOverflow) {
    int32_t timerCounterValueReal = localTimerCounter - state_.timerCounterValueOld;
    // Wrap-around detection — handle both directions.
    // TCA0 counts 0 … MODULO-1.  The raw difference can be anywhere in
    // [-(MODULO-1) … +(MODULO-1)].  We expect a value very close to 0
    // (a few counts of OCXO jitter).  Any magnitude > MODULO/2 means the
    // counter wrapped; correct it back into the [-MODULO/2 … +MODULO/2] range.
    if (timerCounterValueReal < -(MODULO / 2)) {
        timerCounterValueReal += MODULO; // counter wrapped downward (captured value jumped back near 0)
    } else if (timerCounterValueReal > (MODULO / 2)) {
        timerCounterValueReal -= MODULO; // counter wrapped upward   (e.g. raw +49999 → corrected -1)
    }
    state_.timerCounterValueReal = timerCounterValueReal;
    state_.timerCounterValueOld  = localTimerCounter;

    // Compute timerCounterError using int32_t arithmetic to avoid unsigned long
    // overflow wrapping. lastOverflow * MODULO can exceed int32_t if lastOverflow
    // is a spurious large value (e.g. missed PPS ISR accumulating multiple seconds
    // of overflows). Clamp lastOverflow to the maximum plausible value first:
    // COUNTS_PER_PPS / MODULO = 100 overflows per second; allow up to 2× for safety.
    const auto clampedOverflow = static_cast<int32_t>(
        lastOverflow > 200UL ? 200UL : lastOverflow);
    state_.timerCounterError = COUNTS_PER_PPS - timerCounterValueReal - clampedOverflow * MODULO;
}

void CalculationController::ticLinearization(const int32_t localTicValue) {
    // Polynomial linearization of tic value using a cubic correction polynomial.
    // Coefficients x2 and x3 are user-tunable; x1 is derived so that the polynomial
    // has unity gain at full scale (x1 = 1 - x2*1000 - x3*1e6, using pre-scaled coefficients).
    //
    // Horner form:  linearize(tic) = s * (x1 + s * (x2 + s * x3))
    // where s = (tic - ticMin) / (ticMax - ticMin) * 1000   (normalised to 0-1000)
    //
    // ticCorrectedNetValue = linearize(ticValue) - linearize(ticOffset)
    // This centres the output on zero at ticOffset, ready for the PID loop.

    state_.ticValue = localTicValue;

    // Recover the "logical" x1 from the pre-scaled coefficients for the unity-gain constraint.
    // Pre-scaled:  x2_stored = x2/1000, x3_stored = x3/100000
    // Unity-gain:  x1 + x2 + x3 = 1  =>  x1 = 1 - x2_stored*1000 - x3_stored*100000
    const double x1 = 1.0
        - state_.x2Coefficient * 1000.0
        - state_.x3Coefficient * 100000.0;

    auto linearize = [&](const double tic) -> double {
        const double normalizedTic = (tic - TIC_MIN) / (TIC_MAX - TIC_MIN) * 1000.0;
        return normalizedTic * (x1 + normalizedTic * (state_.x2Coefficient + normalizedTic * state_.x3Coefficient));
    };

    state_.ticValueCorrectionOffset = linearize(state_.ticOffset);
    // ReSharper disable once CppRedundantCastExpression
    state_.ticValueCorrection   = linearize(static_cast<double>(state_.ticValue));
    state_.ticCorrectedNetValue = state_.ticValueCorrection - state_.ticValueCorrectionOffset;
    // the expectation is that ticCorrectedNetValue is now centred on zero at ticOffset, so the PI loop can treat it as a signed error value.
}

void CalculationController::computeFrequencyError() {
    // Rate of change of the fine (TIC) phase error component (still contains wraps;
    // phaseTracking() removes them).
    state_.ticDelta = state_.ticCorrectedNetValue - (state_.ticValueCorrectionOld - state_.ticValueCorrectionOffset);
}

void CalculationController::phaseTracking(const OpMode mode) {
    // Coarse frequency estimate from the TCA0 counter: unambiguous but noisy
    // (interrupt-latency jitter), so EMA-filtered. Glitch ticks are ignored.
    // NOTE: explicit comparison rather than abs() — Arduino abs() is 16-bit on AVR.
    if (state_.timerCounterError >= -COARSE_ERROR_SANITY_LIMIT &&
        state_.timerCounterError <= COARSE_ERROR_SANITY_LIMIT) {
        const auto tce = static_cast<double>(state_.timerCounterError);
        if (!state_.timerCounterErrorFilterSeeded) {
            state_.timerCounterErrorFiltered     = tce;
            state_.timerCounterErrorFilterSeeded = true;
        } else {
            state_.timerCounterErrorFiltered +=
                (tce - state_.timerCounterErrorFiltered) / static_cast<double>(state_.ticFilterConst);
        }
    }

    // ticDelta is only known modulo one sawtooth span. Choose the span multiple that
    // lies closest to the coarse estimate — this removes wraps and also resolves
    // frequency errors larger than half a span per second (which alias in the TIC).
    const double coarseDelta = state_.timerCounterErrorFiltered * TIC_COUNTS_PER_TIMER_COUNT;
    const double spanCount   = floor((state_.ticDelta - coarseDelta) / TIC_WRAP_SPAN + 0.5);
    state_.ticDeltaUnwrapped = state_.ticDelta - spanCount * TIC_WRAP_SPAN;
    state_.ticWrapped        = spanCount != 0.0;

    // Short moving average of the unwrapped slope (FLL input / P-term in FLL mode).
    state_.ticDeltaHistory[state_.ticDeltaHistoryIndex] = state_.ticDeltaUnwrapped;
    state_.ticDeltaHistoryIndex = static_cast<uint8_t>(
        (state_.ticDeltaHistoryIndex + 1U) % PTERM_SMOOTHING_SAMPLES);
    if (state_.ticDeltaHistoryCount < PTERM_SMOOTHING_SAMPLES) {
        state_.ticDeltaHistoryCount++;
    }
    double ticDeltaSum = 0.0;
    for (uint8_t i = 0; i < state_.ticDeltaHistoryCount; ++i) {
        ticDeltaSum += state_.ticDeltaHistory[i];
    }
    state_.ticDeltaSmoothed = ticDeltaSum / static_cast<double>(state_.ticDeltaHistoryCount);

    // Continuous phase for the PLL. While not phase-tracking, follow the wrapped
    // value so the PLL starts from the current in-range phase on hand-over.
    if (mode != RUN || state_.fllActive) {
        state_.ticPhaseUnwrapped = state_.ticCorrectedNetValue;
    } else {
        state_.ticPhaseUnwrapped += state_.ticDeltaUnwrapped;
    }

    if (mode != RUN) {
        state_.fllActive      = true;
        state_.fllSettleCount = 0;
    }
}

static double clampPTerm(const double pTerm) {
    if (pTerm > PTERM_MAX_COUNTS) return PTERM_MAX_COUNTS;
    if (pTerm < -PTERM_MAX_COUNTS) return -PTERM_MAX_COUNTS;
    return pTerm;
}

void CalculationController::bumplessTransfer(const double oldPTerm, const double newPTerm) {
    // Move the difference between the outgoing and incoming P-terms into the
    // integrator so the DAC output does not jump when switching FLL <-> PLL.
    state_.iAccumulator += oldPTerm - newPTerm;
    if (state_.iAccumulator < static_cast<double>(state_.dacMinValue))
        state_.iAccumulator = static_cast<double>(state_.dacMinValue);
    if (state_.iAccumulator > static_cast<double>(state_.dacMaxValue))
        state_.iAccumulator = static_cast<double>(state_.dacMaxValue);
    state_.iRemainder = 0.0;
}

void CalculationController::piLoop(const OpMode mode) {
    // Only run the control loop in RUN mode.
    if (mode != RUN) {
        state_.pTerm = 0.0;
        return;
    }

    // Two modes:
    //  FLL (pull-in): P = gain × smoothed slope; integrator integrates the slope.
    //      Needs no phase information, so TIC wraps cannot blind it.
    //  PLL (tracking): PI on the unwrapped phase.
    //      P = gain·damping/timeConst·φ,  I += gain/timeConst²·φ
    //      → natural period ≈ timeConst, damping ratio ≈ damping/2 (when gain ≈ 1/EFC
    //      sensitivity). A phase-proportional term is required for a damped loop.
    const double timeConst = static_cast<double>(state_.timeConst);
    const double fllPTerm  = clampPTerm(state_.ticDeltaSmoothed * state_.gain);
    const double pllPTerm  = clampPTerm(state_.ticPhaseUnwrapped * state_.gain * state_.damping / timeConst);

    bool integrate = true;
    double iInput  = 0.0;

    if (state_.fllActive) {
        const bool settled = !state_.ticWrapped && fabs(state_.ticDeltaSmoothed) < FLL_EXIT_SLOPE;
        state_.fllSettleCount = settled ? state_.fllSettleCount + 1 : 0;

        if (state_.fllSettleCount >= state_.ticFilterConst) {
            state_.fllActive      = false;
            state_.fllSettleCount = 0;
            bumplessTransfer(fllPTerm, pllPTerm);
            state_.pTerm = pllPTerm;
            integrate    = false;
        } else {
            state_.pTerm = fllPTerm;
            iInput       = state_.ticDeltaSmoothed * state_.gain / FLL_TIME_CONST;
        }
    } else if (fabs(state_.ticPhaseUnwrapped) > PHASE_UNWRAP_LIMIT ||
               fabs(state_.ticDeltaSmoothed) > FLL_ENTER_SLOPE) {
        // Phase slipped too far or frequency jumped — fall back to FLL pull-in.
        state_.fllActive      = true;
        state_.fllSettleCount = 0;
        bumplessTransfer(pllPTerm, fllPTerm);
        state_.pTerm = fllPTerm;
        integrate    = false;
    } else {
        state_.pTerm = pllPTerm;
        iInput       = state_.ticPhaseUnwrapped * state_.gain / (timeConst * timeConst);
    }

    // --- I-term (one step) ---
    // Fractional remainder is carried forward to avoid truncation drift.
    if (integrate) {
        const double iStep      = iInput + state_.iRemainder;
        const double iStepFloor = floor(iStep);

        // --- Anti-windup: do not apply an I-step that pushes deeper into a rail ---
        const bool atMin = state_.iAccumulator <= static_cast<double>(state_.dacMinValue);
        const bool atMax = state_.iAccumulator >= static_cast<double>(state_.dacMaxValue);

        if ((atMin && iStepFloor < 0.0) || (atMax && iStepFloor > 0.0)) {
            state_.iRemainder = 0.0;
        } else {
            state_.iRemainder   = iStep - iStepFloor;
            state_.iAccumulator += iStepFloor;

            if (state_.iAccumulator < static_cast<double>(state_.dacMinValue)) {
                state_.iAccumulator = static_cast<double>(state_.dacMinValue);
                state_.iRemainder   = 0.0;
            }
            if (state_.iAccumulator > static_cast<double>(state_.dacMaxValue)) {
                state_.iAccumulator = static_cast<double>(state_.dacMaxValue);
                state_.iRemainder   = 0.0;
            }
        }
    }

    // --- Combine: integrator bias + proportional correction ---
    const double dacOutput = state_.iAccumulator + state_.pTerm;

    // --- Clamp to DAC limits and write ---
    const auto dacClamped = static_cast<uint16_t>(
        dacOutput < static_cast<double>(state_.dacMinValue)
            ? static_cast<double>(state_.dacMinValue)
            : dacOutput > static_cast<double>(state_.dacMaxValue)
            ? static_cast<double>(state_.dacMaxValue)
            : dacOutput);

    state_.dacValue   = dacClamped;
    state_.dacVoltage = static_cast<float>(dacClamped) / static_cast<float>(DAC_MAX_VALUE) * DAC_VREF;
    setDac_(dacClamped);
}

void CalculationController::lockDetection(const OpMode mode) {
    // Lock is only meaningful while the PLL is tracking phase. The EMA-filtered
    // wrapped phase must not be used: it averages a wrapping sawtooth to ~0 and
    // falsely reported lock in 2026-12-18 run1/run2.
    if (mode != RUN || state_.fllActive) {
        state_.ppsLocked    = false;
        state_.ppsLockCount = 0;
        return;
    }

    const double absPhase = fabs(state_.ticPhaseUnwrapped);

    if (state_.ppsLocked) {
        if (absPhase > UNLOCK_THRESHOLD) {
            state_.ppsLocked    = false;
            state_.ppsLockCount = 0;
        }
    } else if (absPhase < LOCK_THRESHOLD) {
        state_.ppsLockCount++;
        if (state_.ppsLockCount >= state_.ticFilterConst) {
            state_.ppsLocked = true;
        }
    } else {
        state_.ppsLockCount = 0;
    }
}

void CalculationController::updateSnapshots(const int32_t localTimerCounter) {
    state_.timeOld               = state_.time;
    state_.timerCounterValueOld  = localTimerCounter;
    state_.ticValueOld           = state_.ticValue;
    state_.ticValueCorrectionOld = state_.ticValueCorrection;
}

void CalculationController::storeState(const OpMode opMode) {
    // Three-phase save cadence based purely on elapsed time — no resetting counters.
    //
    //   Phase 1 — t < 3600 s  (first hour):        save every 10 minutes (600 s)
    //   Phase 2 — t < 43200 s (first 12 hours):    save every hour       (3600 s)
    //   Phase 3 — t >= 43200 s (after 12 hours):   save every 12 hours   (43200 s)
    //
    // state_.storeStateTime is seconds since RUN and is always increasing, so each phase
    // boundary is crossed exactly once and the modulo check gives the right cadence
    // within each phase with no counter resets needed.

    if (state_.time <= 0 || opMode != RUN) return;

    state_.storeStateTime++;

    constexpr int32_t kOneHour     = 3600;
    constexpr int32_t kTwelveHours = 43200;

    if (state_.storeStateTime < kOneHour) {
        // Phase 1: save every 10 minutes.
        constexpr int32_t kTenMinutes = 600;
        if (state_.storeStateTime % kTenMinutes == 0) {
            saveState_(getEEPROMState());
        }
    } else if (state_.storeStateTime < kTwelveHours) {
        // Phase 2: save every hour.
        if (state_.storeStateTime % kOneHour == 0) {
            saveState_(getEEPROMState());
        }
    } else {
        // Phase 3: save every 12 hours.
        if (state_.storeStateTime % kTwelveHours == 0) {
            saveState_(getEEPROMState());
        }
    }
}

EEPROMState CalculationController::getEEPROMState() const {
    return {
        state_.dacValue,
        state_.iAccumulator,
    };
}

void CalculationController::setEEPROMState(const EEPROMState& eepromState) {
    state_.dacValue     = eepromState.dacValue;
    state_.dacVoltage   = static_cast<float>(eepromState.dacValue) / static_cast<float>(DAC_MAX_VALUE) * DAC_VREF;
    state_.iAccumulator = eepromState.iAccumulator;
    state_.iRemainder   = 0.0; // always start fresh — remainder from previous session is meaningless
    setDac_(eepromState.dacValue); // drive the hardware immediately
}
