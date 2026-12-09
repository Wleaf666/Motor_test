#pragma once

#include "main.h"

#include <array>
#include <cstdint>

/**
 * On-board ADC voltage measurement: a two-rank circular DMA scan converted to volts.
 *
 * Rank order follows the CubeMX ADC scan: rank 1 is the auxiliary input, rank 2 the
 * divided-down PWM output voltage. Construction only stores the handle and scaling; the
 * owning object must outlive the DMA transfer, so keep it static.
 */
class VoltageSensor final {
public:
    struct Config {
        float reference; // ADC reference voltage in volts.
        float divider_top; // Output divider resistor to the measured node.
        float divider_bottom; // Output divider resistor to ground.
    };

    VoltageSensor(ADC_HandleTypeDef* adc, const Config& config);
    VoltageSensor(const VoltageSensor&) = delete;
    VoltageSensor& operator=(const VoltageSensor&) = delete;

    // Startup: calibrate before starting the scan.
    [[nodiscard]] HAL_StatusTypeDef calibrate();
    // The STM32G4 can start conversion even when this fails, so stop() is still required.
    [[nodiscard]] HAL_StatusTypeDef start();
    [[nodiscard]] HAL_StatusTypeDef stop();

    // Latest DMA samples; safe from any context, values may come from different scans.
    [[nodiscard]] float outputVoltage() const;
    [[nodiscard]] float auxiliaryVoltage() const;

private:
    static constexpr std::size_t AuxiliaryRank = 0;
    static constexpr std::size_t OutputRank = 1;

    [[nodiscard]] float adcVoltage(std::size_t rank) const;

    ADC_HandleTypeDef* adc_;
    float reference_;
    float divider_total_;
    float divider_bottom_;
    alignas(std::uint32_t) std::array<std::uint16_t, 2> samples_{};
};
