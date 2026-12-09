#include "torque/TorqueSensor.hpp"

#include "cmsis_os2.h"

namespace {
    // Sensor calibration: full-scale bridge voltage after gain 128 maps to TorqueRange.
    constexpr float TorqueVoltageRange = 0.0075f * 128;
    constexpr float TorqueRange = 20.0f;

    constexpr std::uint32_t ZeroSamples = 32;

    // Last runtime faults remain visible in the debugger across later successful samples.
    struct TorqueSensorDiagnostics {
        ADS1220::Status last_sensor_error = ADS1220::Status::Ok;
        bool filter_fault = false;
    };
} // namespace

// Stable debugger symbol; not part of the runtime API.
extern "C" {
    constinit TorqueSensorDiagnostics torque_sensor_diagnostics{};
}

namespace Torque {
    TorqueSensor::TorqueSensor(SPI_HandleTypeDef* spi, const ADS1220::Config& config)
        : adc_{spi, config} {}

    TorqueSensor::result<> TorqueSensor::init() {
        if (const auto status = adc_.Init(); status != ADS1220::Status::Ok) {
            return std::unexpected(Error{Stage::Init, static_cast<std::int32_t>(status)});
        }
        return {};
    }

    TorqueSensor::result<> TorqueSensor::calibrateZero() {
        const std::uint32_t tick_frequency = osKernelGetTickFreq();
        const std::uint32_t sample_interval = (tick_frequency * 60U + 999U) / 1000U;

        // Preserve the one-second settle; only fresh samples contribute to the zero point.
        if (const auto status = osDelay(tick_frequency); status != osOK) {
            return std::unexpected(Error{Stage::SettleDelay, status});
        }
        float zero_sum = 0.0f;
        for (std::uint32_t index = 0; index < ZeroSamples; ++index) {
            if (const auto status = osDelay(sample_interval); status != osOK) {
                return std::unexpected(Error{Stage::SampleDelay, status});
            }
            if (const auto status = adc_.Update(); status != ADS1220::Status::Ok) {
                return std::unexpected(Error{Stage::Sample, static_cast<std::int32_t>(status)});
            }
            zero_sum += adc_.GetGainVoltage();
        }
        bias_ = zero_sum / static_cast<float>(ZeroSamples);
        return {};
    }

    bool TorqueSensor::configureFilter(float process_noise, float measurement_noise) {
        return filter_.configure(process_noise, measurement_noise);
    }

    TorqueSensor::result<std::optional<float>> TorqueSensor::poll() {
        const auto status = adc_.Update();
        if (status == ADS1220::Status::NotReady) {
            return std::nullopt;
        }
        if (status != ADS1220::Status::Ok) {
            torque_sensor_diagnostics.last_sensor_error = status;
            return std::unexpected(Error{Stage::Sample, static_cast<std::int32_t>(status)});
        }
        const float signed_torque =
            (adc_.GetGainVoltage() - bias_) / TorqueVoltageRange * TorqueRange;
        float filtered;
        if (!filter_.update(signed_torque, filtered)) {
            torque_sensor_diagnostics.filter_fault = true;
            return std::unexpected(Error{Stage::Filter});
        }
        return filtered;
    }

    ADS1220::Status TorqueSensor::powerDown() {
        return adc_.PowerDown();
    }
} // namespace Torque
