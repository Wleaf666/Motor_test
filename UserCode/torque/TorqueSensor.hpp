#pragma once

#include "ADS1220/ADS1220.hpp"
#include "torque/FeedbackFilter.hpp"

#include <cstdint>
#include <optional>
#include <result/result.hpp>

namespace Torque {
    /**
     * Torque measurement chain: ADS1220 bridge voltage -> no-load zero -> signed torque ->
     * Kalman-filtered magnitude.
     *
     * One task owns every method. Construction only binds the SPI handle; init() touches
     * hardware. The filter is updated only by fresh ADS1220 samples, never by cached data.
     */
    class TorqueSensor final {
    public:
        // Which part failed; status is in that part's domain (ADS1220::Status or osStatus_t).
        enum class Stage : std::uint8_t {
            Init,
            SettleDelay,
            SampleDelay,
            Sample,
            Filter
        };

        struct Error {
            Stage stage;
            std::int32_t status = 0;
        };

        template <class T = void>
        using result = ::result::Result<Error, T>;

        TorqueSensor(SPI_HandleTypeDef* spi, const ADS1220::Config& config);
        TorqueSensor(const TorqueSensor&) = delete;
        TorqueSensor& operator=(const TorqueSensor&) = delete;

        [[nodiscard]] result<> init();
        // Blocks for the 1 s settle plus 32 fresh samples; RTOS task context only.
        // The sensor must be unloaded: any applied load becomes part of the zero.
        [[nodiscard]] result<> calibrateZero();
        // Takes effect from the next fresh sample, which re-seeds the estimate.
        [[nodiscard]] bool configureFilter(float process_noise, float measurement_noise);
        // A value is a new filtered magnitude; nullopt means the conversion is still running.
        // Errors are also recorded in torque_sensor_diagnostics.
        [[nodiscard]] result<std::optional<float>> poll();
        // Startup rollback only.
        [[nodiscard]] ADS1220::Status powerDown();

    private:
        ADS1220 adc_;
        FeedbackFilter filter_{};
        float bias_ = 0.0f;
    };
} // namespace Torque
