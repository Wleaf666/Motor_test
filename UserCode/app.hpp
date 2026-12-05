#pragma once

#include "ADS1220/ADS1220.hpp"
#include "HostCommunication/HostCommunication.hpp"
#include "parameters/ParameterStorage.hpp"
#include "torque/FeedbackFilter.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>

// The application owns the peripheral adapters, DMA buffer and estimator. Startup
// configures them before releasing the tasks; control keeps its own loop state.
class AppRuntime final {
public:
    AppRuntime(SPI_HandleTypeDef& spi,
        UART_HandleTypeDef& uart,
        std::uintptr_t parameter_start,
        std::size_t parameter_size);

    [[nodiscard]] ADS1220& sensor() noexcept {
        return sensor_;
    }
    [[nodiscard]] HostCommunication& host() noexcept {
        return host_;
    }
    [[nodiscard]] Torque::ParameterStorage& parameterStorage() noexcept {
        return storage_;
    }
    [[nodiscard]] std::array<std::uint16_t, 2>& adcSamples() noexcept {
        return adc_samples_;
    }
    [[nodiscard]] bool configureFilter(const Torque::Parameters& parameters);
    void setTorqueBias(float bias) noexcept {
        torque_bias_ = bias;
    }
    void releaseTasks() noexcept;

    void voltageTick();
    static void sampleTask(void* argument);
    static void transmitTask(void* argument);

private:
    void sampleOnce();

    ADS1220 sensor_;
    HostCommunication host_;
    Torque::ParameterStorage storage_;
    Torque::FeedbackFilter filter_;
    alignas(std::uint32_t) std::array<std::uint16_t, 2> adc_samples_{};
    float torque_bias_ = 0.0f;
    float auxiliary_voltage_ = 5.0f;
    // Last faults remain visible in the debugger across later successful cycles.
    std::optional<HostCommunication::PublishError> last_publish_error_;
    std::optional<HostCommunication::TxError> last_tx_error_;
    ADS1220::Status last_sensor_error_ = ADS1220::Status::Ok;
    bool filter_fault_ = false;
    static_assert(std::atomic<bool>::is_always_lock_free);
    std::atomic<bool> tasks_ready_{false};
};

// Orchestrate startup; returns after successful startup or if fault reporting cannot sleep.
void runAppStartup();
extern "C" void Init(void*);
