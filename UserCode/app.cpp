#include "app.hpp"

#include "cmsis_os2.h"
#include "control.hpp"

namespace {
    constexpr float AdcReference = 3.3f;
    constexpr float AdcMax = 4095.0f;
    constexpr int DividerTop = 82;
    constexpr int DividerBottom = 10;
    constexpr float TorqueVoltageRange = 0.0075f * 128;
    constexpr float TorqueRange = 20.0f;

    constexpr ADS1220::Config SensorConfig{
        .data_rate = ADS1220::DataRate::Normal20,
        .filter = ADS1220::FirFilter::Reject50And60,
    };
}

extern "C" void Init(void*) {
    runAppStartup();
    osThreadExit();
}

AppRuntime::AppRuntime(SPI_HandleTypeDef& spi, UART_HandleTypeDef& uart,
    std::uintptr_t parameter_start, std::size_t parameter_size)
    : sensor_(&spi, SensorConfig),
      host_(&uart, Control::MaxVoltage),
      storage_(parameter_start, parameter_size) {}

bool AppRuntime::configureFilter(const Torque::Parameters& parameters) {
    return filter_.configure(parameters.process_noise, parameters.measurement_noise);
}

void AppRuntime::releaseTasks() noexcept {
    tasks_ready_.store(true, std::memory_order_release);
}

void AppRuntime::voltageTick() {
    const float adc_voltage = adc_samples_[1] / AdcMax * AdcReference;
    Control::voltageTick(adc_voltage * (DividerBottom + DividerTop) / DividerBottom);
}

void AppRuntime::sampleOnce() {
    if (const auto command = host_.takeCommand()) {
        // The one response slot stays reserved until DMA accepts the reply.
        const auto response = Control::handleCommand(*command, filter_, storage_);
        if (const auto published = host_.publishResponse(response); !published) {
            last_publish_error_ = published.error();
        }
    }
    auxiliary_voltage_ = adc_samples_[0] / AdcMax * AdcReference;

    const auto status = sensor_.Update();
    if (status == ADS1220::Status::Ok) {
        const float signed_torque =
            (sensor_.GetGainVoltage() - torque_bias_) / TorqueVoltageRange * TorqueRange;
        float filtered;
        if (filter_.update(signed_torque, filtered)) {
            Control::updateTorqueFeedback(filtered);
        } else {
            filter_fault_ = true;
            Control::invalidateTorqueFeedback();
        }
    } else if (status != ADS1220::Status::NotReady) {
        last_sensor_error_ = status;
        Control::invalidateTorqueFeedback();
    }
}

void AppRuntime::sampleTask(void* argument) {
    auto& app = *static_cast<AppRuntime*>(argument);
    // Init has higher priority. A task left after failed rollback still cannot run.
    if (!app.tasks_ready_.load(std::memory_order_acquire)) {
        osThreadExit();
    }
    for (;;) {
        app.sampleOnce();
        osDelay(1);
    }
}

void AppRuntime::transmitTask(void* argument) {
    auto& app = *static_cast<AppRuntime*>(argument);
    if (!app.tasks_ready_.load(std::memory_order_acquire)) {
        osThreadExit();
    }
    for (;;) {
        // At 1 kHz the sender runs every 10 ms; responses take priority over telemetry.
        osDelay(10);
        const auto outcome = app.host_.hasPendingResponse()
            ? app.host_.sendPendingResponse()
            : app.host_.SendFeedback(Control::voltageFeedback(), Control::torqueFeedback());
        if (!outcome) {
            app.last_tx_error_ = outcome.error();
        }
    }
}
