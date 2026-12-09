#include "app.hpp"

#include "ADS1220/ADS1220.hpp"
#include "HostCommunication/HostCommunication.hpp"
#include "control.hpp"
#include "parameters/ParameterStorage.hpp"
#include "torque/FeedbackFilter.hpp"

#include "FreeRTOS.h"
#include "adc.h"
#include "cmsis_os2.h"
#include "spi.h"
#include "task.h"
#include "tim.h"
#include "usart.h"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <result/result.hpp>

extern "C" std::uint8_t __torque_parameters_start[];
extern "C" std::uint8_t __torque_parameters_size[];

namespace {
    using host_protocol::BootStep;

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

    struct BootFailure {
        BootStep step = BootStep::None;
        // The stage identifies the domain of the original status code.
        std::int32_t status = 0;
        HostCommunication::InitStep uart_step = HostCommunication::InitStep::None;
    };

    template <class T = void>
    using result = ::result::Result<BootFailure, T>;

    struct BootCleanup {
        osStatus_t terminate_torque = osOK;
        HAL_StatusTypeDef stop_tim3 = HAL_OK;
        HAL_StatusTypeDef stop_tim2 = HAL_OK;
        HAL_StatusTypeDef unregister_tim3 = HAL_OK;
        HAL_StatusTypeDef unregister_tim2 = HAL_OK;
        HAL_StatusTypeDef abort_uart_rx = HAL_OK;
        HAL_StatusTypeDef stop_adc_dma = HAL_OK;
        ADS1220::Status power_down_ads = ADS1220::Status::Ok;
    };

    struct BootDiagnostics {
        BootFailure failure;
        BootCleanup cleanup;
        HAL_StatusTypeDef report_status = HAL_OK;
    };

    // Last runtime faults remain visible in the debugger across later successful cycles.
    struct AppDiagnostics {
        float auxiliary_voltage = 5.0f;
        std::optional<HostCommunication::PublishError> last_publish_error;
        std::optional<HostCommunication::TxError> last_tx_error;
        ADS1220::Status last_sensor_error = ADS1220::Status::Ok;
        bool filter_fault = false;
        Torque::ParameterStorage::SaveError last_storage_error{
            Torque::ParameterStorage::Status::Ok,
            false,
        };
    };
} // namespace

// Stable debugger symbols; not part of the runtime API.
extern "C" {
    constinit BootDiagnostics boot_diagnostics{};
    constinit AppDiagnostics app_diagnostics{};
}

namespace {
    // -------------------------------------------------------------------------
    // Parameters module
    // -------------------------------------------------------------------------
    Torque::ParameterStorage storage{
        reinterpret_cast<std::uintptr_t>(__torque_parameters_start),
        reinterpret_cast<std::uintptr_t>(__torque_parameters_size),
    };
    constinit Torque::Parameters boot_parameters{};

    [[nodiscard]] result<> initParameters() {
        if (const auto status = storage.load(boot_parameters);
            status != Torque::ParameterStorage::Status::Ok &&
            status != Torque::ParameterStorage::Status::NotFound) {
            return std::unexpected(
                BootFailure{BootStep::LoadParameters, static_cast<std::int32_t>(status)});
        }
        return {};
    }

    // -------------------------------------------------------------------------
    // Torque sensor & filter module
    // -------------------------------------------------------------------------
    ADS1220 sensor{&hspi1, SensorConfig};
    Torque::FeedbackFilter filter{};
    float torque_bias = 0.0f;
    bool ads_initialized = false;

    [[nodiscard]] result<> initSensor() {
        if (const auto status = sensor.Init(); status != ADS1220::Status::Ok) {
            return std::unexpected(
                BootFailure{BootStep::InitializeAds, static_cast<std::int32_t>(status)});
        }
        ads_initialized = true;
        return {};
    }

    [[nodiscard]] result<> calibrateTorqueBias() {
        const std::uint32_t tick_frequency = osKernelGetTickFreq();
        const std::uint32_t sample_interval = (tick_frequency * 60U + 999U) / 1000U;
        constexpr std::uint32_t ZeroSamples = 32;

        // Preserve the one-second settle; only fresh samples contribute to the zero point.
        if (const auto status = osDelay(tick_frequency); status != osOK) {
            return std::unexpected(BootFailure{BootStep::BiasSettlingDelay, status});
        }
        float zero_sum = 0.0f;
        for (std::uint32_t index = 0; index < ZeroSamples; ++index) {
            if (const auto status = osDelay(sample_interval); status != osOK) {
                return std::unexpected(BootFailure{BootStep::BiasSampleDelay, status});
            }
            if (const auto status = sensor.Update(); status != ADS1220::Status::Ok) {
                return std::unexpected(
                    BootFailure{BootStep::BiasSample, static_cast<std::int32_t>(status)});
            }
            zero_sum += sensor.GetGainVoltage();
        }
        torque_bias = zero_sum / static_cast<float>(ZeroSamples);
        return {};
    }

    void stopSensor() {
        if (ads_initialized) {
            boot_diagnostics.cleanup.power_down_ads = sensor.PowerDown();
        }
    }

    // -------------------------------------------------------------------------
    // On-board ADC module
    // -------------------------------------------------------------------------
    alignas(std::uint32_t) std::array<std::uint16_t, 2> adc_samples{};
    bool adc_dma_attempted = false;

    [[nodiscard]] result<> initAdc() {
        if (const auto status = HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
            status != HAL_OK) {
            return std::unexpected(
                BootFailure{BootStep::CalibrateAdc, static_cast<std::int32_t>(status)});
        }
        // STM32G4 can start conversion even when HAL_DMA_Start_IT fails.
        adc_dma_attempted = true;
        if (const auto status = HAL_ADC_Start_DMA(&hadc2,
                reinterpret_cast<std::uint32_t*>(adc_samples.data()),
                adc_samples.size());
            status != HAL_OK) {
            return std::unexpected(
                BootFailure{BootStep::StartAdcDma, static_cast<std::int32_t>(status)});
        }
        return {};
    }

    void stopAdc() {
        if (adc_dma_attempted) {
            boot_diagnostics.cleanup.stop_adc_dma = HAL_ADC_Stop_DMA(&hadc2);
        }
    }

    // -------------------------------------------------------------------------
    // Host communication module
    // -------------------------------------------------------------------------
    HostCommunication host{&huart3, Control::MaxVoltage};
    bool uart_rx_started = false;

    [[nodiscard]] result<> initHost() {
        if (const auto outcome = host.Init(); !outcome) {
            boot_diagnostics.cleanup.abort_uart_rx = outcome.error().abort_status;
            return std::unexpected(BootFailure{
                BootStep::InitializeHost,
                static_cast<std::int32_t>(outcome.error().hal_status),
                outcome.error().step,
            });
        }
        uart_rx_started = true;
        return {};
    }

    void stopHost() {
        if (uart_rx_started) {
            boot_diagnostics.cleanup.abort_uart_rx = host.abortStartupReceive();
        }
    }

    // -------------------------------------------------------------------------
    // Control & timer callbacks module
    // -------------------------------------------------------------------------
    bool tim2_registered = false;
    bool tim3_registered = false;
    bool tim2_started = false;
    bool tim3_started = false;

    // TIM2 更新中断回调（10 kHz，72 MHz / 36 / 200）：电压内环控制。
    void tim2VoltageCallback(TIM_HandleTypeDef*) {
        const float adc_voltage = adc_samples[1] / AdcMax * AdcReference;
        Control::voltageTick(adc_voltage * (DividerBottom + DividerTop) / DividerBottom);
    }

    // TIM3 更新中断回调（100 Hz，72 MHz / 360 / 2000）：扭矩外环控制。
    void tim3TorqueCallback(TIM_HandleTypeDef*) {
        Control::torqueTick();
    }

    [[nodiscard]] result<> initControl() {
        Control::configure(boot_parameters);
        if (!filter.configure(boot_parameters.process_noise, boot_parameters.measurement_noise)) {
            return std::unexpected(BootFailure{BootStep::ConfigureFilter});
        }
        return {};
    }

    [[nodiscard]] result<> initTimers() {
        if (const auto status =
                HAL_TIM_RegisterCallback(&htim2, HAL_TIM_PERIOD_ELAPSED_CB_ID, tim2VoltageCallback);
            status != HAL_OK) {
            return std::unexpected(
                BootFailure{BootStep::RegisterTim2, static_cast<std::int32_t>(status)});
        }
        tim2_registered = true;
        if (const auto status =
                HAL_TIM_RegisterCallback(&htim3, HAL_TIM_PERIOD_ELAPSED_CB_ID, tim3TorqueCallback);
            status != HAL_OK) {
            return std::unexpected(
                BootFailure{BootStep::RegisterTim3, static_cast<std::int32_t>(status)});
        }
        tim3_registered = true;
        if (const auto status = HAL_TIM_Base_Start_IT(&htim2); status != HAL_OK) {
            return std::unexpected(
                BootFailure{BootStep::StartTim2, static_cast<std::int32_t>(status)});
        }
        tim2_started = true;
        if (const auto status = HAL_TIM_Base_Start_IT(&htim3); status != HAL_OK) {
            return std::unexpected(
                BootFailure{BootStep::StartTim3, static_cast<std::int32_t>(status)});
        }
        tim3_started = true;
        return {};
    }

    void stopTimers() {
        auto& cleanup = boot_diagnostics.cleanup;
        if (tim3_started) {
            cleanup.stop_tim3 = HAL_TIM_Base_Stop_IT(&htim3);
        }
        if (tim2_started) {
            cleanup.stop_tim2 = HAL_TIM_Base_Stop_IT(&htim2);
        }
        if (tim3_registered) {
            cleanup.unregister_tim3 =
                HAL_TIM_UnRegisterCallback(&htim3, HAL_TIM_PERIOD_ELAPSED_CB_ID);
        }
        if (tim2_registered) {
            cleanup.unregister_tim2 =
                HAL_TIM_UnRegisterCallback(&htim2, HAL_TIM_PERIOD_ELAPSED_CB_ID);
        }
    }

    // -------------------------------------------------------------------------
    // Runtime tasks & command orchestration module
    // -------------------------------------------------------------------------
    static_assert(std::atomic<bool>::is_always_lock_free);
    std::atomic<bool> tasks_ready{false};

    constexpr uint32_t TorqueStackBytes = 1024U;
    constexpr uint32_t HostStackBytes = 512U;
    static_assert(TorqueStackBytes % sizeof(StackType_t) == 0);
    static_assert(HostStackBytes % sizeof(StackType_t) == 0);

    alignas(portBYTE_ALIGNMENT) StackType_t torque_stack[TorqueStackBytes / sizeof(StackType_t)];
    alignas(portBYTE_ALIGNMENT) StackType_t host_stack[HostStackBytes / sizeof(StackType_t)];
    alignas(portBYTE_ALIGNMENT) StaticTask_t torque_tcb;
    alignas(portBYTE_ALIGNMENT) StaticTask_t host_tcb;

    constexpr osThreadAttr_t torque_attributes{
        .name = "torque",
        .cb_mem = &torque_tcb,
        .cb_size = sizeof(torque_tcb),
        .stack_mem = torque_stack,
        .stack_size = sizeof(torque_stack),
    };
    constexpr osThreadAttr_t host_attributes{
        .name = "host",
        .cb_mem = &host_tcb,
        .cb_size = sizeof(host_tcb),
        .stack_mem = host_stack,
        .stack_size = sizeof(host_stack),
    };

    using ParameterMember = float Torque::Parameters::*;

    [[nodiscard]] std::optional<ParameterMember> parameterMember(uint32_t id) {
        using Id = host_protocol::ParameterId;
        switch (static_cast<Id>(id)) {
            case Id::Kp:
                return &Torque::Parameters::kp;
            case Id::Ki:
                return &Torque::Parameters::ki;
            case Id::Kd:
                return &Torque::Parameters::kd;
            case Id::ProcessNoise:
                return &Torque::Parameters::process_noise;
            case Id::MeasurementNoise:
                return &Torque::Parameters::measurement_noise;
            case Id::TorqueLimit:
                return &Torque::Parameters::torque_limit;
            default:
                return std::nullopt;
        }
    }

    [[nodiscard]] host_protocol::Response handleCommand(const host_protocol::Command& command) {
        using Type = host_protocol::CommandType;
        using Result = host_protocol::Result;

        if (command.type != Type::GetParameter && command.type != Type::SetParameter &&
            command.type != Type::SaveParameters) {
            return Control::handleCommand(command);
        }

        host_protocol::Response response{
            command.type,
            command.sequence,
            Result::Ok,
            0.0f,
            false,
            false,
        };
        if (command.type == Type::SaveParameters) {
            if (!Control::isOutputStopped()) {
                response.result = Result::OutputActive;
            } else if (const auto saved = storage.save(Control::parameters(), true); !saved) {
                app_diagnostics.last_storage_error = saved.error();
                response.value = static_cast<float>(saved.error().status);
                response.result = Result::StorageError;
            }
        } else {
            const auto member = parameterMember(command.argument);
            if (!member) {
                response.result = Result::InvalidValue;
            } else if (command.type == Type::GetParameter) {
                response.value = Control::parameters().*(*member);
            } else {
                const auto& current = Control::parameters();
                auto next = current;
                next.*(*member) = command.value;
                const bool noise_changed = next.process_noise != current.process_noise ||
                                           next.measurement_noise != current.measurement_noise;
                if (!Torque::isValid(next) ||
                    (noise_changed &&
                        !filter.configure(next.process_noise, next.measurement_noise))) {
                    response.result = Result::InvalidValue;
                } else {
                    Control::applyParameters(next);
                    response.value = command.value;
                }
            }
        }

        const auto flags = Control::flags();
        response.torque_enabled = flags.torque_enabled;
        response.feedback_valid = flags.feedback_valid;
        return response;
    }

    void sampleOnce() {
        if (const auto command = host.takeCommand()) {
            // The one response slot stays reserved until DMA accepts the reply.
            const auto response = handleCommand(*command);
            if (const auto published = host.publishResponse(response); !published) {
                app_diagnostics.last_publish_error = published.error();
            }
        }
        app_diagnostics.auxiliary_voltage = adc_samples[0] / AdcMax * AdcReference;

        const auto status = sensor.Update();
        if (status == ADS1220::Status::Ok) {
            const float signed_torque =
                (sensor.GetGainVoltage() - torque_bias) / TorqueVoltageRange * TorqueRange;
            float filtered;
            if (filter.update(signed_torque, filtered)) {
                Control::updateTorqueFeedback(filtered);
            } else {
                app_diagnostics.filter_fault = true;
                Control::invalidateTorqueFeedback();
            }
        } else if (status != ADS1220::Status::NotReady) {
            app_diagnostics.last_sensor_error = status;
            Control::invalidateTorqueFeedback();
        }
    }

    void sampleTask(void*) {
        // Init has higher priority. A task left after failed rollback still cannot run.
        if (!tasks_ready.load(std::memory_order_acquire)) {
            osThreadExit();
        }
        for (;;) {
            sampleOnce();
            osDelay(1);
        }
    }

    void transmitTask(void*) {
        if (!tasks_ready.load(std::memory_order_acquire)) {
            osThreadExit();
        }
        for (;;) {
            // At 1 kHz the sender runs every 10 ms; responses take priority over telemetry.
            osDelay(10);
            const auto outcome =
                host.hasPendingResponse()
                    ? host.sendPendingResponse()
                    : host.SendFeedback(Control::voltageFeedback(), Control::torqueFeedback());
            if (!outcome) {
                app_diagnostics.last_tx_error = outcome.error();
            }
        }
    }

    [[nodiscard]] result<> initTasks() {
        const auto sample = osThreadNew(sampleTask, nullptr, &torque_attributes);
        if (sample == nullptr) {
            return std::unexpected(BootFailure{BootStep::CreateTorqueTask});
        }
        if (osThreadNew(transmitTask, nullptr, &host_attributes) == nullptr) {
            boot_diagnostics.cleanup.terminate_torque = osThreadTerminate(sample);
            return std::unexpected(BootFailure{BootStep::CreateHostTask});
        }
        return {};
    }

    // -------------------------------------------------------------------------
    // Boot fault handling & rollback helpers
    // -------------------------------------------------------------------------
    [[nodiscard]] bool tryInit(result<> (*step)()) {
        if (const auto outcome = step(); !outcome) {
            boot_diagnostics.failure = outcome.error();
            return false;
        }
        return true;
    }

    void rollback() {
        // No task has been released, so PWM has not been enabled even if rollback fails.
        stopTimers();
        stopHost();
        stopAdc();
        stopSensor();
    }

    std::uint8_t cleanupMask(const BootCleanup& cleanup) {
        return static_cast<std::uint8_t>(
            ((cleanup.terminate_torque != osOK) << 0U) | ((cleanup.stop_tim3 != HAL_OK) << 1U) |
            ((cleanup.stop_tim2 != HAL_OK) << 2U) | ((cleanup.unregister_tim3 != HAL_OK) << 3U) |
            ((cleanup.unregister_tim2 != HAL_OK) << 4U) |
            ((cleanup.abort_uart_rx != HAL_OK) << 5U) | ((cleanup.stop_adc_dma != HAL_OK) << 6U) |
            ((cleanup.power_down_ads != ADS1220::Status::Ok) << 7U));
    }

    void reportBootFault() {
        const auto& failure = boot_diagnostics.failure;
        host_protocol::Frame frame;
        host_protocol::encodeBootFault(failure.step,
            static_cast<std::uint8_t>(failure.uart_step),
            cleanupMask(boot_diagnostics.cleanup),
            failure.status,
            frame);
        const auto interval = osKernelGetTickFreq();

        // CubeMX has initialized USART3. No application TX task is allowed to run, so
        // polling TX is independent of the driver's RX state and DMA callbacks.
        for (;;) {
            boot_diagnostics.report_status =
                HAL_UART_Transmit(&huart3, frame.data(), frame.size(), 20U);
            // Repeat for an operator who connects after the failure. Never spin if delay fails.
            if (osDelay(interval) != osOK) {
                return;
            }
        }
    }
} // namespace

extern "C" void Init(void*) {
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);

    const bool ready = tryInit(initParameters) && tryInit(initSensor) && tryInit(initAdc) &&
                       tryInit(calibrateTorqueBias) && tryInit(initHost) && tryInit(initControl) &&
                       tryInit(initTimers) && tryInit(initTasks);

    if (ready) {
        tasks_ready.store(true, std::memory_order_release);
    } else {
        rollback();
        reportBootFault();
    }
    osThreadExit();
}
