#include "app.hpp"

#include "ADS1220/ADS1220.hpp"
#include "HostCommunication/HostCommands.hpp"
#include "HostCommunication/HostCommunication.hpp"
#include "control/MotorControl.hpp"
#include "parameters/ParameterStorage.hpp"
#include "parameters/Tuning.hpp"
#include "torque/TorqueSensor.hpp"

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
    };
} // namespace

// Stable debugger symbols; not part of the runtime API.
extern "C" {
    constinit BootDiagnostics boot_diagnostics{};
    constinit AppDiagnostics app_diagnostics{};
}

namespace {
    // Each startup step registers the undo action for a resource right after acquiring it.
    // On failure the actions run in reverse order, so only acquired resources are released.
    class StartupCleanup final {
    public:
        using Action = void (*)();

        void push(Action action) {
            // Capacity covers every registration below; raise it when adding a step.
            if (count_ < actions_.size()) {
                actions_[count_++] = action;
            }
        }

        void run() {
            while (count_ > 0) {
                actions_[--count_]();
            }
        }

    private:
        std::array<Action, 8> actions_{};
        std::size_t count_ = 0;
    };

    constinit StartupCleanup startup_cleanup{};

    // -------------------------------------------------------------------------
    // Torque sensor module
    // -------------------------------------------------------------------------
    Torque::TorqueSensor torque_sensor{&hspi1, SensorConfig};

    // Map the sensor's own failure stage to the stable boot-fault wire identifier.
    [[nodiscard]] BootFailure sensorBootFailure(const Torque::TorqueSensor::Error& error) {
        using Stage = Torque::TorqueSensor::Stage;
        switch (error.stage) {
            case Stage::Init:
                return {BootStep::InitializeAds, error.status};
            case Stage::SettleDelay:
                return {BootStep::BiasSettlingDelay, error.status};
            case Stage::SampleDelay:
                return {BootStep::BiasSampleDelay, error.status};
            case Stage::Sample:
            case Stage::Filter:
                break;
        }
        return {BootStep::BiasSample, error.status};
    }

    [[nodiscard]] result<> initSensor() {
        if (const auto outcome = torque_sensor.init(); !outcome) {
            return std::unexpected(sensorBootFailure(outcome.error()));
        }
        startup_cleanup.push(
            [] { boot_diagnostics.cleanup.power_down_ads = torque_sensor.powerDown(); });
        return {};
    }

    [[nodiscard]] result<> calibrateTorqueBias() {
        if (const auto outcome = torque_sensor.calibrateZero(); !outcome) {
            return std::unexpected(sensorBootFailure(outcome.error()));
        }
        return {};
    }

    // -------------------------------------------------------------------------
    // On-board ADC module
    // -------------------------------------------------------------------------
    alignas(std::uint32_t) std::array<std::uint16_t, 2> adc_samples{};

    [[nodiscard]] result<> initAdc() {
        if (const auto status = HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
            status != HAL_OK) {
            return std::unexpected(
                BootFailure{BootStep::CalibrateAdc, static_cast<std::int32_t>(status)});
        }
        // STM32G4 can start conversion even when HAL_DMA_Start_IT fails, so register the
        // stop before attempting the start.
        startup_cleanup.push(
            [] { boot_diagnostics.cleanup.stop_adc_dma = HAL_ADC_Stop_DMA(&hadc2); });
        if (const auto status = HAL_ADC_Start_DMA(&hadc2,
                reinterpret_cast<std::uint32_t*>(adc_samples.data()),
                adc_samples.size());
            status != HAL_OK) {
            return std::unexpected(
                BootFailure{BootStep::StartAdcDma, static_cast<std::int32_t>(status)});
        }
        return {};
    }

    // -------------------------------------------------------------------------
    // Host communication module
    // -------------------------------------------------------------------------
    HostCommunication host{&huart3, MotorControl::MaxVoltage};

    [[nodiscard]] result<> initHost() {
        if (const auto outcome = host.Init(); !outcome) {
            boot_diagnostics.cleanup.abort_uart_rx = outcome.error().abort_status;
            return std::unexpected(BootFailure{
                BootStep::InitializeHost,
                static_cast<std::int32_t>(outcome.error().hal_status),
                outcome.error().step,
            });
        }
        startup_cleanup.push(
            [] { boot_diagnostics.cleanup.abort_uart_rx = host.abortStartupReceive(); });
        return {};
    }

    // -------------------------------------------------------------------------
    // Control & timer callbacks module
    // -------------------------------------------------------------------------
    // PWM output: TIM1 CH1 (PA8), 20 kHz carrier.
    MotorControl motor_control{&htim1, TIM_CHANNEL_1};

    // TIM2 更新中断回调（10 kHz，72 MHz / 36 / 200）：电压内环控制。
    void tim2VoltageCallback(TIM_HandleTypeDef*) {
        const float adc_voltage = adc_samples[1] / AdcMax * AdcReference;
        motor_control.voltageTick(adc_voltage * (DividerBottom + DividerTop) / DividerBottom);
    }

    // TIM3 更新中断回调（100 Hz，72 MHz / 360 / 2000）：扭矩外环控制。
    void tim3TorqueCallback(TIM_HandleTypeDef*) {
        motor_control.torqueTick();
    }

    // -------------------------------------------------------------------------
    // Parameters module
    // -------------------------------------------------------------------------
    // Linker-reserved last two Flash pages; the storage verifies the layout itself.
    Torque::ParameterStorage storage{
        reinterpret_cast<std::uintptr_t>(__torque_parameters_start),
        reinterpret_cast<std::uintptr_t>(__torque_parameters_size),
    };
    Torque::Tuning tuning{storage, motor_control, torque_sensor};

    [[nodiscard]] result<> initParameters() {
        if (const auto loaded = tuning.load(); !loaded) {
            return std::unexpected(
                BootFailure{BootStep::LoadParameters, static_cast<std::int32_t>(loaded.error())});
        }
        return {};
    }

    [[nodiscard]] result<> initControl() {
        if (const auto configured = tuning.configure(); !configured) {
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
        startup_cleanup.push([] {
            boot_diagnostics.cleanup.unregister_tim2 =
                HAL_TIM_UnRegisterCallback(&htim2, HAL_TIM_PERIOD_ELAPSED_CB_ID);
        });
        if (const auto status =
                HAL_TIM_RegisterCallback(&htim3, HAL_TIM_PERIOD_ELAPSED_CB_ID, tim3TorqueCallback);
            status != HAL_OK) {
            return std::unexpected(
                BootFailure{BootStep::RegisterTim3, static_cast<std::int32_t>(status)});
        }
        startup_cleanup.push([] {
            boot_diagnostics.cleanup.unregister_tim3 =
                HAL_TIM_UnRegisterCallback(&htim3, HAL_TIM_PERIOD_ELAPSED_CB_ID);
        });
        if (const auto status = HAL_TIM_Base_Start_IT(&htim2); status != HAL_OK) {
            return std::unexpected(
                BootFailure{BootStep::StartTim2, static_cast<std::int32_t>(status)});
        }
        startup_cleanup.push(
            [] { boot_diagnostics.cleanup.stop_tim2 = HAL_TIM_Base_Stop_IT(&htim2); });
        if (const auto status = HAL_TIM_Base_Start_IT(&htim3); status != HAL_OK) {
            return std::unexpected(
                BootFailure{BootStep::StartTim3, static_cast<std::int32_t>(status)});
        }
        startup_cleanup.push(
            [] { boot_diagnostics.cleanup.stop_tim3 = HAL_TIM_Base_Stop_IT(&htim3); });
        return {};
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

    HostCommands commands{motor_control, tuning};

    void sampleOnce() {
        if (const auto command = host.takeCommand()) {
            // The one response slot stays reserved until DMA accepts the reply.
            const auto response = commands.handle(*command);
            if (const auto published = host.publishResponse(response); !published) {
                app_diagnostics.last_publish_error = published.error();
            }
        }
        app_diagnostics.auxiliary_voltage = adc_samples[0] / AdcMax * AdcReference;

        // SPI, conversion and filter faults stop the torque loop; manual voltage is unaffected.
        if (const auto sample = torque_sensor.poll(); !sample) {
            motor_control.invalidateTorqueFeedback();
        } else if (*sample) {
            motor_control.updateTorqueFeedback(**sample);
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
            const auto outcome = host.hasPendingResponse()
                                     ? host.sendPendingResponse()
                                     : host.SendFeedback(motor_control.voltageFeedback(),
                                           motor_control.torqueFeedback());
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
    // Startup sequence
    // -------------------------------------------------------------------------
    // Run in order; the first failure stops the sequence. Order matters: the zero point needs
    // the sensor, and the timers must not start before the PID and filter are configured.
    constexpr std::array<result<> (*)(), 8> StartupSteps{
        initParameters,
        initSensor,
        initAdc,
        calibrateTorqueBias,
        initHost,
        initControl,
        initTimers,
        initTasks,
    };

    // -------------------------------------------------------------------------
    // Boot fault reporting
    // -------------------------------------------------------------------------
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

    for (const auto step : StartupSteps) {
        if (const auto outcome = step(); !outcome) {
            boot_diagnostics.failure = outcome.error();
            // No task has been released, so PWM has not been enabled even if rollback fails.
            startup_cleanup.run();
            reportBootFault();
            osThreadExit();
        }
    }
    tasks_ready.store(true, std::memory_order_release);
    osThreadExit();
}
