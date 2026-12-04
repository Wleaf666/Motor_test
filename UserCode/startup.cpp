#include "app.hpp"
#include "control.hpp"
#include "tasks.hpp"

#include "adc.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include <result/result.hpp>

extern "C" std::uint8_t __torque_parameters_start[];
extern "C" std::uint8_t __torque_parameters_size[];

namespace {
    using host_protocol::BootStep;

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

    struct BootProgress {
        Torque::Parameters parameters{};
        bool ads_initialized = false;
        bool adc_dma_attempted = false;
        bool uart_rx_started = false;
        bool tim2_registered = false;
        bool tim3_registered = false;
        bool tim2_started = false;
        bool tim3_started = false;
    };

    // Construction only binds handles and storage. Hardware access starts in Init.
    AppRuntime runtime{hspi1, huart3, reinterpret_cast<std::uintptr_t>(__torque_parameters_start),
        reinterpret_cast<std::uintptr_t>(__torque_parameters_size)};
}

// Stable debugger symbol; not part of the runtime API.
extern "C" {
    constinit BootDiagnostics boot_diagnostics{};
}

namespace {
    [[nodiscard]] result<> loadParameters(BootProgress& progress) {
        if (const auto status = runtime.parameterStorage().load(progress.parameters);
            status != Torque::ParameterStorage::Status::Ok &&
            status != Torque::ParameterStorage::Status::NotFound) {
            return std::unexpected(BootFailure{BootStep::LoadParameters,
                static_cast<std::int32_t>(status)});
        }
        return {};
    }

    [[nodiscard]] result<> startSensor(BootProgress& progress) {
        if (const auto status = runtime.sensor().Init(); status != ADS1220::Status::Ok) {
            return std::unexpected(BootFailure{BootStep::InitializeAds,
                static_cast<std::int32_t>(status)});
        }
        progress.ads_initialized = true;
        return {};
    }

    [[nodiscard]] result<> startAdc(BootProgress& progress) {
        if (const auto status = HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
            status != HAL_OK) {
            return std::unexpected(BootFailure{BootStep::CalibrateAdc,
                static_cast<std::int32_t>(status)});
        }
        // STM32G4 can start conversion even when HAL_DMA_Start_IT fails.
        progress.adc_dma_attempted = true;
        auto& samples = runtime.adcSamples();
        if (const auto status = HAL_ADC_Start_DMA(&hadc2,
                reinterpret_cast<std::uint32_t*>(samples.data()), samples.size());
            status != HAL_OK) {
            return std::unexpected(BootFailure{BootStep::StartAdcDma,
                static_cast<std::int32_t>(status)});
        }
        return {};
    }

    [[nodiscard]] result<float> getBias(ADS1220& sensor) {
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
                return std::unexpected(BootFailure{BootStep::BiasSample,
                    static_cast<std::int32_t>(status)});
            }
            zero_sum += sensor.GetGainVoltage();
        }
        return zero_sum / static_cast<float>(ZeroSamples);
    }

    [[nodiscard]] result<> measureBias(BootProgress&) {
        const auto bias = getBias(runtime.sensor());
        if (!bias) {
            return std::unexpected(bias.error());
        }
        runtime.setTorqueBias(*bias);
        return {};
    }

    [[nodiscard]] result<> startHost(BootProgress& progress) {
        if (const auto host = runtime.host().Init(); !host) {
            boot_diagnostics.cleanup.abort_uart_rx = host.error().abort_status;
            return std::unexpected(BootFailure{BootStep::InitializeHost,
                static_cast<std::int32_t>(host.error().hal_status), host.error().step});
        }
        progress.uart_rx_started = true;
        return {};
    }

    void voltageTimer(TIM_HandleTypeDef*) { runtime.voltageTick(); }
    void torqueTimer(TIM_HandleTypeDef*) { Control::torqueTick(); }

    [[nodiscard]] result<> startTimers(BootProgress& progress) {
        if (const auto status =
                HAL_TIM_RegisterCallback(&htim2, HAL_TIM_PERIOD_ELAPSED_CB_ID, voltageTimer);
            status != HAL_OK) {
            return std::unexpected(BootFailure{BootStep::RegisterTim2,
                static_cast<std::int32_t>(status)});
        }
        progress.tim2_registered = true;
        if (const auto status =
                HAL_TIM_RegisterCallback(&htim3, HAL_TIM_PERIOD_ELAPSED_CB_ID, torqueTimer);
            status != HAL_OK) {
            return std::unexpected(BootFailure{BootStep::RegisterTim3,
                static_cast<std::int32_t>(status)});
        }
        progress.tim3_registered = true;
        if (const auto status = HAL_TIM_Base_Start_IT(&htim2); status != HAL_OK) {
            return std::unexpected(BootFailure{BootStep::StartTim2,
                static_cast<std::int32_t>(status)});
        }
        progress.tim2_started = true;
        if (const auto status = HAL_TIM_Base_Start_IT(&htim3); status != HAL_OK) {
            return std::unexpected(BootFailure{BootStep::StartTim3,
                static_cast<std::int32_t>(status)});
        }
        progress.tim3_started = true;
        return {};
    }

    [[nodiscard]] result<> startControl(BootProgress& progress) {
        Control::configure(progress.parameters);
        if (!runtime.configureFilter(progress.parameters)) {
            return std::unexpected(BootFailure{BootStep::ConfigureFilter});
        }
        return startTimers(progress);
    }

    [[nodiscard]] result<> startTasks(BootProgress&) {
        if (const auto tasks = Tasks::init(runtime); !tasks) {
            boot_diagnostics.cleanup.terminate_torque = tasks.error().terminate_status;
            return std::unexpected(
                BootFailure{tasks.error().task == Tasks::Task::Torque ? BootStep::CreateTorqueTask
                                                                      : BootStep::CreateHostTask});
        }
        return {};
    }

    [[nodiscard]] result<> startApplication(BootProgress& progress) {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
        // Keep one step result live on the 512-byte Init stack, even in Debug.
        static constexpr auto steps = {loadParameters, startSensor, startAdc, measureBias,
            startHost, startControl, startTasks};
        for (const auto step : steps) {
            if (auto outcome = step(progress); !outcome) {
                return outcome;
            }
        }
        return {};
    }

    void rollback(BootProgress const& progress) {
        auto& cleanup = boot_diagnostics.cleanup;
        // No task has been released, so PWM has not been enabled even if rollback fails.
        if (progress.tim3_started) {
            cleanup.stop_tim3 = HAL_TIM_Base_Stop_IT(&htim3);
        }
        if (progress.tim2_started) {
            cleanup.stop_tim2 = HAL_TIM_Base_Stop_IT(&htim2);
        }
        if (progress.tim3_registered) {
            cleanup.unregister_tim3 = HAL_TIM_UnRegisterCallback(&htim3, HAL_TIM_PERIOD_ELAPSED_CB_ID);
        }
        if (progress.tim2_registered) {
            cleanup.unregister_tim2 = HAL_TIM_UnRegisterCallback(&htim2, HAL_TIM_PERIOD_ELAPSED_CB_ID);
        }
        if (progress.uart_rx_started) {
            cleanup.abort_uart_rx = runtime.host().abortStartupReceive();
        }
        if (progress.adc_dma_attempted) {
            cleanup.stop_adc_dma = HAL_ADC_Stop_DMA(&hadc2);
        }
        if (progress.ads_initialized) {
            cleanup.power_down_ads = runtime.sensor().PowerDown();
        }
    }

    std::uint8_t cleanupMask(const BootCleanup& cleanup) {
        return static_cast<std::uint8_t>(
            ((cleanup.terminate_torque != osOK) << 0U) |
            ((cleanup.stop_tim3 != HAL_OK) << 1U) |
            ((cleanup.stop_tim2 != HAL_OK) << 2U) |
            ((cleanup.unregister_tim3 != HAL_OK) << 3U) |
            ((cleanup.unregister_tim2 != HAL_OK) << 4U) |
            ((cleanup.abort_uart_rx != HAL_OK) << 5U) |
            ((cleanup.stop_adc_dma != HAL_OK) << 6U) |
            ((cleanup.power_down_ads != ADS1220::Status::Ok) << 7U));
    }

    [[noreturn]] void reportBootFault() {
        const auto& failure = boot_diagnostics.failure;
        host_protocol::Frame frame;
        host_protocol::encodeBootFault(failure.step, static_cast<std::uint8_t>(failure.uart_step),
            cleanupMask(boot_diagnostics.cleanup), failure.status, frame);
        const auto interval = osKernelGetTickFreq();

        // CubeMX has initialized USART3. No application TX task is allowed to run, so
        // polling TX is independent of the driver's RX state and DMA callbacks.
        for (;;) {
            boot_diagnostics.report_status = HAL_UART_Transmit(&huart3, frame.data(), frame.size(), 20U);
            // Repeat for an operator who connects after the failure. Never spin if delay fails.
            if (osDelay(interval) != osOK) {
                osThreadExit();
            }
        }
    }
}

extern "C" void Init(void*) {
    // Single boot pass. Keep the loaded parameters off the small Init task stack.
    static constinit BootProgress progress;
    if (const auto outcome = startApplication(progress); !outcome) {
        boot_diagnostics.failure = outcome.error();
        rollback(progress);
        reportBootFault();
    }
    runtime.releaseTasks();
    osThreadExit();
}
