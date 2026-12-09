// Application entry: assembles the modules, binds them to this board's peripherals and decides
// which context runs what. Control, measurement and command rules live in the modules.

#include "app.hpp"

#include "ADS1220/ADS1220.hpp"
#include "HostCommunication/HostCommands.hpp"
#include "HostCommunication/HostCommunication.hpp"
#include "boot/Startup.hpp"
#include "control/MotorControl.hpp"
#include "parameters/ParameterStorage.hpp"
#include "parameters/Tuning.hpp"
#include "torque/TorqueSensor.hpp"
#include "voltage/VoltageSensor.hpp"

#include "FreeRTOS.h"
#include "adc.h"
#include "cmsis_os2.h"
#include "spi.h"
#include "task.h"
#include "tim.h"
#include "usart.h"
#include <array>
#include <atomic>
#include <cstdint>
#include <optional>

extern "C" std::uint8_t __torque_parameters_start[];
extern "C" std::uint8_t __torque_parameters_size[];

namespace {
    using host_protocol::BootStep;

    // Last runtime faults remain visible in the debugger across later successful cycles.
    struct AppDiagnostics {
        float auxiliary_voltage = 5.0f;
        std::optional<HostCommunication::PublishError> last_publish_error;
        std::optional<HostCommunication::TxError> last_tx_error;
    };
} // namespace

// Stable debugger symbol; not part of the runtime API.
extern "C" {
    constinit AppDiagnostics app_diagnostics{};
}

namespace {
    // -------------------------------------------------------------------------
    // Modules bound to this board
    // -------------------------------------------------------------------------
    // ADS1220 on SPI1: AIN0-AIN1, gain 128, external 5 V reference.
    Torque::TorqueSensor torque_sensor{&hspi1,
        {
            .data_rate = ADS1220::DataRate::Normal20,
            .filter = ADS1220::FirFilter::Reject50And60,
        }};

    // ADC2 scan: rank 1 PB2 auxiliary, rank 2 PB15 output divider 82 k / 10 k.
    VoltageSensor voltage_sensor{&hadc2,
        {
            .reference = 3.3f,
            .divider_top = 82.0f,
            .divider_bottom = 10.0f,
        }};

    // PWM output: TIM1 CH1 (PA8), 20 kHz carrier.
    MotorControl motor_control{&htim1, TIM_CHANNEL_1};

    // Host link: USART3, 115200 8N1, RX/TX DMA.
    HostCommunication host{&huart3, MotorControl::MaxVoltage};

    // Linker-reserved last two Flash pages; the storage verifies the layout itself.
    Torque::ParameterStorage storage{
        reinterpret_cast<std::uintptr_t>(__torque_parameters_start),
        reinterpret_cast<std::uintptr_t>(__torque_parameters_size),
    };
    Torque::Tuning tuning{storage, motor_control, torque_sensor};
    HostCommands commands{motor_control, tuning};

    // -------------------------------------------------------------------------
    // Timer interrupts
    // -------------------------------------------------------------------------
    // TIM2 更新中断回调（10 kHz，72 MHz / 36 / 200）：电压内环控制。
    void tim2VoltageCallback(TIM_HandleTypeDef*) {
        motor_control.voltageTick(voltage_sensor.outputVoltage());
    }

    // TIM3 更新中断回调（100 Hz，72 MHz / 360 / 2000）：扭矩外环控制。
    void tim3TorqueCallback(TIM_HandleTypeDef*) {
        motor_control.torqueTick();
    }

    // -------------------------------------------------------------------------
    // Tasks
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

    void sampleOnce() {
        if (const auto command = host.takeCommand()) {
            // The one response slot stays reserved until DMA accepts the reply.
            const auto response = commands.handle(*command);
            if (const auto published = host.publishResponse(response); !published) {
                app_diagnostics.last_publish_error = published.error();
            }
        }
        app_diagnostics.auxiliary_voltage = voltage_sensor.auxiliaryVoltage();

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

    // -------------------------------------------------------------------------
    // Startup steps: each acquires one group of resources and registers their undo actions
    // -------------------------------------------------------------------------
    [[nodiscard]] boot::result<> initParameters() {
        if (const auto loaded = tuning.load(); !loaded) {
            return boot::fail(BootStep::LoadParameters, static_cast<std::int32_t>(loaded.error()));
        }
        return {};
    }

    [[nodiscard]] boot::result<> initSensor() {
        if (const auto outcome = torque_sensor.init(); !outcome) {
            return boot::fail(outcome.error());
        }
        boot::onRollback(
            [] { boot_diagnostics.cleanup.power_down_ads = torque_sensor.powerDown(); });
        return {};
    }

    [[nodiscard]] boot::result<> initAdc() {
        if (const auto status = voltage_sensor.calibrate(); status != HAL_OK) {
            return boot::fail(BootStep::CalibrateAdc, status);
        }
        // STM32G4 can start conversion even when the DMA start fails, so register the stop
        // before attempting the start.
        boot::onRollback([] { boot_diagnostics.cleanup.stop_adc_dma = voltage_sensor.stop(); });
        if (const auto status = voltage_sensor.start(); status != HAL_OK) {
            return boot::fail(BootStep::StartAdcDma, status);
        }
        return {};
    }

    // Blocks about 3 s; the sensor must be unloaded.
    [[nodiscard]] boot::result<> calibrateTorqueZero() {
        if (const auto outcome = torque_sensor.calibrateZero(); !outcome) {
            return boot::fail(outcome.error());
        }
        return {};
    }

    [[nodiscard]] boot::result<> initHost() {
        if (const auto outcome = host.Init(); !outcome) {
            boot_diagnostics.cleanup.abort_uart_rx = outcome.error().abort_status;
            return std::unexpected(boot::Failure{
                BootStep::InitializeHost,
                outcome.error().hal_status,
                outcome.error().step,
            });
        }
        boot::onRollback(
            [] { boot_diagnostics.cleanup.abort_uart_rx = host.abortStartupReceive(); });
        return {};
    }

    [[nodiscard]] boot::result<> initControl() {
        if (const auto configured = tuning.configure(); !configured) {
            return boot::fail(BootStep::ConfigureFilter);
        }
        return {};
    }

    [[nodiscard]] boot::result<> initTimers() {
        if (const auto status =
                HAL_TIM_RegisterCallback(&htim2, HAL_TIM_PERIOD_ELAPSED_CB_ID, tim2VoltageCallback);
            status != HAL_OK) {
            return boot::fail(BootStep::RegisterTim2, status);
        }
        boot::onRollback([] {
            boot_diagnostics.cleanup.unregister_tim2 =
                HAL_TIM_UnRegisterCallback(&htim2, HAL_TIM_PERIOD_ELAPSED_CB_ID);
        });
        if (const auto status =
                HAL_TIM_RegisterCallback(&htim3, HAL_TIM_PERIOD_ELAPSED_CB_ID, tim3TorqueCallback);
            status != HAL_OK) {
            return boot::fail(BootStep::RegisterTim3, status);
        }
        boot::onRollback([] {
            boot_diagnostics.cleanup.unregister_tim3 =
                HAL_TIM_UnRegisterCallback(&htim3, HAL_TIM_PERIOD_ELAPSED_CB_ID);
        });
        if (const auto status = HAL_TIM_Base_Start_IT(&htim2); status != HAL_OK) {
            return boot::fail(BootStep::StartTim2, status);
        }
        boot::onRollback([] { boot_diagnostics.cleanup.stop_tim2 = HAL_TIM_Base_Stop_IT(&htim2); });
        if (const auto status = HAL_TIM_Base_Start_IT(&htim3); status != HAL_OK) {
            return boot::fail(BootStep::StartTim3, status);
        }
        boot::onRollback([] { boot_diagnostics.cleanup.stop_tim3 = HAL_TIM_Base_Stop_IT(&htim3); });
        return {};
    }

    [[nodiscard]] boot::result<> initTasks() {
        const auto sample = osThreadNew(sampleTask, nullptr, &torque_attributes);
        if (sample == nullptr) {
            return boot::fail(BootStep::CreateTorqueTask);
        }
        if (osThreadNew(transmitTask, nullptr, &host_attributes) == nullptr) {
            boot_diagnostics.cleanup.terminate_torque = osThreadTerminate(sample);
            return boot::fail(BootStep::CreateHostTask);
        }
        return {};
    }

    // Run in order; the first failure stops the sequence. Order matters: the zero point needs
    // the sensor, and the timers must not start before the PID and filter are configured.
    constexpr std::array<boot::result<> (*)(), 8> StartupSteps{
        initParameters,
        initSensor,
        initAdc,
        calibrateTorqueZero,
        initHost,
        initControl,
        initTimers,
        initTasks,
    };
} // namespace

extern "C" void Init(void*) {
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);

    for (const auto step : StartupSteps) {
        if (const auto outcome = step(); !outcome) {
            // No task has been released, so PWM has not been enabled even if rollback fails.
            boot::handleFailure(outcome.error(), &huart3);
            osThreadExit();
        }
    }
    tasks_ready.store(true, std::memory_order_release);
    osThreadExit();
}
