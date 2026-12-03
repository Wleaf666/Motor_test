#include "cmsis_os2.h"
#include "adc.h"
#include "tim.h"
#include "algorithm"
#include "spi.h"
#include "usart.h"
#include <atomic>
#include <expected>

#include "pid_motor.hpp"

#include "ADS1220/ADS1220.hpp"
#include "HostCommunication/HostCommunication.hpp"
#include "parameters/ParameterStorage.hpp"
#include "torque/FeedbackFilter.hpp"
#include "control.hpp"
#include "tasks.hpp"

constexpr float V_in        = 24.0;
constexpr float PWM_CNT_MAX = 3599 * 0.9;
constexpr float Vref        = 3.3f;

constexpr int Rtop    = 82;
constexpr int Rbottom = 10;

constexpr float MAX_VOUT = 18.0;
constexpr float ADC_MAX  = 4095.0f;

alignas(uint32_t) uint16_t ADC_Value[2];

// 任务与定时器 ISR 之间使用无锁原子量，不依赖 volatile 进行同步。
static_assert(std::atomic<float>::is_always_lock_free);
std::atomic<float> V_target{ 0.0f };

PIDMotor*                 V_pid             = nullptr;
ADS1220*                  ADS1220_          = nullptr;
HostCommunication*        Host_             = nullptr;
PIDMotor*                 torque_pid        = nullptr;
Torque::FeedbackFilter*   torque_filter     = nullptr;
Torque::ParameterStorage* parameter_storage = nullptr;

std::atomic<float> Torque_feedback{ 0.0f };
std::atomic<bool>  output_running{ false };
Torque::Parameters torque_parameters{};
float              torque_target         = 0.0f;
bool               torque_enabled        = false;
bool               torque_feedback_valid = false;
bool               output_stopped        = true;
extern "C" uint8_t __torque_parameters_start[];
extern "C" uint8_t __torque_parameters_size[];
PIDMotor::Config   V_cfg = { .Kp = 5000.0, .Ki = 20.0, .Kd = 0.0, .abs_output_max = PWM_CNT_MAX };

namespace Startup
{
enum class BootStep : uint8_t
{
    None,
    LoadParameters,
    InitializeAds,
    CalibrateAdc,
    StartAdcDma,
    BiasSettlingDelay,
    BiasSampleDelay,
    BiasSample,
    InitializeHost,
    ConfigureFilter,
    RegisterTim2,
    RegisterTim3,
    StartTim2,
    StartTim3,
    CreateTorqueTask,
    CreateHostTask,
};

struct BootFailure
{
    BootStep step = BootStep::None;
    // The stage identifies the domain; keep its exact numeric code for the debugger.
    int32_t                     status    = 0;
    HostCommunication::InitStep uart_step = HostCommunication::InitStep::None;
};

struct BootCleanup
{
    osStatus_t        terminate_torque = osOK;
    HAL_StatusTypeDef stop_tim3        = HAL_OK;
    HAL_StatusTypeDef stop_tim2        = HAL_OK;
    HAL_StatusTypeDef unregister_tim3  = HAL_OK;
    HAL_StatusTypeDef unregister_tim2  = HAL_OK;
    HAL_StatusTypeDef abort_uart_rx    = HAL_OK;
    HAL_StatusTypeDef stop_adc_dma     = HAL_OK;
    ADS1220::Status   power_down_ads   = ADS1220::Status::Ok;
};

// Debugger-visible even when the UART could not start. Cleanup never replaces the primary cause.
struct BootDiagnostics
{
    BootFailure failure;
    BootCleanup cleanup;
} boot_diagnostics{};

static_assert(std::atomic<bool>::is_always_lock_free);
static std::atomic<bool> boot_ready{ false };

struct BootProgress
{
    bool ads_initialized   = false;
    bool adc_dma_attempted = false;
    bool uart_rx_started   = false;
    bool tim2_registered   = false;
    bool tim3_registered   = false;
    bool tim2_started      = false;
    bool tim3_started      = false;
};

[[nodiscard]] static std::expected<void, BootFailure> ADC_init(BootProgress& progress)
{
    if (const auto status = HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED); status != HAL_OK)
    {
        return std::unexpected(BootFailure{ BootStep::CalibrateAdc, static_cast<int32_t>(status) });
    }
    // STM32G4 can start conversion even when HAL_DMA_Start_IT fails.
    progress.adc_dma_attempted = true;
    if (const auto status = HAL_ADC_Start_DMA(&hadc2, reinterpret_cast<uint32_t*>(ADC_Value), 2);
        status != HAL_OK)
    {
        return std::unexpected(BootFailure{ BootStep::StartAdcDma, static_cast<int32_t>(status) });
    }
    return {};
}

[[nodiscard]] static bool PID_init()
{
    V_pid      = new PIDMotor(V_cfg);
    torque_pid = new PIDMotor(
            { torque_parameters.kp, torque_parameters.ki, torque_parameters.kd, MAX_VOUT });
    torque_filter = new Torque::FeedbackFilter;
    return torque_filter->configure(torque_parameters.process_noise,
                                    torque_parameters.measurement_noise);
}
} // namespace Startup

float              adc_V;
std::atomic<float> V_feedback{ 0.0f };
float              output;
float              pwm_output;

void TIM2_Vout_pid_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
    (void)htim;
    int32_t raw_V       = ADC_Value[1];
    adc_V               = raw_V / ADC_MAX * Vref;
    const float voltage = adc_V * (Rbottom + Rtop) / Rbottom;
    V_feedback.store(voltage, std::memory_order_relaxed);
    if (!output_running.load(std::memory_order_acquire))
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
        return;
    }
    pwm_output = V_pid->calc(V_target.load(std::memory_order_relaxed), voltage);
    pwm_output = std::clamp(pwm_output, 0.0f, PWM_CNT_MAX);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, static_cast<uint32_t>(pwm_output));
}

constexpr float Vrange              = 0.0075f * 128;
constexpr float TorqueRange         = 20.0f;
constexpr float TorquePerVolt       = 0.5f; // Temporary calibration: N.m per volt.
constexpr float TorqueVoltageMargin = 1.5f; // Extra PID correction headroom in volts.

void TIM3_Torque_pid_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
    (void)htim;
    if (!torque_enabled || !torque_feedback_valid ||
        !output_running.load(std::memory_order_acquire))
    {
        return;
    }
    if (torque_target == 0.0f)
    {
        torque_pid->reset();
        torque_pid->setOutputMax(0.0f);
        V_target.store(0.0f, std::memory_order_relaxed);
        return;
    }
    // Bound before division so even a very large finite target cannot overflow.
    const float feedforward   = std::min(torque_target, MAX_VOUT * TorquePerVolt) / TorquePerVolt;
    const float voltage_limit = std::min(feedforward + TorqueVoltageMargin, MAX_VOUT);
    torque_pid->setOutputMax(voltage_limit);
    // Use the driver's feedforward and anti-windup, with unchanged discrete gains.
    const float voltage = torque_pid->calc(torque_target,
                                           Torque_feedback.load(std::memory_order_relaxed),
                                           feedforward);
    if (!std::isfinite(voltage))
    {
        torque_enabled = false;
        torque_pid->reset();
        output_running.store(false, std::memory_order_release);
        V_target.store(0.0f, std::memory_order_relaxed);
        return;
    }
    V_target.store(std::clamp(voltage, 0.0f, voltage_limit), std::memory_order_relaxed);
}

namespace Startup
{
[[nodiscard]] static std::expected<void, BootFailure> TIM_init(BootProgress& progress)
{
    if (const auto status = HAL_TIM_RegisterCallback(&htim2,
                                                     HAL_TIM_PERIOD_ELAPSED_CB_ID,
                                                     TIM2_Vout_pid_PeriodElapsedCallback);
        status != HAL_OK)
    {
        return std::unexpected(BootFailure{ BootStep::RegisterTim2, static_cast<int32_t>(status) });
    }
    progress.tim2_registered = true;
    if (const auto status = HAL_TIM_RegisterCallback(&htim3,
                                                     HAL_TIM_PERIOD_ELAPSED_CB_ID,
                                                     TIM3_Torque_pid_PeriodElapsedCallback);
        status != HAL_OK)
    {
        return std::unexpected(BootFailure{ BootStep::RegisterTim3, static_cast<int32_t>(status) });
    }
    progress.tim3_registered = true;
    if (const auto status = HAL_TIM_Base_Start_IT(&htim2); status != HAL_OK)
    {
        return std::unexpected(BootFailure{ BootStep::StartTim2, static_cast<int32_t>(status) });
    }
    progress.tim2_started = true;
    if (const auto status = HAL_TIM_Base_Start_IT(&htim3); status != HAL_OK)
    {
        return std::unexpected(BootFailure{ BootStep::StartTim3, static_cast<int32_t>(status) });
    }
    progress.tim3_started = true;
    return {};
}

[[nodiscard]] static std::expected<void, BootFailure> ADS1220_init(BootProgress& progress)
{
    static constexpr ADS1220::Config cfg{
        .data_rate = ADS1220::DataRate::Normal20,
        .filter    = ADS1220::FirFilter::Reject50And60,
    };

    ADS1220_ = new ADS1220(&hspi1, cfg);
    // Init() 内部自动完成偏移校准，失败时不启动后续控制和采样。
    if (const auto status = ADS1220_->Init(); status != ADS1220::Status::Ok)
    {
        return std::unexpected(
                BootFailure{ BootStep::InitializeAds, static_cast<int32_t>(status) });
    }
    progress.ads_initialized = true;
    return {};
}
} // namespace Startup

float Vref_5V               = 5.0;
float TorqueV_feedback_bias = 0;

namespace Startup
{
[[nodiscard]] static std::expected<float, BootFailure> getBias()
{
    const uint32_t     tick_frequency  = osKernelGetTickFreq();
    const uint32_t     sample_interval = (tick_frequency * 60U + 999U) / 1000U;
    constexpr uint32_t zero_samples    = 32;

    // Preserve the existing one-second settle; only fresh samples contribute to the zero point.
    if (const auto status = osDelay(tick_frequency); status != osOK)
    {
        return std::unexpected(BootFailure{ BootStep::BiasSettlingDelay, status });
    }
    float zero_sum = 0.0f;
    for (uint32_t index = 0; index < zero_samples; ++index)
    {
        if (const auto status = osDelay(sample_interval); status != osOK)
        {
            return std::unexpected(BootFailure{ BootStep::BiasSampleDelay, status });
        }
        if (const auto status = ADS1220_->Update(); status != ADS1220::Status::Ok)
        {
            return std::unexpected(
                    BootFailure{ BootStep::BiasSample, static_cast<int32_t>(status) });
        }
        zero_sum += ADS1220_->GetGainVoltage();
    }
    return zero_sum / static_cast<float>(zero_samples);
}
} // namespace Startup

void Task_get_torque(void* argument)
{
    (void)argument;
    // Init has higher priority. A task left behind after failed termination cannot run the
    // application.
    if (!Startup::boot_ready.load(std::memory_order_acquire))
    {
        osThreadExit();
    }
    for (;;)
    {
        Host_update(MAX_VOUT);
        Vref_5V           = ADC_Value[0] / ADC_MAX * Vref;
        const auto status = ADS1220_->Update();
        if (status == ADS1220::Status::Ok)
        {
            Control::updateTorqueFeedback((ADS1220_->GetGainVoltage() - TorqueV_feedback_bias) /
                                          Vrange * TorqueRange);
        }
        else if (status != ADS1220::Status::NotReady)
        {
            Control::invalidateTorqueFeedback();
        }
        osDelay(1);
    }
}

HAL_StatusTypeDef Host_tx_status = HAL_OK;

void Task_host_communication(void* argument)
{
    (void)argument;
    if (!Startup::boot_ready.load(std::memory_order_acquire))
    {
        osThreadExit();
    }
    for (;;)
    {
        // 本工程 FreeRTOS 时基为 1 kHz，10 tick 对应 10 ms。
        osDelay(10);
        // One task owns TX: responses take priority and remain pending while DMA is busy.
        Host_tx_status =
                Host_->hasPendingResponse()
                        ? Host_->sendPendingResponse()
                        : Host_->SendFeedback(V_feedback.load(std::memory_order_relaxed),
                                              Torque_feedback.load(std::memory_order_relaxed));
    }
}

namespace Startup
{
[[nodiscard]] static std::expected<void, BootFailure> loadParameters(BootProgress&)
{
    Host_             = new HostCommunication(&huart3, MAX_VOUT);
    parameter_storage = new Torque::ParameterStorage(
            reinterpret_cast<std::uintptr_t>(__torque_parameters_start),
            reinterpret_cast<std::uintptr_t>(__torque_parameters_size));
    // A missing record keeps the defaults; an invalid region is a boot fault.
    if (const auto status = parameter_storage->load(torque_parameters);
        status != Torque::ParameterStorage::Status::Ok &&
        status != Torque::ParameterStorage::Status::NotFound)
    {
        return std::unexpected(
                BootFailure{ BootStep::LoadParameters, static_cast<int32_t>(status) });
    }
    return {};
}

[[nodiscard]] static std::expected<void, BootFailure> measureBias(BootProgress&)
{
    // Complete unloaded zeroing before starting UART receive and control timers.
    const auto bias = getBias();
    if (!bias)
    {
        return std::unexpected(bias.error());
    }
    TorqueV_feedback_bias = *bias;
    return {};
}

[[nodiscard]] static std::expected<void, BootFailure> startHost(BootProgress& progress)
{
    if (const auto host = Host_->Init(); !host)
    {
        boot_diagnostics.cleanup.abort_uart_rx = host.error().abort_status;
        return std::unexpected(BootFailure{ BootStep::InitializeHost,
                                            static_cast<int32_t>(host.error().hal_status),
                                            host.error().step });
    }
    progress.uart_rx_started = true;
    return {};
}

[[nodiscard]] static std::expected<void, BootFailure> startControl(BootProgress& progress)
{
    if (!PID_init())
    {
        return std::unexpected(BootFailure{ BootStep::ConfigureFilter });
    }
    return TIM_init(progress);
}

[[nodiscard]] static std::expected<void, BootFailure> startTasks(BootProgress&)
{
    if (const auto tasks = Tasks::init(); !tasks)
    {
        boot_diagnostics.cleanup.terminate_torque = tasks.error().terminate_status;
        return std::unexpected(BootFailure{ tasks.error().task == Tasks::Task::Torque
                                                    ? BootStep::CreateTorqueTask
                                                    : BootStep::CreateHostTask });
    }
    return {};
}

[[nodiscard]] static std::expected<void, BootFailure> startApplication(BootProgress& progress)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    // Keep only one step result live on the 512-byte Init task stack, even in Debug.
    static constexpr auto steps = { loadParameters, ADS1220_init, ADC_init,  measureBias,
                                    startHost,      startControl, startTasks };
    for (const auto step : steps)
    {
        if (auto result = step(progress); !result)
        {
            return result;
        }
    }
    return {};
}

static void rollbackStartup(const BootProgress& progress)
{
    auto& cleanup = boot_diagnostics.cleanup;
    // PWM was never started; if a timer callback survives, output_running is still false.
    if (progress.tim3_started)
        cleanup.stop_tim3 = HAL_TIM_Base_Stop_IT(&htim3);
    if (progress.tim2_started)
        cleanup.stop_tim2 = HAL_TIM_Base_Stop_IT(&htim2);
    if (progress.tim3_registered)
        cleanup.unregister_tim3 = HAL_TIM_UnRegisterCallback(&htim3, HAL_TIM_PERIOD_ELAPSED_CB_ID);
    if (progress.tim2_registered)
        cleanup.unregister_tim2 = HAL_TIM_UnRegisterCallback(&htim2, HAL_TIM_PERIOD_ELAPSED_CB_ID);
    if (progress.uart_rx_started)
        cleanup.abort_uart_rx = Host_->abortStartupReceive();
    if (progress.adc_dma_attempted)
        cleanup.stop_adc_dma = HAL_ADC_Stop_DMA(&hadc2);
    if (progress.ads_initialized)
        cleanup.power_down_ads = ADS1220_->PowerDown();
}
} // namespace Startup

extern "C" void Init(void* argument)
{
    (void)argument;
    Startup::BootProgress progress;
    if (const auto result = Startup::startApplication(progress); !result)
    {
        Startup::boot_diagnostics.failure = result.error();
        Startup::rollbackStartup(progress);
    }
    else
    {
        Startup::boot_ready.store(true, std::memory_order_release);
    }
    osThreadExit();
}
