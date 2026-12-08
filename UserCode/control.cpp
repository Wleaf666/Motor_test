#include "control.hpp"

#include "isr_lock.h"
#include "pid_motor.hpp"
#include "tim.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <result/result.hpp>

namespace {
    constexpr float PwmCountMax = 3599 * 0.9f;
    constexpr float TorquePerVolt = 0.5f; // Temporary calibration: N.m per volt.
    constexpr float TorqueVoltageMargin = 1.5f; // Extra PID correction headroom in volts.

    PIDMotor voltage_pid;
    PIDMotor torque_pid;
    Torque::Parameters torque_parameters{};

    // Shared between tasks and timer ISRs; the task masks interrupts for the torque state.
    static_assert(std::atomic<float>::is_always_lock_free);
    std::atomic<float> voltage_target{0.0f};
    std::atomic<float> voltage_feedback{0.0f};
    std::atomic<float> torque_feedback{0.0f};
    std::atomic<bool> output_running{false};
    float torque_target = 0.0f;
    bool torque_enabled = false;
    bool torque_feedback_valid = false;

    // Task-owned: software disabling the loops does not establish that PWM is stopped.
    bool output_stopped = true;

    enum class PwmOperation : uint8_t { None, Start, Stop };

    struct PwmError {
        PwmOperation operation = PwmOperation::None;
        HAL_StatusTypeDef status = HAL_OK;
    };

    using PwmResult = ::result::Result<PwmError>;

    struct ControlDiagnostics {
        PwmError pwm;
    };
} // namespace

extern "C" {
    constinit ControlDiagnostics control_diagnostics{};
}

namespace {
    PIDMotor::Config torqueConfig(const Torque::Parameters& parameters) {
        return {parameters.kp, parameters.ki, parameters.kd, Control::MaxVoltage};
    }

    [[nodiscard]] PwmResult stopOutput() {
        {
            const ISRGuard guard;
            torque_enabled = false;
            torque_pid.reset();
            voltage_target.store(0.0f, std::memory_order_relaxed);
            output_running.store(false, std::memory_order_release);
        }
        const auto status = output_stopped ? HAL_OK : HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
        output_stopped = status == HAL_OK;
        voltage_pid.reset(); // TIM2 cannot access the controller while output_running is false.
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
        if (status != HAL_OK) {
            return std::unexpected(PwmError{PwmOperation::Stop, status});
        }
        return {};
    }

    [[nodiscard]] PwmResult startOutput() {
        if (output_running.load(std::memory_order_acquire)) {
            return {};
        }
        voltage_pid.reset();
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
        // A failed HAL operation is not proof that the physical output is stopped.
        output_stopped = false;
        if (const auto status = HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1); status != HAL_OK) {
            return std::unexpected(PwmError{PwmOperation::Start, status});
        }
        output_running.store(true, std::memory_order_release);
        return {};
    }

    bool reportPwmResult(const PwmResult& outcome, host_protocol::Response& response) {
        if (outcome) {
            return true;
        }
        control_diagnostics.pwm = outcome.error();
        response.result = host_protocol::Result::HardwareError;
        return false;
    }

    void readFlags(host_protocol::Response& response) {
        const auto current = Control::flags();
        response.torque_enabled = current.torque_enabled;
        response.feedback_valid = current.feedback_valid;
    }
} // namespace

namespace Control {
    void configure(const Torque::Parameters& parameters) {
        voltage_pid.setConfig({
            .Kp = 5000.0f,
            .Ki = 20.0f,
            .Kd = 0.0f,
            .abs_output_max = PwmCountMax,
        });
        torque_pid.setConfig(torqueConfig(parameters));
        torque_parameters = parameters;
    }

    void applyParameters(const Torque::Parameters& parameters) {
        torque_parameters = parameters;
        const ISRGuard guard;
        torque_pid.setConfig(torqueConfig(parameters));
        torque_pid.reset();
        torque_target = std::min(torque_target, parameters.torque_limit);
    }

    const Torque::Parameters& parameters() {
        return torque_parameters;
    }

    void voltageTick(float measured_voltage) {
        voltage_feedback.store(measured_voltage, std::memory_order_relaxed);
        if (!output_running.load(std::memory_order_acquire)) {
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
            return;
        }
        const float pwm_output = voltage_pid.calc(
            voltage_target.load(std::memory_order_relaxed),
            measured_voltage);
        __HAL_TIM_SET_COMPARE(
            &htim1,
            TIM_CHANNEL_1,
            static_cast<uint32_t>(std::clamp(pwm_output, 0.0f, PwmCountMax)));
    }

    void torqueTick() {
        if (!torque_enabled || !torque_feedback_valid ||
            !output_running.load(std::memory_order_acquire)) {
            return;
        }
        if (torque_target == 0.0f) {
            torque_pid.reset();
            torque_pid.setOutputMax(0.0f);
            voltage_target.store(0.0f, std::memory_order_relaxed);
            return;
        }
        // Bound before division so even a very large finite target cannot overflow.
        const float feedforward =
            std::min(torque_target, MaxVoltage * TorquePerVolt) / TorquePerVolt;
        const float voltage_limit = std::min(feedforward + TorqueVoltageMargin, MaxVoltage);
        torque_pid.setOutputMax(voltage_limit);
        // Use the driver's feedforward and anti-windup, with unchanged discrete gains.
        const float voltage = torque_pid.calc(
            torque_target,
            torque_feedback.load(std::memory_order_relaxed),
            feedforward);
        if (!std::isfinite(voltage)) {
            torque_enabled = false;
            torque_pid.reset();
            output_running.store(false, std::memory_order_release);
            voltage_target.store(0.0f, std::memory_order_relaxed);
            return;
        }
        voltage_target.store(std::clamp(voltage, 0.0f, voltage_limit), std::memory_order_relaxed);
    }

    float voltageFeedback() {
        return voltage_feedback.load(std::memory_order_relaxed);
    }

    float torqueFeedback() {
        return torque_feedback.load(std::memory_order_relaxed);
    }

    void updateTorqueFeedback(float filtered) {
        torque_feedback.store(filtered, std::memory_order_relaxed);
        const ISRGuard guard;
        torque_feedback_valid = true;
    }

    void invalidateTorqueFeedback() {
        bool active;
        {
            const ISRGuard guard;
            active = torque_enabled;
            torque_feedback_valid = false;
        }
        // Invalid torque must stop its own loop, not change the existing manual voltage mode.
        if (active) {
            if (const auto stopped = stopOutput(); !stopped) {
                control_diagnostics.pwm = stopped.error();
            }
        }
    }

    Flags flags() {
        const ISRGuard guard;
        return {torque_enabled, torque_feedback_valid};
    }

    bool isOutputStopped() {
        return !flags().torque_enabled && output_stopped &&
            voltage_target.load(std::memory_order_relaxed) == 0.0f;
    }

    host_protocol::Response handleCommand(const host_protocol::Command& command) {
        using Type = host_protocol::CommandType;
        using Result = host_protocol::Result;
        host_protocol::Response response{
            command.type,
            command.sequence,
            Result::Ok,
            0.0f,
            false,
            false,
        };
        readFlags(response);
        switch (command.type) {
            case Type::SetVoltage:
                if (!std::isfinite(command.value) || command.value < 0.0f ||
                    command.value > MaxVoltage) {
                    response.result = Result::InvalidValue;
                } else if (command.value == 0.0f) {
                    reportPwmResult(stopOutput(), response);
                } else if (response.torque_enabled) {
                    response.result = Result::ModeConflict;
                } else if (reportPwmResult(startOutput(), response)) {
                    voltage_target.store(command.value, std::memory_order_relaxed);
                    response.value = command.value;
                }
                break;
            case Type::SetTorque:
                if (!std::isfinite(command.value) || command.value < 0.0f ||
                    command.value > torque_parameters.torque_limit) {
                    response.result = Result::InvalidValue;
                } else {
                    {
                        const ISRGuard guard;
                        torque_target = command.value;
                    }
                    response.value = command.value;
                }
                break;
            case Type::SetTorqueEnabled:
                if (command.argument > 1U) {
                    response.result = Result::InvalidValue;
                } else if (command.argument == 0U) {
                    reportPwmResult(stopOutput(), response);
                } else if (!response.feedback_valid) {
                    response.result = Result::NotReady;
                } else if (reportPwmResult(stopOutput(), response) &&
                    reportPwmResult(startOutput(), response)) {
                    {
                        const ISRGuard guard;
                        torque_enabled = true;
                    }
                    response.value = 1.0f;
                }
                break;
            case Type::GetState:
                response.value = torque_target;
                break;
            default:
                response.result = Result::InvalidValue;
                break;
        }
        readFlags(response);
        return response;
    }
} // namespace Control
