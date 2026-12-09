#include "control/MotorControl.hpp"

#include "isr_lock.h"

#include <algorithm>
#include <cmath>

namespace {
    constexpr float PwmCountMax = 3599 * 0.9f;
    constexpr float TorquePerVolt = 0.5f; // Temporary calibration: N.m per volt.
    constexpr float TorqueVoltageMargin = 1.5f; // Extra PID correction headroom in volts.

    enum class PwmOperation : std::uint8_t { None, Start, Stop };

    struct PwmError {
        PwmOperation operation = PwmOperation::None;
        HAL_StatusTypeDef status = HAL_OK;
    };

    struct ControlDiagnostics {
        PwmError pwm;
    };

    PIDMotor::Config torqueConfig(const Torque::Parameters& parameters) {
        return {parameters.kp, parameters.ki, parameters.kd, MotorControl::MaxVoltage};
    }
} // namespace

// Stable debugger symbol; not part of the runtime API.
extern "C" {
    constinit ControlDiagnostics control_diagnostics{};
}

MotorControl::MotorControl(TIM_HandleTypeDef* pwm_timer, std::uint32_t pwm_channel)
    : pwm_timer_{pwm_timer}, pwm_channel_{pwm_channel} {}

void MotorControl::configure(const Torque::Parameters& parameters) {
    voltage_pid_.setConfig({
        .Kp = 5000.0f,
        .Ki = 20.0f,
        .Kd = 0.0f,
        .abs_output_max = PwmCountMax,
    });
    torque_pid_.setConfig(torqueConfig(parameters));
    parameters_ = parameters;
}

void MotorControl::applyParameters(const Torque::Parameters& parameters) {
    parameters_ = parameters;
    const ISRGuard guard;
    torque_pid_.setConfig(torqueConfig(parameters));
    torque_pid_.reset();
    torque_target_ = std::min(torque_target_, parameters.torque_limit);
}

const Torque::Parameters& MotorControl::parameters() const {
    return parameters_;
}

void MotorControl::setCompare(std::uint32_t value) {
    __HAL_TIM_SET_COMPARE(pwm_timer_, pwm_channel_, value);
}

MotorControl::result<> MotorControl::stopOutput() {
    {
        const ISRGuard guard;
        mode_.store(Mode::Stopped, std::memory_order_release);
        torque_pid_.reset();
        voltage_target_.store(0.0f, std::memory_order_relaxed);
    }
    const auto status = pwm_stopped_ ? HAL_OK : HAL_TIM_PWM_Stop(pwm_timer_, pwm_channel_);
    pwm_stopped_ = status == HAL_OK;
    voltage_pid_.reset(); // TIM2 cannot access the controller while the mode is Stopped.
    setCompare(0U);
    if (status != HAL_OK) {
        control_diagnostics.pwm = {PwmOperation::Stop, status};
        return std::unexpected(Error::Hardware);
    }
    return {};
}

MotorControl::result<> MotorControl::startOutput(Mode mode) {
    if (mode_.load(std::memory_order_acquire) != Mode::Stopped) {
        return {};
    }
    voltage_pid_.reset();
    setCompare(0U);
    // A failed HAL operation is not proof that the physical output is stopped.
    pwm_stopped_ = false;
    if (const auto status = HAL_TIM_PWM_Start(pwm_timer_, pwm_channel_); status != HAL_OK) {
        control_diagnostics.pwm = {PwmOperation::Start, status};
        return std::unexpected(Error::Hardware);
    }
    mode_.store(mode, std::memory_order_release);
    return {};
}

MotorControl::result<> MotorControl::setVoltage(float voltage) {
    if (!std::isfinite(voltage) || voltage < 0.0f || voltage > MaxVoltage) {
        return std::unexpected(Error::InvalidValue);
    }
    if (voltage == 0.0f) {
        return stopOutput();
    }
    if (mode_.load(std::memory_order_acquire) == Mode::Torque) {
        return std::unexpected(Error::ModeConflict);
    }
    if (const auto started = startOutput(Mode::Voltage); !started) {
        return started;
    }
    voltage_target_.store(voltage, std::memory_order_relaxed);
    return {};
}

MotorControl::result<> MotorControl::setTorqueTarget(float torque) {
    if (!std::isfinite(torque) || torque < 0.0f || torque > parameters_.torque_limit) {
        return std::unexpected(Error::InvalidValue);
    }
    const ISRGuard guard;
    torque_target_ = torque;
    return {};
}

MotorControl::result<> MotorControl::enableTorque() {
    if (!state().feedback_valid) {
        return std::unexpected(Error::NotReady);
    }
    // Restart from a stopped output so both PID states begin clean.
    return stopOutput().and_then([this] { return startOutput(Mode::Torque); });
}

MotorControl::result<> MotorControl::disableTorque() {
    return stopOutput();
}

void MotorControl::voltageTick(float measured_voltage) {
    voltage_feedback_.store(measured_voltage, std::memory_order_relaxed);
    if (mode_.load(std::memory_order_acquire) == Mode::Stopped) {
        setCompare(0U);
        return;
    }
    const float pwm_output =
        voltage_pid_.calc(voltage_target_.load(std::memory_order_relaxed), measured_voltage);
    setCompare(static_cast<std::uint32_t>(std::clamp(pwm_output, 0.0f, PwmCountMax)));
}

void MotorControl::torqueTick() {
    if (mode_.load(std::memory_order_acquire) != Mode::Torque || !feedback_valid_) {
        return;
    }
    if (torque_target_ == 0.0f) {
        torque_pid_.reset();
        torque_pid_.setOutputMax(0.0f);
        voltage_target_.store(0.0f, std::memory_order_relaxed);
        return;
    }
    // Bound before division so even a very large finite target cannot overflow.
    const float feedforward =
        std::min(torque_target_, MaxVoltage * TorquePerVolt) / TorquePerVolt;
    const float voltage_limit = std::min(feedforward + TorqueVoltageMargin, MaxVoltage);
    torque_pid_.setOutputMax(voltage_limit);
    // Use the driver's feedforward and anti-windup, with unchanged discrete gains.
    const float voltage = torque_pid_.calc(
        torque_target_,
        torque_feedback_.load(std::memory_order_relaxed),
        feedforward);
    if (!std::isfinite(voltage)) {
        torque_pid_.reset();
        mode_.store(Mode::Stopped, std::memory_order_release);
        voltage_target_.store(0.0f, std::memory_order_relaxed);
        return;
    }
    voltage_target_.store(std::clamp(voltage, 0.0f, voltage_limit), std::memory_order_relaxed);
}

void MotorControl::updateTorqueFeedback(float filtered) {
    torque_feedback_.store(filtered, std::memory_order_relaxed);
    const ISRGuard guard;
    feedback_valid_ = true;
}

void MotorControl::invalidateTorqueFeedback() {
    bool active;
    {
        const ISRGuard guard;
        active = mode_.load(std::memory_order_relaxed) == Mode::Torque;
        feedback_valid_ = false;
    }
    // Invalid torque must stop its own loop, not change the existing manual voltage mode.
    // A stop failure is recorded in control_diagnostics; there is no caller to report to.
    if (active) {
        static_cast<void>(stopOutput());
    }
}

MotorControl::State MotorControl::state() const {
    const ISRGuard guard;
    return {mode_.load(std::memory_order_relaxed), feedback_valid_};
}

float MotorControl::torqueTarget() const {
    return torque_target_;
}

float MotorControl::voltageFeedback() const {
    return voltage_feedback_.load(std::memory_order_relaxed);
}

float MotorControl::torqueFeedback() const {
    return torque_feedback_.load(std::memory_order_relaxed);
}

bool MotorControl::isOutputStopped() const {
    return state().mode != Mode::Torque && pwm_stopped_ &&
        voltage_target_.load(std::memory_order_relaxed) == 0.0f;
}
