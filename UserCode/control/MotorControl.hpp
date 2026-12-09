#pragma once

#include "main.h"
#include "parameters/Parameters.hpp"
#include "pid_motor.hpp"

#include <atomic>
#include <cstdint>
#include <result/result.hpp>

/**
 * Voltage inner loop, torque outer loop and the PWM output state machine.
 *
 * Contexts: one task calls configure/apply/commands/feedback updates; the voltage timer ISR
 * calls voltageTick and the torque timer ISR calls torqueTick. Construction only binds the
 * PWM timer and channel; nothing touches hardware until a command starts the output.
 *
 * Mode is the software loop permission seen by the ISRs. Whether PWM is physically stopped
 * is tracked separately: a failed HAL stop leaves Mode::Stopped but output not stopped.
 */
class MotorControl final {
public:
    static constexpr float MaxVoltage = 18.0f;

    enum class Mode : std::uint8_t {
        Stopped,
        Voltage,
        Torque
    };

    enum class Error : std::uint8_t {
        InvalidValue,
        NotReady, // Torque loop requested without valid torque feedback.
        ModeConflict, // Non-zero voltage requested while the torque loop owns the output.
        Hardware, // PWM start/stop failed; detail is in control_diagnostics.pwm.
    };

    template <class T = void>
    using result = ::result::Result<Error, T>;

    // Consistent snapshot of what a host needs to interpret the control state.
    struct State {
        Mode mode = Mode::Stopped;
        bool feedback_valid = false;
    };

    MotorControl(TIM_HandleTypeDef* pwm_timer, std::uint32_t pwm_channel);
    MotorControl(const MotorControl&) = delete;
    MotorControl& operator=(const MotorControl&) = delete;

    // Uses only the torque PID gains and torque limit; Q/R belong to the torque sensor.
    // Startup only, before the control timers start.
    void configure(const Torque::Parameters& parameters);
    // Runtime: resets the torque PID and clamps the current target to the new limit.
    void applyParameters(const Torque::Parameters& parameters);

    // 0 V stops the output in any mode; a non-zero voltage starts manual voltage mode.
    [[nodiscard]] result<> setVoltage(float voltage);
    // Absolute torque magnitude in [0, torque_limit]; does not start the output.
    [[nodiscard]] result<> setTorqueTarget(float torque);
    [[nodiscard]] result<> enableTorque();
    // Disables the torque loop and stops the output.
    [[nodiscard]] result<> disableTorque();

    void voltageTick(float measured_voltage);
    void torqueTick();

    void updateTorqueFeedback(float filtered);
    // Stops the output only if the torque loop was active; manual voltage mode is unaffected.
    void invalidateTorqueFeedback();

    [[nodiscard]] State state() const;
    [[nodiscard]] float torqueTarget() const;
    [[nodiscard]] float voltageFeedback() const;
    [[nodiscard]] float torqueFeedback() const;
    // True only when PWM is confirmed stopped and no loop can restart it on its own.
    [[nodiscard]] bool isOutputStopped() const;

private:
    [[nodiscard]] result<> stopOutput();
    [[nodiscard]] result<> startOutput(Mode mode);
    void setCompare(std::uint32_t value);

    TIM_HandleTypeDef* pwm_timer_;
    std::uint32_t pwm_channel_;

    PIDMotor voltage_pid_;
    PIDMotor torque_pid_;
    float torque_limit_ = 0.0f; // Task-owned: validates setTorqueTarget.

    // Shared with the timer ISRs. Task writes to mode_, torque_target_ and feedback_valid_
    // happen with interrupts masked so TIM3 sees them together.
    static_assert(std::atomic<float>::is_always_lock_free);
    static_assert(std::atomic<Mode>::is_always_lock_free);
    std::atomic<Mode> mode_{Mode::Stopped};
    std::atomic<float> voltage_target_{0.0f};
    std::atomic<float> voltage_feedback_{0.0f};
    std::atomic<float> torque_feedback_{0.0f};
    float torque_target_ = 0.0f;
    bool feedback_valid_ = false;

    // Task-owned: software disabling the loops does not establish that PWM is stopped.
    bool pwm_stopped_ = true;
};
