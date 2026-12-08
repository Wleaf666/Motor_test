#pragma once

#include "HostCommunication/HostProtocol.hpp"
#include "parameters/Parameters.hpp"

namespace Control {
    inline constexpr float MaxVoltage = 18.0f;

    struct Flags {
        bool torque_enabled = false;
        bool feedback_valid = false;
    };

    // Configure once at startup, before starting the timers.
    void configure(const Torque::Parameters& parameters);
    void applyParameters(const Torque::Parameters& parameters);
    [[nodiscard]] const Torque::Parameters& parameters();

    void voltageTick(float measured_voltage);
    void torqueTick();

    [[nodiscard]] float voltageFeedback();
    [[nodiscard]] float torqueFeedback();
    void updateTorqueFeedback(float filtered);
    void invalidateTorqueFeedback();

    [[nodiscard]] Flags flags();
    [[nodiscard]] bool isOutputStopped();
    [[nodiscard]] host_protocol::Response handleCommand(const host_protocol::Command& command);
} // namespace Control
