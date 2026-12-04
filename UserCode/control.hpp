#pragma once

#include "HostCommunication/HostProtocol.hpp"

namespace Torque {
struct Parameters;
class ParameterStorage;
class FeedbackFilter;
}

namespace Control {
inline constexpr float MaxVoltage = 18.0f;

// Configure once at startup, before starting the timers.
void configure(const Torque::Parameters& parameters);
void voltageTick(float measured_voltage);
void torqueTick();
float voltageFeedback();
float torqueFeedback();
void updateTorqueFeedback(float filtered);
void invalidateTorqueFeedback();
host_protocol::Response handleCommand(const host_protocol::Command& command,
    Torque::FeedbackFilter& filter, Torque::ParameterStorage& storage);
} // namespace Control
