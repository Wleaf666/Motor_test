#pragma once

#include <atomic>

class PIDMotor;
class HostCommunication;
namespace Torque
{
struct Parameters;
class ParameterStorage;
class FeedbackFilter;
}

// Application-private bindings. Definitions and ownership remain in app.cpp.
// The sampling task owns commands/filtering; shared PID state keeps its IRQ guards.
extern PIDMotor* V_pid;
extern PIDMotor* torque_pid;
extern HostCommunication* Host_;
extern Torque::FeedbackFilter* torque_filter;
extern Torque::ParameterStorage* parameter_storage;
extern Torque::Parameters torque_parameters;
extern std::atomic<float> V_target;
extern std::atomic<float> Torque_feedback;
extern std::atomic<bool> output_running;
extern float torque_target;
extern bool torque_enabled;
extern bool torque_feedback_valid;
extern bool output_stopped;

namespace Control
{
bool stopOutput();
void invalidateTorqueFeedback();
void updateTorqueFeedback(float signed_torque);
} // namespace Control

void Host_update(float max_voltage);
