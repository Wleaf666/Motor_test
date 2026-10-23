#include "control.hpp"

#include "HostCommunication/HostCommunication.hpp"
#include "parameters/ParameterStorage.hpp"
#include "torque/FeedbackFilter.hpp"
#include "pid_motor.hpp"
#include "tim.h"
#include <algorithm>
#include <cmath>

bool Control::stopOutput()
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    torque_enabled = false;
    torque_pid->reset();
    V_target.store(0.0f, std::memory_order_relaxed);
    output_running.store(false, std::memory_order_release);
    __set_PRIMASK(primask);
    const bool stopped = output_stopped || HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1) == HAL_OK;
    output_stopped = stopped;
    V_pid->reset(); // TIM2 cannot access the controller while output_running is false.
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    return stopped;
}

namespace
{
bool startOutput()
{
    if (output_running.load(std::memory_order_acquire))
    {
        return true;
    }
    V_pid->reset();
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    // A failed HAL operation is not proof that the physical output is stopped.
    output_stopped = false;
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
    {
        return false;
    }
    output_running.store(true, std::memory_order_release);
    return true;
}

void applyParameters(const Torque::Parameters& parameters, float max_voltage)
{
    const bool noise_changed = parameters.process_noise != torque_parameters.process_noise ||
                               parameters.measurement_noise != torque_parameters.measurement_noise;
    torque_parameters = parameters; // Same task owns configuration and the Kalman estimator.
    if (noise_changed)
    {
        torque_filter->configure(parameters.process_noise, parameters.measurement_noise);
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    torque_pid->setConfig({parameters.kp, parameters.ki, parameters.kd, max_voltage});
    torque_pid->reset();
    torque_target = std::min(torque_target, parameters.torque_limit);
    __set_PRIMASK(primask);
}

bool parameterValue(Torque::Parameters& parameters, uint32_t id, float*& value)
{
    using Id = host_protocol::ParameterId;
    switch (static_cast<Id>(id))
    {
    case Id::Kp: value = &parameters.kp; break;
    case Id::Ki: value = &parameters.ki; break;
    case Id::Kd: value = &parameters.kd; break;
    case Id::ProcessNoise: value = &parameters.process_noise; break;
    case Id::MeasurementNoise: value = &parameters.measurement_noise; break;
    case Id::TorqueLimit: value = &parameters.torque_limit; break;
    default: return false;
    }
    return true;
}
} // namespace

void Control::invalidateTorqueFeedback()
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool active = torque_enabled;
    torque_feedback_valid = false;
    __set_PRIMASK(primask);
    // Invalid torque must stop its own loop, not change the existing manual voltage mode.
    if (active) Control::stopOutput();
}

void Control::updateTorqueFeedback(float signed_torque)
{
    float filtered;
    if (torque_filter->update(signed_torque, filtered))
    {
        Torque_feedback.store(filtered, std::memory_order_relaxed);
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        torque_feedback_valid = true;
        __set_PRIMASK(primask);
    }
    else
    {
        Control::invalidateTorqueFeedback();
    }
}

void Host_update(float max_voltage)
{
    using Type = host_protocol::CommandType;
    using Result = host_protocol::Result;
    host_protocol::Command command;
    if (!Host_->TakeCommand(command))
    {
        return;
    }
    host_protocol::Response response{command.type, command.sequence, Result::Ok, 0.0f, false, false};
    const uint32_t initial_primask = __get_PRIMASK();
    __disable_irq();
    response.torque_enabled = torque_enabled;
    response.feedback_valid = torque_feedback_valid;
    __set_PRIMASK(initial_primask);
    switch (command.type)
    {
    case Type::SetVoltage:
        if (!std::isfinite(command.value) || command.value < 0.0f || command.value > max_voltage)
        {
            response.result = Result::InvalidValue;
        }
        else if (command.value == 0.0f)
        {
            if (!Control::stopOutput()) response.result = Result::HardwareError;
        }
        else if (response.torque_enabled)
        {
            response.result = Result::ModeConflict;
        }
        else if (!startOutput())
        {
            response.result = Result::HardwareError;
        }
        else
        {
            V_target.store(command.value, std::memory_order_relaxed);
            response.value = command.value;
        }
        break;
    case Type::SetTorque:
        if (!std::isfinite(command.value) || command.value < 0.0f ||
            command.value > torque_parameters.torque_limit)
        {
            response.result = Result::InvalidValue;
        }
        else
        {
            const uint32_t primask = __get_PRIMASK();
            __disable_irq();
            torque_target = command.value;
            __set_PRIMASK(primask);
            response.value = command.value;
        }
        break;
    case Type::SetTorqueEnabled:
        if (command.argument > 1U)
        {
            response.result = Result::InvalidValue;
        }
        else if (command.argument == 0U)
        {
            if (!Control::stopOutput()) response.result = Result::HardwareError;
        }
        else if (!response.feedback_valid)
        {
            response.result = Result::NotReady;
        }
        else if (!Control::stopOutput() || !startOutput())
        {
            response.result = Result::HardwareError;
        }
        else
        {
            const uint32_t primask = __get_PRIMASK();
            __disable_irq();
            torque_enabled = true;
            __set_PRIMASK(primask);
            response.value = 1.0f;
        }
        break;
    case Type::SetParameter:
    case Type::GetParameter:
    {
        auto parameters = torque_parameters;
        float* value = nullptr;
        if (!parameterValue(parameters, command.argument, value))
        {
            response.result = Result::InvalidValue;
        }
        else if (command.type == Type::GetParameter)
        {
            response.value = *value;
        }
        else
        {
            *value = command.value;
            if (!Torque::isValid(parameters))
            {
                response.result = Result::InvalidValue;
            }
            else
            {
                applyParameters(parameters, max_voltage);
                response.value = *value;
            }
        }
        break;
    }
    case Type::SaveParameters:
        if (response.torque_enabled || !output_stopped || V_target.load(std::memory_order_relaxed) != 0.0f)
        {
            response.result = Result::OutputActive;
        }
        else
        {
            const auto status = parameter_storage->save(torque_parameters, true);
            response.value = static_cast<float>(status);
            if (status != Torque::ParameterStorage::Status::Ok) response.result = Result::StorageError;
        }
        break;
    case Type::GetState:
        response.value = torque_target;
        break;
    default:
        response.result = Result::InvalidValue;
        break;
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    response.torque_enabled = torque_enabled;
    response.feedback_valid = torque_feedback_valid;
    __set_PRIMASK(primask);
    // TakeCommand reserves this one response slot until DMA accepts the reply.
    Host_->PublishResponse(response);
}
