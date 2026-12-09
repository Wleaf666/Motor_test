#include "HostCommands.hpp"

#include <optional>
#include <variant>

namespace {
    using Type = host_protocol::CommandType;
    using Result = host_protocol::Result;
    using ParameterMember = float Torque::Parameters::*;

    [[nodiscard]] std::optional<ParameterMember> parameterMember(std::uint32_t id) {
        using Id = host_protocol::ParameterId;
        switch (static_cast<Id>(id)) {
            case Id::Kp:
                return &Torque::Parameters::kp;
            case Id::Ki:
                return &Torque::Parameters::ki;
            case Id::Kd:
                return &Torque::Parameters::kd;
            case Id::ProcessNoise:
                return &Torque::Parameters::process_noise;
            case Id::MeasurementNoise:
                return &Torque::Parameters::measurement_noise;
            case Id::TorqueLimit:
                return &Torque::Parameters::torque_limit;
            default:
                return std::nullopt;
        }
    }

    [[nodiscard]] Result toResult(MotorControl::Error error) {
        switch (error) {
            case MotorControl::Error::InvalidValue:
                break;
            case MotorControl::Error::NotReady:
                return Result::NotReady;
            case MotorControl::Error::ModeConflict:
                return Result::ModeConflict;
            case MotorControl::Error::Hardware:
                return Result::HardwareError;
        }
        return Result::InvalidValue;
    }

    // On success echo the accepted value; on failure leave the value at zero.
    void reply(const MotorControl::result<>& outcome, float value,
        host_protocol::Response& response) {
        if (outcome) {
            response.value = value;
        } else {
            response.result = toResult(outcome.error());
        }
    }
} // namespace

HostCommands::HostCommands(MotorControl& control, Torque::Tuning& tuning)
    : control_{control}, tuning_{tuning} {}

host_protocol::Response HostCommands::handle(const host_protocol::Command& command) {
    host_protocol::Response response{
        command.type,
        command.sequence,
        Result::Ok,
        0.0f,
        false,
        false,
    };

    switch (command.type) {
        case Type::SetVoltage:
            reply(control_.setVoltage(command.value), command.value, response);
            break;
        case Type::SetTorque:
            reply(control_.setTorqueTarget(command.value), command.value, response);
            break;
        case Type::SetTorqueEnabled:
            if (command.argument > 1U) {
                response.result = Result::InvalidValue;
            } else if (command.argument == 0U) {
                reply(control_.disableTorque(), 0.0f, response);
            } else {
                reply(control_.enableTorque(), 1.0f, response);
            }
            break;
        case Type::GetState:
            response.value = control_.torqueTarget();
            break;
        case Type::SetParameter:
        case Type::GetParameter:
            handleParameter(command, response);
            break;
        case Type::SaveParameters:
            if (const auto saved = tuning_.save(); !saved) {
                if (const auto* storage_error =
                        std::get_if<Torque::ParameterStorage::SaveError>(&saved.error())) {
                    // The wire carries only the primary storage status.
                    response.value = static_cast<float>(storage_error->status);
                    response.result = Result::StorageError;
                } else {
                    response.result = Result::OutputActive;
                }
            }
            break;
        default:
            response.result = Result::InvalidValue;
            break;
    }

    // Report the state after the command so the host sees its effect.
    const auto state = control_.state();
    response.torque_enabled = state.mode == MotorControl::Mode::Torque;
    response.feedback_valid = state.feedback_valid;
    return response;
}

void HostCommands::handleParameter(
    const host_protocol::Command& command, host_protocol::Response& response) {
    const auto member = parameterMember(command.argument);
    if (!member) {
        response.result = Result::InvalidValue;
        return;
    }
    if (command.type == Type::GetParameter) {
        response.value = tuning_.current().*(*member);
        return;
    }
    auto next = tuning_.current();
    next.*(*member) = command.value;
    if (tuning_.apply(next)) {
        response.value = command.value;
    } else {
        response.result = Result::InvalidValue;
    }
}
