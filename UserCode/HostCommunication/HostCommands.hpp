#pragma once

#include "HostProtocol.hpp"
#include "control/MotorControl.hpp"
#include "parameters/Tuning.hpp"

/**
 * Host command adapter: the only place that knows both the wire protocol and the business
 * modules. It turns a decoded command into MotorControl / Tuning calls and maps their
 * errors to protocol result codes. It holds no business state of its own.
 *
 * Runs in the single task that consumes host commands; Tuning::save blocks on Flash.
 */
class HostCommands final {
public:
    HostCommands(MotorControl& control, Torque::Tuning& tuning);
    HostCommands(const HostCommands&) = delete;
    HostCommands& operator=(const HostCommands&) = delete;

    [[nodiscard]] host_protocol::Response handle(const host_protocol::Command& command);

private:
    void handleParameter(const host_protocol::Command& command, host_protocol::Response& response);

    MotorControl& control_;
    Torque::Tuning& tuning_;
};
