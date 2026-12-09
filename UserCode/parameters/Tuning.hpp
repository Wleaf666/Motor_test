#pragma once

#include "control/MotorControl.hpp"
#include "parameters/ParameterStorage.hpp"
#include "parameters/Parameters.hpp"
#include "torque/TorqueSensor.hpp"

#include <result/result.hpp>
#include <variant>

namespace Torque {
    /**
     * Single owner of the persistent tuning: torque PID gains, Kalman Q/R and torque limit.
     *
     * A change is validated once and then applied to every user: the torque loop in
     * MotorControl and the filter in TorqueSensor. One task owns every method, the same task
     * that polls the sensor, so the filter is never reconfigured concurrently.
     */
    class Tuning final {
    public:
        struct InvalidParameters {};
        // Save refused because PWM is not confirmed stopped.
        struct OutputActive {};
        using SaveError = std::variant<OutputActive, ParameterStorage::SaveError>;

        Tuning(ParameterStorage& storage, MotorControl& control, TorqueSensor& sensor);
        Tuning(const Tuning&) = delete;
        Tuning& operator=(const Tuning&) = delete;

        // Startup: read the newest valid record. NotFound keeps the defaults and succeeds.
        [[nodiscard]] ::result::Result<ParameterStorage::Status> load();
        // Startup, before the control timers start: configure the PID and the filter.
        [[nodiscard]] ::result::Result<InvalidParameters> configure();

        [[nodiscard]] const Parameters& current() const;
        // All-or-nothing: an invalid set leaves PID, filter and current() unchanged.
        [[nodiscard]] ::result::Result<InvalidParameters> apply(const Parameters& next);
        // Blocking Flash write; never call from an ISR. Errors are also recorded in
        // parameter_diagnostics.
        [[nodiscard]] ::result::Result<SaveError> save();

    private:
        ParameterStorage& storage_;
        MotorControl& control_;
        TorqueSensor& sensor_;
        Parameters current_{};
    };
} // namespace Torque
