#include "parameters/Tuning.hpp"

namespace {
    // The last storage fault remains visible in the debugger across later successful saves.
    struct ParameterDiagnostics {
        Torque::ParameterStorage::SaveError last_storage_error{
            Torque::ParameterStorage::Status::Ok,
            false,
        };
    };
} // namespace

// Stable debugger symbol; not part of the runtime API.
extern "C" {
    constinit ParameterDiagnostics parameter_diagnostics{};
}

namespace Torque {
    Tuning::Tuning(ParameterStorage& storage, MotorControl& control, TorqueSensor& sensor)
        : storage_{storage}, control_{control}, sensor_{sensor} {}

    ::result::Result<ParameterStorage::Status> Tuning::load() {
        if (const auto status = storage_.load(current_);
            status != ParameterStorage::Status::Ok &&
            status != ParameterStorage::Status::NotFound) {
            return std::unexpected(status);
        }
        return {};
    }

    ::result::Result<Tuning::InvalidParameters> Tuning::configure() {
        control_.configure(current_);
        if (!sensor_.configureFilter(current_.process_noise, current_.measurement_noise)) {
            return std::unexpected(InvalidParameters{});
        }
        return {};
    }

    const Parameters& Tuning::current() const {
        return current_;
    }

    ::result::Result<Tuning::InvalidParameters> Tuning::apply(const Parameters& next) {
        if (!isValid(next)) {
            return std::unexpected(InvalidParameters{});
        }
        // Reconfiguring restarts the filter estimate, so only do it when Q or R changed.
        const bool noise_changed = next.process_noise != current_.process_noise ||
                                   next.measurement_noise != current_.measurement_noise;
        if (noise_changed &&
            !sensor_.configureFilter(next.process_noise, next.measurement_noise)) {
            return std::unexpected(InvalidParameters{});
        }
        control_.applyParameters(next);
        current_ = next;
        return {};
    }

    ::result::Result<Tuning::SaveError> Tuning::save() {
        if (!control_.isOutputStopped()) {
            return std::unexpected(OutputActive{});
        }
        if (const auto saved = storage_.save(current_, true); !saved) {
            parameter_diagnostics.last_storage_error = saved.error();
            return std::unexpected(saved.error());
        }
        return {};
    }
} // namespace Torque
