#pragma once

#include "Parameters.hpp"

#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>

namespace Torque
{
/**
 * Two-page STM32G431 parameter storage, using the existing HAL Flash driver.
 *
 * Construct with the linker-reserved region start and size. No hardware is touched
 * by construction. One task exclusively owns load/save and all Flash operations.
 * save is blocking and must never run in an ISR. The caller must physically stop
 * output and prevent concurrent restart before passing output_stopped=true, and
 * keep it stopped until save returns. A zero target alone is not proof of this.
 * Records use version 2: six floats (PID gains, Kalman Q/R and torque limit),
 * CRC-16 plus its inverse, and a final commit marker in 48 bytes. Version 1
 * records are rejected; load returns NotFound if neither page has a valid v2 record.
 */
class ParameterStorage final
{
public:
    enum class Status : uint8_t
    {
        Ok,
        NotFound,
        InvalidLayout,
        InvalidParameters,
        OutputActive,
        UnlockFailed,
        EraseFailed,
        ProgramFailed,
        VerifyFailed,
        LockFailed,
    };

    struct SaveError
    {
        Status status;
        bool relock_failed;
    };

    ParameterStorage(std::uintptr_t region_start, std::size_t region_size) :
        region_start_(region_start), region_size_(region_size)
    {
    }

    // Failure leaves the caller's parameters unchanged. Never supplies guessed defaults.
    Status load(Parameters& parameters) const;
    // Writes only the inactive page, commits last, verifies, then relocks Flash.
    // If relocking also fails, status retains the primary failure.
    [[nodiscard]] std::expected<void, SaveError> save(const Parameters& parameters, bool output_stopped);

private:
    struct LocatedRecord
    {
        unsigned slot;
        uint32_t generation;
        Parameters parameters;
    };

    bool checkLayout() const;
    std::optional<LocatedRecord> readSlot(unsigned slot) const;
    std::optional<LocatedRecord> findLatest() const;

    std::uintptr_t region_start_;
    std::size_t region_size_;
};
} // namespace Torque
