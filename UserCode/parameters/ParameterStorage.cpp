#include "ParameterStorage.hpp"

#include "main.h"
#include "crc.hpp"

#include <array>
#include <cstring>
#include <limits>

namespace Torque
{
namespace
{
using Record = std::array<uint8_t, 48>;
using RecordCrc = crc::CRCX<16, 0x1021, 0xFFFF, false, false, 0x0000>;
constexpr uint32_t Magic = 0x51524F54U;
constexpr uint32_t Version = 2U;
constexpr uint32_t Commit = 0x44455653U;
constexpr uint32_t PayloadSize = 24U;
constexpr std::size_t PayloadEnd = 16U + PayloadSize;

static_assert(sizeof(Record) % sizeof(uint64_t) == 0);

static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
static_assert(FLASH_PAGE_SIZE == 2048U, "Storage layout requires G431 2 KB pages");
#if defined(FLASH_OPTR_DBANK)
#error "ParameterStorage is for the single-bank STM32G431 only"
#endif

void writeUint32(uint8_t* data, uint32_t value)
{
    for (unsigned index = 0; index < 4; ++index)
    {
        data[index] = static_cast<uint8_t>(value >> (index * 8U));
    }
}

uint32_t readUint32(const uint8_t* data)
{
    return static_cast<uint32_t>(data[0]) | (static_cast<uint32_t>(data[1]) << 8U) |
           (static_cast<uint32_t>(data[2]) << 16U) | (static_cast<uint32_t>(data[3]) << 24U);
}

void writeFloat(uint8_t* data, float value)
{
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    writeUint32(data, bits);
}

float readFloat(const uint8_t* data)
{
    const uint32_t bits = readUint32(data);
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

uint32_t checksum(const Record& record)
{
    const uint32_t crc = RecordCrc::calc(record.data(), PayloadEnd);
    return crc | ((crc ^ 0xFFFFU) << 16U);
}

Record encode(const Parameters& parameters, uint32_t generation)
{
    Record record;
    writeUint32(record.data(), Magic);
    writeUint32(record.data() + 4, Version);
    writeUint32(record.data() + 8, generation);
    writeUint32(record.data() + 12, PayloadSize);
    writeFloat(record.data() + 16, parameters.kp);
    writeFloat(record.data() + 20, parameters.ki);
    writeFloat(record.data() + 24, parameters.kd);
    writeFloat(record.data() + 28, parameters.process_noise);
    writeFloat(record.data() + 32, parameters.measurement_noise);
    writeFloat(record.data() + 36, parameters.torque_limit);
    writeUint32(record.data() + PayloadEnd, checksum(record));
    writeUint32(record.data() + PayloadEnd + 4U, Commit);
    return record;
}
} // namespace

bool ParameterStorage::checkLayout() const
{
    const std::uintptr_t flash_end = static_cast<std::uintptr_t>(FLASH_BASE) + FLASH_SIZE;
    return region_size_ == 2U * FLASH_PAGE_SIZE && FLASH_SIZE >= region_size_ &&
           region_start_ == flash_end - region_size_;
}

bool ParameterStorage::readSlot(unsigned slot, Parameters& parameters, uint32_t& generation) const
{
    Record record;
    std::memcpy(record.data(), reinterpret_cast<const void*>(region_start_ + slot * FLASH_PAGE_SIZE),
                record.size());
    if (readUint32(record.data()) != Magic || readUint32(record.data() + 4) != Version ||
        readUint32(record.data() + 12) != PayloadSize ||
        readUint32(record.data() + PayloadEnd + 4U) != Commit ||
        readUint32(record.data() + PayloadEnd) != checksum(record))
    {
        return false;
    }
    const Parameters candidate{readFloat(record.data() + 16), readFloat(record.data() + 20),
                               readFloat(record.data() + 24), readFloat(record.data() + 28),
                               readFloat(record.data() + 32), readFloat(record.data() + 36)};
    if (!isValid(candidate))
    {
        return false;
    }
    parameters = candidate;
    generation = readUint32(record.data() + 8);
    return true;
}

int ParameterStorage::findLatest(Parameters& parameters, uint32_t& generation) const
{
    int latest = -1;
    for (unsigned slot = 0; slot < 2; ++slot)
    {
        Parameters candidate;
        uint32_t candidate_generation;
        if (!readSlot(slot, candidate, candidate_generation))
        {
            continue;
        }
        // Only adjacent successful saves coexist; unsigned comparison handles wraparound.
        const uint32_t distance = candidate_generation - generation;
        if (latest < 0 || (distance != 0U && distance < 0x80000000U))
        {
            latest = static_cast<int>(slot);
            parameters = candidate;
            generation = candidate_generation;
        }
    }
    return latest;
}

ParameterStorage::Status ParameterStorage::load(Parameters& parameters) const
{
    if (!checkLayout())
    {
        return Status::InvalidLayout;
    }
    uint32_t generation = 0;
    return findLatest(parameters, generation) < 0 ? Status::NotFound : Status::Ok;
}

std::expected<void, ParameterStorage::SaveError> ParameterStorage::save(const Parameters& parameters,
                                                                       bool output_stopped)
{
    if (!output_stopped)
    {
        return std::unexpected(SaveError{Status::OutputActive, false});
    }
    if (!checkLayout())
    {
        return std::unexpected(SaveError{Status::InvalidLayout, false});
    }
    if (!isValid(parameters))
    {
        return std::unexpected(SaveError{Status::InvalidParameters, false});
    }

    Parameters previous;
    uint32_t generation = 0;
    const int latest = findLatest(previous, generation);
    const unsigned destination = latest < 0 ? 0U : static_cast<unsigned>(latest) ^ 1U;
    const std::uintptr_t address = region_start_ + destination * FLASH_PAGE_SIZE;
    const Record record = encode(parameters, generation + 1U);

    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return std::unexpected(SaveError{Status::UnlockFailed, false});
    }

    FLASH_EraseInitTypeDef erase{};
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    erase.Page = static_cast<uint32_t>((address - FLASH_BASE) / FLASH_PAGE_SIZE);
    erase.NbPages = 1;
    uint32_t page_error = 0xFFFFFFFFU;
    Status result = Status::Ok;
    if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK || page_error != 0xFFFFFFFFU)
    {
        result = Status::EraseFailed;
    }
    else
    {
        // The final aligned doubleword contains both the checksum and commit marker.
        for (std::size_t offset = 0; offset < record.size(); offset += sizeof(uint64_t))
        {
            uint64_t word;
            std::memcpy(&word, record.data() + offset, sizeof(word));
            if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                                  static_cast<uint32_t>(address + offset), word) != HAL_OK)
            {
                result = Status::ProgramFailed;
                break;
            }
        }
        if (result == Status::Ok &&
            std::memcmp(reinterpret_cast<const void*>(address), record.data(), record.size()) != 0)
        {
            result = Status::VerifyFailed;
        }
    }

    // Relock on every path after a successful unlock, including erase/program errors.
    const bool relock_failed = HAL_FLASH_Lock() != HAL_OK;
    if (result != Status::Ok)
    {
        return std::unexpected(SaveError{result, relock_failed});
    }
    if (relock_failed)
    {
        return std::unexpected(SaveError{Status::LockFailed, true});
    }
    return {};
}
} // namespace Torque
