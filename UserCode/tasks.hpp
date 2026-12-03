#pragma once

#include "cmsis_os2.h"
#include <expected>

class AppRuntime;

namespace Tasks
{
enum class Task { Torque, Host };

struct InitError
{
    Task task;
    osStatus_t terminate_status = osOK; // Only the torque task may need to be rolled back.
};

[[nodiscard]] std::expected<void, InitError> init(AppRuntime& runtime);
} // namespace Tasks
