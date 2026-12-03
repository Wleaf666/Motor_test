#pragma once

#include "cmsis_os2.h"
#include <expected>

// Existing application task entry points; scheduling and priority are unchanged.
void Task_get_torque(void* argument);
void Task_host_communication(void* argument);
namespace Tasks
{
enum class Task { Torque, Host };

struct InitError
{
    Task task;
    osStatus_t terminate_status = osOK; // Only the torque task may need to be rolled back.
};

[[nodiscard]] std::expected<void, InitError> init();
} // namespace Tasks
