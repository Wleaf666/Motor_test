#include "tasks.hpp"

#include "FreeRTOS.h"
#include "task.h"
#include "ADS1220/ADS1220.hpp"
#include "HostCommunication/HostCommunication.hpp"
#include "parameters/ParameterStorage.hpp"
#include "torque/FeedbackFilter.hpp"
#include "pid_motor.hpp"

constexpr uint32_t TorqueTaskStackBytes = 1024U;
constexpr uint32_t HostTaskStackBytes = 512U;

// Objects and both existing business tasks' stacks/control blocks share the boot arena.
// This avoids exhausting the separate 3 KB RTOS heap while Init is still alive.
static_assert(sizeof(ADS1220) + 2U * sizeof(PIDMotor) + sizeof(HostCommunication) +
                  sizeof(Torque::FeedbackFilter) + sizeof(Torque::ParameterStorage) +
                  TorqueTaskStackBytes + HostTaskStackBytes + 2U * sizeof(StaticTask_t) +
                  2U * sizeof(osThreadAttr_t) + alignof(HostCommunication) - 1U +
                  12U * (alignof(std::max_align_t) - 1U) <= 4096U);

std::expected<void, Tasks::InitError> Tasks::init()
{
    // Keep the descriptors in the boot arena too; Init retains its existing small stack.
    auto* sample_attributes = new osThreadAttr_t{};
    sample_attributes->name = "torque";
    sample_attributes->stack_mem = new StackType_t[TorqueTaskStackBytes / sizeof(StackType_t)];
    sample_attributes->stack_size = TorqueTaskStackBytes;
    sample_attributes->cb_mem = new StaticTask_t;
    sample_attributes->cb_size = sizeof(StaticTask_t);
    const auto sample_task = osThreadNew(Task_get_torque, nullptr, sample_attributes);
    if (sample_task == nullptr)
    {
        return std::unexpected(InitError{Task::Torque});
    }

    auto* host_attributes = new osThreadAttr_t{};
    host_attributes->name = "host";
    host_attributes->stack_mem = new StackType_t[HostTaskStackBytes / sizeof(StackType_t)];
    host_attributes->stack_size = HostTaskStackBytes;
    host_attributes->cb_mem = new StaticTask_t;
    host_attributes->cb_size = sizeof(StaticTask_t);
    const auto host_task = osThreadNew(Task_host_communication, nullptr, host_attributes);
    if (host_task == nullptr)
    {
        return std::unexpected(InitError{Task::Host, osThreadTerminate(sample_task)});
    }
    return {};
}
