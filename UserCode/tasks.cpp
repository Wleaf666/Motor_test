#include "tasks.hpp"

#include "app.hpp"
#include "FreeRTOS.h"
#include "task.h"

namespace {
    constexpr uint32_t TorqueStackBytes = 1024U;
    constexpr uint32_t HostStackBytes = 512U;
    static_assert(TorqueStackBytes % sizeof(StackType_t) == 0);
    static_assert(HostStackBytes % sizeof(StackType_t) == 0);

    alignas(portBYTE_ALIGNMENT) StackType_t torque_stack[TorqueStackBytes / sizeof(StackType_t)];
    alignas(portBYTE_ALIGNMENT) StackType_t host_stack[HostStackBytes / sizeof(StackType_t)];
    alignas(portBYTE_ALIGNMENT) StaticTask_t torque_tcb;
    alignas(portBYTE_ALIGNMENT) StaticTask_t host_tcb;

    constexpr osThreadAttr_t torque_attributes{
        .name = "torque",
        .cb_mem = &torque_tcb,
        .cb_size = sizeof(torque_tcb),
        .stack_mem = torque_stack,
        .stack_size = sizeof(torque_stack),
    };
    constexpr osThreadAttr_t host_attributes{
        .name = "host",
        .cb_mem = &host_tcb,
        .cb_size = sizeof(host_tcb),
        .stack_mem = host_stack,
        .stack_size = sizeof(host_stack),
    };
}

std::expected<void, Tasks::InitError> Tasks::init(AppRuntime& runtime) {
    const auto sample = osThreadNew(AppRuntime::sampleTask, &runtime, &torque_attributes);
    if (sample == nullptr) {
        return std::unexpected(InitError{Task::Torque});
    }
    if (osThreadNew(AppRuntime::transmitTask, &runtime, &host_attributes) == nullptr) {
        return std::unexpected(InitError{Task::Host, osThreadTerminate(sample)});
    }
    return {};
}
