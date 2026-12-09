#pragma once

#include "ADS1220/ADS1220.hpp"
#include "HostCommunication/HostCommunication.hpp"
#include "HostCommunication/HostProtocol.hpp"
#include "torque/TorqueSensor.hpp"

#include "cmsis_os2.h"
#include "main.h"
#include <cstdint>
#include <result/result.hpp>

/**
 * Startup supervision: first-failure record, reverse-order rollback and the 0x83 boot fault
 * report. Init context only; nothing here is used after the application tasks are released.
 */
namespace boot {
    struct Failure {
        host_protocol::BootStep step = host_protocol::BootStep::None;
        // The step identifies the domain of the original status code.
        std::int32_t status = 0;
        HostCommunication::InitStep uart_step = HostCommunication::InitStep::None;
    };

    template <class T = void>
    using result = ::result::Result<Failure, T>;

    // Rollback outcome per resource; encoded bit by bit as the 0x83 frame cleanup mask.
    struct Cleanup {
        osStatus_t terminate_torque = osOK;
        HAL_StatusTypeDef stop_tim3 = HAL_OK;
        HAL_StatusTypeDef stop_tim2 = HAL_OK;
        HAL_StatusTypeDef unregister_tim3 = HAL_OK;
        HAL_StatusTypeDef unregister_tim2 = HAL_OK;
        HAL_StatusTypeDef abort_uart_rx = HAL_OK;
        HAL_StatusTypeDef stop_adc_dma = HAL_OK;
        ADS1220::Status power_down_ads = ADS1220::Status::Ok;
    };

    struct Diagnostics {
        Failure failure;
        Cleanup cleanup;
        HAL_StatusTypeDef report_status = HAL_OK;
    };

    // A failed step with a status code from its own domain (HAL, RTOS or driver status).
    [[nodiscard]] std::unexpected<Failure> fail(host_protocol::BootStep step,
        std::int32_t status = 0);
    // Map a torque sensor failure stage to its stable boot-fault wire identifier.
    [[nodiscard]] std::unexpected<Failure> fail(const Torque::TorqueSensor::Error& error);

    using UndoAction = void (*)();
    // Register right after acquiring a resource; on failure actions run in reverse order.
    void onRollback(UndoAction action);

    // Record the first failure, roll back, then send the 0x83 frame on the CubeMX-initialized
    // UART about once per second. Returns only if the RTOS delay fails.
    void handleFailure(const Failure& failure, UART_HandleTypeDef* report_uart);
} // namespace boot

// Stable debugger symbol; not part of the runtime API.
extern "C" boot::Diagnostics boot_diagnostics;
