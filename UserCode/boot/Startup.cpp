#include "boot/Startup.hpp"

#include <array>
#include <cstddef>

extern "C" {
    constinit boot::Diagnostics boot_diagnostics{};
}

namespace {
    using host_protocol::BootStep;

    class UndoStack final {
    public:
        void push(boot::UndoAction action) {
            // Capacity covers every registration in app.cpp; raise it when adding one.
            if (count_ < actions_.size()) {
                actions_[count_++] = action;
            }
        }

        void run() {
            while (count_ > 0) {
                actions_[--count_]();
            }
        }

    private:
        std::array<boot::UndoAction, 8> actions_{};
        std::size_t count_ = 0;
    };

    constinit UndoStack undo_stack{};

    [[nodiscard]] std::uint8_t cleanupMask(const boot::Cleanup& cleanup) {
        return static_cast<std::uint8_t>(
            ((cleanup.terminate_torque != osOK) << 0U) | ((cleanup.stop_tim3 != HAL_OK) << 1U) |
            ((cleanup.stop_tim2 != HAL_OK) << 2U) | ((cleanup.unregister_tim3 != HAL_OK) << 3U) |
            ((cleanup.unregister_tim2 != HAL_OK) << 4U) |
            ((cleanup.abort_uart_rx != HAL_OK) << 5U) | ((cleanup.stop_adc_dma != HAL_OK) << 6U) |
            ((cleanup.power_down_ads != ADS1220::Status::Ok) << 7U));
    }

    void report(UART_HandleTypeDef* uart) {
        const auto& failure = boot_diagnostics.failure;
        host_protocol::Frame frame;
        host_protocol::encodeBootFault(failure.step,
            static_cast<std::uint8_t>(failure.uart_step),
            cleanupMask(boot_diagnostics.cleanup),
            failure.status,
            frame);
        const auto interval = osKernelGetTickFreq();

        // No application TX task is allowed to run, so polling TX is independent of the
        // driver's RX state and DMA callbacks.
        for (;;) {
            boot_diagnostics.report_status =
                HAL_UART_Transmit(uart, frame.data(), frame.size(), 20U);
            // Repeat for an operator who connects after the failure. Never spin if delay fails.
            if (osDelay(interval) != osOK) {
                return;
            }
        }
    }
} // namespace

namespace boot {
    std::unexpected<Failure> fail(BootStep step, std::int32_t status) {
        return std::unexpected(Failure{step, status});
    }

    std::unexpected<Failure> fail(const Torque::TorqueSensor::Error& error) {
        using Stage = Torque::TorqueSensor::Stage;
        switch (error.stage) {
            case Stage::Init:
                return fail(BootStep::InitializeAds, error.status);
            case Stage::SettleDelay:
                return fail(BootStep::BiasSettlingDelay, error.status);
            case Stage::SampleDelay:
                return fail(BootStep::BiasSampleDelay, error.status);
            case Stage::Sample:
            case Stage::Filter:
                break;
        }
        return fail(BootStep::BiasSample, error.status);
    }

    void onRollback(UndoAction action) {
        undo_stack.push(action);
    }

    void handleFailure(const Failure& failure, UART_HandleTypeDef* report_uart) {
        boot_diagnostics.failure = failure;
        undo_stack.run();
        report(report_uart);
    }
} // namespace boot
