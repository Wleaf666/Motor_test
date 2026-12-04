#pragma once

#include "HostProtocol.hpp"
#include "UartRxSync.hpp"

#include <atomic>
#include <expected>
#include <optional>

/**
 * @brief 固定帧上位机通信：有序命令、单待发应答及电压/扭矩反馈。
 *
 * 一个长期存活的对象独占 USART 及 RX/TX 回调，Init 在启动任务前调用。
 * 一个任务顺序调用 takeCommand/publishResponse，一个发送任务独占两种 Send 方法。
 * ISR 只验证帧并入队，不执行控制，不分配堆内存；FIFO 满时丢弃新命令。
 */
class HostCommunication final : private protocol::UartRxSync<1, host_protocol::FrameSize, true>
{
public:
    HostCommunication(UART_HandleTypeDef* huart, float max_voltage);
    HostCommunication(const HostCommunication&) = delete;
    HostCommunication& operator=(const HostCommunication&) = delete;

    enum class InitStep : uint8_t
    {
        None = 0, AlreadyActive = 1, CheckConfig = 2, RegisterRx = 3,
        RegisterTx = 4, RegisterError = 5, StartReceive = 6,
    };
    struct InitError
    {
        InitStep step;
        HAL_StatusTypeDef hal_status = HAL_OK; // Meaningful only for callback registration errors.
        HAL_StatusTypeDef abort_status = HAL_OK;
    };

    [[nodiscard]] std::expected<void, InitError> Init();
    // Boot rollback only, before the TX task is allowed to run.
    [[nodiscard]] HAL_StatusTypeDef abortStartupReceive();
    // Empty when there is no command, or the pending response blocks consumption.
    [[nodiscard]] std::optional<host_protocol::Command> takeCommand();
    enum class PublishError : uint8_t { ResponsePending, InvalidValue };
    // A pending response is never overwritten, including when the new value is invalid.
    [[nodiscard]] std::expected<void, PublishError> publishResponse(const host_protocol::Response& response);
    bool hasPendingResponse() const;
    enum class TxState : uint8_t { Submitted, Idle, Busy };
    enum class TxStep : uint8_t { NotInitialized, Recover, EncodeFeedback, Submit };
    struct TxError
    {
        TxStep step;
        HAL_StatusTypeDef hal_status = HAL_OK; // Meaningful for Recover or Submit.
    };
    using TxResult = std::expected<TxState, TxError>;

    // Only successful DMA submission releases the response slot.
    [[nodiscard]] TxResult sendPendingResponse();
    [[nodiscard]] TxResult SendFeedback(float voltage, float torque);

private:
    using Receiver = protocol::UartRxSync<1, host_protocol::FrameSize, true>;

    bool CheckConfig() const;
    // Single TX task only: never recycle storage before DMA and the UART wire are complete.
    struct TxAccess
    {
        bool acquired = false;
        HAL_StatusTypeDef recovery_status = HAL_OK;
    };
    TxAccess acquireTx();
    std::expected<void, InitError> RegisterCallbacks();
    static HostCommunication* FromHandle(UART_HandleTypeDef* huart);
    static void RxCompleteCallback(UART_HandleTypeDef* huart);
    static void TxCompleteCallback(UART_HandleTypeDef* huart);
    static void UartErrorCallback(UART_HandleTypeDef* huart);

    const std::array<uint8_t, 1>& header() const override;
    bool decode(const uint8_t* data) override;
    void ErrorCallback();

    static_assert(std::atomic<uint32_t>::is_always_lock_free,
                  "ISR command FIFO requires lock-free 32-bit atomic operations");
    static_assert(std::atomic<bool>::is_always_lock_free,
                  "DMA ownership requires lock-free boolean atomic operations");
    static constexpr uint32_t CommandCapacity = 8;
    static_assert(std::atomic<HostCommunication*>::is_always_lock_free);
    static std::atomic<HostCommunication*> Instance_;

    Receiver::Buffer RxBuffer_;
    host_protocol::Frame TxBuffer_{};
    float MaxVoltage_;
    std::array<host_protocol::Command, CommandCapacity> commands_{};
    // ISR owns write, command task owns read. Unsigned distance stays in [0, 8].
    std::atomic<uint32_t> command_write_{0};
    std::atomic<uint32_t> command_read_{0};
    host_protocol::Frame pending_response_{};
    std::atomic<bool> response_pending_{false};
    std::atomic<bool> TxBusy_{false};
    bool Initialized_ = false;
    uint8_t TxSequence_ = 0;
};
