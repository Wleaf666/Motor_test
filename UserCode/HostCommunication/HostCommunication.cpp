#include "HostCommunication.hpp"

HostCommunication* HostCommunication::Instance_ = nullptr;

HostCommunication::HostCommunication(UART_HandleTypeDef* huart, float max_voltage) :
    Receiver(huart, RxBuffer_), MaxVoltage_(max_voltage)
{
}

bool HostCommunication::Init()
{
    if (Initialized_ || (Instance_ != nullptr && Instance_ != this) || !CheckConfig())
    {
        return false;
    }

    Instance_ = this;
    if (!RegisterCallbacks() || !startReceive())
    {
        HAL_UART_AbortReceive(huart());
        Instance_ = nullptr;
        return false;
    }
    Initialized_ = true;
    return true;
}

bool HostCommunication::takeCommand(host_protocol::Command& command)
{
    if (hasPendingResponse())
    {
        return false;
    }
    const uint32_t read = command_read_.load(std::memory_order_relaxed);
    if (read == command_write_.load(std::memory_order_acquire))
    {
        return false;
    }
    command = commands_[read % CommandCapacity];
    command_read_.store(read + 1U, std::memory_order_release);
    return true;
}

bool HostCommunication::publishResponse(const host_protocol::Response& response)
{
    if (hasPendingResponse() || !host_protocol::encodeResponse(response, pending_response_))
    {
        return false;
    }
    response_pending_.store(true, std::memory_order_release);
    return true;
}

bool HostCommunication::hasPendingResponse() const
{
    return response_pending_.load(std::memory_order_acquire);
}

HAL_StatusTypeDef HostCommunication::acquireTx()
{
    if (TxBusy_.load(std::memory_order_acquire))
    {
        auto* uart = huart();
        // A zero DMA count alone is not enough: the UART may still shift the final byte.
        // Conversely, TC may be stale while DMA still has bytes. Require both facts.
        if (__HAL_DMA_GET_COUNTER(uart->hdmatx) != 0U ||
            __HAL_UART_GET_FLAG(uart, UART_FLAG_TC) == RESET)
        {
            return HAL_BUSY;
        }
        // Quiesce old DMA/TC interrupts and restore HAL state before starting another frame.
        // No timeout, busy-wait, reinitialization or application-side register writes.
        const auto status = HAL_UART_AbortTransmit(uart);
        if (status != HAL_OK)
        {
            return status;
        }
        TxBusy_.store(false, std::memory_order_release);
    }

    bool expected = false;
    return TxBusy_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)
        ? HAL_OK : HAL_BUSY;
}

HAL_StatusTypeDef HostCommunication::sendPendingResponse()
{
    if (!Initialized_)
    {
        return HAL_ERROR;
    }
    if (!hasPendingResponse())
    {
        return HAL_OK;
    }
    const auto acquired = acquireTx();
    if (acquired != HAL_OK)
    {
        return acquired;
    }
    TxBuffer_ = pending_response_;
    const auto status = HAL_UART_Transmit_DMA(huart(), TxBuffer_.data(), TxBuffer_.size());
    if (status == HAL_OK)
    {
        response_pending_.store(false, std::memory_order_release);
    }
    else
    {
        TxBusy_.store(false, std::memory_order_release);
    }
    return status;
}

HAL_StatusTypeDef HostCommunication::SendFeedback(float voltage, float torque)
{
    if (!Initialized_)
    {
        return HAL_ERROR;
    }
    const auto acquired = acquireTx();
    if (acquired != HAL_OK)
    {
        return acquired;
    }
    if (!host_protocol::EncodeFeedback(voltage, torque, TxSequence_, TxBuffer_))
    {
        TxBusy_.store(false, std::memory_order_release);
        return HAL_ERROR;
    }
    const auto status = HAL_UART_Transmit_DMA(huart(), TxBuffer_.data(), TxBuffer_.size());
    if (status == HAL_OK)
    {
        ++TxSequence_;
    }
    else
    {
        TxBusy_.store(false, std::memory_order_release);
    }
    return status;
}

const std::array<uint8_t, 1>& HostCommunication::header() const
{
    static constexpr std::array<uint8_t, 1> value{host_protocol::Header};
    return value;
}

bool HostCommunication::decode(const uint8_t* data)
{
    // DMA 已开始接下一帧，先复制到固定大小栈快照，禁止保存 DMA 数据指针。
    host_protocol::Frame frame;
    std::memcpy(frame.data(), data, frame.size());
    host_protocol::Command command;
    if (!host_protocol::decodeCommand(frame, command) ||
        (command.type == host_protocol::CommandType::SetVoltage &&
         (!std::isfinite(command.value) || command.value < 0.0f || command.value > MaxVoltage_)))
    {
        return false;
    }
    const uint32_t write = command_write_.load(std::memory_order_relaxed);
    if (write - command_read_.load(std::memory_order_acquire) == CommandCapacity)
    {
        return false; // Preserve all eight older commands; drop the incoming frame.
    }
    commands_[write % CommandCapacity] = command;
    command_write_.store(write + 1U, std::memory_order_release);
    return true;
}

void HostCommunication::ErrorCallback()
{
    auto* uart = huart();
    const bool tx_dma_error = (uart->ErrorCode & HAL_UART_ERROR_DMA) != 0U &&
        uart->hdmatx != nullptr && uart->hdmatx->ErrorCode != HAL_DMA_ERROR_NONE;
    if (tx_dma_error && HAL_UART_AbortTransmit(uart) == HAL_OK)
    {
        // 只有确认 DMA 已停止后，才允许重用发送缓冲区。
        TxBusy_.store(false, std::memory_order_release);
    }
    errorHandler(); // 复用接收器的 RX 错误恢复，不干预正常 TX。
}

bool HostCommunication::CheckConfig() const
{
    const auto* uart = huart();
    if (uart == nullptr || uart->hdmarx == nullptr || uart->hdmatx == nullptr ||
        !std::isfinite(MaxVoltage_) || MaxVoltage_ <= 0.0f)
    {
        return false;
    }

    const auto& rx = uart->hdmarx->Init;
    const auto& tx = uart->hdmatx->Init;
    // CubeMX 负责配置；这里只确认当前协议所需的 RX 循环 / TX 单次字节传输。
    return rx.Mode == DMA_CIRCULAR && tx.Mode == DMA_NORMAL &&
           rx.Direction == DMA_PERIPH_TO_MEMORY && tx.Direction == DMA_MEMORY_TO_PERIPH &&
           rx.MemDataAlignment == DMA_MDATAALIGN_BYTE && tx.MemDataAlignment == DMA_MDATAALIGN_BYTE &&
           rx.PeriphDataAlignment == DMA_PDATAALIGN_BYTE && tx.PeriphDataAlignment == DMA_PDATAALIGN_BYTE &&
           rx.MemInc == DMA_MINC_ENABLE && tx.MemInc == DMA_MINC_ENABLE &&
           rx.PeriphInc == DMA_PINC_DISABLE && tx.PeriphInc == DMA_PINC_DISABLE;
}

bool HostCommunication::RegisterCallbacks()
{
    auto* uart = huart();
    return HAL_UART_RegisterCallback(uart, HAL_UART_RX_COMPLETE_CB_ID, RxCompleteCallback) == HAL_OK &&
           HAL_UART_RegisterCallback(uart, HAL_UART_TX_COMPLETE_CB_ID, TxCompleteCallback) == HAL_OK &&
           HAL_UART_RegisterCallback(uart, HAL_UART_ERROR_CB_ID, UartErrorCallback) == HAL_OK;
}

HostCommunication* HostCommunication::FromHandle(UART_HandleTypeDef* uart)
{
    return Instance_ != nullptr && Instance_->huart() == uart ? Instance_ : nullptr;
}

void HostCommunication::RxCompleteCallback(UART_HandleTypeDef* uart)
{
    if (auto* host = FromHandle(uart))
    {
        host->receiveCallback();
    }
}

void HostCommunication::TxCompleteCallback(UART_HandleTypeDef* uart)
{
    if (auto* host = FromHandle(uart))
    {
        host->TxBusy_.store(false, std::memory_order_release);
    }
}

void HostCommunication::UartErrorCallback(UART_HandleTypeDef* uart)
{
    if (auto* host = FromHandle(uart))
    {
        host->ErrorCallback();
    }
}
