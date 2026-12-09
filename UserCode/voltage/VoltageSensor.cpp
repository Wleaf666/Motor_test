#include "voltage/VoltageSensor.hpp"

namespace {
    constexpr float AdcMax = 4095.0f; // 12-bit right-aligned conversion.
} // namespace

VoltageSensor::VoltageSensor(ADC_HandleTypeDef* adc, const Config& config)
    : adc_{adc}, reference_{config.reference},
      divider_total_{config.divider_top + config.divider_bottom},
      divider_bottom_{config.divider_bottom} {}

HAL_StatusTypeDef VoltageSensor::calibrate() {
    return HAL_ADCEx_Calibration_Start(adc_, ADC_SINGLE_ENDED);
}

HAL_StatusTypeDef VoltageSensor::start() {
    return HAL_ADC_Start_DMA(adc_,
        reinterpret_cast<std::uint32_t*>(samples_.data()),
        samples_.size());
}

HAL_StatusTypeDef VoltageSensor::stop() {
    return HAL_ADC_Stop_DMA(adc_);
}

float VoltageSensor::adcVoltage(std::size_t rank) const {
    return samples_[rank] / AdcMax * reference_;
}

float VoltageSensor::outputVoltage() const {
    return adcVoltage(OutputRank) * divider_total_ / divider_bottom_;
}

float VoltageSensor::auxiliaryVoltage() const {
    return adcVoltage(AuxiliaryRank);
}
