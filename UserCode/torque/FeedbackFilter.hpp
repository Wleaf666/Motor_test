#pragma once

#include <cmath>
#include <utility>
#include "EKF.hpp"

namespace Torque
{
/** Task-owned magnitude estimation using the cpkg one-dimensional EKF core.
 * Q is process variance per new sample; R is measurement variance, not Hz.
 * No timer/PID work is performed here. configure and update have one task owner.
 */
class FeedbackFilter final
{
public:
    bool configure(float process_noise, float measurement_noise)
    {
        if (!std::isfinite(process_noise) || process_noise < 0.0f ||
            !std::isfinite(measurement_noise) || measurement_noise <= 0.0f)
        {
            return false;
        }
        filter_.Q[0][0] = process_noise;
        measurement_noise_[0][0] = measurement_noise;
        initialized_ = false;
        return true;
    }

    // Call only once per successful ADC reading, never repeatedly on cached data.
    // Invalid input or numerical failure leaves the caller's published value unchanged.
    bool update(float signed_torque, float& magnitude)
    {
        if (!std::isfinite(signed_torque) || measurement_noise_[0][0] <= 0.0f)
        {
            initialized_ = false;
            return false;
        }
        const float sample = std::fabs(signed_torque);
        if (!initialized_)
        {
            filter_.x[0] = sample;
            filter_.P[0][0] = measurement_noise_[0][0];
            initialized_ = true;
        }
        else
        {
            const float variance = filter_.P[0][0] + filter_.Q[0][0] + measurement_noise_[0][0];
            if (!std::isfinite(variance) || variance <= 0.0f || !std::isfinite(1.0f / variance))
            {
                initialized_ = false;
                return false;
            }
            filter_.predict(filter_.x, Identity);
            math::Vec<float, 1> innovation{};
            innovation[0] = sample - filter_.x[0];
            filter_.update(innovation, Identity, measurement_noise_);
            if (!std::isfinite(filter_.x[0]) || filter_.x[0] < 0.0f ||
                !std::isfinite(filter_.P[0][0]) || filter_.P[0][0] < 0.0f)
            {
                initialized_ = false;
                return false;
            }
        }
        magnitude = filter_.x[0];
        return true;
    }

private:
    static constexpr auto Identity = math::Mat<float, 1, 1>::identity();
    math::ekf::EKF<float, 1> filter_{};
    math::Mat<float, 1, 1> measurement_noise_{};
    bool initialized_ = false;
};
} // namespace Torque
