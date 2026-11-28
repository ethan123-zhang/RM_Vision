// 双车小陀螺 critic 的纯逻辑部分（计划任务 4.3）。
//
// 单独拆出来是为了能用 gtest 直接断言：
//   * 请求没收到、为零、或过期（age > timeout）时，额外代价必须为 0；
//   * 请求有效时，候选轨迹角速度越接近参考值代价越小。
// 插件本体（src/spin_rate_critic.cpp）只负责订阅话题、把 yaws 差分换算成角速度。

#ifndef SENTRY_BRINGUP__SPIN_RATE_CRITIC_CORE_HPP_
#define SENTRY_BRINGUP__SPIN_RATE_CRITIC_CORE_HPP_

#include <cmath>
#include <cstddef>

namespace mppi::critics
{

/// 视为"没有请求"的参考值死区（rad/s）
constexpr float kSpinRequestEpsilon = 1e-3f;

/// 请求是否有效：收到过、未超时、且参考值非零。
inline bool spinRequestActive(
  bool received, double age_s, float target, double timeout_s)
{
  if (!received || timeout_s <= 0.0) {
    return false;
  }
  if (age_s < 0.0 || age_s > timeout_s) {
    return false;
  }
  return std::fabs(target) > kSpinRequestEpsilon;
}

/// 一条候选轨迹的额外代价：平均(|wz - target| - tolerance) 的正部。
/// 容差内的偏差不计费（避免在参考值附近抖动），超出部分线性累加。
inline float spinRateExtraCost(
  float target, const float * wz, std::size_t count, float tolerance)
{
  if (count == 0) {
    return 0.0f;
  }
  float sum = 0.0f;
  for (std::size_t i = 0; i < count; ++i) {
    const float excess = std::fabs(wz[i] - target) - tolerance;
    if (excess > 0.0f) {
      sum += excess;
    }
  }
  return sum / static_cast<float>(count);
}

/// 角度归一化到 (-pi, pi]，供 yaw 差分使用
inline float wrapToPi(float angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

}  // namespace mppi::critics

#endif  // SENTRY_BRINGUP__SPIN_RATE_CRITIC_CORE_HPP_