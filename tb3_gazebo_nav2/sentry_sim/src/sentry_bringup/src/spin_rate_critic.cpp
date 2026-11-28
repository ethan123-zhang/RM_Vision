// MPPI 小陀螺 critic（计划任务 4.3）：把"允许的旋转速率"变成候选轨迹的软代价。
//
// 工作方式
//   1. 订阅 `/sentry/spin_request`（std_msgs/Float32，rad/s），记下参考角速度与到达时刻；
//   2. 每次 MPPI 打分时，对每条候选轨迹用 `trajectories.yaws` 相邻差分 / model_dt 算
//      预测角速度，超出容差的部分累加成额外代价（见 spin_rate_critic_core.hpp 的纯函数）；
//   3. 请求没收到 / 参考值为 0 / 超过 request_timeout 未更新 → **不加任何代价**，
//      行为与不装这个 critic 完全一致（单测断言这一点）。
//
// 只影响角速度目标，不动平移；障碍物与路径跟踪的 critic 照旧参与打分。
// 类名必须落在 `mppi::critics` 命名空间：MPPI 的 critic 加载器按
// `mppi::critics::<critics 列表里的名字>` 解析插件。

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "nav2_mppi_controller/critic_function.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"

#include "sentry_bringup/spin_rate_critic_core.hpp"

namespace mppi::critics
{

class SpinRateCritic : public CriticFunction
{
public:
  void initialize() override
  {
    auto getParam = parameters_handler_->getParamGetter(name_);
    getParam(weight_, "cost_weight", 40.0f);
    getParam(tolerance_, "rate_tolerance", 0.15f);
    getParam(timeout_s_, "request_timeout", 0.30);
    getParam(topic_, "request_topic", std::string("/sentry/spin_request"));

    auto node = parent_.lock();
    if (!node) {
      RCLCPP_ERROR(logger_, "SpinRateCritic: no parent node, disabled");
      return;
    }
    // 与任务层发布者一致：reliable、volatile、depth 1
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    subscription_ = node->create_subscription<std_msgs::msg::Float32>(
      topic_, qos,
      [this, node](const std_msgs::msg::Float32::SharedPtr msg) {
        target_ = msg->data;
        last_rx_s_ = node->now().seconds();
        received_ = true;
      });
    RCLCPP_INFO(
      logger_,
      "SpinRateCritic: topic=%s weight=%.2f tolerance=%.2f rad/s timeout=%.2f s",
      topic_.c_str(), weight_, tolerance_, timeout_s_);
  }

  void score(CriticData & data) override
  {
    if (!enabled_ || !received_ || !subscription_) {
      return;
    }
    auto node = parent_.lock();
    if (!node) {
      return;
    }
    const double age = node->now().seconds() - last_rx_s_;
    if (!spinRequestActive(received_, age, target_, timeout_s_)) {
      return;                     // 没请求 / 为零 / 过期：额外代价为 0
    }

    const auto & yaws = data.trajectories.yaws;
    if (yaws.shape(0) == 0 || yaws.shape(1) < 2) {
      return;
    }
    const float dt = data.model_dt;
    if (dt <= 1e-6f) {
      return;
    }

    const std::size_t batch = static_cast<std::size_t>(yaws.shape(0));
    const std::size_t steps = static_cast<std::size_t>(yaws.shape(1));
    std::vector<float> rates(steps - 1);
    for (std::size_t b = 0; b < batch; ++b) {
      for (std::size_t t = 1; t < steps; ++t) {
        rates[t - 1] = wrapToPi(
          static_cast<float>(yaws(b, t)) - static_cast<float>(yaws(b, t - 1))) / dt;
      }
      const float cost = spinRateExtraCost(target_, rates.data(), rates.size(), tolerance_);
      if (cost > 0.0f) {
        data.costs(b) += weight_ * cost;
      }
    }
  }

private:
  float weight_{40.0f};
  float tolerance_{0.15f};
  double timeout_s_{0.30};
  std::string topic_;
  float target_{0.0f};
  bool received_{false};
  double last_rx_s_{-1.0e9};
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr subscription_;
};

}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::SpinRateCritic, mppi::critics::CriticFunction)