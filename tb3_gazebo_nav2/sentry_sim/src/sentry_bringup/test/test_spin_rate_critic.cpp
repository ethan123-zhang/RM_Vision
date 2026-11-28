// 小陀螺 critic 纯逻辑的离线用例（计划任务 4.3 的"请求未收到/为零/过期时额外代价为零"）。
//
// 跑法：colcon test --packages-select sentry_bringup --ctest-args -R spin_rate
//      或直接跑 install 目录下的 test_spin_rate_critic

#include <cmath>
#include <limits>
#include <vector>

#include "gtest/gtest.h"

#include "sentry_bringup/spin_rate_critic_core.hpp"

using mppi::critics::spinRateExtraCost;
using mppi::critics::spinRequestActive;
using mppi::critics::wrapToPi;

TEST(SpinRequestActive, NoMessageIsInactive)
{
  // 没收到过消息：即使参考值看起来有效也不能算有效
  EXPECT_FALSE(spinRequestActive(false, 0.0, 0.8f, 0.30));
}

TEST(SpinRequestActive, ZeroTargetIsInactive)
{
  EXPECT_FALSE(spinRequestActive(true, 0.0, 0.0f, 0.30));
  EXPECT_FALSE(spinRequestActive(true, 0.0, 1e-4f, 0.30));
}

TEST(SpinRequestActive, StaleRequestIsInactive)
{
  EXPECT_TRUE(spinRequestActive(true, 0.29, 0.8f, 0.30));
  EXPECT_FALSE(spinRequestActive(true, 0.31, 0.8f, 0.30));
  // 时间倒流/异常 age 也不能当成有效
  EXPECT_FALSE(spinRequestActive(true, -1.0, 0.8f, 0.30));
}

TEST(SpinRequestActive, WrongTimeoutIsInactive)
{
  EXPECT_FALSE(spinRequestActive(true, 0.0, 0.8f, 0.0));
}

TEST(SpinRateExtraCost, ZeroWhenSequenceEmpty)
{
  EXPECT_FLOAT_EQ(spinRateExtraCost(0.8f, nullptr, 0, 0.15f), 0.0f);
}

TEST(SpinRateExtraCost, ZeroWithinTolerance)
{
  const std::vector<float> rates{0.75f, 0.80f, 0.90f};
  // 全部落在 target ± tolerance 内
  EXPECT_FLOAT_EQ(
    spinRateExtraCost(0.8f, rates.data(), rates.size(), 0.15f), 0.0f);
}

TEST(SpinRateExtraCost, GrowsWithRateError)
{
  const std::vector<float> slow{0.2f, 0.2f, 0.2f};
  const std::vector<float> fast{0.75f, 0.75f, 0.75f};
  const float slow_cost = spinRateExtraCost(0.8f, slow.data(), slow.size(), 0.10f);
  const float fast_cost = spinRateExtraCost(0.8f, fast.data(), fast.size(), 0.10f);
  EXPECT_GT(slow_cost, 0.0f);
  EXPECT_GT(slow_cost, fast_cost);
  // 0.8-0.2-0.1 = 0.5；0.8-0.75-0.1 < 0  => 0
  EXPECT_NEAR(slow_cost, 0.5f, 1e-5f);
}

TEST(SpinRateExtraCost, SignSymmetric)
{
  const std::vector<float> positive{0.2f, 0.2f};
  const std::vector<float> negative{-1.4f, -1.4f};
  const float a = spinRateExtraCost(0.8f, positive.data(), positive.size(), 0.0f);
  const float b = spinRateExtraCost(-0.8f, negative.data(), negative.size(), 0.0f);
  EXPECT_NEAR(a, b, 1e-5f);
}

TEST(SpinRateExtraCost, NegativeTargetSupported)
{
  const std::vector<float> rates{-0.75f, -0.80f};
  EXPECT_FLOAT_EQ(
    spinRateExtraCost(-0.8f, rates.data(), rates.size(), 0.15f), 0.0f);
}

TEST(WrapToPi, HandlesWrapAround)
{
  // ±π 是分支切点，两种符号都合法；比绝对值
  EXPECT_NEAR(std::fabs(wrapToPi(3.0f * 3.14159265f)), 3.14159265f, 1e-4f);
  EXPECT_NEAR(std::fabs(wrapToPi(-3.0f * 3.14159265f)), 3.14159265f, 1e-4f);
  EXPECT_NEAR(wrapToPi(0.1f), 0.1f, 1e-6f);
  // 3π/2 -> -π/2（跨分支的典型情况）
  EXPECT_NEAR(wrapToPi(1.5f * 3.14159265f), -0.5f * 3.14159265f, 1e-4f);
}