#include "amr_navigation/jerk_smooth_critic.hpp"

#include <algorithm>
#include <cmath>

#include "pluginlib/class_list_macros.hpp"

namespace mppi::critics
{

void JerkSmoothCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(cost_weight_, "cost_weight", 2.0f);
  int power_tmp = 1;
  getParam(power_tmp, "cost_power", 1);
  cost_power_ = static_cast<unsigned int>(std::max(1, power_tmp));
  getParam(linear_jerk_weight_, "linear_jerk_weight", 1.0f);
  getParam(angular_jerk_weight_, "angular_jerk_weight", 0.35f);
  getParam(max_linear_jerk_, "max_linear_jerk", 0.12f);
  getParam(max_angular_jerk_, "max_angular_jerk", 0.25f);

  RCLCPP_INFO(
    logger_,
    "JerkSmoothCritic configured (weight=%.2f, power=%u, thr_lin=%.2f, thr_ang=%.2f)",
    cost_weight_, cost_power_, max_linear_jerk_, max_angular_jerk_);
}

void JerkSmoothCritic::score(CriticData & data)
{
  if (!enabled_) {
    return;
  }

  const size_t batch_size = data.state.vx.shape(0);
  const size_t time_steps = data.state.vx.shape(1);
  if (time_steps < 3 || data.model_dt <= 1e-4f) {
    return;
  }

  const float dt = data.model_dt;
  const auto & vx = data.state.vx;
  const auto & wz = data.state.wz;

  for (size_t b = 0; b < batch_size; ++b) {
    float traj_pen = 0.0f;
    for (size_t t = 2; t < time_steps; ++t) {
      // Discrete 2nd difference (proportional to jerk * dt^2, naturally O(0.05..0.3))
      const float d2v = std::abs(vx(b, t) - 2.0f * vx(b, t - 1) + vx(b, t - 2));
      const float d2w = std::abs(wz(b, t) - 2.0f * wz(b, t - 1) + wz(b, t - 2));

      const float d2v_ex = std::max(d2v - max_linear_jerk_, 0.0f);
      const float d2w_ex = std::max(d2w - max_angular_jerk_, 0.0f);

      traj_pen += (
        linear_jerk_weight_ * (0.2f * d2v + d2v_ex) +
        angular_jerk_weight_ * (0.2f * d2w + d2w_ex)) * dt;
    }

    float cost_add = traj_pen;
    for (unsigned int p = 1; p < cost_power_; ++p) {
      cost_add *= traj_pen;
    }
    data.costs(b) += cost_add * cost_weight_;
  }
}

}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::JerkSmoothCritic, mppi::critics::CriticFunction)
