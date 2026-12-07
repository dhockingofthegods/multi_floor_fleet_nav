#include "amr_navigation/degeneracy_speed_critic.hpp"

#include <algorithm>
#include <cmath>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Warray-bounds"
#pragma GCC diagnostic ignored "-Wstringop-overflow"
#include <xtensor/xmath.hpp>
#pragma GCC diagnostic pop

#include "pluginlib/class_list_macros.hpp"

namespace mppi::critics
{

void DegeneracySpeedCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(cost_weight_, "cost_weight", 15.0f);
  int power_tmp = 2;
  getParam(power_tmp, "cost_power", 2);
  cost_power_ = static_cast<unsigned int>(std::max(1, power_tmp));
  getParam(health_topic_, "health_topic", std::string("/amr_1/localization_health"));
  getParam(nominal_vx_max_, "nominal_vx_max", 0.75f);
  getParam(degraded_vx_max_, "degraded_vx_max", 0.28f);
  getParam(nominal_wz_max_, "nominal_wz_max", 1.2f);
  getParam(degraded_wz_max_, "degraded_wz_max", 0.55f);
  getParam(inlier_low_threshold_, "inlier_low_threshold", 0.65f);
  getParam(health_timeout_sec_, "health_timeout_sec", 2.0f);

  auto node = parent_.lock();
  if (!node) {
    throw std::runtime_error("DegeneracySpeedCritic failed to lock parent node");
  }
  clock_ = node->get_clock();

  health_sub_ = node->create_subscription<amr_msgs::msg::LocalizationHealth>(
    health_topic_, 10,
    std::bind(&DegeneracySpeedCritic::onHealth, this, std::placeholders::_1));

  RCLCPP_INFO(
    logger_,
    "DegeneracySpeedCritic configured (topic=%s, nominal_v=%.2f -> degraded_v=%.2f, weight=%.1f)",
    health_topic_.c_str(), nominal_vx_max_, degraded_vx_max_, cost_weight_);
}

void DegeneracySpeedCritic::onHealth(const amr_msgs::msg::LocalizationHealth::SharedPtr msg)
{
  const float deg_risk = msg->is_degenerate ? 1.0f : 0.0f;
  const float inlier_risk = std::clamp(
    (inlier_low_threshold_ - msg->scan_inlier_ratio) / 0.35f, 0.0f, 1.0f);
  const float combined = std::clamp(std::max(deg_risk, inlier_risk), 0.0f, 1.0f);

  risk_level_.store(combined, std::memory_order_relaxed);
  last_msg_ns_.store(clock_->now().nanoseconds(), std::memory_order_relaxed);
}

void DegeneracySpeedCritic::score(CriticData & data)
{
  if (!enabled_) {
    return;
  }

  const int64_t last_ns = last_msg_ns_.load(std::memory_order_relaxed);
  if (last_ns <= 0) {
    return;
  }
  const double age_sec =
    static_cast<double>(clock_->now().nanoseconds() - last_ns) * 1e-9;
  if (age_sec > static_cast<double>(health_timeout_sec_)) {
    return;
  }

  const float r = risk_level_.load(std::memory_order_relaxed);
  if (r <= 0.01f) {
    return;
  }

  const float v_cap = nominal_vx_max_ - r * (nominal_vx_max_ - degraded_vx_max_);
  const float w_cap = nominal_wz_max_ - r * (nominal_wz_max_ - degraded_wz_max_);

  const auto vx_excess = xt::maximum(xt::fabs(data.state.vx) - v_cap, 0.0f);
  const auto wz_excess = xt::maximum(xt::fabs(data.state.wz) - w_cap, 0.0f);

  if (cost_power_ > 1) {
    data.costs += xt::pow(
      xt::sum(vx_excess + 0.5f * wz_excess, {1}, xt::evaluation_strategy::immediate) *
      data.model_dt,
      cost_power_) * cost_weight_;
  } else {
    data.costs +=
      xt::sum(vx_excess + 0.5f * wz_excess, {1}, xt::evaluation_strategy::immediate) *
      data.model_dt * cost_weight_;
  }
}

}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::DegeneracySpeedCritic, mppi::critics::CriticFunction)
