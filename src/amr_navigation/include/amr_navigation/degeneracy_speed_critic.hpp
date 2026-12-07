#ifndef AMR_NAVIGATION__DEGENERACY_SPEED_CRITIC_HPP_
#define AMR_NAVIGATION__DEGENERACY_SPEED_CRITIC_HPP_

#include <atomic>
#include <cstdint>
#include <string>

#include "amr_msgs/msg/localization_health.hpp"
#include "nav2_mppi_controller/critic_data.hpp"
#include "nav2_mppi_controller/critic_function.hpp"
#include "nav2_mppi_controller/tools/utils.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mppi::critics
{

/**
 * @brief Dynamic MPPI critic that smoothly caps linear and angular velocity
 * trajectories when LocalizationHealth indicates corridor degeneracy or low scan inliers.
 */
class DegeneracySpeedCritic : public CriticFunction
{
public:
  void initialize() override;
  void score(CriticData & data) override;

private:
  void onHealth(const amr_msgs::msg::LocalizationHealth::SharedPtr msg);

  float cost_weight_{15.0f};
  unsigned int cost_power_{2};
  std::string health_topic_{"/amr_1/localization_health"};
  float nominal_vx_max_{0.75f};
  float degraded_vx_max_{0.28f};
  float nominal_wz_max_{1.2f};
  float degraded_wz_max_{0.55f};
  float inlier_low_threshold_{0.65f};
  float health_timeout_sec_{2.0f};

  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Subscription<amr_msgs::msg::LocalizationHealth>::SharedPtr health_sub_;
  std::atomic<float> risk_level_{0.0f};
  std::atomic<int64_t> last_msg_ns_{0};
};

}  // namespace mppi::critics

#endif  // AMR_NAVIGATION__DEGENERACY_SPEED_CRITIC_HPP_
