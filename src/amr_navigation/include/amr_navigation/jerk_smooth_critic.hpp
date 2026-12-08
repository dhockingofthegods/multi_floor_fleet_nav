#ifndef AMR_NAVIGATION__JERK_SMOOTH_CRITIC_HPP_
#define AMR_NAVIGATION__JERK_SMOOTH_CRITIC_HPP_

#include "nav2_mppi_controller/critic_data.hpp"
#include "nav2_mppi_controller/critic_function.hpp"

namespace mppi::critics
{

/**
 * @brief Autoware-style Motion Velocity smoothness MPPI critic that penalizes
 * high linear and angular jerk across sampled control rollouts to protect fragile cargo.
 */
class JerkSmoothCritic : public CriticFunction
{
public:
  void initialize() override;
  void score(CriticData & data) override;

private:
  float cost_weight_{6.0f};
  unsigned int cost_power_{2};
  float linear_jerk_weight_{1.0f};
  float angular_jerk_weight_{0.4f};
  float max_linear_jerk_{2.5f};
  float max_angular_jerk_{4.0f};
};

}  // namespace mppi::critics

#endif  // AMR_NAVIGATION__JERK_SMOOTH_CRITIC_HPP_
