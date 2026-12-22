#include <chrono>
#include <iostream>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <rmf_building_sim_gz_plugins/components/Door.hpp>
#include <rmf_building_sim_gz_plugins/components/Lift.hpp>

namespace amr_sim_world
{

class LiftCmdSanitizerPlugin
  : public gz::sim::System,
    public gz::sim::ISystemPreUpdate
{
public:
  void PreUpdate(
    const gz::sim::UpdateInfo & info,
    gz::sim::EntityComponentManager & ecm) override
  {
    ecm.Each<gz::sim::components::LiftCmd>(
      [&](const gz::sim::Entity & entity,
          gz::sim::components::LiftCmd * cmd) -> bool
      {
        if (cmd == nullptr) {
          return true;
        }
        auto & data = cmd->Data();
        const int ds = static_cast<int>(data.door_state);
        const bool invalid_door =
          (ds != static_cast<int>(gz::sim::DoorModeCmp::CLOSE) &&
          ds != static_cast<int>(gz::sim::DoorModeCmp::OPEN));
        const bool uninit_boot_cmd =
          (info.simTime < std::chrono::seconds(2) &&
          data.session_id.empty() &&
          data.door_state != gz::sim::DoorModeCmp::CLOSE);

        if (invalid_door || uninit_boot_cmd) {
          data.door_state = gz::sim::DoorModeCmp::CLOSE;
          ecm.SetChanged(
            entity,
            gz::sim::components::LiftCmd::typeId,
            gz::sim::ComponentState::OneTimeChange);
          gzmsg << "[LiftCmdSanitizer] Sanitized invalid/boot LiftCmd door_state="
                << ds << " -> CLOSE (entity=" << entity
                << ", dest=" << data.destination_floor << ")" << std::endl;
        }
        return true;
      });
  }
};

}  // namespace amr_sim_world

GZ_ADD_PLUGIN(
  amr_sim_world::LiftCmdSanitizerPlugin,
  gz::sim::System,
  amr_sim_world::LiftCmdSanitizerPlugin::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(
  amr_sim_world::LiftCmdSanitizerPlugin,
  "amr_lift_cmd_sanitizer")
