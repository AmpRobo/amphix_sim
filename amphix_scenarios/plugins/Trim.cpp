// SPDX-License-Identifier: GPL-3.0-or-later
#include <AmphixCore/actuators/LinkActuator.h>
#include <AmphixCore/core/Robot.h>
#include <AmphixCore/core/SimulationApp.h>
#include <AmphixCore/core/SimulationManager.h>
#include <amphix_ros_wrapper/ROS2ActuatorPluginInterface.h>

namespace amphix
{
// One optional distributed flotation correction per ASR-SDM, independent of
// the screw drives. Without a ratio the stock mesh buoyancy is unchanged.
class Trim final : public LinkActuator, public ROS2ActuatorPluginInterface
{
public:
    explicit Trim(const char* name) : LinkActuator(name)
    {
        debug_.data = std::make_shared<std::vector<glm::vec3>>();
    }
    LinkActuatorType GetLinkActuatorType() const override { return LinkActuatorType::PLUGIN; }

    using Publishers = std::unordered_map<std::string, rclcpp::PublisherBase::SharedPtr>;
    using Topics = std::unordered_map<std::string, std::string>;
    void CreatePublishers(const rclcpp::Node::SharedPtr&, Publishers&, Topics&) const override {}
    void Publish(const rclcpp::Node::SharedPtr&, Publishers&) const override {}

    // Use the wrapper's node during scene loading, not a second ROS node or a
    // per-step subscription. The two inputs are startup parameter names.
    void CreateSubscribers(const rclcpp::Node::SharedPtr& node,
        std::unordered_map<std::string, rclcpp::SubscriptionBase::SharedPtr>&, Topics& inputs) override
    {
        const auto& overrides = node->get_node_parameters_interface()->get_parameter_overrides();
        const auto& ratio = inputs.at("ballast_ratio");
        const auto& height = inputs.at("cb_height");
        if(!overrides.count(ratio) && !overrides.count(height))
            return;
        rcl_interfaces::msg::ParameterDescriptor desc;
        desc.read_only = true;
        ratio_ = node->has_parameter(ratio) ? node->get_parameter(ratio).as_double()
                                            : node->declare_parameter<double>(ratio, 0., desc);
        height_ = node->has_parameter(height) ? node->get_parameter(height).as_double()
                                              : node->declare_parameter<double>(height, 0., desc);
        if(!std::isfinite(ratio_) || ratio_ <= 0 || !std::isfinite(height_) ||
           !SimulationApp::GetApp()->GetSimulationManager()->GetOcean())
        {
            RCLCPP_ERROR(node->get_logger(), "Trim needs an ocean, positive ballast_ratio and finite cb_height");
            ratio_ = 0;
        }
    }

    void Update(Scalar) override
    {
        if(!ratio_)
            return;
        auto* sim = SimulationApp::GetApp()->GetSimulationManager();
        auto* ocean = sim->GetOcean();
        if(!robot_)
            robot_ = sim->GetRobot(GetName().substr(0, GetName().rfind('/')));
        if(!robot_ || !ocean)
            return;

        const Scalar density = ocean->GetLiquid().density;
        for(size_t i = 0; auto* link = robot_->GetLink(i); ++i)
        {
            Vector3 lo, hi;
            link->GetAabb(lo, hi);
            if(ocean->GetDepth(hi) <= 0) // Flat surface, NED coordinates.
                continue;
            const Transform cg = link->GetCgTransform();
            const Vector3 cb = cg.getBasis() * link->GetCb();
            const Scalar volume = link->GetVolume();
            if(volume <= 0)
                continue;
            Vector3 force = -density * volume * sim->GetGravity();
            Vector3 torque = cb.cross(force);
            if(ocean->GetDepth(lo) <= 0)
            {
                // Query the same clipped mesh integral even for non-buoyant
                // rotor proxies, for which the stock solver skips this step.
                force.setZero();
                torque.setZero();
                Vector3 unused;
                Scalar wet, submerged;
                debug_.GetDataAsPoints()->clear();
                SolidEntity::ComputeHydrodynamicForcesSurface({false, true}, link->GetPhysicsMesh(),
                    ocean, cg, link->GetCTransform(), V0(), V0(), force, torque,
                    unused, unused, unused, unused, wet, submerged, debug_);
            }
            // The merged base's up direction is +Z; other housings use +X.
            Vector3 offset = V0();
            if(link == attach_)
                offset = link->GetOTransform().getBasis().getColumn(2) * height_;
            else if(link->GetName().find("/screwdrive_segment_") != std::string::npos)
                offset = link->GetOTransform().getBasis().getColumn(0) * height_;

            // Subtract what the engine already applies. Retain the shift in
            // the centroid of the immersed part relative to full immersion.
            const Scalar scale = link->GetMass() / (ratio_ * density * volume);
            const Scalar correction = scale - (link->IsBuoyant() ? 1 : 0);
            link->ApplyCentralForce(force * correction);
            link->ApplyTorque(torque * correction + (offset - cb).cross(force * scale));
        }
    }

private:
    Renderable debug_;
    Robot* robot_ = nullptr;
    Scalar ratio_ = 0, height_ = 0;
};

extern "C" ConstructInfo getConstructInfo() { return {}; }
extern "C" Actuator* create(const char* name, ConstructInfo*) { return new Trim(name); }
extern "C" void destroy(Actuator* actuator) { delete actuator; }
}
