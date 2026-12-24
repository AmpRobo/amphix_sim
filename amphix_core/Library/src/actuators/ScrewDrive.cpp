// SPDX-License-Identifier: GPL-3.0-or-later
#include "actuators/ScrewDrive.h"

#include "core/DeviceFactory.h"
#include "core/MaterialManager.h"
#include "core/SimulationApp.h"
#include "core/SimulationManager.h"
#include "entities/SolidEntity.h"
#include "entities/StaticEntity.h"
#include "entities/forcefields/Ocean.h"
#include <cmath>
#include <iterator>

namespace amphix
{

namespace
{
    // Blade contact regularization. The deflection reaches the static friction limit
    // at STICK_TRAVEL; SLIP_VELOCITY sets the damping that settles it.
    constexpr Scalar STICK_TRAVEL(0.002); // [m]
    constexpr Scalar SLIP_VELOCITY(0.05); // [m/s]
}

ScrewDrive::ScrewDrive(std::string_view uniqueName, Scalar diameter, Scalar lead, bool rightHand,
                       Scalar thrustCoeff, Scalar torqueCoeff, Scalar dragCoeff)
    : LinkActuator(uniqueName), diameter_(diameter), lead_(rightHand ? lead : -lead),
      thrustCoeff_(thrustCoeff), torqueCoeff_(torqueCoeff), dragCoeff_(dragCoeff)
{
}

LinkActuatorType ScrewDrive::GetLinkActuatorType() const
{
    return LinkActuatorType::SCREW_DRIVE;
}

void ScrewDrive::SetBladeContact(std::string_view material)
{
    bladeMaterial_ = material;
    if(attach_)
        attach_->SetExternalTraction(!bladeMaterial_.empty());
}

void ScrewDrive::AttachToSolid(SolidEntity* body, const Transform& origin)
{
    LinkActuator::AttachToSolid(body, origin);
    if(attach_ && !bladeMaterial_.empty())
        attach_->SetExternalTraction(true);
}

void ScrewDrive::Update(Scalar dt)
{
    Actuator::Update(dt);
    if(!attach_)
        return;

    const Transform frame = GetActuatorFrame();

    // Use the actual rotor motion, not its motor setpoint or a second rotor model.
    const Vector3 axis = frame.getBasis().getColumn(2);
    const Vector3 omega = attach_->GetAngularVelocity();
    const Vector3 linear = attach_->GetLinearVelocity();

    if(Ocean* ocean = SimulationApp::GetApp()->GetSimulationManager()->GetOcean())
        ApplyWaterLoads(*ocean, frame.getOrigin(), axis, linear, omega);
    if(!bladeMaterial_.empty() && dt > 0)
        ApplyBladeContact(dt, axis, linear, omega);
}

void ScrewDrive::ApplyWaterLoads(Ocean& ocean, const Vector3& centre, const Vector3& axis, const Vector3& linear, const Vector3& omega)
{
    // Approximate the submerged arc of the blade tips at the rotor centre.
    const Scalar depth = ocean.GetDepth(centre);
    const Scalar span = diameter_ * Scalar(0.5) * axis.cross(Vector3(0, 0, 1)).length();
    if(depth <= -span)
        return;

    const Scalar wet = depth >= span ? Scalar(1) : Scalar(0.5) + btAsin(depth / span) / SIMD_PI;
    const Scalar rho = wet * ocean.GetLiquid().density;
    const Scalar n = axis.dot(omega) / SIMD_2_PI; // [rev/s]
    const Vector3 offset = centre - attach_->GetCgTransform().getOrigin();
    const Vector3 velocity = linear + omega.cross(offset);
    const Scalar advance = axis.dot(velocity - ocean.GetFluidVelocity(centre));

    // The blades push water until the screw advances by one lead per turn. The load
    // scales with the slip and the flow over the blades: it is thrustCoeff at zero
    // advance and dragCoeff when the shaft is locked.
    const Scalar d2 = diameter_ * diameter_;
    const Scalar slip = n * lead_ - advance;
    const Scalar thrust = rho * d2 * slip * std::hypot(thrustCoeff_ * d2 * n / lead_, dragCoeff_ * advance);

    // An ideal screw trades shaft for axial power one to one through its lead. The rest
    // of the bollard torque is blade drag, which always opposes the spin, so the water
    // never supplies net power.
    const Scalar lossCoeff = btMax(Scalar(0), torqueCoeff_ - thrustCoeff_ * btFabs(lead_) / (SIMD_2_PI * diameter_));
    const Scalar torque = -lead_ * thrust / SIMD_2_PI - rho * d2 * d2 * diameter_ * lossCoeff * n * btFabs(n);
    const Vector3 force = axis * thrust;
    attach_->ApplyCentralForce(force);
    attach_->ApplyTorque(offset.cross(force) + axis * torque);
}

void ScrewDrive::ApplyBladeContact(Scalar dt, const Vector3& axis, const Vector3& linear, const Vector3& omega)
{
    auto* sim = SimulationApp::GetApp()->GetSimulationManager();
    auto* dispatcher = sim->GetDynamicsWorld()->getDispatcher();
    const Vector3 cg = attach_->GetCgTransform().getOrigin();
    const Vector3 spin = axis * omega.dot(axis);
    const Scalar helixSlope = lead_ / (SIMD_PI * diameter_);
    for(auto& stick : sticks_)
        stick.second.touching = false;

    for(int i = 0; i < dispatcher->getNumManifolds(); ++i)
    {
        const auto* manifold = dispatcher->getManifoldByIndexInternal(i);
        const bool first = manifold->getBody0()->getUserPointer() == static_cast<Entity*>(attach_);
        if(!first && manifold->getBody1()->getUserPointer() != static_cast<Entity*>(attach_))
            continue;
        const auto* other = first ? manifold->getBody1() : manifold->getBody0();
        const auto* bed = static_cast<const Entity*>(other->getUserPointer());
        if(!bed || bed->GetType() != EntityType::STATIC || manifold->getNumContacts() == 0)
            continue;

        const auto material = static_cast<const StaticEntity*>(bed)->GetMaterial();
        const Friction mu = sim->GetMaterialManager()->GetMaterialsInteraction(bladeMaterial_, material.name);
        const Scalar stiffness = btMax(mu.fStatic, mu.fDynamic);
        Stick& stick = sticks_[other];
        stick.touching = true;
        const Scalar previous = stick.deflection;
        Scalar load(0);
        Scalar weighted(0);
        for(int j = 0; j < manifold->getNumContacts(); ++j)
        {
            // In pre-tick the normal impulse is from the last solver step.
            const auto& cp = manifold->getContactPoint(j);
            const Vector3 point = first ? cp.getPositionWorldOnB() : cp.getPositionWorldOnA();
            if(cp.getAppliedImpulse() <= 0)
                continue;
            const Vector3 normal = first ? cp.m_normalWorldOnB : -cp.m_normalWorldOnB;
            Vector3 side = normal.cross(axis);
            if(side.fuzzyZero())
                continue;
            side.normalize();
            const Vector3 forward = side.cross(normal);
            const Vector3 arm = point - cg;
            // Unwrap the helix on the contact plane. A force across the flight
            // produces both axial traction and an opposing torque at the rim.
            const Vector3 blade = (forward - side * helixSlope).normalized();
            const Vector3 v = linear + omega.cross(arm);
            const Scalar slip = blade.dot(v);
            // Lateral ploughing is caused by translation, not shaft rotation. It also keeps
            // a round robot from rolling off freely, which diverges at large time steps.
            const Scalar drift = side.dot(v - spin.cross(arm));
            const Scalar speed2 = slip * slip + drift * drift;
            const Scalar friction = mu.fDynamic + (mu.fStatic - mu.fDynamic) / (1 + 1000 * speed2);
            // Across the flight the blade sticks elastically, so that a parked robot holds
            // on a slope, and slides at the Coulomb limit. Lateral ploughing is only damped,
            // because a round body can still roll sideways. Both components share one limit.
            Scalar deflection = previous + slip * dt;
            const Scalar across = stiffness * (deflection / STICK_TRAVEL + slip / SLIP_VELOCITY);
            const Scalar along = friction * drift / btSqrt(drift * drift + SLIP_VELOCITY * SLIP_VELOCITY);
            const Vector3 resistance = blade * across + side * along;
            const Scalar demand = resistance.length();
            const Scalar limit = demand > friction ? friction / demand : Scalar(1);
            const Scalar normalForce = cp.getAppliedImpulse() / dt;
            deflection *= limit;
            load += normalForce;
            weighted += normalForce * deflection;
            const Vector3 force = resistance * (-limit * normalForce);
            const Vector3 lateralMoment = arm.cross(side * (-limit * normalForce * along));
            attach_->ApplyCentralForce(force);
            attach_->ApplyTorque(arm.cross(force) - axis * lateralMoment.dot(axis));
        }
        if(load > 0)
            stick.deflection = weighted / load;
    }

    // Forget the beds that the rotor has left.
    for(auto it = sticks_.begin(); it != sticks_.end();)
        it = it->second.touching ? std::next(it) : sticks_.erase(it);
}

ConstructInfo ScrewDrive::GetConstructInfo()
{
    ConstructInfo info;
    auto& specs = info.nodes["specs"];
    specs.optional = false;
    specs.attributes["diameter"] = {ConstructInfoValueType::SCALAR, false};
    specs.attributes["lead"] = {ConstructInfoValueType::SCALAR, false};
    specs.attributes["right"] = {ConstructInfoValueType::BOOL, false};
    specs.attributes["thrust_coeff"] = {ConstructInfoValueType::SCALAR, false};
    specs.attributes["torque_coeff"] = {ConstructInfoValueType::SCALAR, false};
    specs.attributes["drag_coeff"] = {ConstructInfoValueType::SCALAR, true};
    auto& blade = info.nodes["blade_contact"];
    blade.optional = true;
    blade.attributes["material"] = {ConstructInfoValueType::STRING, false};
    return info;
}

std::unique_ptr<ScrewDrive> ScrewDrive::Construct(std::string_view uniqueName, ConstructInfo& info)
{
    const auto& specs = info.nodes.at("specs").attributes;
    const Scalar diameter = std::get<Scalar>(specs.at("diameter").value);
    const Scalar lead = std::get<Scalar>(specs.at("lead").value);
    const bool right = std::get<bool>(specs.at("right").value);
    const Scalar kt = std::get<Scalar>(specs.at("thrust_coeff").value);
    const Scalar kq = std::get<Scalar>(specs.at("torque_coeff").value);
    const Scalar kd = specs.at("drag_coeff").valid ? std::get<Scalar>(specs.at("drag_coeff").value) : Scalar(0);
    if(!std::isfinite(diameter) || diameter <= 0 || !std::isfinite(lead) || lead <= 0 ||
       !std::isfinite(kt) || kt < 0 || !std::isfinite(kq) || kq < 0 || !std::isfinite(kd) || kd < 0)
        return nullptr;

    auto drive = std::make_unique<ScrewDrive>(uniqueName, diameter, lead, right, kt, kq, kd);
    const auto& blade = info.nodes.at("blade_contact").attributes;
    if(blade.at("material").valid)
    {
        const auto& material = std::get<std::string>(blade.at("material").value);
        if(material.empty() ||
           SimulationApp::GetApp()->GetSimulationManager()->GetMaterialManager()->GetMaterial(material).name != material)
            return nullptr;
        drive->SetBladeContact(material);
    }
    return drive;
}

REGISTER_ACTUATOR("screw_drive", ScrewDrive)

}
