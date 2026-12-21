// SPDX-License-Identifier: GPL-3.0-or-later
#include "actuators/ScrewDrive.h"

#include "actuators/ActuatorDynamics.h"
#include "core/DeviceFactory.h"
#include "core/MaterialManager.h"
#include "core/SimulationApp.h"
#include "core/SimulationManager.h"
#include "entities/SolidEntity.h"
#include "entities/StaticEntity.h"
#include "entities/forcefields/Ocean.h"
#include <cmath>

namespace amphix
{

ScrewDrive::ScrewDrive(std::string_view uniqueName, Scalar diameter, bool rightHand,
                       Scalar thrustCoeff, Scalar torqueCoeff)
    : LinkActuator(uniqueName), diameter_(diameter), rightHand_(rightHand),
      thrustCoeff_(thrustCoeff), torqueCoeff_(torqueCoeff)
{
}

LinkActuatorType ScrewDrive::GetLinkActuatorType() const
{
    return LinkActuatorType::SCREW_DRIVE;
}

void ScrewDrive::SetBladeContact(Scalar lead, std::string_view material)
{
    helixSlope_ = (rightHand_ ? lead : -lead) / (SIMD_PI * diameter_);
    bladeMaterial_ = material;
}

void ScrewDrive::Update(Scalar dt)
{
    Actuator::Update(dt);
    Ocean* ocean = SimulationApp::GetApp()->GetSimulationManager()->GetOcean();
    if(!attach_ || !ocean)
        return;

    const Transform frame = GetActuatorFrame();

    // Use the actual rotor motion, not its motor setpoint or a second rotor model.
    const Vector3 axis = frame.getBasis().getColumn(2);
    const Vector3 offset = frame.getOrigin() - attach_->GetCgTransform().getOrigin();
    const Vector3 omega = attach_->GetAngularVelocity();
    const Vector3 linear = attach_->GetLinearVelocity();

    // Approximate the submerged arc of the blade tips at the rotor centre.
    const Scalar depth = ocean->GetDepth(frame.getOrigin());
    const Scalar span = diameter_ * Scalar(0.5) * axis.cross(Vector3(0, 0, 1)).length();
    if(depth > -span)
    {
        const Scalar wet = depth >= span ? Scalar(1) : Scalar(0.5) + btAsin(depth / span) / SIMD_PI;
        FDThrust model(thrustCoeff_, thrustCoeff_, torqueCoeff_, diameter_, rightHand_, wet * ocean->GetLiquid().density);
        const Scalar spin = axis.dot(omega);
        const Vector3 velocity = linear + omega.cross(offset);
        model.SetIncomingFluidVelocity(axis.dot(velocity - ocean->GetFluidVelocity(frame.getOrigin())));
        auto [thrust, torque] = model.Update(spin);

        // FDThrust changes sign at an advance of D per turn. When the bed
        // overdrives the screw, never return more shaft power than drag absorbs.
        const Scalar coupledTorque = (rightHand_ ? -1 : 1) * diameter_ * thrust / SIMD_2_PI;
        if(torque * spin > coupledTorque * spin)
            torque = coupledTorque;
        const Vector3 force = axis * thrust;
        attach_->ApplyCentralForce(force);
        attach_->ApplyTorque(offset.cross(force) + axis * torque);
    }
    if(helixSlope_ != 0 && dt > 0)
        ApplyBladeContact(dt, axis, linear, omega);
}

void ScrewDrive::ApplyBladeContact(Scalar dt, const Vector3& axis, const Vector3& linear, const Vector3& omega)
{
    auto* sim = SimulationApp::GetApp()->GetSimulationManager();
    auto* dispatcher = sim->GetDynamicsWorld()->getDispatcher();
    const Vector3 cg = attach_->GetCgTransform().getOrigin();
    const Vector3 spin = axis * omega.dot(axis);
    for(int i = 0; i < dispatcher->getNumManifolds(); ++i)
    {
        const auto* manifold = dispatcher->getManifoldByIndexInternal(i);
        const bool first = manifold->getBody0()->getUserPointer() == static_cast<Entity*>(attach_);
        if(!first && manifold->getBody1()->getUserPointer() != static_cast<Entity*>(attach_))
            continue;
        const auto* other = first ? manifold->getBody1() : manifold->getBody0();
        const auto* bed = static_cast<const Entity*>(other->getUserPointer());
        if(!bed || bed->GetType() != EntityType::STATIC)
            continue;

        const auto material = static_cast<const StaticEntity*>(bed)->GetMaterial();
        const Friction mu = sim->GetMaterialManager()->GetMaterialsInteraction(bladeMaterial_, material.name);
        for(int j = 0; j < manifold->getNumContacts(); ++j)
        {
            // In pre-tick the normal impulse is from the last solver step.
            const auto& cp = manifold->getContactPoint(j);
            const Vector3 point = first ? cp.getPositionWorldOnB() : cp.getPositionWorldOnA();
            if(cp.getAppliedImpulse() <= 0 || !sim->GetOcean()->IsInsideFluid(point))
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
            const Vector3 blade = (forward - side * helixSlope_).normalized();
            const Vector3 v = linear + omega.cross(arm);
            const Scalar slip = blade.dot(v);
            // Lateral ploughing is caused by translation, not shaft rotation.
            const Scalar drift = side.dot(v - spin.cross(arm));
            const Scalar speed2 = slip * slip + drift * drift;
            const Scalar friction = mu.fDynamic + (mu.fStatic - mu.fDynamic) / (1 + 1000 * speed2);
            // Both components share the same Coulomb limit. Smooth reversal
            // over 0.05 m/s instead of switching the force sign abruptly.
            const Vector3 resistance = blade * slip + side * drift;
            const Scalar scale = -friction * cp.getAppliedImpulse() /
                                 (dt * btSqrt(resistance.length2() + Scalar(0.05 * 0.05)));
            const Vector3 force = resistance * scale;
            const Vector3 lateralMoment = arm.cross(side * (scale * drift));
            attach_->ApplyCentralForce(force);
            attach_->ApplyTorque(arm.cross(force) - axis * lateralMoment.dot(axis));
        }
    }
}

ConstructInfo ScrewDrive::GetConstructInfo()
{
    ConstructInfo info;
    auto& specs = info.nodes["specs"];
    specs.optional = false;
    specs.attributes["diameter"] = {ConstructInfoValueType::SCALAR, false};
    specs.attributes["right"] = {ConstructInfoValueType::BOOL, false};
    specs.attributes["thrust_coeff"] = {ConstructInfoValueType::SCALAR, false};
    specs.attributes["torque_coeff"] = {ConstructInfoValueType::SCALAR, false};
    auto& blade = info.nodes["blade_contact"];
    blade.optional = true;
    blade.attributes["lead"] = {ConstructInfoValueType::SCALAR, false};
    blade.attributes["material"] = {ConstructInfoValueType::STRING, false};
    return info;
}

std::unique_ptr<ScrewDrive> ScrewDrive::Construct(std::string_view uniqueName, ConstructInfo& info)
{
    const auto& specs = info.nodes.at("specs").attributes;
    const Scalar diameter = std::get<Scalar>(specs.at("diameter").value);
    const bool right = std::get<bool>(specs.at("right").value);
    const Scalar kt = std::get<Scalar>(specs.at("thrust_coeff").value);
    const Scalar kq = std::get<Scalar>(specs.at("torque_coeff").value);
    if(!std::isfinite(diameter) || diameter <= 0 || !std::isfinite(kt) || kt < 0 || !std::isfinite(kq) || kq < 0)
        return nullptr;

    auto drive = std::make_unique<ScrewDrive>(uniqueName, diameter, right, kt, kq);
    const auto& blade = info.nodes.at("blade_contact").attributes;
    if(blade.at("lead").valid)
    {
        const Scalar lead = std::get<Scalar>(blade.at("lead").value);
        const auto& material = std::get<std::string>(blade.at("material").value);
        if(!std::isfinite(lead) || lead <= 0 || material.empty() ||
           SimulationApp::GetApp()->GetSimulationManager()->GetMaterialManager()->GetMaterial(material).name != material)
            return nullptr;
        drive->SetBladeContact(lead, material);
    }
    return drive;
}

REGISTER_ACTUATOR("screw_drive", ScrewDrive)

}
