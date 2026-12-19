// SPDX-License-Identifier: GPL-3.0-or-later
#include <AmphixCore/actuators/LinkActuator.h>
#include <AmphixCore/core/MaterialManager.h>
#include <AmphixCore/core/SimulationApp.h>
#include <AmphixCore/core/SimulationManager.h>
#include <AmphixCore/entities/SolidEntity.h>
#include <AmphixCore/entities/StaticEntity.h>
#include <AmphixCore/entities/forcefields/Ocean.h>
#include <BulletDynamics/Featherstone/btMultiBodyLinkCollider.h>
#include <cmath>

namespace amphix
{
// The stock Servo supplies motor torque. This link actuator supplies only
// the environment's force and opposing shaft torque, never a velocity target.
class ScrewDrive final : public LinkActuator
{
public:
    ScrewDrive(const char* name, const ConstructInfoNode& config) : LinkActuator(name)
    {
        const auto& a = config.attributes;
        screwLead_ = std::get<Scalar>(a.at("lead").value);
        groundThrustGain_ = std::get<Scalar>(a.at("ground_gain").value);
        lateralGain_ = std::get<Scalar>(a.at("lateral_gain").value);
        waterDiameter_ = std::get<Scalar>(a.at("water_diameter").value);
        waterKt_ = std::get<Scalar>(a.at("water_kt").value);
        waterKq_ = std::get<Scalar>(a.at("water_kq").value);
        tauMax_ = std::get<Scalar>(a.at("max_torque").value);
        material_ = std::get<std::string>(a.at("material").value);
    }

    LinkActuatorType GetLinkActuatorType() const override { return LinkActuatorType::PLUGIN; }
    void Update(Scalar dt) override;

private:
    Friction GroundTractionLimits(SimulationManager& sim, Scalar dt, Vector3& normal) const;
    std::string material_;
    Scalar screwLead_, groundThrustGain_, lateralGain_, waterDiameter_, waterKt_, waterKq_, tauMax_;
    Scalar axialShear_ = 0, lateralShear_ = 0;
};

Friction ScrewDrive::GroundTractionLimits(SimulationManager& sim, Scalar dt, Vector3& normal) const
{
    // Pre-tick sees the impulses from the previous fixed physics substep.
    Friction limits{};
    normal.setZero();
    const btCollisionObject* collider = attach_->GetMultiBodyLinkCollider();
    const Vector3 gravity = sim.GetGravity();
    btDispatcher* dispatcher = sim.GetDynamicsWorld()->getDispatcher();
    for(int i = 0; i < dispatcher->getNumManifolds(); ++i)
    {
        const btPersistentManifold* manifold = dispatcher->getManifoldByIndexInternal(i);
        const bool rotorIsA = manifold->getBody0() == collider;
        if(!rotorIsA && manifold->getBody1() != collider)
            continue;

        const btCollisionObject* other = rotorIsA ? manifold->getBody1() : manifold->getBody0();
        const auto* entity = static_cast<const Entity*>(other->getUserPointer());
        if(entity == nullptr || entity->GetType() != EntityType::STATIC)
            continue;

        Scalar load = 0;
        for(int j = 0; j < manifold->getNumContacts(); ++j)
        {
            const btManifoldPoint& contact = manifold->getContactPoint(j);
            const Vector3 groundNormal = rotorIsA ? contact.m_normalWorldOnB : -contact.m_normalWorldOnB;
            if(contact.getAppliedImpulse() <= Scalar(0) || groundNormal.dot(gravity) >= Scalar(0))
                continue;
            const Scalar force = contact.getAppliedImpulse() / dt;
            load += force;
            normal += groundNormal * force;
        }
        if(load > Scalar(0))
        {
            // Use the material pair, not the frictionless proxy material.
            const auto* ground = static_cast<const StaticEntity*>(entity);
            const Friction friction = sim.GetMaterialManager()->GetMaterialsInteraction(
                material_, ground->GetMaterial().name);
            limits.fStatic += load * friction.fStatic;
            limits.fDynamic += load * friction.fDynamic;
        }
    }
    return limits;
}

void ScrewDrive::Update(Scalar dt)
{
    Actuator::Update(dt);
    if(!attach_ || dt <= 0)
        return;

    SolidEntity& rotor = *attach_;
    const Transform pose = GetActuatorFrame();
    const Vector3 axis = pose.getBasis().getColumn(2);
    const Scalar spin = rotor.GetAngularVelocity().dot(axis);
    const Vector3 velocity = rotor.GetLinearVelocity();
    SimulationManager& sim = *SimulationApp::GetApp()->GetSimulationManager();
    Ocean* ocean = sim.GetOcean();
    Vector3 drive(0, 0, 0);
    Scalar torque = 0;

    if(ocean && rotor.GetSurface() > 0 && rotor.GetWettedSurface() > 0)
    {
        // Blade loads supplement the smooth body's mesh drag. Use the last fluid
        // update's wetted fraction, also available on non-buoyant rotors.
        const Scalar wet = btMin(Scalar(1), rotor.GetWettedSurface() / rotor.GetSurface());
        const Scalar advance = (velocity - ocean->GetFluidVelocity(pose.getOrigin())).dot(axis);
        const Scalar n = spin / SIMD_2_PI;
        const Scalar pitch = screwLead_ * SIMD_2_PI;
        const Scalar u = pitch * n;
        const Scalar d2 = waterDiameter_ * waterDiameter_;
        const Scalar rhoD4 = wet * ocean->GetLiquid().density * d2 * d2;
        // Signed quadratic speeds avoid dividing by rpm. At zero spin this is
        // passive tow drag; at zero advance it gives the specified bollard KT.
        const Scalar thrust = rhoD4 * waterKt_ * (u * btFabs(u) - advance * btFabs(advance)) / (pitch * pitch);
        drive = axis * thrust;
        // KQ includes the helical load at bollard. Only its nonnegative remainder
        // is independent spin loss, so thrust and torque cannot create net power.
        const Scalar loss = waterDiameter_ * waterKq_ - btFabs(screwLead_) * waterKt_;
        torque = -screwLead_ * thrust - rhoD4 * loss * n * btFabs(n);
    }

    // A submerged screw can still bear load on the seabed. Ground slip uses
    // velocity relative to the static support, never relative to the current.
    Vector3 normal(0, 0, 0);
    const Friction limits = groundThrustGain_ > 0
        ? GroundTractionLimits(sim, dt, normal) : Friction{};
    if(!normal.fuzzyZero())
        normal.normalize();
    Vector3 side = normal.cross(axis);
    if(side.fuzzyZero() || (limits.fStatic <= 0 && limits.fDynamic <= 0))
    {
        // A new contact cannot inherit shear from a previous support.
        axialShear_ = lateralShear_ = 0;
    }
    else
    {
        side.normalize();
        const Vector3 forward = side.cross(normal);
        // Absolute shaft spin includes housing roll and is conjugate to the reaction torque.
        const Scalar advance = screwLead_ * spin;
        const Scalar slip = advance - velocity.dot(forward);
        const Scalar maxForce = tauMax_ / btFabs(screwLead_);
        Scalar axial = groundThrustGain_ * slip;
        Scalar lateral = -lateralGain_ * velocity.dot(side);

        // A stationary blade stores elastic shear (stiffness = damping / 50 ms).
        // Rotation renews the patch. Use the material combiner's Stribeck speed
        // scale, but with screw advance rather than smooth-cylinder rolling.
        const Scalar renewal = Scalar(1000) * advance * advance;
        const Scalar limit = limits.fDynamic + (limits.fStatic - limits.fDynamic) / (1 + renewal);
        const Scalar ratio = dt / Scalar(0.05);
        axialShear_ = (axialShear_ + ratio * axial) / (1 + ratio * renewal);
        lateralShear_ = (lateralShear_ + ratio * lateral) / (1 + ratio * renewal);
        const Scalar trialAxial = axial + axialShear_;
        const Scalar trialLateral = lateral + lateralShear_;
        if(btFabs(trialAxial) <= maxForce &&
           trialAxial * trialAxial + trialLateral * trialLateral <= limit * limit)
        {
            axial = trialAxial;
            lateral = trialLateral;
        }
        else
        {
            // Breakaway: discard stored deformation and use the sliding friction circle.
            axialShear_ = lateralShear_ = 0;
            axial = btClamped(axial, -maxForce, maxForce);
            const Scalar magnitude = btSqrt(axial * axial + lateral * lateral);
            if(magnitude > limits.fDynamic)
            {
                axial *= limits.fDynamic / magnitude;
                lateral *= limits.fDynamic / magnitude;
            }
        }
        drive += forward * axial;
        torque -= screwLead_ * axial;
        rotor.ApplyCentralForce(side * lateral);
    }

    // One shaft, one torque budget. Lateral contact resistance is not motor driven.
    if(btFabs(torque) > tauMax_)
    {
        drive *= tauMax_ / btFabs(torque);
        torque = btClamped(torque, -tauMax_, tauMax_);
    }
    rotor.ApplyCentralForce(drive);
    rotor.ApplyTorque(axis * torque);
}

extern "C" ConstructInfo getConstructInfo()
{
    ConstructInfo info;
    auto& node = info.nodes["axial_thrust"];
    node.optional = false;
    for(auto key : {"lead", "ground_gain", "lateral_gain", "water_diameter", "water_kt", "water_kq", "max_torque"})
        node.attributes[key] = {ConstructInfoValueType::SCALAR, false};
    node.attributes["material"] = {ConstructInfoValueType::STRING, false};
    return info;
}

extern "C" Actuator* create(const char* name, ConstructInfo* info)
{
    const auto& node = info->nodes.at("axial_thrust");
    const auto& a = node.attributes;
    for(const auto& [key, attr] : a)
    {
        if(attr.valueType != ConstructInfoValueType::SCALAR)
            continue;
        const Scalar value = std::get<Scalar>(attr.value);
        if(!std::isfinite(value) || (key != "lead" && value < 0))
            return nullptr;
    }
    const Scalar lead = std::get<Scalar>(a.at("lead").value);
    const Scalar diameter = std::get<Scalar>(a.at("water_diameter").value);
    if(btFuzzyZero(lead) || diameter == 0 || std::get<Scalar>(a.at("max_torque").value) == 0 ||
       diameter * std::get<Scalar>(a.at("water_kq").value) < btFabs(lead) * std::get<Scalar>(a.at("water_kt").value))
        return nullptr;
    return new ScrewDrive(name, node);
}

extern "C" void destroy(Actuator* actuator) { delete actuator; }
}
