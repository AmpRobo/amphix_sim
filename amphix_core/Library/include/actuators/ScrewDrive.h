// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "actuators/LinkActuator.h"
#include <unordered_map>

class btCollisionObject;

namespace amphix
{
    class Ocean;

    //! Hydrodynamic and blade contact loads on a motor-driven screw.
    //! The actuator's local +Z is the shaft axis; its origin is the thrust point.
    class ScrewDrive final : public LinkActuator
    {
    public:
        //! A constructor. Positive spin produces +Z thrust for a right-handed screw.
        /*!
         \param uniqueName a name of the actuator
         \param diameter blade tip diameter D [m]
         \param lead axial travel per turn of the helix [m]
         \param rightHand handedness of the helix
         \param thrustCoeff bollard thrust / (rho n^2 D^4), n in rev/s
         \param torqueCoeff bollard shaft torque / (rho n^2 D^5)
         \param dragCoeff axial drag of the locked screw / (rho u^2 D^2)
         */
        ScrewDrive(std::string_view uniqueName, Scalar diameter, Scalar lead, bool rightHand,
                   Scalar thrustCoeff, Scalar torqueCoeff, Scalar dragCoeff = Scalar(0));

        //! Enable traction on static bodies, in and out of water. The friction is that of
        //! the given blade material and replaces the friction of the smooth collision proxy.
        void SetBladeContact(std::string_view material);
        void AttachToSolid(SolidEntity* body, const Transform& origin) override;
        void Update(Scalar dt) override;
        LinkActuatorType GetLinkActuatorType() const override;

        static ConstructInfo GetConstructInfo();
        static std::unique_ptr<ScrewDrive> Construct(std::string_view uniqueName, ConstructInfo& info);

    private:
        void ApplyWaterLoads(Ocean& ocean, const Vector3& centre, const Vector3& axis, const Vector3& linear, const Vector3& omega);
        void ApplyBladeContact(Scalar dt, const Vector3& axis, const Vector3& linear, const Vector3& omega);

        Scalar diameter_;
        Scalar lead_; // Signed: positive for a right-handed screw
        Scalar thrustCoeff_;
        Scalar torqueCoeff_;
        Scalar dragCoeff_;
        std::string bladeMaterial_; // Empty: no blade contact

        //! Elastic deflection across the flight [m] at the contact with one bed.
        struct Stick
        {
            Scalar deflection = 0;
            bool touching = false;
        };
        std::unordered_map<const btCollisionObject*, Stick> sticks_;
    };
}
