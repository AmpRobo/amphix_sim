// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "actuators/LinkActuator.h"

namespace amphix
{
    //! Hydrodynamic and submerged blade contact loads on a motor-driven screw.
    //! The actuator's local +Z is the shaft axis; its origin is the thrust point.
    class ScrewDrive final : public LinkActuator
    {
    public:
        //! Diameter is in metres. Positive spin produces +Z thrust for a right-handed screw.
        ScrewDrive(std::string_view uniqueName, Scalar diameter, bool rightHand,
                   Scalar thrustCoeff, Scalar torqueCoeff);

        //! Enable submerged traction. Lead is axial travel per turn [m]; the
        //! material is the blade material, not the smooth collision proxy.
        void SetBladeContact(Scalar lead, std::string_view material);
        void Update(Scalar dt) override;
        LinkActuatorType GetLinkActuatorType() const override;

        static ConstructInfo GetConstructInfo();
        static std::unique_ptr<ScrewDrive> Construct(std::string_view uniqueName, ConstructInfo& info);

    private:
        void ApplyBladeContact(Scalar dt, const Vector3& axis, const Vector3& linear, const Vector3& omega);

        Scalar diameter_;
        bool rightHand_;
        Scalar thrustCoeff_;
        Scalar torqueCoeff_;
        Scalar helixSlope_ = 0;
        std::string bladeMaterial_;
    };
}
