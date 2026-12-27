/*    
    This file is a part of Amphix.

    Amphix is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    Amphix is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/

//
//  FishSchool.h
//  Amphix
//

#pragma once

#include <random>

#include "core/MaterialManager.h"
#include "entities/Entity.h"
#include "graphics/OpenGLDataStructs.h"

namespace amphix
{
    //! A structure containing the parameters of a fish school.
    struct FishSchoolSettings
    {
        size_t count;           //!< Number of fish
        unsigned int seed;      //!< Seed of the random generator (the same seed gives the same motion)
        Vector3 regionCenter;   //!< Center of the box that the fish stay in, in the world frame [m]
        Vector3 regionSize;     //!< Dimensions of the box that the fish stay in [m]
        Scalar speed;           //!< Cruising speed [m/s]
        Scalar separation;      //!< Distance that the fish keep from each other [m] (<= 0 means 1.5 body lengths)
        Scalar perception;      //!< Distance at which the fish see each other [m] (<= 0 means 5 body lengths)
        Scalar avoidRadius;     //!< Distance at which the fish start to flee from moving bodies [m] (<= 0 disables it)
        Scalar sizeVariation;   //!< Relative spread of the fish size, e.g., 0.2 means a scale of 0.8 to 1.2

        FishSchoolSettings() : count(50), seed(1), regionCenter(V0()), regionSize(10, 10, 4), speed(0.5),
            separation(0), perception(0), avoidRadius(1.5), sizeVariation(0.2) {}
    };

    //! A class representing a school of fish.
    /*!
     The motion is kinematic and follows the boids rules (separation, alignment, cohesion). The fish stay inside
     a box and flee from the moving bodies. They have no collision shapes, so they do not exert any forces
     and are only visible to the cameras and the image-based sonars. All fish share one mesh, which has to
     be modelled with the nose along the X axis and the belly along the Z axis.
     */
    class FishSchool : public Entity
    {
    public:
        //! A constructor.
        /*!
         \param uniqueName a name for the fish school
         \param settings the parameters of the fish school
         \param modelFilename a path to the 3d model of a fish
         \param scale a scale factor to be used when reading the mesh file
         \param material the name of the material the fish are made of
         \param look the name of the graphical material used for rendering
         */
        FishSchool(std::string_view uniqueName, const FishSchoolSettings& settings, std::string_view modelFilename, Scalar scale,
                   std::string_view material, std::string_view look = "");

        //! A method adding the fish school to the simulation manager.
        /*!
         \param sm a pointer to the simulation manager
         */
        void AddToSimulation(SimulationManager* sm) override;

        //! A method updating the position and velocity of the fish.
        /*!
         \param sm a pointer to the simulation manager
         \param dt a time step [s]
         */
        void Update(SimulationManager* sm, Scalar dt);

        //! A method returning the elements that should be rendered.
        std::vector<Renderable> Render() override;

        //! A method used to set display mode used for the fish.
        /*!
         \param m flag defining the display mode
         */
        void SetDisplayMode(DisplayMode m);

        //! A method returning the type of the entity.
        EntityType GetType() const override;

        //! A method returning the extents of the box containing the centers of all fish.
        /*!
         \param min a point located at the minimum coordinate corner
         \param max a point located at the maximum coordinate corner
         */
        void GetAabb(Vector3& min, Vector3& max) override;

        //! A method returning the number of fish.
        size_t GetNumOfFish() const;

        //! A method returning the pose of a fish in the world frame.
        /*!
         \param index an index of the fish
         \return a pose of the fish
         */
        Transform GetFishTransform(size_t index) const;

        //! A method returning the linear velocity of a fish in the world frame.
        /*!
         \param index an index of the fish
         \return a linear velocity [m/s]
         */
        Vector3 GetFishLinearVelocity(size_t index) const;

        //! A method returning the length of the fish model [m].
        Scalar GetBodyLength() const;

    private:
        struct Fish
        {
            Vector3 position;
            Scalar yaw, pitch;      // Heading
            Scalar speed;
            Scalar yawRate, pitchRate;
            Scalar targetYaw, targetPitch, targetSpeed;
            Scalar tailPhase;       // Phase of the swimming motion
            Vector3 wander;         // Slowly changing random direction
            Quaternion orientation; // Heading combined with the swimming motion
            Vector3 angularVel;
            Scalar scale;
        };

        static Vector3 Heading(const Fish& f);
        Scalar Random(Scalar min, Scalar max);
        Vector3 RandomInRegion(Scalar fraction);
        void CollectObstacles(SimulationManager* sm);
        void Steer(Scalar dt);

        FishSchoolSettings settings_;
        Vector3 regionMin_;
        Vector3 regionMax_;
        Scalar bodyLength_;
        std::mt19937 generator_;
        std::vector<Fish> fish_;
        std::vector<std::pair<Vector3, Vector3>> obstacles_; // Bounding boxes of the moving bodies
        Vector3 goal_;           // Point that the whole school swims towards
        Scalar goalTime_;        // Time left to reach the goal
        Scalar steeringTime_;    // Time since the last steering update

        Material mat_;
        int lookId_;
        int graObjectId_;
        DisplayMode dm_;
    };
}
