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
//  FishSchool.cpp
//  Amphix
//

#include "entities/FishSchool.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "core/GraphicalSimulationApp.h"
#include "core/SimulationManager.h"
#include "entities/FeatherstoneEntity.h"
#include "entities/SolidEntity.h"
#include "graphics/OpenGLContent.h"
#include "graphics/OpenGLPipeline.h"

namespace amphix
{

namespace
{
    const Scalar STEERING_PERIOD(0.05);     // Time between the updates of the steering [s]
    const Scalar MAX_PITCH(0.5);            // Limit of the climb/dive angle [rad]
    const Scalar MAX_TURN_RATE(3.0);        // Limit of the turn rate when cruising [rad/s]
    const Scalar TURN_GAIN(3.0);            // Turn rate per heading error [1/s]
    const Scalar TURN_RESPONSE(8.0);        // How fast the turn rate reaches its set value [1/s]
    const Scalar SPEED_RESPONSE(2.0);       // How fast the speed reaches its set value [1/s]
    const Scalar ESCAPE_GAIN(2.0);          // Increase of the speed and of the turn rate limit when fleeing
    const Scalar YAW_AMPLITUDE(0.09);       // Amplitude of the swimming motion [rad]
    const Scalar TAIL_BEAT_PER_LENGTH(1.5); // Tail beats per body length travelled (Strouhal number of 0.3)
    const Scalar GOAL_TIMEOUT(20.0);        // Time after which the school picks a new goal [s]

    // Weights of the steering directions
    const Scalar W_HEADING(1.0);
    const Scalar W_SEPARATION(2.0);
    const Scalar W_ALIGNMENT(1.0);
    const Scalar W_COHESION(0.8);
    const Scalar W_GOAL(0.5);
    const Scalar W_WANDER(0.3);
    const Scalar W_REGION(4.0);
    const Scalar W_AVOID(8.0);
}

FishSchool::FishSchool(std::string_view uniqueName, const FishSchoolSettings& settings, std::string_view modelFilename, Scalar scale,
    std::string_view material, std::string_view look) : Entity(uniqueName), settings_(settings), generator_(settings.seed)
{
    for(int i=0; i<3; ++i)
        if(!(settings_.regionSize[i] > Scalar(0)))
            throw std::invalid_argument("Fish school region has to have positive dimensions");
    if(!(settings_.speed > Scalar(0)))
        throw std::invalid_argument("Fish school speed has to be positive");

    mat_ = SimulationApp::GetApp()->GetSimulationManager()->GetMaterialManager()->GetMaterial(material);
    lookId_ = graObjectId_ = -1;
    dm_ = DisplayMode::GRAPHICAL;

    //Load the model shared by all fish
    std::unique_ptr<Mesh> mesh = OpenGLContent::LoadMesh(modelFilename, scale, false);
    GLfloat minX = std::numeric_limits<GLfloat>::max();
    GLfloat maxX = std::numeric_limits<GLfloat>::lowest();
    for(size_t i=0; i<mesh->GetNumOfVertices(); ++i)
    {
        GLfloat x = mesh->GetVertexPos(i).x;
        minX = std::min(minX, x);
        maxX = std::max(maxX, x);
    }
    bodyLength_ = btMax(Scalar(maxX) - Scalar(minX), Scalar(0.001));

    if(SimulationApp::GetApp()->HasGraphics())
    {
        OpenGLContent* content = static_cast<GraphicalSimulationApp*>(SimulationApp::GetApp())->GetGlPipeline()->GetContent();
        lookId_ = content->GetLookId(look);
        graObjectId_ = content->BuildObject(mesh.get());
    }

    //Complete the settings
    if(settings_.separation <= Scalar(0))
        settings_.separation = Scalar(1.5) * bodyLength_;
    if(settings_.perception <= Scalar(0))
        settings_.perception = Scalar(5) * bodyLength_;
    settings_.sizeVariation = btClamped(settings_.sizeVariation, Scalar(0), Scalar(0.9));
    regionMin_ = settings_.regionCenter - settings_.regionSize/Scalar(2);
    regionMax_ = settings_.regionCenter + settings_.regionSize/Scalar(2);

    //Place the fish in a ball large enough to keep them separated, all swimming in a similar direction
    goal_ = RandomInRegion(Scalar(0.6));
    goalTime_ = GOAL_TIMEOUT;
    steeringTime_ = STEERING_PERIOD; //Steer in the first step

    const Scalar radius = settings_.separation * Scalar(std::cbrt((double)settings_.count));
    const Vector3 start = RandomInRegion(Scalar(0.3));
    const Scalar startYaw = Random(-SIMD_PI, SIMD_PI);
    fish_.resize(settings_.count);
    for(Fish& f : fish_)
    {
        Vector3 offset;
        do
        {
            const Scalar x = Random(-1, 1);
            const Scalar y = Random(-1, 1);
            const Scalar z = Random(-1, 1);
            offset.setValue(x, y, z);
        }
        while(offset.length2() > Scalar(1));

        f.position = start + offset * radius;
        f.position.setMax(regionMin_);
        f.position.setMin(regionMax_);
        f.yaw = f.targetYaw = btNormalizeAngle(startYaw + Random(Scalar(-0.3), Scalar(0.3)));
        f.pitch = f.targetPitch = Scalar(0);
        f.speed = f.targetSpeed = settings_.speed * Random(Scalar(0.9), Scalar(1.1));
        f.yawRate = f.pitchRate = Scalar(0);
        f.tailPhase = Random(0, SIMD_2_PI);
        f.wander = V0();
        f.scale = Scalar(1) + Random(-1, 1) * settings_.sizeVariation;
        f.orientation = Quaternion(f.yaw + YAW_AMPLITUDE * btSin(f.tailPhase), f.pitch, Scalar(0));
        f.angularVel = V0();
    }
}

EntityType FishSchool::GetType() const
{
    return EntityType::FISH_SCHOOL;
}

size_t FishSchool::GetNumOfFish() const
{
    return fish_.size();
}

Transform FishSchool::GetFishTransform(size_t index) const
{
    return Transform(fish_.at(index).orientation, fish_.at(index).position);
}

Vector3 FishSchool::GetFishLinearVelocity(size_t index) const
{
    return Heading(fish_.at(index)) * fish_.at(index).speed;
}

Scalar FishSchool::GetBodyLength() const
{
    return bodyLength_;
}

void FishSchool::SetDisplayMode(DisplayMode m)
{
    dm_ = m;
}

void FishSchool::GetAabb(Vector3& min, Vector3& max)
{
    min.setValue(BT_LARGE_FLOAT, BT_LARGE_FLOAT, BT_LARGE_FLOAT);
    max.setValue(-BT_LARGE_FLOAT, -BT_LARGE_FLOAT, -BT_LARGE_FLOAT);
    for(const Fish& f : fish_)
    {
        min.setMin(f.position);
        max.setMax(f.position);
    }
}

void FishSchool::AddToSimulation(SimulationManager* sm)
{
    //Nothing to add to the dynamics world, the fish are not physical bodies
    (void)sm;
}

Vector3 FishSchool::Heading(const Fish& f)
{
    //The Z axis of the world points down
    return Vector3(btCos(f.pitch) * btCos(f.yaw), btCos(f.pitch) * btSin(f.yaw), -btSin(f.pitch));
}

Scalar FishSchool::Random(Scalar min, Scalar max)
{
    //The distributions of the standard library differ between implementations
    return min + (max - min) * Scalar(generator_()) / Scalar(std::mt19937::max());
}

Vector3 FishSchool::RandomInRegion(Scalar fraction)
{
    const Vector3 half = settings_.regionSize * (fraction/Scalar(2));
    const Scalar x = Random(-half.x(), half.x());
    const Scalar y = Random(-half.y(), half.y());
    const Scalar z = Random(-half.z(), half.z());
    return settings_.regionCenter + Vector3(x, y, z);
}

void FishSchool::CollectObstacles(SimulationManager* sm)
{
    obstacles_.clear();
    if(settings_.avoidRadius <= Scalar(0))
        return;

    auto addObstacle = [this](Entity* ent)
    {
        Vector3 min, max;
        ent->GetAabb(min, max);
        obstacles_.push_back(std::make_pair(min, max));
    };

    Entity* ent;
    for(unsigned int i=0; (ent = sm->GetEntity(i)) != nullptr; ++i)
    {
        if(ent->GetType() == EntityType::SOLID)
            addObstacle(ent);
        else if(ent->GetType() == EntityType::ANIMATED)
        {
            //Animated bodies can be just moving frames
            btRigidBody* body = static_cast<MovingEntity*>(ent)->GetRigidBody();
            if(body != nullptr && body->getCollisionShape()->getShapeType() != EMPTY_SHAPE_PROXYTYPE)
                addObstacle(ent);
        }
        else if(ent->GetType() == EntityType::FEATHERSTONE)
        {
            //Links are added separately, because the box around a whole robot could be mostly empty
            FeatherstoneEntity* multibody = static_cast<FeatherstoneEntity*>(ent);
            for(size_t h=0; h<multibody->GetNumOfLinks(); ++h)
                addObstacle(multibody->GetLink(h).solid.get());
        }
    }
}

void FishSchool::Steer(Scalar dt)
{
    //Choose the goal of the school
    Vector3 center = V0();
    for(const Fish& f : fish_)
        center += f.position;
    center /= Scalar(fish_.size());

    goalTime_ -= dt;
    if(goalTime_ <= Scalar(0) || (goal_ - center).length() < Scalar(2) * settings_.speed)
    {
        goal_ = RandomInRegion(Scalar(0.6));
        goalTime_ = GOAL_TIMEOUT;
    }

    //The fish start turning back at this distance from the sides of the region
    const Scalar turnMargin = btMax(Scalar(3) * settings_.speed / MAX_TURN_RATE, bodyLength_);
    const Scalar perception2 = settings_.perception * settings_.perception;

    for(size_t i=0; i<fish_.size(); ++i)
    {
        Fish& f = fish_[i];

        //Other fish
        Vector3 separation = V0();
        Vector3 alignment = V0();
        Vector3 cohesion = V0();
        size_t neighbours = 0;
        for(size_t h=0; h<fish_.size(); ++h)
        {
            if(h == i)
                continue;
            const Vector3 d = fish_[h].position - f.position;
            const Scalar dist2 = d.length2();
            if(dist2 >= perception2)
                continue;

            ++neighbours;
            cohesion += d;
            alignment += Heading(fish_[h]);
            const Scalar dist = btSqrt(dist2);
            if(dist < settings_.separation && dist > SIMD_EPSILON)
                separation -= d/dist * (Scalar(1) - dist/settings_.separation);
        }
        if(neighbours > 0)
        {
            cohesion /= Scalar(neighbours) * settings_.perception;
            alignment /= Scalar(neighbours);
        }

        //Sides of the region
        Vector3 region = V0();
        for(int h=0; h<3; ++h)
        {
            const Scalar margin = btMin(turnMargin, settings_.regionSize[h]/Scalar(4));
            region[h] = btClamped(Scalar(1) - (f.position[h] - regionMin_[h])/margin, Scalar(0), Scalar(1))
                      - btClamped(Scalar(1) - (regionMax_[h] - f.position[h])/margin, Scalar(0), Scalar(1));
        }

        //Moving bodies
        Vector3 avoid = V0();
        Scalar danger(0);
        for(const auto& box : obstacles_)
        {
            Vector3 closest = f.position;
            closest.setMax(box.first);
            closest.setMin(box.second);
            Vector3 away = f.position - closest;
            Scalar dist = away.length();
            if(dist >= settings_.avoidRadius)
                continue;
            if(dist < SIMD_EPSILON) //Inside of the box
                away = f.position - (box.first + box.second)/Scalar(2);

            const Scalar proximity = Scalar(1) - dist/settings_.avoidRadius;
            if(away.length2() > SIMD_EPSILON)
                avoid += away.normalized() * proximity;
            danger = btMax(danger, proximity);
        }

        //Randomness
        const Scalar wx = Random(-1, 1);
        const Scalar wy = Random(-1, 1);
        const Scalar wz = Random(-1, 1);
        f.wander = f.wander * Scalar(0.95) + Vector3(wx, wy, wz) * Scalar(0.3);

        //Combine
        const Vector3 toGoal = goal_ - f.position;
        const Vector3 direction = Heading(f) * W_HEADING
                                + separation * W_SEPARATION
                                + alignment * W_ALIGNMENT
                                + cohesion * W_COHESION
                                + toGoal / btMax(toGoal.length(), Scalar(1)) * W_GOAL
                                + f.wander * W_WANDER
                                + region * W_REGION
                                + avoid * W_AVOID;
        const Scalar horizontal = btSqrt(direction.x()*direction.x() + direction.y()*direction.y());
        if(horizontal > SIMD_EPSILON)
            f.targetYaw = btAtan2(direction.y(), direction.x());
        f.targetPitch = btClamped(btAtan2(-direction.z(), horizontal), -MAX_PITCH, MAX_PITCH);
        f.targetSpeed = settings_.speed * (Scalar(1) + danger * ESCAPE_GAIN + Scalar(0.2) * btClamped(f.wander.x(), Scalar(-1), Scalar(1)));
    }
}

void FishSchool::Update(SimulationManager* sm, Scalar dt)
{
    if(fish_.empty() || dt <= Scalar(0))
        return;

    //Steering compares all pairs of fish, so it is updated less often than the motion
    steeringTime_ += dt;
    if(steeringTime_ >= STEERING_PERIOD)
    {
        CollectObstacles(sm);
        Steer(steeringTime_);
        steeringTime_ = Scalar(0);
    }

    const Scalar turnResponse = btMin(TURN_RESPONSE * dt, Scalar(1));
    const Scalar speedResponse = btMin(SPEED_RESPONSE * dt, Scalar(1));

    for(Fish& f : fish_)
    {
        //Turn
        const Scalar maxTurnRate = MAX_TURN_RATE * btMax(f.targetSpeed/settings_.speed, Scalar(1));
        const Scalar yawRate = btClamped(TURN_GAIN * btNormalizeAngle(f.targetYaw - f.yaw), -maxTurnRate, maxTurnRate);
        const Scalar pitchRate = btClamped(TURN_GAIN * (f.targetPitch - f.pitch), -maxTurnRate, maxTurnRate);
        f.yawRate += (yawRate - f.yawRate) * turnResponse;
        f.pitchRate += (pitchRate - f.pitchRate) * turnResponse;
        f.yaw = btNormalizeAngle(f.yaw + f.yawRate * dt);
        f.pitch = btClamped(f.pitch + f.pitchRate * dt, -MAX_PITCH, MAX_PITCH);

        //Move
        f.speed += (f.targetSpeed - f.speed) * speedResponse;
        f.position += Heading(f) * f.speed * dt;
        f.position.setMax(regionMin_);
        f.position.setMin(regionMax_);

        //Swim
        f.tailPhase += SIMD_2_PI * TAIL_BEAT_PER_LENGTH * f.speed / (bodyLength_ * f.scale) * dt;
        f.tailPhase = btFmod(f.tailPhase, SIMD_2_PI);
        const Quaternion orientation(f.yaw + YAW_AMPLITUDE * btSin(f.tailPhase), f.pitch, Scalar(0));
        const Quaternion dq = f.orientation.nearest(orientation) * f.orientation.inverse();
        const Vector3 axis(dq.x(), dq.y(), dq.z());
        f.angularVel = axis * (Scalar(2)/dt); //Small angle
        f.orientation = orientation;
    }
}

std::vector<Renderable> FishSchool::Render()
{
    std::vector<Renderable> items(0);

    if(graObjectId_ >= 0 && IsRenderable())
    {
        items.reserve(fish_.size());
        for(const Fish& f : fish_)
        {
            Renderable item;
            item.type = RenderableType::SOLID;
            item.materialName = mat_.name;
            item.objectId = graObjectId_;
            item.lookId = dm_ == DisplayMode::GRAPHICAL ? lookId_ : -1;
            item.model = glm::scale(glMatrixFromTransform(Transform(f.orientation, f.position)), glm::vec3((GLfloat)f.scale));
            item.cor = glVectorFromVector(f.position);
            item.vel = glVectorFromVector(Heading(f) * f.speed);
            item.avel = glVectorFromVector(f.angularVel);
            items.push_back(item);
        }
    }

    return items;
}

}
