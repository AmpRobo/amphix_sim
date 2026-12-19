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
//  OpenGLOceanParticles.h
//  Amphix
//
//  Created by Patryk Cieslak on 04/08/19.
//  Copyright (c) 2019-2026 Patryk Cieslak. All rights reserved.
//

#include "graphics/OpenGLOceanParticles.h"

#include <algorithm>

#include "core/GraphicalSimulationApp.h"
#include "core/SimulationManager.h"
#include "graphics/OpenGLState.h"
#include "graphics/GLSLShader.h"
#include "graphics/OpenGLPipeline.h"
#include "graphics/OpenGLView.h"
#include "graphics/OpenGLContent.h"
#include "graphics/OpenGLAtmosphere.h"
#include "graphics/OpenGLOcean.h"
#include "entities/forcefields/Ocean.h"
#include "utils/SystemUtil.hpp"

#define FLOC_ATLAS_TILES 4 //Floc shapes per side of the texture atlas
#define FLOC_TILE_SIZE 64  //Size of one floc shape [px]

namespace amphix
{
    
GLuint OpenGLOceanParticles::flakeTexture = 0;
GLuint OpenGLOceanParticles::flocTexture = 0;
GLuint OpenGLOceanParticles::noiseTexture = 0;
std::unique_ptr<GLSLShader> OpenGLOceanParticles::renderShader;
std::unique_ptr<GLSLShader> OpenGLOceanParticles::renderIdShader;
std::unique_ptr<GLSLShader> OpenGLOceanParticles::updateShader;

static OceanParticlesSettings MakeParticlesSettings(size_t numOfParticles, GLfloat visibleRange)
{
    OceanParticlesSettings settings;
    settings.count = (GLuint)numOfParticles;
    settings.range = visibleRange;
    return settings;
}

OpenGLOceanParticles::OpenGLOceanParticles(size_t numOfParticles, GLfloat visibleRange) 
    : OpenGLOceanParticles(MakeParticlesSettings(numOfParticles, visibleRange))
{
}

OpenGLOceanParticles::OpenGLOceanParticles(const OceanParticlesSettings& settings) 
    : OpenGLParticles(settings.count), uniformd_(0, 1.f), normald_(0, 1.f)
{
    initialised_ = false;
    range_ = fabsf(settings.range);
    sizeMin_ = fabsf(settings.sizeMin);
    sizeMax_ = std::max(fabsf(settings.sizeMax), sizeMin_);
    albedo_ = glm::clamp(settings.albedo, 0.f, 1.f);
    flocs_ = settings.flocs;
    lastEyePos_ = glm::vec3(0);
}
    
OpenGLOceanParticles::~OpenGLOceanParticles()
{
}

void OpenGLOceanParticles::Create(glm::vec3 eyePos)
{
    lastEyePos_ = eyePos;
    //Create particles randomly (uniformly) distributed inside a sphere
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, particlePosSSBO_);
    glm::vec4* positions = (glm::vec4*)glMapBufferRange(GL_SHADER_STORAGE_BUFFER, 0, sizeof(glm::vec4) * nParticles_, GL_MAP_WRITE_BIT | GL_MAP_INVALIDATE_BUFFER_BIT);
    for(GLuint i=0; i<nParticles_; ++i) 
    {
        GLfloat r = cbrtf(uniformd_(generator_)) * range_; //cbrtf for uniform distribution in sphere volume
        GLfloat halfSize = 0.5f * (sizeMin_ + uniformd_(generator_) * (sizeMax_ - sizeMin_));
        *(positions++) = glm::vec4(r * glm::normalize(glm::vec3(normald_(generator_), normald_(generator_), normald_(generator_))) + eyePos, halfSize);
    }
    glUnmapBuffer(GL_SHADER_STORAGE_BUFFER);

    glBindBuffer(GL_SHADER_STORAGE_BUFFER, particleVelSSBO_);
    glm::vec4* velocities = (glm::vec4*)glMapBufferRange(GL_SHADER_STORAGE_BUFFER, 0, sizeof(glm::vec4) * nParticles_, GL_MAP_WRITE_BIT | GL_MAP_INVALIDATE_BUFFER_BIT);
    memset(velocities, 0, sizeof(glm::vec4) * nParticles_);
    glUnmapBuffer(GL_SHADER_STORAGE_BUFFER);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
    initialised_ = true;
}
    
void OpenGLOceanParticles::Update(OpenGLView* view, GLfloat dt)
{
    glm::vec3 eyePos = view->GetEyePosition();
    lastEyePos_ = eyePos;

    //Check if ever updated
    if(!initialised_)
    {
        Create(eyePos);
        return;
    }

    //Move particles
    updateShader->Use();
    updateShader->SetUniform("dt", dt);
    updateShader->SetUniform("numParticles", nParticles_);
    updateShader->SetUniform("eyePos", eyePos);
    updateShader->SetUniform("R", range_);
    OpenGLState::BindTexture(TEX_MAT_ALBEDO, GL_TEXTURE_3D, noiseTexture);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, SSBO_PARTICLE_POS, particlePosSSBO_);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, SSBO_PARTICLE_VEL, particleVelSSBO_);
    glDispatchCompute((GLuint)ceil(nParticles_/256.0), 1, 1);
    OpenGLState::UnbindTexture(TEX_MAT_ALBEDO);
    OpenGLState::UseProgram(0);
    glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);
}
    
void OpenGLOceanParticles::Draw(OpenGLView* view, OpenGLOcean* glOcn)
{
    glm::mat4 MV = view->GetViewMatrix();
    renderShader->Use();
    renderShader->SetUniform("MV", MV);
    renderShader->SetUniform("iMV", glm::inverse(MV));
    renderShader->SetUniform("P", view->GetProjectionMatrix());
    renderShader->SetUniform("FC", view->GetLogDepthConstant());
    renderShader->SetUniform("eyePos", view->GetEyePosition());
    renderShader->SetUniform("viewDir", view->GetLookingDirection());
    renderShader->SetUniform("cWater", glOcn->GetLightAttenuation());
    renderShader->SetUniform("bWater", glOcn->GetLightScattering());
    renderShader->SetUniform("color", glm::vec4(albedo_, albedo_, albedo_, 1.f)); //Look color multiplies the texture
    renderShader->SetUniform("atlasSize", flocs_ ? (GLint)FLOC_ATLAS_TILES : 1);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, SSBO_PARTICLE_POS, particlePosSSBO_);
    OpenGLState::BindTexture(TEX_MAT_ALBEDO, GL_TEXTURE_2D, flocs_ ? flocTexture : flakeTexture);
    OpenGLState::EnableBlend();
    glBlendFunc(GL_ONE, GL_ONE);
    OpenGLState::BindVertexArray(particleVAO_);
    glDrawElements(GL_TRIANGLES, nParticles_ * 6, GL_UNSIGNED_INT, 0);
    OpenGLState::BindVertexArray(0);
    OpenGLState::DisableBlend();
    OpenGLState::UnbindTexture(TEX_MAT_ALBEDO);
    OpenGLState::UseProgram(0);
}

void OpenGLOceanParticles::DrawId(OpenGLView* view, GLushort id)
{
    glm::mat4 MV = view->GetViewMatrix();
    renderIdShader->Use();
    renderIdShader->SetUniform("MV", MV);
    renderIdShader->SetUniform("iMV", glm::inverse(MV));
    renderIdShader->SetUniform("P", view->GetProjectionMatrix());
    renderIdShader->SetUniform("FC", view->GetLogDepthConstant());
    renderIdShader->SetUniform("objectId", (GLuint)id);
    renderIdShader->SetUniform("atlasSize", flocs_ ? (GLint)FLOC_ATLAS_TILES : 1);

    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, SSBO_PARTICLE_POS, particlePosSSBO_);
    OpenGLState::BindTexture(TEX_MAT_ALBEDO, GL_TEXTURE_2D, flocs_ ? flocTexture : flakeTexture);
    OpenGLState::BindVertexArray(particleVAO_);
    glDrawElements(GL_TRIANGLES, nParticles_ * 6, GL_UNSIGNED_INT, 0);
    OpenGLState::BindVertexArray(0);
    OpenGLState::UnbindTexture(TEX_MAT_ALBEDO);
    OpenGLState::UseProgram(0);
}
    
void OpenGLOceanParticles::Init()
{
    //Load shaders
	std::vector<GLuint> precompiled;
    precompiled.push_back(OpenGLAtmosphere::GetAtmosphereApi());
    
	std::vector<GLSLSource> sources;
    sources.push_back(GLSLSource(GL_COMPUTE_SHADER, "oceanParticle.comp"));
    updateShader = std::make_unique<GLSLShader>(sources);
    updateShader->AddUniform("dt", ParameterType::FLOAT);
    updateShader->AddUniform("numParticles", ParameterType::UINT);
    updateShader->AddUniform("eyePos", ParameterType::VEC3);
    updateShader->AddUniform("R", ParameterType::FLOAT);
    updateShader->AddUniform("texNoise", ParameterType::INT);
    updateShader->AddUniform("invNoiseSize", ParameterType::FLOAT);
    updateShader->BindUniformBlock("OceanCurrents", UBO_OCEAN_CURRENTS);
    updateShader->BindShaderStorageBlock("Positions", SSBO_PARTICLE_POS);
    updateShader->BindShaderStorageBlock("Velocities", SSBO_PARTICLE_VEL);

    GLuint noiseSize = 16;
    updateShader->Use();
    updateShader->SetUniform("texNoise", TEX_MAT_ALBEDO);
    updateShader->SetUniform("invNoiseSize", 1.f/(GLfloat)noiseSize);
    OpenGLState::UseProgram(0);

    sources.clear();
    sources.push_back(GLSLSource(GL_VERTEX_SHADER, "particle.vert"));
    sources.push_back(GLSLSource(GL_FRAGMENT_SHADER, "lightingNoShadow.frag"));
    sources.push_back(GLSLSource(GL_FRAGMENT_SHADER, "oceanOptics.frag"));
    sources.push_back(GLSLSource(GL_FRAGMENT_SHADER, "oceanSurfaceFlat.glsl"));
    sources.push_back(GLSLSource(GL_FRAGMENT_SHADER, "oceanParticle.frag"));
    sources.push_back(GLSLSource(GL_FRAGMENT_SHADER, "materialUUv.frag"));
    
    renderShader = std::make_unique<GLSLShader>(sources, precompiled);
    renderShader->AddUniform("MV", ParameterType::MAT4);
    renderShader->AddUniform("iMV", ParameterType::MAT4);
    renderShader->AddUniform("P", ParameterType::MAT4);
    renderShader->AddUniform("FC", ParameterType::FLOAT);
    renderShader->AddUniform("eyePos", ParameterType::VEC3);
    renderShader->AddUniform("viewDir", ParameterType::VEC3);
    renderShader->AddUniform("color", ParameterType::VEC4);
    renderShader->AddUniform("atlasSize", ParameterType::INT);
    renderShader->AddUniform("texAlbedo", ParameterType::INT);
    renderShader->AddUniform("enableAlbedoTex", ParameterType::BOOLEAN);
    renderShader->AddUniform("enableNormalTex", ParameterType::BOOLEAN);
    renderShader->AddUniform("reflectivity", ParameterType::FLOAT);
    renderShader->AddUniform("cWater", ParameterType::VEC3);
    renderShader->AddUniform("bWater", ParameterType::VEC3);
    renderShader->AddUniform("transmittance_texture", ParameterType::INT);
    renderShader->AddUniform("scattering_texture", ParameterType::INT);
    renderShader->AddUniform("irradiance_texture", ParameterType::INT);
    renderShader->BindUniformBlock("SunSky", UBO_SUNSKY);
    renderShader->BindUniformBlock("Lights", UBO_LIGHTS);
    renderShader->BindShaderStorageBlock("Positions", SSBO_PARTICLE_POS);

    renderShader->Use();
    renderShader->SetUniform("texAlbedo", TEX_MAT_ALBEDO);
    renderShader->SetUniform("enableAlbedoTex", true);
    renderShader->SetUniform("enableNormalTex", false);
    renderShader->SetUniform("transmittance_texture", TEX_ATM_TRANSMITTANCE);
    renderShader->SetUniform("scattering_texture", TEX_ATM_SCATTERING);
    renderShader->SetUniform("irradiance_texture", TEX_ATM_IRRADIANCE);
    renderShader->SetUniform("reflectivity", 0.f);
    renderShader->SetUniform("color", glm::vec4(0.3f,0.3f,0.3f,1.f));
    renderShader->SetUniform("atlasSize", 1);
    OpenGLState::UseProgram(0);

    sources.clear();
    sources.push_back(GLSLSource(GL_VERTEX_SHADER, "particle.vert"));
    sources.push_back(GLSLSource(GL_FRAGMENT_SHADER, "oceanParticleSegmentation.frag"));
    
    renderIdShader = std::make_unique<GLSLShader>(sources);
    renderIdShader->AddUniform("MV", ParameterType::MAT4);
    renderIdShader->AddUniform("iMV", ParameterType::MAT4);
    renderIdShader->AddUniform("P", ParameterType::MAT4);
    renderIdShader->AddUniform("FC", ParameterType::FLOAT);
    renderIdShader->AddUniform("texAlbedo", ParameterType::INT);
    renderIdShader->AddUniform("objectId", ParameterType::UINT);
    renderIdShader->AddUniform("atlasSize", ParameterType::INT);
    renderIdShader->BindShaderStorageBlock("Positions", SSBO_PARTICLE_POS);

    renderIdShader->Use();
    renderIdShader->SetUniform("texAlbedo", TEX_MAT_ALBEDO);
    renderIdShader->SetUniform("atlasSize", 1);
    OpenGLState::UseProgram(0);

    //Load textures
    flakeTexture = OpenGLContent::LoadInternalTexture("flake.png", true, true);
    flocTexture = GenerateFlocTexture();

    unsigned int seed = (unsigned int)GetTimeInMicroseconds();
    std::mt19937 generator(seed);
    std::uniform_int_distribution<int8_t> dist(-127,127);
    glm::uvec3 noiseSize3(noiseSize, noiseSize, noiseSize);
    std::vector<int8_t> noiseData(noiseSize3.x * noiseSize3.y * noiseSize3.z * 4);
    int8_t* ptr = noiseData.data();
    for(unsigned int z=0; z<noiseSize3.z; ++z)
        for(unsigned int y=0; y<noiseSize3.y; ++y) 
            for(unsigned int x=0; x<noiseSize3.x; ++x) 
            {
              *ptr++ = dist(generator);
              *ptr++ = dist(generator);
              *ptr++ = dist(generator);
              *ptr++ = dist(generator);
            }
    noiseTexture = OpenGLContent::GenerateTexture(GL_TEXTURE_3D, noiseSize3,
                                                  GL_RGBA8_SNORM, GL_RGBA, GL_BYTE, noiseData.data(), FilteringMode::BILINEAR, true);
}

GLuint OpenGLOceanParticles::GenerateFlocTexture()
{
    //Texture atlas of irregular, fluffy aggregates (marine snow flocs), white with density in alpha.
    //A fixed seed gives the same shapes in every run.
    const int tile = FLOC_TILE_SIZE;
    const int tiles = FLOC_ATLAS_TILES;
    const int size = tile * tiles;
    const float center = 0.5f * tile;
    const float maxR = 0.36f * tile; //Shapes stay inside the tile, leaving a transparent border
    std::vector<GLubyte> data(size * size * 4, 255);
    std::vector<float> density(tile * tile);
    std::vector<float> grain(tile * tile);
    std::vector<float> grainTmp(tile * tile);
    std::mt19937 gen(20261219u);
    std::uniform_real_distribution<float> u(0.f, 1.f);

    auto splat = [&](float cx, float cy, float sigma, float weight)
    {
        int r = (int)ceilf(3.f * sigma);
        for(int y = std::max(0, (int)cy - r); y <= std::min(tile - 1, (int)cy + r); ++y)
            for(int x = std::max(0, (int)cx - r); x <= std::min(tile - 1, (int)cx + r); ++x)
            {
                float dx = x + 0.5f - cx;
                float dy = y + 0.5f - cy;
                density[y * tile + x] += weight * expf(-(dx*dx + dy*dy)/(2.f * sigma * sigma));
            }
    };

    for(int t = 0; t < tiles * tiles; ++t)
    {
        std::fill(density.begin(), density.end(), 0.f);

        //Clumped core: overlapping soft blobs placed along a random walk
        std::vector<glm::vec2> blobs;
        int nBlobs = 5 + (int)(u(gen) * 8.f);
        glm::vec2 p(center);
        for(int i = 0; i < nBlobs; ++i)
        {
            float a = u(gen) * 2.f * (float)M_PI;
            p += glm::vec2(cosf(a), sinf(a)) * (2.5f + 4.f * u(gen));
            glm::vec2 d = p - glm::vec2(center);
            if(glm::length(d) > 0.6f * maxR)
                p = glm::vec2(center) + glm::normalize(d) * 0.6f * maxR;
            splat(p.x, p.y, 1.5f + 3.5f * u(gen), 0.4f + 0.6f * u(gen));
            blobs.push_back(p);
        }

        //Wispy strands growing out of the core
        int nStrands = 2 + (int)(u(gen) * 4.f);
        for(int s = 0; s < nStrands; ++s)
        {
            glm::vec2 q = blobs[std::min((size_t)(u(gen) * blobs.size()), blobs.size() - 1)];
            float a = u(gen) * 2.f * (float)M_PI;
            int steps = 8 + (int)(u(gen) * 14.f);
            float sigma = 0.7f + 0.4f * u(gen);
            for(int k = 0; k < steps; ++k)
            {
                a += (u(gen) - 0.5f) * 0.9f;
                q += glm::vec2(cosf(a), sinf(a)) * 1.2f;
                if(glm::length(q - glm::vec2(center)) > maxR)
                    break;
                splat(q.x, q.y, sigma, 0.12f);
            }
        }

        //Fine grain (blurred white noise) for a fluffy, porous look
        for(float& g : grainTmp)
            g = u(gen);
        for(int y = 0; y < tile; ++y)
            for(int x = 0; x < tile; ++x)
            {
                float sum = 0.f;
                for(int dy = -1; dy <= 1; ++dy)
                    for(int dx = -1; dx <= 1; ++dx)
                        sum += grainTmp[glm::clamp(y + dy, 0, tile - 1) * tile + glm::clamp(x + dx, 0, tile - 1)];
                grain[y * tile + x] = sum/9.f;
            }

        float maxDensity = *std::max_element(density.begin(), density.end());
        if(maxDensity <= 0.f)
            maxDensity = 1.f;
        int ox = (t % tiles) * tile;
        int oy = (t / tiles) * tile;
        for(int y = 0; y < tile; ++y)
            for(int x = 0; x < tile; ++x)
            {
                float d = density[y * tile + x]/maxDensity * (0.1f + 1.8f * grain[y * tile + x]);
                float alpha = 1.f - expf(-3.f * d);
                float r = glm::length(glm::vec2(x + 0.5f, y + 0.5f) - glm::vec2(center))/center;
                alpha *= glm::clamp((1.f - r)/0.15f, 0.f, 1.f); //Fade out towards the tile border
                data[((oy + y) * size + ox + x) * 4 + 3] = (GLubyte)(glm::clamp(alpha, 0.f, 1.f) * 255.f + 0.5f);
            }
    }

    GLuint tex = OpenGLContent::GenerateTexture(GL_TEXTURE_2D, glm::uvec3(size, size, 1), GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE, 
                                                data.data(), FilteringMode::TRILINEAR, false);
    //Stop mipmapping before neighbouring shapes in the atlas blend together
    OpenGLState::BindTexture(TEX_BASE, GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, 4);
    OpenGLState::UnbindTexture(TEX_BASE);
    return tex;
}

void OpenGLOceanParticles::Destroy()
{
    if(flakeTexture != 0) glDeleteTextures(1, &flakeTexture);
    if(flocTexture != 0) glDeleteTextures(1, &flocTexture);
    if(noiseTexture != 0) glDeleteTextures(1, &noiseTexture);
    updateShader.reset();
    renderShader.reset();
    renderIdShader.reset();
}
    
}
