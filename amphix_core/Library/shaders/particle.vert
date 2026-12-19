#version 430

out vec3 normal;
out mat3 TBN; //Not used
out vec2 texCoord;
out vec4 fragPos;
out vec3 eyeSpaceNormal;
out float logz;

uniform mat4 MV;
uniform mat4 iMV;
uniform mat4 P;
uniform float FC;
uniform int atlasSize; //Shapes per side of the texture atlas (1 = single sprite)

layout(std140) buffer Positions
{
    vec4 posSize[];
};

//Integer hash giving each particle a stable random shape and orientation
uint hash(uint x)
{
    x ^= x >> 16;
    x *= 0x7feb352dU;
    x ^= x >> 15;
    x *= 0x846ca68bU;
    x ^= x >> 16;
    return x;
}

void main() 
{
    //Expand points to quads without using GS
    int particleID = gl_VertexID >> 2; // 4 vertices per particle
    vec4 particlePosSize = posSize[particleID];

    //Map vertex ID to quad vertex
    vec2 quadPos = vec2( ((gl_VertexID - 1) & 2) >> 1, (gl_VertexID & 2) >> 1);
    vec4 particlePosEye = MV * vec4(particlePosSize.xyz, 1.0);
    
    //Random orientation of the sprite and random shape from the atlas
    uint h = hash(uint(particleID));
    float angle = float(h & 0xFFFFu) / 65535.0 * 6.2831853;
    vec2 corner = quadPos*2.0-1.0;
    corner = vec2(cos(angle)*corner.x - sin(angle)*corner.y, sin(angle)*corner.x + cos(angle)*corner.y);
    vec4 vertexPosEye = particlePosEye + vec4(corner * particlePosSize.w, 0, 0);
    uint tiles = uint(max(atlasSize, 1));
    uint shape = (h >> 16) % (tiles * tiles);
    
    //Fill outputs
    normal = vec3(0.0,0.0,-1.0);
    texCoord = (vec2(float(shape % tiles), float(shape / tiles)) + quadPos) / float(tiles);
    fragPos = iMV * vertexPosEye; 
    eyeSpaceNormal = vec3(0.0,0.0,1.0);
    
    //Compute projected position
    gl_Position = P * vertexPosEye;
    gl_Position.z = log2(max(1e-6, 1.0 + gl_Position.w)) * 2.0 * FC - 1.0;
    logz = 1.0 + gl_Position.w;   
}