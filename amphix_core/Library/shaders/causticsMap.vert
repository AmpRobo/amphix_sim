// SPDX-License-Identifier: GPL-3.0-or-later
/*
    Caustics map: a grid lying on the water surface is moved to where the refracted
    sunlight hits the floor. Light gathers where the grid gets denser (see causticsMap.frag).
*/

#version 330

out vec2 surfacePos;

uniform float t;            // Time, repeats every period [s]
uniform float period;       // [s]
uniform int gridSize;       // Number of cells along the edge of the grid
uniform float mapSize;      // Size of the map [px]

#inject "causticsDef.glsl"

const float PI = 3.14159265358979323846;
const float MARGIN = 0.05;                  // The grid extends beyond the tile, so that light also comes in from its neighbours
const float RMS_SLOPE = 0.09;               // Of the whole surface
const float REFRACTION = 1.0 - 1.0/1.33;    // Deflection of a vertical ray per unit of surface slope

//Ripples with wavelengths of 0.35-1.5 m: number of waves along the x and y edges of the tile, phase
const int NUM_WAVES = 24;
const vec3 waves[NUM_WAVES] = vec3[](
    vec3(9.0, 2.0, 1.786), vec3(8.0, 4.0, 1.839), vec3(9.0, 5.0, 1.875), vec3(11.0, 13.0, 3.677),
    vec3(2.0, 4.0, 0.191), vec3(1.0, 11.0, 0.571), vec3(-1.0, 5.0, 1.302), vec3(-6.0, 14.0, 4.661),
    vec3(-4.0, 5.0, 5.214), vec3(-6.0, 4.0, 5.153), vec3(-11.0, 5.0, 5.520), vec3(-6.0, 1.0, 2.475),
    vec3(-4.0, -1.0, 4.388), vec3(-7.0, -3.0, 1.730), vec3(-4.0, -3.0, 3.851), vec3(-5.0, -6.0, 4.693),
    vec3(-4.0, -13.0, 5.787), vec3(-2.0, -11.0, 1.062), vec3(2.0, -9.0, 3.813), vec3(3.0, -5.0, 4.963),
    vec3(4.0, -4.0, 0.924), vec3(5.0, -3.0, 2.609), vec3(14.0, -5.0, 6.282), vec3(13.0, -3.0, 5.537)
);

void main()
{
    //Each instance is a strip of cells
    vec2 cell = vec2(float(gl_VertexID/2), float(gl_InstanceID + gl_VertexID % 2));
    vec2 p = cell/float(gridSize) * (1.0 + 2.0 * MARGIN) - MARGIN;

    vec2 slope = vec2(0.0);
    float dw = 2.0 * PI/period;
    for(int i=0; i<NUM_WAVES; ++i)
    {
        float n = length(waves[i].xy);
        float w = sqrt(9.81 * 2.0 * PI * n/CAUSTICS_TILE);  // Deep water waves
        w = round(w/dw) * dw;                               // Seamless when the time repeats
        slope += waves[i].xy/n * cos(2.0 * PI * dot(waves[i].xy, p) - w * t + waves[i].z);
    }
    slope *= RMS_SLOPE * sqrt(2.0/float(NUM_WAVES));

    surfacePos = p * mapSize;
    p -= slope * REFRACTION * CAUSTICS_DEPTH/CAUSTICS_TILE;
    gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
}
