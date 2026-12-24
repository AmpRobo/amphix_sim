// SPDX-License-Identifier: GPL-3.0-or-later
#version 330

in vec2 surfacePos;
out float fragColor;

const float MAX_RATIO = 32.0; //Triangles collapsed to a line

void main()
{
    //Area of the water surface that lights this pixel. Overlapping parts of the grid are added by blending.
    //The mean over the map is 1, so the caustics do not change the average illuminance.
    vec2 dx = dFdx(surfacePos);
    vec2 dy = dFdy(surfacePos);
    fragColor = min(abs(dx.x * dy.y - dx.y * dy.x), MAX_RATIO);
}
