// SPDX-License-Identifier: GPL-3.0-or-later
uniform sampler2D texCaustics;
uniform float causticsIntensity; //0 = disabled

const float SUN_BLUR = 0.007; //Angular diameter of the Sun seen from under water [rad]

//Bicubic B-spline filter made of 4 bilinear samples, hides the texels of the narrow bright lines
float CausticsMap(vec2 uv, float lod)
{
    vec2 size = vec2(textureSize(texCaustics, int(lod)));
    vec2 p = uv * size - 0.5;
    vec2 f = fract(p);
    p -= f;
    vec2 f2 = f * f;
    vec2 f3 = f2 * f;
    vec2 w0 = (1.0 - 3.0*f + 3.0*f2 - f3)/6.0;
    vec2 w1 = (4.0 - 6.0*f2 + 3.0*f3)/6.0;
    vec2 w3 = f3/6.0;
    vec2 g = w0 + w1;                                       //Weight of the first two texels
    vec2 a = (p - 0.5 + w1/g)/size;                         //Between texels -1 and 0
    vec2 b = (p + 1.5 + w3/(1.0 - g))/size;                 //Between texels 1 and 2
    return mix(mix(textureLod(texCaustics, b, lod).r, textureLod(texCaustics, vec2(a.x, b.y), lod).r, g.x),
               mix(textureLod(texCaustics, vec2(b.x, a.y), lod).r, textureLod(texCaustics, a, lod).r, g.x), g.y);
}

/*
    Sunlight focused by the ripples of the water surface, relative to a perfectly flat surface.
    \param P position of the fragment
    \param S direction of the sunlight in water
    \param depth depth of the fragment
*/
float Caustics(vec3 P, vec3 S, float depth)
{
    if(causticsIntensity <= 0.0)
        return 1.0;

    depth = max(depth, 0.0);
    vec2 uv = (P.xy - S.xy/S.z * depth)/CAUSTICS_TILE;

    //Blur because of the size of the pixel or the size of the Sun
    float size = float(textureSize(texCaustics, 0).x);
    vec2 dx = dFdx(uv) * size;
    vec2 dy = dFdy(uv) * size;
    float blur = max(sqrt(max(dot(dx, dx), dot(dy, dy))), depth * SUN_BLUR/CAUSTICS_TILE * size);
    float light = CausticsMap(uv, log2(clamp(blur, 1.0, size))); //Not beyond the last mipmap level

    //The light is not focused yet close to the surface and spreads out again in deep water
    float focus = min(depth/CAUSTICS_DEPTH, sqrt(CAUSTICS_DEPTH/max(depth, CAUSTICS_DEPTH)));
    return max(1.0 + causticsIntensity * focus * (light - 1.0), 0.0);
}
