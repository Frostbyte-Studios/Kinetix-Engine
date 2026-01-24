#version 450
#include "common_geometry.glsl"

// SOP Transform: Applies a 4x4 transformation matrix to all points.
// This is the GPU equivalent of the Transform SOP in Houdini.

layout(local_size_x = 256) in;

// --- Parameters ---
layout(push_constant) uniform TransformParams {
    uint numPoints;
    float time;
    float deltaTime;
    mat4 transform;
};

void main() {
    if (!isValidPoint()) return;

    uint idx = getPointIndex();
    
    // Transform position
    vec4 pos = vec4(P[idx].xyz, 1.0);
    P[idx].xyz = (transform * pos).xyz;
    
    // Transform normal (using inverse transpose for correct normal transform)
    // Note: For uniform scaling, mat3(transform) is sufficient
    vec3 normal = normalize(mat3(transform) * N[idx].xyz);
    N[idx].xyz = normal;
}
