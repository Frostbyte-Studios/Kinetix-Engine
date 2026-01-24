#version 450

// Common geometry bindings for Kinetix GPU compute shaders.
// All SOPs and VOPs include this file for consistent buffer access.

// --- Buffer Bindings ---
// Set 0: Geometry data (per-point attributes)
layout(set = 0, binding = 0) buffer PointPositions {
    vec4 P[];  // xyz = position, w = unused
};

layout(set = 0, binding = 1) buffer PointNormals {
    vec4 N[];  // xyz = normal, w = unused
};

layout(set = 0, binding = 2) buffer PointVelocity {
    vec4 v[];  // xyz = velocity, w = unused
};

layout(set = 0, binding = 3) buffer PointColors {
    vec4 Cd[]; // rgba = color
};

// Set 1: Primitive/topology data
layout(set = 1, binding = 0) buffer Indices {
    uint indices[];
};

// --- Push Constants (per-dispatch parameters) ---
layout(push_constant) uniform PushConstants {
    uint numPoints;
    float time;
    float deltaTime;
} pc;

// --- Utility Functions ---
uint getPointIndex() {
    return gl_GlobalInvocationID.x;
}

bool isValidPoint() {
    return getPointIndex() < pc.numPoints;
}
