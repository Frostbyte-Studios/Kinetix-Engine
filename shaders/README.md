# Kinetix GPU Compute Shaders
# This directory contains GLSL compute shaders for GPU-side geometry processing.

## Shader Naming Convention
- `sop_*.glsl` - Surface Operators (geometry modifications)
- `vop_*.glsl` - VEX-like point/prim attribute operators
- `common_*.glsl` - Shared utility functions

## Available Shaders

### sop_transform.glsl
Transforms point positions by a 4x4 matrix.

### sop_noise.glsl
Applies noise displacement to points.

### common_geometry.glsl
Shared geometry buffer bindings and utility functions.
