#version 120

varying vec3 worldPos;

uniform vec3 cameraPos;

void main() {
    float dist = distance(worldPos.xz, cameraPos.xz);
    
    // Grid settings (Houdini-style subtle blue-gray)
    float majorStep = 10.0;
    float minorStep = 1.0;
    
    vec2 coordMinor = worldPos.xz / minorStep;
    vec2 coordMajor = worldPos.xz / majorStep;
    
    // Extremely thin, soft lines
    float lineMinor = min(abs(fract(coordMinor.x - 0.5) - 0.5), abs(fract(coordMinor.y - 0.5) - 0.5));
    float lineMajor = min(abs(fract(coordMajor.x - 0.5) - 0.5), abs(fract(coordMajor.y - 0.5) - 0.5));
    
    // Higher alpha for darker lines to remain visible
    float alphaMinor = smoothstep(0.02, 0.0, lineMinor) * 0.4;
    float alphaMajor = smoothstep(0.01, 0.0, lineMajor) * 0.7;
    
    // Soft distance fade
    float distanceFade = exp(-dist * 0.003);
    float finalAlpha = (alphaMinor + alphaMajor) * distanceFade;
    
    // Deep Slate (Dark but visible) grid color
    vec4 color = vec4(0.05, 0.06, 0.08, finalAlpha);

    // Remove infinite axis lines to clean up the center (Houdini style)
    // We only want the grid itself to show scale.

    if (color.a < 0.001) discard;
    
    gl_FragColor = color;
}
