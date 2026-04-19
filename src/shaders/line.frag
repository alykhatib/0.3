#version 450
// ============================================================
//  line.frag  – Debug renderer line fragment shader
//  Compile: glslc line.frag -o line.frag.spv
// ============================================================

layout(location = 0) in  vec4 fragColor;
layout(location = 0) out vec4 outColor;

void main() {
    outColor = fragColor;
}
