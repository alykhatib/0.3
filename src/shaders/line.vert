#version 450
// ============================================================
//  line.vert  – Debug renderer line vertex shader
//  Compile: glslc line.vert -o line.vert.spv
// ============================================================

layout(location = 0) in vec3 inPosition;
layout(location = 1) in vec4 inColor;

layout(push_constant) uniform PushConstants {
    mat4 projView;  // 64 bytes
} pc;

layout(location = 0) out vec4 fragColor;

void main() {
    gl_Position = pc.projView * vec4(inPosition, 1.0);
    fragColor   = inColor;
}
