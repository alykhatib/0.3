#version 450
// Minimal debug fragment shader for first visible geometry bring-up.
// No descriptor sets required: output vertex color directly.
layout(location = 3) in vec4 fragColor;
layout(location = 0) out vec4 outColor;

void main() {
    outColor = fragColor;
}
