#version 450
// ============================================================
//  forward.vert – Forward-pass vertex shader
//  Handles MVP transform + interpolated outputs for the
//  fragment stage.  Compile with glslc to forward.vert.spv
// ============================================================

// ---- Vertex inputs ----
layout(location = 0) in vec3 inPosition;   // object-space position
layout(location = 1) in vec3 inNormal;     // object-space normal
layout(location = 2) in vec2 inTexCoord;   // UV
layout(location = 3) in vec4 inColor;      // per-vertex tint (optional)

// ---- Push constants: model-view-projection packed tight ----
layout(push_constant) uniform PushConstants {
    mat4 model;
    mat4 viewProjection;
} pc;

// ---- Outputs to fragment stage ----
layout(location = 0) out vec3 fragWorldPos;
layout(location = 1) out vec3 fragNormal;
layout(location = 2) out vec2 fragTexCoord;
layout(location = 3) out vec4 fragColor;

void main() {
    vec4 worldPos    = pc.model * vec4(inPosition, 1.0);
    fragWorldPos     = worldPos.xyz;

    // Normal in world space (assumes uniform scale; use inverse-transpose for non-uniform)
    fragNormal       = normalize(mat3(pc.model) * inNormal);

    fragTexCoord     = inTexCoord;
    fragColor        = inColor;

    gl_Position      = pc.viewProjection * worldPos;
}
