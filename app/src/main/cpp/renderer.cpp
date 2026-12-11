#include <jni.h>
#include <GLES3/gl3.h>
#include <cmath>
#include <memory>
#include "chunk_manager.h"

namespace {

// Single-color + directional/hemisphere shading + baked vertex ambient occlusion (no realtime raycasting)
constexpr const char* kVertSrc = R"(#version 300 es
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in float aAo;
uniform mat4 uViewProj;
uniform vec3 uCamPos;
out vec3 vNormal;
out float vAo;
out float vDist;
void main() {
    gl_Position = uViewProj * vec4(aPos, 1.0);
    vNormal = aNormal;
    vAo = aAo;
    vDist = length(aPos - uCamPos);
})";

constexpr const char* kFragSrc = R"(#version 300 es
precision mediump float;
in vec3 vNormal;
in float vAo;
in float vDist;
uniform vec3 uSoilColor;
uniform vec3 uSkyColor;
out vec4 fragColor;
void main() {
    vec3 n = normalize(vNormal);
    vec3 sunDir = normalize(vec3(0.48, 0.76, 0.44));
    float sunDiff = max(dot(n, sunDir), 0.0);
    float hemi = 0.5 + 0.5 * n.y;
    float ao = mix(0.28, 1.0, clamp(vAo, 0.0, 1.0));
    float shade = (0.34 * hemi + 0.66 * sunDiff) * ao;
    vec3 col = uSoilColor * shade;
    float fog = clamp((vDist - 1600.0) / 5200.0, 0.0, 0.85);
    fragColor = vec4(mix(col, uSkyColor, fog), 1.0);
})";

struct EngineState {
    GLuint program = 0;
    GLint locViewProj = -1, locCamPos = -1, locSoilColor = -1, locSkyColor = -1;
    int width = 1280, height = 720;
    terrain::Vec3 camPos{0.0f, 520.0f, 0.0f};
    float yaw = 0.6f, pitch = -0.18f;
    float moveForward = 0.0f, moveRight = 0.0f, moveUp = 0.0f;
    std::unique_ptr<terrain::ChunkManager> chunks;
};

EngineState* gEngine = nullptr;

GLuint compileShader(GLenum type, const char* src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    return s;
}

void makePerspective(float fovyRad, float aspect, float zn, float zf, float out[16]) {
    float f = 1.0f / std::tan(fovyRad * 0.5f);
    for (int i = 0; i < 16; ++i) out[i] = 0.0f;
    out[0] = f / aspect;
    out[5] = f;
    out[10] = (zf + zn) / (zn - zf);
    out[11] = -1.0f;
    out[14] = (2.0f * zf * zn) / (zn - zf);
}

void makeLookAt(const terrain::Vec3& eye, const terrain::Vec3& center, float out[16]) {
    using namespace terrain;
    Vec3 f = normalize(center - eye);
    Vec3 s = normalize(cross(f, {0.0f, 1.0f, 0.0f}));
    Vec3 u = cross(s, f);
    out[0]=s.x;  out[4]=s.y;  out[8]=s.z;   out[12]=-dot(s, eye);
    out[1]=u.x;  out[5]=u.y;  out[9]=u.z;   out[13]=-dot(u, eye);
    out[2]=-f.x; out[6]=-f.y; out[10]=-f.z; out[14]= dot(f, eye);
    out[3]=0;    out[7]=0;    out[11]=0;    out[15]= 1.0f;
}

void mulMat4(const float a[16], const float b[16], float out[16]) {
    for (int c = 0; c < 4; ++c) {
        for (int r = 0; r < 4; ++r) {
            out[c * 4 + r] =
                a[0 * 4 + r] * b[c * 4 + 0] +
                a[1 * 4 + r] * b[c * 4 + 1] +
                a[2 * 4 + r] * b[c * 4 + 2] +
                a[3 * 4 + r] * b[c * 4 + 3];
        }
    }
}

} // namespace

extern "C" {

JNIEXPORT void JNICALL Java_com_terrain_realscale_MainActivity_nativeInit(JNIEnv*, jobject) {
    delete gEngine;
    gEngine = new EngineState();

    GLuint vs = compileShader(GL_VERTEX_SHADER, kVertSrc);
    GLuint fs = compileShader(GL_FRAGMENT_SHADER, kFragSrc);
    gEngine->program = glCreateProgram();
    glAttachShader(gEngine->program, vs);
    glAttachShader(gEngine->program, fs);
    glLinkProgram(gEngine->program);
    glDeleteShader(vs);
    glDeleteShader(fs);

    gEngine->locViewProj  = glGetUniformLocation(gEngine->program, "uViewProj");
    gEngine->locCamPos    = glGetUniformLocation(gEngine->program, "uCamPos");
    gEngine->locSoilColor = glGetUniformLocation(gEngine->program, "uSoilColor");
    gEngine->locSkyColor  = glGetUniformLocation(gEngine->program, "uSkyColor");

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);

    gEngine->chunks = std::make_unique<terrain::ChunkManager>(202604);
    float startGround = gEngine->chunks->generator().sampleMacro(0.0f, 0.0f).surfaceHeight;
    gEngine->camPos = {0.0f, startGround + 180.0f, 0.0f};
}

JNIEXPORT void JNICALL Java_com_terrain_realscale_MainActivity_nativeResize(JNIEnv*, jobject, jint w, jint h) {
    if (!gEngine) return;
    gEngine->width = w;
    gEngine->height = h > 0 ? h : 1;
    glViewport(0, 0, gEngine->width, gEngine->height);
}

JNIEXPORT void JNICALL Java_com_terrain_realscale_MainActivity_nativeLook(JNIEnv*, jobject, jfloat dx, jfloat dy) {
    if (!gEngine) return;
    gEngine->yaw += dx * 0.004f;
    gEngine->pitch = terrain::clampf(gEngine->pitch - dy * 0.004f, -1.48f, 1.48f);
}

JNIEXPORT void JNICALL Java_com_terrain_realscale_MainActivity_nativeMove(JNIEnv*, jobject, jfloat fwd, jfloat right, jfloat up) {
    if (!gEngine) return;
    gEngine->moveForward = fwd;
    gEngine->moveRight = right;
    gEngine->moveUp = up;
}

JNIEXPORT void JNICALL Java_com_terrain_realscale_MainActivity_nativeRender(JNIEnv*, jobject) {
    if (!gEngine) return;

    float cp = std::cos(gEngine->pitch);
    terrain::Vec3 forward{std::sin(gEngine->yaw) * cp, std::sin(gEngine->pitch), std::cos(gEngine->yaw) * cp};
    terrain::Vec3 right = terrain::normalize(terrain::cross(forward, {0, 1, 0}));

    float speed = (gEngine->camPos.y < 200.0f) ? 2.5f : 7.5f;
    gEngine->camPos = gEngine->camPos + forward * (gEngine->moveForward * speed);
    gEngine->camPos = gEngine->camPos + right   * (gEngine->moveRight   * speed);
    gEngine->camPos.y = terrain::clampf(gEngine->camPos.y + gEngine->moveUp * speed, 2.0f, 1300.0f);

    gEngine->chunks->update(gEngine->camPos, 8);

    const float skyR = 0.74f, skyG = 0.79f, skyB = 0.83f;
    glClearColor(skyR, skyG, skyB, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    float proj[16], view[16], vp[16];
    float aspect = static_cast<float>(gEngine->width) / static_cast<float>(gEngine->height);
    makePerspective(1.047f, aspect, 1.0f, 9000.0f, proj);
    makeLookAt(gEngine->camPos, gEngine->camPos + forward, view);
    mulMat4(proj, view, vp);

    glUseProgram(gEngine->program);
    glUniformMatrix4fv(gEngine->locViewProj, 1, GL_FALSE, vp);
    glUniform3f(gEngine->locCamPos, gEngine->camPos.x, gEngine->camPos.y, gEngine->camPos.z);

    glUniform3f(gEngine->locSoilColor, 0.54f, 0.50f, 0.45f);
    glUniform3f(gEngine->locSkyColor, skyR, skyG, skyB);

    gEngine->chunks->render(gEngine->camPos, vp);
}

} // extern "C"
