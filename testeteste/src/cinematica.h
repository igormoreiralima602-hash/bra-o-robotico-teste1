#pragma once
#include <math.h>
#include <stdint.h>


constexpr float h  = 8.35f;   
constexpr float L1 = 22.0f;   
constexpr float L2 = 14.0f;   
constexpr float L3 = 11.79f;   

constexpr float DEG2RAD = 3.14159265f / 180.0f;
constexpr float RAD2DEG = 180.0f / 3.14159265f;

struct Angulos {
    float th0;
    float th1;
    float th2;
    float th3;
};

struct Pose {
    float x, y, z, phi;
};

enum class IKStatus : uint8_t {
    OK,
    INALCANCAVEL,   
    LIMITE_JUNTA,   
    LIMITE_SERVO    
};

struct LimiteJunta { float min; float max; };

constexpr LimiteJunta LIMITES[4] = {
    { -90.0f,  90.0f},   
    {   0.0f, 180.0f},   
    {-150.0f,   0.0f},   
    { -90.0f,  90.0f},   
};

// servo = zero + dir * junta   (TODO: calibrar com o braço montado)
struct ConfigServo { float zero; float dir; };

constexpr ConfigServo SERVOS[4] = {
    {90.0f, +1.0f},   
    { 0.0f, +1.0f},   
    {90.0f, -1.0f},   
    {90.0f, +1.0f},   
};

inline IKStatus IC(float x, float y, float z, float phi_deg, Angulos &out) {
    constexpr float TOL = 1e-4f;

    float r   = hypotf(x, y);
    float phi = phi_deg * DEG2RAD;

    float th0 = atan2f(y, x);

    float wr = r - L3 * cosf(phi);
    float wz = z - h - L3 * sinf(phi);

    float d = hypotf(wr, wz);

    if (d > L1 + L2 + TOL || d < fabsf(L1 - L2) - TOL) {
        out = {0, 0, 0, 0};
        return IKStatus::INALCANCAVEL;
    }

    float c2 = (d * d - L1 * L1 - L2 * L2) / (2.0f * L1 * L2);
    c2 = fmaxf(-1.0f, fminf(1.0f, c2));
    float th2 = -acosf(c2);

    float th1 = atan2f(wz, wr) - atan2f(L2 * sinf(th2), L1 + L2 * cosf(th2));
    float th3 = phi - th1 - th2;

    out = {th0 * RAD2DEG, th1 * RAD2DEG, th2 * RAD2DEG, th3 * RAD2DEG};
    return IKStatus::OK;
}

inline void FK(const Angulos &a, float &x, float &y, float &z) {
    float t0 = a.th0 * DEG2RAD, t1 = a.th1 * DEG2RAD;
    float t2 = a.th2 * DEG2RAD, t3 = a.th3 * DEG2RAD;
    float r = L1 * cosf(t1) + L2 * cosf(t1 + t2) + L3 * cosf(t1 + t2 + t3);
    z = h + L1 * sinf(t1) + L2 * sinf(t1 + t2) + L3 * sinf(t1 + t2 + t3);
    x = r * cosf(t0);
    y = r * sinf(t0);
}

inline bool dentroDosLimites(const Angulos &a) {
    const float v[4] = {a.th0, a.th1, a.th2, a.th3};
    for (int i = 0; i < 4; i++) {
        if (v[i] < LIMITES[i].min || v[i] > LIMITES[i].max) return false;
    }
    return true;
}

inline float juntaParaServo(int i, float juntaDeg) {
    return SERVOS[i].zero + SERVOS[i].dir * juntaDeg;
}

inline IKStatus ICSegura(float x, float y, float z, float phi_deg,
                         Angulos &juntas, float servo[4]) {
    IKStatus s = IC(x, y, z, phi_deg, juntas);
    if (s != IKStatus::OK) return s;
    if (!dentroDosLimites(juntas)) return IKStatus::LIMITE_JUNTA;

    const float v[4] = {juntas.th0, juntas.th1, juntas.th2, juntas.th3};
    float tmp[4];
    for (int i = 0; i < 4; i++) {
        tmp[i] = juntaParaServo(i, v[i]);
        if (tmp[i] < 0.0f || tmp[i] > 180.0f) return IKStatus::LIMITE_SERVO;
    }
    for (int i = 0; i < 4; i++) servo[i] = tmp[i];
    return IKStatus::OK;
}

inline Pose lerpPose(const Pose &a, const Pose &b, float t) {
    return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t,
            a.z + (b.z - a.z) * t, a.phi + (b.phi - a.phi) * t};
}