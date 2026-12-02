#pragma once
#include <math.h>
#include <stdint.h>


constexpr float H_BASE = 8.35f;   
constexpr float L1     = 22.0f;
constexpr float L2     = 14.0f;
constexpr float L3     = 11.79f;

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

constexpr int NS = 7;   
constexpr int NJ = 4;  


struct ConfigServo { int8_t junta; float zero; float dir; };

constexpr ConfigServo SERVOS[NS] = {
    { 0,  90.0f, +1.0f},   
    { 1,   0.0f, +1.0f},  
    { 1, 180.0f, -1.0f},   
    { 2,  90.0f, -1.0f},  
    { 3,  90.0f, +1.0f},   
    {-1,   0.0f,  0.0f},   
    {-1,   0.0f,  0.0f},   
};

inline float juntaParaServo(int s, float juntaDeg) { return SERVOS[s].zero + SERVOS[s].dir * juntaDeg; }
inline float servoParaJunta(int s, float angServo) { return (angServo - SERVOS[s].zero) / SERVOS[s].dir; }

// Primeiro servo de uma junta (usado para ler o angulo da junta)
inline int servoPrincipal(int junta) {
    for (int s = 0; s < NS; s++) if (SERVOS[s].junta == junta) return s;
    return -1;
}


inline void servosParaJuntas(const float ang[NS], float j[NJ]) {
    for (int k = 0; k < NJ; k++) {
        int s = servoPrincipal(k);
        j[k] = (s >= 0) ? servoParaJunta(s, ang[s]) : 0.0f;
    }
}

// Leva um angulo para o intervalo (-180, 180]
inline float normaliza180(float a) {
    while (a >   180.0f) a -= 360.0f;
    while (a <= -180.0f) a += 360.0f;
    return a;
}

inline IKStatus IC(float x, float y, float z, float phi_deg, Angulos &out) {
    constexpr float TOL = 1e-4f;

    float r   = hypotf(x, y);
    float phi = phi_deg * DEG2RAD;

    float th0 = atan2f(y, x);


    float wr = r - L3 * cosf(phi);
    float wz = z - H_BASE - L3 * sinf(phi);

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

    out = {th0 * RAD2DEG,
           th1 * RAD2DEG,
           th2 * RAD2DEG,
           normaliza180(th3 * RAD2DEG)};  
    return IKStatus::OK;
}

inline void FK(const Angulos &a, float &x, float &y, float &z) {
    float t0 = a.th0 * DEG2RAD, t1 = a.th1 * DEG2RAD;
    float t2 = a.th2 * DEG2RAD, t3 = a.th3 * DEG2RAD;
    float r = L1 * cosf(t1) + L2 * cosf(t1 + t2) + L3 * cosf(t1 + t2 + t3);
    z = H_BASE + L1 * sinf(t1) + L2 * sinf(t1 + t2) + L3 * sinf(t1 + t2 + t3);
    x = r * cosf(t0);
    y = r * sinf(t0);
}

inline bool dentroDosLimites(const Angulos &a) {
    constexpr float EPS = 1e-3f;
    const float v[4] = {a.th0, a.th1, a.th2, a.th3};
    for (int i = 0; i < 4; i++) {
        if (v[i] < LIMITES[i].min - EPS || v[i] > LIMITES[i].max + EPS) return false;
    }
    return true;
}


inline IKStatus ICSegura(float x, float y, float z, float phi_deg,
                         Angulos &juntas, float servo[NS]) {
    constexpr float EPS = 1e-3f;   
    IKStatus st = IC(x, y, z, phi_deg, juntas);
    if (st != IKStatus::OK) return st;
    if (!dentroDosLimites(juntas)) return IKStatus::LIMITE_JUNTA;

    const float v[NJ] = {juntas.th0, juntas.th1, juntas.th2, juntas.th3};
    float tmp[NS];
    for (int s = 0; s < NS; s++) {
        int k = SERVOS[s].junta;
        if (k < 0) continue;
        tmp[s] = juntaParaServo(s, v[k]);
        if (tmp[s] < -EPS || tmp[s] > 180.0f + EPS) return IKStatus::LIMITE_SERVO;
        tmp[s] = fmaxf(0.0f, fminf(180.0f, tmp[s]));
    }
    for (int s = 0; s < NS; s++) if (SERVOS[s].junta >= 0) servo[s] = tmp[s];
    return IKStatus::OK;
}

inline Pose lerpPose(const Pose &a, const Pose &b, float t) {
    return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t,
            a.z + (b.z - a.z) * t, a.phi + (b.phi - a.phi) * t};
}
