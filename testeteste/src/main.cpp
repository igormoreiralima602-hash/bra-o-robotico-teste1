#include <Arduino.h>
#include <ESP32Servo.h>
#include "cinematica.h"

// ======== AJUSTE AQUI ========
constexpr int NS = 7;     // total de servos
constexpr int NJ = 4;     // juntas controladas pela cinematica (0-3)

// 0 base, 1 ombro, 2 cotovelo, 3 punho, 4-6 extras (garra, rotacao, etc.)
const int PINOS[NS]  = {13, 14, 27, 26, 25, 33, 32};   // confira os seus
const int US_MIN[NS] = {500, 500, 500, 500, 500, 500, 500};
const int US_MAX[NS] = {2400, 2400, 2400, 2400, 2400, 2400, 2400};
// =============================

Servo servos[NS];
float atual[NS];
bool armado = false;

const char* nomeStatus(IKStatus s) {
    switch (s) {
        case IKStatus::OK:           return "OK";
        case IKStatus::INALCANCAVEL: return "INALCANCAVEL";
        case IKStatus::LIMITE_JUNTA: return "LIMITE_JUNTA";
        case IKStatus::LIMITE_SERVO: return "LIMITE_SERVO";
    }
    return "?";
}

void escreve(int i, float ang) {
    ang = constrain(ang, 0.0f, 180.0f);
    atual[i] = ang;
    int us = US_MIN[i] + (int)((US_MAX[i] - US_MIN[i]) * ang / 180.0f);
    servos[i].writeMicroseconds(us);
}

void moverTodos(const float alvo[NS], float vel = 1.0f, int passoMs = 15) {
    bool chegou = false;
    while (!chegou) {
        chegou = true;
        for (int i = 0; i < NS; i++) {
            float d = alvo[i] - atual[i];
            if (fabsf(d) > vel) { escreve(i, atual[i] + (d > 0 ? vel : -vel)); chegou = false; }
            else if (d != 0)    { escreve(i, alvo[i]); }
        }
        delay(passoMs);
    }
}

void copiaAtual(float alvo[NS]) {
    for (int i = 0; i < NS; i++) alvo[i] = atual[i];
}

void ajuda() {
    Serial.println("\n--- COMANDOS ---");
    Serial.println("a                    armar (liga os servos um a um em 90; SEGURE o braco!)");
    Serial.println("m <s> <ang>          servo s (0-6) para ang de servo (0-180)");
    Serial.println("u <s> <us>           servo s em microssegundos");
    Serial.println("j <s> <ang>          junta s (0-3) para ang de JUNTA (usa zero/dir/limites)");
    Serial.println("h                    pose de referencia (juntas 0-3 no zero)");
    Serial.println("c                    todos os 7 servos a 90");
    Serial.println("p <x> <y> <z> <phi>  pose pela cinematica inversa (so servos 0-3)");
    Serial.println("f                    posicao estimada da ponta (FK)");
    Serial.println("i                    autoteste matematico IC->FK");
    Serial.println("t                    trajetoria de teste em linha reta");
    Serial.println("s                    mostra o angulo atual dos 7 servos");
}

void imprimeFK() {
    float v[NJ];
    for (int i = 0; i < NJ; i++) v[i] = (atual[i] - SERVOS[i].zero) / SERVOS[i].dir;
    Angulos a = {v[0], v[1], v[2], v[3]};
    float x, y, z;
    FK(a, x, y, z);
    Serial.printf("juntas: %.1f %.1f %.1f %.1f\n", v[0], v[1], v[2], v[3]);
    Serial.printf("ponta estimada: x=%.2f y=%.2f z=%.2f  (confira com a regua)\n", x, y, z);
}

void mostraServos() {
    for (int i = 0; i < NS; i++) Serial.printf("servo %d: %.1f\n", i, atual[i]);
}

void autoteste() {
    int ok = 0, falhas = 0, inalc = 0;
    float erroMax = 0;
    for (float x = -10; x <= 10; x += 1)
    for (float y = -10; y <= 10; y += 1)
    for (float z = 0;   z <= 15; z += 1)
    for (float phi = -90; phi <= 90; phi += 30) {
        Angulos a;
        if (IC(x, y, z, phi, a) != IKStatus::OK) { inalc++; continue; }
        float xf, yf, zf;
        FK(a, xf, yf, zf);
        float e = sqrtf((x-xf)*(x-xf) + (y-yf)*(y-yf) + (z-zf)*(z-zf));
        if (e > erroMax) erroMax = e;
        (e > 0.01f) ? falhas++ : ok++;
    }
    Serial.printf("IC->FK: ok=%d falhas=%d inalcancaveis=%d erroMax=%.5f\n",
                  ok, falhas, inalc, erroMax);
}

bool irParaPose(float x, float y, float z, float phi, float vel = 1.0f) {
    Angulos j; float servo[NJ];
    IKStatus st = ICSegura(x, y, z, phi, j, servo);
    if (st != IKStatus::OK) {
        Serial.printf("Pose (%.1f,%.1f,%.1f,%.0f): %s\n", x, y, z, phi, nomeStatus(st));
        return false;
    }
    Serial.printf("juntas: %.1f %.1f %.1f %.1f | servos: %.1f %.1f %.1f %.1f\n",
                  j.th0, j.th1, j.th2, j.th3, servo[0], servo[1], servo[2], servo[3]);
    float alvo[NS];
    copiaAtual(alvo);                       // extras ficam parados
    for (int i = 0; i < NJ; i++) alvo[i] = servo[i];
    moverTodos(alvo, vel);
    return true;
}

void trajetoria() {
    // EDITE: pontos dentro do alcance do SEU braco
    Pose A = {8, -4, 8, 0};
    Pose B = {8,  4, 8, 0};
    const int N = 30;
    for (int i = 0; i <= N; i++) {
        Pose p = lerpPose(A, B, (float)i / N);
        if (!irParaPose(p.x, p.y, p.z, p.phi, 2.0f)) { Serial.println("Trajetoria interrompida."); return; }
    }
    Serial.println("Trajetoria concluida.");
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    for (int i = 0; i < NS; i++) {
        servos[i].setPeriodHertz(50);
        servos[i].attach(PINOS[i], US_MIN[i], US_MAX[i]);
        atual[i] = 90;
    }
    Serial.println("Servos configurados, mas SEM sinal. Digite 'a' para armar.");
    ajuda();
}

void loop() {
    if (!Serial.available()) return;
    String linha = Serial.readStringUntil('\n');
    linha.trim();
    if (linha.length() == 0) return;

    char cmd = linha[0];
    int s; float v, x, y, z, phi;

    if (cmd == 'a') {
        // liga um por vez para nao puxar toda a corrente de uma vez
        for (int i = 0; i < NS; i++) { escreve(i, 90); delay(300); }
        armado = true;
        Serial.println("Armado.");
        return;
    }
    if (cmd == 'i') { autoteste(); return; }
    if (!armado)    { Serial.println("Digite 'a' primeiro."); return; }

    if (cmd == 'm' && sscanf(linha.c_str(), "m %d %f", &s, &v) == 2 && s >= 0 && s < NS) {
        float alvo[NS]; copiaAtual(alvo);
        alvo[s] = constrain(v, 0.0f, 180.0f);
        moverTodos(alvo);
        Serial.printf("servo %d -> %.1f\n", s, atual[s]);
    } else if (cmd == 'u' && sscanf(linha.c_str(), "u %d %f", &s, &v) == 2 && s >= 0 && s < NS) {
        int us = constrain((int)v, 400, 2600);
        servos[s].writeMicroseconds(us);
        atual[s] = 180.0f * (us - US_MIN[s]) / (float)(US_MAX[s] - US_MIN[s]);
        Serial.printf("servo %d -> %d us (~%.1f graus)\n", s, us, atual[s]);
    } else if (cmd == 'j' && sscanf(linha.c_str(), "j %d %f", &s, &v) == 2 && s >= 0 && s < NJ) {
        if (v < LIMITES[s].min || v > LIMITES[s].max) {
            Serial.printf("Junta %d fora do limite (%.0f a %.0f)\n", s, LIMITES[s].min, LIMITES[s].max);
        } else {
            float sv = juntaParaServo(s, v);
            if (sv < 0 || sv > 180) { Serial.printf("Servo sairia do curso (%.1f)\n", sv); }
            else {
                float alvo[NS]; copiaAtual(alvo);
                alvo[s] = sv;
                moverTodos(alvo);
                Serial.printf("junta %d = %.1f -> servo %.1f\n", s, v, sv);
            }
        }
    } else if (cmd == 'h') {
        float alvo[NS]; copiaAtual(alvo);
        for (int i = 0; i < NJ; i++) alvo[i] = constrain(SERVOS[i].zero, 0.0f, 180.0f);
        moverTodos(alvo);
        Serial.println("Pose de referencia.");
    } else if (cmd == 'c') {
        float alvo[NS];
        for (int i = 0; i < NS; i++) alvo[i] = 90;
        moverTodos(alvo);
    } else if (cmd == 'p' && sscanf(linha.c_str(), "p %f %f %f %f", &x, &y, &z, &phi) == 4) {
        irParaPose(x, y, z, phi);
    } else if (cmd == 'f') {
        imprimeFK();
    } else if (cmd == 's') {
        mostraServos();
    } else if (cmd == 't') {
        trajetoria();
    } else {
        ajuda();
    }
}