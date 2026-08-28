#include "DedoPID.h"

DedoPID dedo(10, 11, 12, A1, 7, 0, 1000, 50);

// ── Ganhos da cascata (obtidos do MATLAB: main_cascata_observador.m) ─────────
// Anel externo PI (posição → ref. velocidade)
float Kp_ext = 10.6959f;
float Ti_ext = 5.0f;

// Anel interno PI (velocidade → PWM)
float Kp_vel = 10.784976f;
float Ti_vel = 0.066667f;

// Saturação da referência de velocidade (passos/s)
float VelRefMax = 18.5f;

// ── Parâmetros do observador (obtidos do MATLAB: main_cascata_observador.m) ──
// Coeficientes do modelo estruturado
// a1, a2  : coeficientes do denominador do modelo de velocidade
// b1      : ganho do modelo de velocidade
// b2Ts    : b2 * Ts (elemento [0][1] da matriz Aobs)
// Substituir pelos valores calculados em MATLAB após identificação ARX
float obs_a1   = 0.23560567f;  // = A1 + 1
float obs_a2   = 0.21034760f;  // = -A3
float obs_b1   = 0.10035888f;
float obs_b2Ts = 0.71562218f;

// Ganho do observador L (calculado com place() no MATLAB)
// L = place(Aobs', Cobs', polos_obs)'
// NOTA: obs_L2 original (-41.9) amplificava ruído do ADC em ±8.8 steps/s
// por amostra. Reduzido empiricamente; resintonizar com MATLAB se necessário.
float obs_L0 =   0.39559433f;
float obs_L1 =  -2.01747185f;
float obs_L2 =  -5.0f;          // era -41.89746076f

// ── Sequência de referências ──────────────────────────────────────────────────
int referencias[] = {0, 10, 20, 5, 15, 20, 0};
const int numReferencias = sizeof(referencias) / sizeof(referencias[0]);

unsigned long tempoPorReferencia = 5000;
unsigned long tempoInicio        = 0;
int           ultimoIndiceRef    = -1;
bool          terminouTeste      = false;

// Impressão periódica (de 20 em 20 ms — ritmo do controlador a 50 Hz)
const unsigned long PERIODO_PRINT_MS = 20;
unsigned long       ultimoPrint      = 0;

void setup() {
  Serial.begin(115200);

  dedo.begin();
  dedo.setGanhos(Kp_ext, Ti_ext, Kp_vel, Ti_vel);
  dedo.setVelRefMax(VelRefMax);
  dedo.setObserverParams(obs_a1, obs_a2, obs_b1, obs_b2Ts,
                         obs_L0, obs_L1, obs_L2);

  dedo.setGanhoSupervisor(1.0f);
  dedo.setPWMMax(255);
  dedo.ligarMotor();
  dedo.desativarPWMFixo();

  tempoInicio = millis();

  Serial.println("# ===============================================");
  Serial.println("# TESTE CONTROLADOR CASCATA DedoPID");
  Serial.println("# Anel externo: P (posicao -> vel. ref.)");
  Serial.println("# Anel interno: PI (velocidade -> PWM)");
  Serial.println("# Observador de Luenberger");
  Serial.println("# ===============================================");

  Serial.println("tempo_ms,pos_desejada,pos_atual,vel_observador,ref_vel,pwm_atual,direcao,estavel,a_mover,Kp_ext,Ti_ext,Kp_vel,Ti_vel");
}

void loop() {
  if (terminouTeste) {
    return;
  }

  unsigned long tempoAtual    = millis();
  unsigned long tempoDecorrido = tempoAtual - tempoInicio;

  int indiceRef = tempoDecorrido / tempoPorReferencia;

  if (indiceRef < numReferencias) {
    int posDesejada = referencias[indiceRef];

    if (indiceRef != ultimoIndiceRef) {
      Serial.print("# Nova referencia: ");
      Serial.println(posDesejada);
      ultimoIndiceRef = indiceRef;
    }

    dedo.setPosicao(posDesejada);
    dedo.atualizar();

    // Imprime apenas a cada PERIODO_PRINT_MS (20 ms) — sincronizado com o
    // ritmo do controlador, mas independente da velocidade do loop().
    if (tempoAtual - ultimoPrint >= PERIODO_PRINT_MS) {
      ultimoPrint = tempoAtual;

      Serial.print(tempoAtual);
      Serial.print(",");
      Serial.print(posDesejada);
      Serial.print(",");
      Serial.print(dedo.getPosicaoAtual());
      Serial.print(",");
      Serial.print(dedo.getVelocidadeObservador(), 4);
      Serial.print(",");
      Serial.print(dedo.getRefVelocidade(), 4);
      Serial.print(",");
      Serial.print(dedo.getPWMAtual());
      Serial.print(",");
      Serial.print(dedo.getDirecaoAtual());
      Serial.print(",");
      Serial.print(dedo.estaEstavel() ? 1 : 0);
      Serial.print(",");
      Serial.print(dedo.estaAMover() ? 1 : 0);
      Serial.print(",");
      Serial.print(Kp_ext, 4);
      Serial.print(",");
      Serial.print(Ti_ext, 4);
      Serial.print(",");
      Serial.print(Kp_vel, 4);
      Serial.print(",");
      Serial.println(Ti_vel, 6);
    }
  } else {
    dedo.forceStop();
    Serial.println("# Fim do teste");
    terminouTeste = true;
  }
}
