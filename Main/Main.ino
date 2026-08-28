#include "DedoPID.h"
#include "EmgSensor.h"

// =====================================================
// IDENTIFICACAO DOS DEDOS
// O resto do supervisor é orientado a tabelas indexadas
// por este enum, para evitar lógica duplicada por dedo.
// =====================================================
enum DedoId : uint8_t {
  DEDO_INDICADOR = 0,
  DEDO_POLEGAR,
  DEDO_RESTANTES,
  NUM_DEDOS
};

// =====================================================
// DEDOS (controladores em cascata)
// IMPORTANTE: os três dedos partilham o mesmo pino STBY (7).
// forceStop()/resume() actuam nessa linha partilhada e
// afetariam TODOS os motores -> o supervisor usa apenas
// desligarMotor()/ligarMotor() (por dedo). Não usar
// forceStop() aqui sem rever o hardware.
// =====================================================
DedoPID dedosPID[NUM_DEDOS] = {
  DedoPID(10, 11, 12, A1, 7, 0, 1000, 50),  // DEDO_INDICADOR
  DedoPID( 6,  9,  8, A2, 7, 0, 1000, 50),  // DEDO_POLEGAR
  DedoPID( 5,  3,  4, A0, 7, 0, 1000, 50)   // DEDO_RESTANTES
};

// =====================================================
// AFINACAO DO CONTROLO
// Valores obtidos do MATLAB (main_cascata_observador.m).
//
// O DedoPID é uma cascata:
//   anel externo (posição)   -> setGanhos arg 1,2: kp_ext, ti_ext
//   anel interno (velocidade)-> setGanhos arg 3,4: kp_vel, ti_vel
// Observador de Luenberger (place() no MATLAB):
//   b1 == 0  -> usa o fallback de derivada discreta.
//
// NOTA: os três dedos partilham a mesma identificação/afinação.
// Se uma identificação ARX por dedo estiver disponível, basta
// diferenciar as linhas da tabela CFG abaixo.
// =====================================================
struct GanhosCascata   { float kpExt, tiExt, kpVel, tiVel; };
struct ParamsObservador { float a1, a2, b1, b2Ts, L0, L1, L2; };  // b1==0 => desativado

struct DedoConfig {
  const char* nome;
  const char* abrev;        // etiqueta curta para o debug
  int   refMin, refMax;     // limites mecânicos da referência
  GanhosCascata   ganhos;
  float velRefMax;          // saturação da referência de velocidade
  int   pwmMin;             // compensação de zona morta
  ParamsObservador obs;
};

// Afinação partilhada (MATLAB: main_cascata_observador.m).
const GanhosCascata    GANHOS_PADRAO   = { 10.6959f, 5.0f, 10.784976f, 0.066667f };
const float            VEL_REF_PADRAO  = 18.5f;
const int              PWM_MIN_PADRAO  = 150;
// a1 = A1+1, a2 = -A3, b2Ts = b2*Ts; L de place(). L2 reduzido (-5.0) para
// atenuar a amplificação de ruído do ADC observada com o valor original.
const ParamsObservador OBS_PADRAO      = { 0.23560567f, 0.21034760f, 0.10035888f,
                                           0.71562218f, 0.39559433f, -2.01747185f, -5.0f };

const DedoConfig CFG[NUM_DEDOS] = {
  // nome          abrev  refMin refMax   ganhos          velRefMax       pwmMin          observador
  { "Indicador",   "I",     0,    25,     GANHOS_PADRAO,  VEL_REF_PADRAO, PWM_MIN_PADRAO, OBS_PADRAO },
  { "Polegar",     "P",     0,    40,     GANHOS_PADRAO,  VEL_REF_PADRAO, PWM_MIN_PADRAO, OBS_PADRAO },
  { "Restantes",   "R",     0,    25,     GANHOS_PADRAO,  VEL_REF_PADRAO, PWM_MIN_PADRAO, OBS_PADRAO }
};

// =====================================================
// EMG
// Ajustar estes parâmetros à calibração real
// =====================================================
const int EMG_PIN = A4;
const unsigned long WINDOW_MS = 300;
const uint8_t NUM_WINDOWS = 4;
const unsigned long START_HOLD_MS = 40;
const unsigned long COOLDOWN_MS = 1200;

const float LOW_THRESHOLD = 243.0f;
const float HIGH_THRESHOLD = 515.0f;
const float START_THRESHOLD = 243.0f;

// Deteção de falha do sensor EMG (delegada ao EmgSensor).
// Faixa plausível do ADC; fora dela a amostra é inválida.
const float         EMG_RAIL_LOW           = 5.0f;
const float         EMG_RAIL_HIGH          = 1018.0f;
const unsigned long EMG_FALHA_MS           = 500;   // inválidas contínuas até falha
const unsigned long EMG_TIMEOUT_AQUISICAO_MS = 3000;  // recolha máxima (4x300ms + margem)

EmgSensor emg(EMG_PIN, WINDOW_MS, NUM_WINDOWS);

// =====================================================
// BOTOES
// INPUT_PULLUP -> LOW = premido
// =====================================================
const int PIN_BOTAO_CIMA  = A3;
const int PIN_BOTAO_BAIXO = 2;

// =====================================================
// MODOS / POSES / EMG
// =====================================================
enum ModoMao {
  MODO_AUTOMATICO = 0,
  MODO_MANUAL
};

enum IntensidadePega {
  PEGA_FORTE = 0,
  PEGA_FRACA
};

enum PoseMao {
  POSE_ABERTA = 0,
  POSE_FECHADA,
  POSE_PINCA,
  NUM_POSES
};

enum OperacaoBotoes {
  OP_NENHUMA = 0,
  OP_TROCAR_MODO,
  OP_TOGGLE_LOCK_AUTOMATICO,
  OP_TOGGLE_FORCA_AUTOMATICO,
  OP_MANUAL_ABERTA_OU_PINCA,
  OP_MANUAL_FECHADA_OU_PINCA
};

enum ActivationLevel : uint8_t {
  ACT_NONE = 0,
  ACT_LOW,
  ACT_MEDIUM,
  ACT_HIGH,
  ACT_NOISY
};

// =====================================================
// ESTADO GLOBAL
// =====================================================
ModoMao modoAtual = MODO_MANUAL;
IntensidadePega intensidadeAtual = PEGA_FORTE;
PoseMao poseAtual = POSE_ABERTA;
PoseMao poseDesejadaGlobal = POSE_ABERTA;

bool lockAutomatico = false;

// =====================================================
// POSES
// Referências [pose][dedo]. Ajustar à mecânica real.
// A ordem das colunas segue o enum DedoId.
// =====================================================
const int POSE_REFS[NUM_POSES][NUM_DEDOS] = {
  /* POSE_ABERTA  */ { 23, 40, 23 },
  /* POSE_FECHADA */ {  0,  0,  0 },
  /* POSE_PINCA   */ {  1, 10, 23 }
};

// =====================================================
// SUPERVISAO DE MOVIMENTO (sem sensor de corrente)
// Resposta graduada: NORMAL -> reduz esforço -> desliga.
// =====================================================
const unsigned long TEMPO_MIN_AVALIAR_BLOQUEIO_MS = 300;
const unsigned long JANELA_PROGRESSO_MS           = 250;
const int           DELTA_POS_MINIMO              = 1;
const int           PWM_BLOQUEIO_MIN              = 150;
const float         VEL_STALL_PASSOS_S            = 2.0f;   // velocidade ~nula sob carga
const unsigned long TEMPO_REDUCAO_GANHO_MS        = 400;
const unsigned long TEMPO_DESLIGAR_MS             = 900;
const unsigned long TEMPO_TIMEOUT_GLOBAL_MS       = 5000;

const int   PWM_MAX_NORMAL = 255;
const float GANHO_FORTE     = 1.0f;   // intensidade PEGA_FORTE
const float GANHO_FRACA     = 0.65f;  // intensidade PEGA_FRACA
const float GANHO_SUSPEITA  = 0.5f;   // multiplicador durante suspeita de bloqueio

struct EstadoSupervisorDedo {
  int ultimaPosJanela = 0;
  unsigned long ultimoCheckJanelaMs = 0;

  bool suspeitaBloqueio = false;
  bool bloqueado = false;
  unsigned long inicioSuspeitaMs = 0;
};

EstadoSupervisorDedo supDedos[NUM_DEDOS];

// =====================================================
// ESTADO DO SENSOR EMG
// A deteção de falha vive no EmgSensor; aqui só guardamos a
// borda para registar a transição no Serial uma única vez.
// =====================================================
bool emgFalhaReportada = false;
int ultimaLeituraEMG = 0;

// =====================================================
// ESTADO DOS BOTOES
// =====================================================
struct EstadoBotao {
  bool premido = false;
  bool longPress2sDisparado = false;
};

EstadoBotao botaoCima;
EstadoBotao botaoBaixo;

unsigned long inicioPremirCimaMs = 0;
unsigned long inicioPremirBaixoMs = 0;

bool comboAtivo = false;
bool comboJaDisparou = false;
unsigned long inicioComboMs = 0;

// =====================================================
// DEBUG
// =====================================================
unsigned long ultimoPrintMs = 0;
const unsigned long intervaloPrintMs = 200;

// =====================================================
// AUXILIARES DE APRESENTACAO
// =====================================================
const char* activationToString(ActivationLevel level) {
  switch (level) {
    case ACT_LOW: return "BAIXA";
    case ACT_MEDIUM: return "MEDIA";
    case ACT_HIGH: return "ALTA";
    case ACT_NOISY: return "RUIDOSA";
    default: return "SEM_CLASSIFICACAO";
  }
}

const char* poseToString(PoseMao pose) {
  switch (pose) {
    case POSE_ABERTA: return "ABERTA";
    case POSE_FECHADA: return "FECHADA";
    case POSE_PINCA: return "PINCA";
    default: return "?";
  }
}

const char* estadoDedoToString(uint8_t i) {
  if (supDedos[i].bloqueado) return "BLOQ";
  if (supDedos[i].suspeitaBloqueio) return "SUSP";
  return "OK";
}

void sequenceToString(const uint8_t* sequence, uint8_t length, char* out, size_t outSize) {
  if (out == nullptr || outSize == 0) return;
  out[0] = '\0';
  if (sequence == nullptr || length == 0) return;

  size_t used = 0;
  for (uint8_t i = 0; i < length; ++i) {
    int written = 0;
    if (i == 0) {
      written = snprintf(out + used, outSize - used, "%u", sequence[i]);
    } else {
      written = snprintf(out + used, outSize - used, "-%u", sequence[i]);
    }

    if (written <= 0) break;
    if ((size_t)written >= (outSize - used)) break;
    used += (size_t)written;
  }
}

// =====================================================
// VALIDACAO DE SEQUENCIAS EMG
// =====================================================
bool isAlternatingExtremeNoise(const uint8_t* sequence, uint8_t length) {
  if (sequence == nullptr || length < 4) return false;

  bool padrao1313 = true;
  bool padrao3131 = true;

  for (uint8_t i = 0; i < length; ++i) {
    uint8_t esperado1313 = (i % 2 == 0) ? 1 : 3;
    uint8_t esperado3131 = (i % 2 == 0) ? 3 : 1;

    if (sequence[i] != esperado1313) padrao1313 = false;
    if (sequence[i] != esperado3131) padrao3131 = false;
  }

  return padrao1313 || padrao3131;
}

bool hasTooManyAbruptJumps(const uint8_t* sequence, uint8_t length) {
  if (sequence == nullptr || length < 2) return false;

  uint8_t jumps13 = 0;
  for (uint8_t i = 1; i < length; ++i) {
    uint8_t a = sequence[i - 1];
    uint8_t b = sequence[i];
    if ((a == 1 && b == 3) || (a == 3 && b == 1)) {
      jumps13++;
    }
  }

  return jumps13 >= 2;
}

bool isSequencePossiblyNoisy(const uint8_t* sequence, uint8_t length) {
  if (sequence == nullptr || length == 0) return true;
  if (isAlternatingExtremeNoise(sequence, length)) return true;
  if (hasTooManyAbruptJumps(sequence, length)) return true;
  return false;
}

ActivationLevel classifySequence(const uint8_t* sequence, uint8_t length) {
  if (sequence == nullptr || length == 0) return ACT_NONE;
  if (isSequencePossiblyNoisy(sequence, length)) return ACT_NOISY;

  float mediaClasse = (float)EmgSensor::sumSequence(sequence, length) / (float)length;

  if (mediaClasse <= 1.66f) return ACT_LOW;
  if (mediaClasse <= 2.33f) return ACT_MEDIUM;
  return ACT_HIGH;
}

// =====================================================
// SETUP
// =====================================================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_BOTAO_CIMA, INPUT_PULLUP);
  pinMode(PIN_BOTAO_BAIXO, INPUT_PULLUP);

  for (uint8_t i = 0; i < NUM_DEDOS; i++) {
    const DedoConfig& c = CFG[i];
    dedosPID[i].begin();
    dedosPID[i].setGanhos(c.ganhos.kpExt, c.ganhos.tiExt, c.ganhos.kpVel, c.ganhos.tiVel);
    dedosPID[i].setVelRefMax(c.velRefMax);
    dedosPID[i].setPWMMin(c.pwmMin);
    dedosPID[i].setPWMMax(PWM_MAX_NORMAL);
    if (c.obs.b1 != 0.0f) {
      dedosPID[i].setObserverParams(c.obs.a1, c.obs.a2, c.obs.b1, c.obs.b2Ts,
                                    c.obs.L0, c.obs.L1, c.obs.L2);
    }
    reporDedoNormal(i);
  }

  emg.begin();
  emg.setThresholds(LOW_THRESHOLD, HIGH_THRESHOLD);
  emg.setStartThreshold(START_THRESHOLD);
  emg.setContractionStartHoldMs(START_HOLD_MS);
  emg.setCooldownMs(COOLDOWN_MS);
  emg.setPlausibleRange(EMG_RAIL_LOW, EMG_RAIL_HIGH);
  emg.setSensorFaultMs(EMG_FALHA_MS);
  emg.setAcquisitionTimeoutMs(EMG_TIMEOUT_AQUISICAO_MS);

  aplicarPose(POSE_ABERTA);

  Serial.println(F("# Supervisor v3 (cascata) iniciado"));
  Serial.println(F("# Modo inicial: AUTOMATICO"));
}

// =====================================================
// LOOP
// =====================================================
void loop() {
  OperacaoBotoes op = tratarBotoes();
  executarOperacaoBotoes(op);

  atualizarSupervisorEMG();

  // Supervisão (decide e aplica influência) seguida do passo de controlo.
  for (uint8_t i = 0; i < NUM_DEDOS; i++) {
    supervisionarDedo(i);
    dedosPID[i].atualizar();
  }

  imprimirEstadoDebug();
}

// =====================================================
// EMG -> SUPERVISOR
// BAIXA  -> sem ação
// MEDIA  -> pinça
// ALTA   -> alterna ABERTA <-> FECHADA
//           se estiver em PINCA, passa para ABERTA
// RUIDOSA -> ignora
// =====================================================
void atualizarSupervisorEMG() {
  if (modoAtual != MODO_AUTOMATICO) return;
  if (lockAutomatico) return;

  unsigned long nowMs = millis();
  int raw = analogRead(EMG_PIN);
   ultimaLeituraEMG = raw

  EmgUpdateResult result = emg.update((float)raw, nowMs);

  // Falha de sensor (detetada na biblioteca): regista a borda e não age.
  if (result.sensorFault) {
    if (!emgFalhaReportada) {
      emgFalhaReportada = true;
      Serial.println(F("# EMG FALHA: sinal preso/invalido"));
    }
    return;
  } else if (emgFalhaReportada) {
    emgFalhaReportada = false;
    Serial.println(F("# EMG recuperado"));
  }

  if (result.acquisitionTimeout) {
    Serial.println(F("# EMG: timeout de aquisicao"));
  }

  if (result.stateChanged) {
    if (result.previousState == EmgState::WAITING_FOR_CONTRACTION_START &&
        result.state == EmgState::COLLECTING_WINDOWS) {
      Serial.println(F("# EMG: inicio recolha"));
    }

    if (result.previousState == EmgState::COOLDOWN &&
        result.state == EmgState::WAITING_FOR_CONTRACTION_START) {
      Serial.println(F("# EMG: fim cooldown"));
    }
  }

  if (!result.hasNewSequence) return;

  char seqText[32];
  sequenceToString(result.sequence, result.sequenceLength, seqText, sizeof(seqText));

  ActivationLevel level = classifySequence(result.sequence, result.sequenceLength);

  Serial.print(F("# EMG sequencia="));
  Serial.print(seqText);
  Serial.print(F(" classificacao="));
  Serial.println(activationToString(level));

  if (level == ACT_LOW) {
    Serial.println(F("# EMG baixa - sem acao"));
  }
  else if (level == ACT_MEDIUM) {
    aplicarPose(POSE_PINCA);
  }
  else if (level == ACT_HIGH) {
    if (poseAtual == POSE_ABERTA) {
      aplicarPose(POSE_FECHADA);
    } else {
      aplicarPose(POSE_ABERTA);
    }
  }
  else if (level == ACT_NOISY) {
    Serial.println(F("# EMG ruidoso - ignorado"));
  }

  emg.acceptSequence(nowMs);
}

// =====================================================
// BOTOES
// =====================================================
OperacaoBotoes tratarBotoes() {
  bool cimaPremido = (digitalRead(PIN_BOTAO_CIMA) == LOW);
  bool baixoPremido = (digitalRead(PIN_BOTAO_BAIXO) == LOW);
  unsigned long agora = millis();

  if (cimaPremido && baixoPremido) {
    if (!comboAtivo) {
      comboAtivo = true;
      comboJaDisparou = false;
      inicioComboMs = agora;
    }

    if (!comboJaDisparou && (agora - inicioComboMs >= 5000)) {
      comboJaDisparou = true;
      botaoCima.longPress2sDisparado = true;
      botaoBaixo.longPress2sDisparado = true;
      return OP_TROCAR_MODO;
    }

    return OP_NENHUMA;
  } else {
    comboAtivo = false;
  }

  if (cimaPremido && !botaoCima.premido) {
    botaoCima.premido = true;
    botaoCima.longPress2sDisparado = false;
    inicioPremirCimaMs = agora;
  }
  else if (!cimaPremido && botaoCima.premido) {
    botaoCima.premido = false;
    botaoCima.longPress2sDisparado = false;
  }

  if (baixoPremido && !botaoBaixo.premido) {
    botaoBaixo.premido = true;
    botaoBaixo.longPress2sDisparado = false;
    inicioPremirBaixoMs = agora;
  }
  else if (!baixoPremido && botaoBaixo.premido) {
    botaoBaixo.premido = false;
    botaoBaixo.longPress2sDisparado = false;
  }

  if (botaoCima.premido && !botaoCima.longPress2sDisparado) {
    if (agora - inicioPremirCimaMs >= 2000) {
      botaoCima.longPress2sDisparado = true;
      if (modoAtual == MODO_AUTOMATICO) return OP_TOGGLE_FORCA_AUTOMATICO;
      return OP_MANUAL_ABERTA_OU_PINCA;
    }
  }

  if (botaoBaixo.premido && !botaoBaixo.longPress2sDisparado) {
    if (agora - inicioPremirBaixoMs >= 2000) {
      botaoBaixo.longPress2sDisparado = true;
      if (modoAtual == MODO_AUTOMATICO) return OP_TOGGLE_LOCK_AUTOMATICO;
      return OP_MANUAL_FECHADA_OU_PINCA;
    }
  }

  return OP_NENHUMA;
}

void executarOperacaoBotoes(OperacaoBotoes op) {
  if (op == OP_NENHUMA) return;

  switch (op) {
    case OP_TROCAR_MODO:
      if (modoAtual == MODO_AUTOMATICO) {
        modoAtual = MODO_MANUAL;
        Serial.println(F("# Modo -> MANUAL"));
      } else {
        modoAtual = MODO_AUTOMATICO;
        Serial.println(F("# Modo -> AUTOMATICO"));
      }
      break;

    case OP_TOGGLE_FORCA_AUTOMATICO:
      if (intensidadeAtual == PEGA_FORTE) {
        intensidadeAtual = PEGA_FRACA;
        Serial.println(F("# Intensidade -> FRACA"));
      } else {
        intensidadeAtual = PEGA_FORTE;
        Serial.println(F("# Intensidade -> FORTE"));
      }
      break;

    case OP_TOGGLE_LOCK_AUTOMATICO:
      lockAutomatico = !lockAutomatico;
      Serial.print(F("# Lock automatico -> "));
      Serial.println(lockAutomatico ? "ATIVO" : "INATIVO");
      break;

    case OP_MANUAL_ABERTA_OU_PINCA:
      if (poseAtual == POSE_ABERTA) aplicarPose(POSE_PINCA);
      else aplicarPose(POSE_ABERTA);
      break;

    case OP_MANUAL_FECHADA_OU_PINCA:
      if (poseAtual == POSE_FECHADA) aplicarPose(POSE_PINCA);
      else aplicarPose(POSE_FECHADA);
      break;

    default:
      break;
  }
}

// =====================================================
// POSES
// =====================================================
void aplicarPose(PoseMao pose) {
  poseDesejadaGlobal = pose;
  poseAtual = pose;

  for (uint8_t i = 0; i < NUM_DEDOS; i++) {
    int ref = constrain(POSE_REFS[pose][i], CFG[i].refMin, CFG[i].refMax);
    dedosPID[i].setPosicao(ref);
    reporDedoNormal(i);
  }

  Serial.print(F("# Pose -> "));
  Serial.println(poseToString(pose));
}

// =====================================================
// DEDOS / SUPERVISAO
// =====================================================
float ganhoBaseIntensidade() {
  return (intensidadeAtual == PEGA_FORTE) ? GANHO_FORTE : GANHO_FRACA;
}

// Repõe um dedo no estado operacional normal (após pose ou recuperação).
void reporDedoNormal(uint8_t i) {
  DedoPID& dedo = dedosPID[i];
  EstadoSupervisorDedo& sup = supDedos[i];

  dedo.ligarMotor();
  dedo.setPWMMax(PWM_MAX_NORMAL);
  dedo.setGanhoSupervisor(ganhoBaseIntensidade());

  sup.suspeitaBloqueio = false;
  sup.bloqueado = false;
  sup.inicioSuspeitaMs = 0;
  sup.ultimaPosJanela = dedo.getPosicaoAtual();
  sup.ultimoCheckJanelaMs = millis();
}

// Deteção de colisão/bloqueio sem sensor de corrente, combinando:
//   posição medida vs. desejada, esforço (PWM), velocidade (observador)
//   e tempo de movimento. Resposta graduada: reduz esforço e, se persistir,
//   desliga o motor. O estado "bloqueado" fica latched até nova pose.
void supervisionarDedo(uint8_t i) {
  DedoPID& dedo = dedosPID[i];
  EstadoSupervisorDedo& sup = supDedos[i];
  const DedoConfig& cfg = CFG[i];
  unsigned long agora = millis();

  // Bloqueio confirmado: motor permanece desligado até reporDedoNormal().
  if (sup.bloqueado) return;

  int   posAtual    = dedo.getPosicaoAtual();
  int   posDesejada = dedo.getPosicaoDesejada();
  int   erroAbs     = abs(posDesejada - posAtual);
  int   pwm         = dedo.getPWMAtual();
  float vel         = fabs(dedo.getVelocidadeObservador());

  // Parado: estado normal, sem suspeita.
  if (!dedo.estaAMover()) {
    sup.suspeitaBloqueio = false;
    sup.inicioSuspeitaMs = 0;
    sup.ultimaPosJanela = posAtual;
    sup.ultimoCheckJanelaMs = agora;
    dedo.setGanhoSupervisor(ganhoBaseIntensidade());
    return;
  }

  // Timeout global de movimento (segurança dura).
  if (dedo.getTempoMovimentoMs() >= TEMPO_TIMEOUT_GLOBAL_MS) {
    dedo.desligarMotor();
    sup.bloqueado = true;
    sup.suspeitaBloqueio = false;
    sup.inicioSuspeitaMs = 0;
    Serial.print(F("# Timeout global de movimento em "));
    Serial.println(cfg.nome);
    return;
  }

  // Janela de arranque: não avaliar (evita falsos positivos no transitório).
  if (dedo.getTempoMovimentoMs() < TEMPO_MIN_AVALIAR_BLOQUEIO_MS) {
    sup.ultimaPosJanela = posAtual;
    sup.ultimoCheckJanelaMs = agora;
    dedo.setGanhoSupervisor(ganhoBaseIntensidade());
    return;
  }

  // Avaliação de progresso de janela em janela.
  if (agora - sup.ultimoCheckJanelaMs >= JANELA_PROGRESSO_MS) {
    int  deltaPos        = abs(posAtual - sup.ultimaPosJanela);
    bool poucoProgresso  = (deltaPos <= DELTA_POS_MINIMO);
    bool baixaVelocidade = (vel <= VEL_STALL_PASSOS_S);

    // Colisão/bloqueio forte: esforço elevado, sem progresso e sem velocidade.
    bool stallForte = (pwm >= PWM_BLOQUEIO_MIN) && poucoProgresso && baixaVelocidade;
    // Preso junto à referência (não assenta).
    bool stallPertoRef = (erroAbs > 0 && erroAbs <= 2) && (pwm > 0) && poucoProgresso;

    if (stallForte || stallPertoRef) {
      if (!sup.suspeitaBloqueio) {
        sup.suspeitaBloqueio = true;
        sup.inicioSuspeitaMs = agora;
        Serial.print(F("# Suspeita de bloqueio em "));
        Serial.println(cfg.nome);
      } else if (agora - sup.inicioSuspeitaMs >= TEMPO_DESLIGAR_MS) {
        dedo.desligarMotor();
        sup.bloqueado = true;
        Serial.print(F("# Bloqueio confirmado em "));
        Serial.println(cfg.nome);
        return;
      }
    } else {
      sup.suspeitaBloqueio = false;
      sup.inicioSuspeitaMs = 0;
    }

    sup.ultimaPosJanela = posAtual;
    sup.ultimoCheckJanelaMs = agora;
  }

  // Influência do supervisor num único ponto: intensidade base, reduzida
  // durante a suspeita. Substitui o antigo setPWMMax(reduzido), que o novo
  // DedoPID limita a [150,255] e que era reposto a cada ciclo.
  float ganho = ganhoBaseIntensidade();
  if (sup.suspeitaBloqueio &&
      (agora - sup.inicioSuspeitaMs) >= TEMPO_REDUCAO_GANHO_MS) {
    ganho *= GANHO_SUSPEITA;
  }
  dedo.setGanhoSupervisor(ganho);
}

// =====================================================
// DEBUG
// =====================================================
void imprimirDedoDebug(uint8_t i) {
  DedoPID& dedo = dedosPID[i];

  Serial.print(',');
  Serial.print(CFG[i].abrev);
  Serial.print('=');
  Serial.print(dedo.getPosicaoAtual());
  Serial.print('/');
  Serial.print(dedo.getPosicaoDesejada());
  Serial.print(F(",PWM="));
  Serial.print(dedo.getPWMAtual());
  Serial.print(F(",V="));
  Serial.print(dedo.getVelocidadeObservador(), 1);
  Serial.print(F(",ST="));
  Serial.print(estadoDedoToString(i));
}

void imprimirEstadoDebug() {
  if (millis() - ultimoPrintMs < intervaloPrintMs) return;
  ultimoPrintMs = millis();

  Serial.print(F("MODO="));
  Serial.print(modoAtual == MODO_AUTOMATICO ? "AUTO" : "MANUAL");

  Serial.print(F(",LOCK="));
  Serial.print(lockAutomatico ? 1 : 0);

  Serial.print(F(",POSE="));
  Serial.print(poseToString(poseAtual));

  Serial.print(F(",FORCA="));
  Serial.print(intensidadeAtual == PEGA_FORTE ? "FORTE" : "FRACA");

  Serial.print(F(",EMG="));
  Serial.print(emg.hasSensorFault() ? "FALHA" : "OK");

  Serial.print(F(",EMGraw="));
  Serial.print(ultimaLeituraEMG);

  for (uint8_t i = 0; i < NUM_DEDOS; i++) {
    imprimirDedoDebug(i);
  }

  Serial.println();
}
