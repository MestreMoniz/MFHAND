const int EMG_PIN = A4;

const unsigned long PREPARE_TIME_MS = 1000;   // 1 s antes de cada fase
const unsigned long ACTIVE_TIME_MS  = 5000;   // contração
const unsigned long REST_TIME_MS    = 5000;   // repouso
const unsigned long LOG_INTERVAL_MS = 60;     // período de logging

const int NUM_CYCLES = 4;

enum EstadoCalibracao {
  ESPERA,
  PREPARAR_CONTRAIR,
  CONTRAIR,
  PREPARAR_DESCANSAR,
  DESCANSAR,
  TERMINADO
};

EstadoCalibracao estado = ESPERA;

unsigned long calibrationStartMs = 0;
unsigned long stateStartMs = 0;
unsigned long lastLogMs = 0;

// médias incrementais acumuladas ao longo de todos os ciclos
float activeMean = 0.0f;
float restMean = 0.0f;

unsigned long activeCount = 0;
unsigned long restCount = 0;

// thresholds finais
float lowThreshold = NAN;
float highThreshold = NAN;

int cicloAtual = 0;

// evento pendente para marcar transições no CSV
const char* pendingEvent = "";

// --------------------------------------------------
// Helpers
// --------------------------------------------------
const char* nomeEstado(EstadoCalibracao e) {
  switch (e) {
    case ESPERA: return "ESPERA";
    case PREPARAR_CONTRAIR: return "PREPARAR_CONTRAIR";
    case CONTRAIR: return "CONTRAIR";
    case PREPARAR_DESCANSAR: return "PREPARAR_DESCANSAR";
    case DESCANSAR: return "DESCANSAR";
    case TERMINADO: return "TERMINADO";
    default: return "UNKNOWN";
  }
}

void atualizarMediaIncremental(float valor, float &media, unsigned long &contador) {
  contador++;
  media += (valor - media) / (float)contador;
}

float obterPhaseMean() {
  if (estado == CONTRAIR) return activeMean;
  if (estado == DESCANSAR) return restMean;
  return NAN;
}

unsigned long tempoRelativoMs(unsigned long nowMs) {
  return nowMs - calibrationStartMs;
}

// --------------------------------------------------
// Impressão
// --------------------------------------------------
void imprimirCabecalhoCSV() {
  Serial.println("time_ms,raw,phase_mean,active_mean,rest_mean,state,cycle,event,low_threshold,high_threshold");
}

void imprimirLinhaCSV(unsigned long nowMs, int raw, const char* eventName) {
  unsigned long t = tempoRelativoMs(nowMs);
  float phaseMean = obterPhaseMean();

  String linha = "";

  linha += String(t);
  linha += ",";
  linha += String(raw);
  linha += ",";

  if (isnan(phaseMean)) linha += "NaN";
  else linha += String(phaseMean, 6);
  linha += ",";

  if (activeCount == 0) linha += "NaN";
  else linha += String(activeMean, 6);
  linha += ",";

  if (restCount == 0) linha += "NaN";
  else linha += String(restMean, 6);
  linha += ",";

  linha += nomeEstado(estado);
  linha += ",";
  linha += String(cicloAtual);
  linha += ",";
  linha += (eventName ? eventName : "");
  linha += ",";

  if (isnan(lowThreshold)) linha += "NaN";
  else linha += String(lowThreshold, 6);
  linha += ",";

  if (isnan(highThreshold)) linha += "NaN";
  else linha += String(highThreshold, 6);

  Serial.println(linha);
}

void imprimirMensagem(const char* msg) {
  String linha = "# ";
  linha += msg;
  Serial.println(linha);
}

void imprimirResultadosFinais() {
  Serial.println("# ===== RESULTADOS DA CALIBRACAO =====");

  String l1 = "# activeMean: ";
  l1 += String(activeMean, 6);
  Serial.println(l1);

  String l2 = "# restMean: ";
  l2 += String(restMean, 6);
  Serial.println(l2);

  String l3 = "# lowThreshold: ";
  l3 += String(lowThreshold, 6);
  Serial.println(l3);

  String l4 = "# highThreshold: ";
  l4 += String(highThreshold, 6);
  Serial.println(l4);

  Serial.println("# ====================================");
}

// --------------------------------------------------
// Estado
// --------------------------------------------------
void mudarEstado(EstadoCalibracao novoEstado, unsigned long nowMs, const char* eventName) {
  estado = novoEstado;
  stateStartMs = nowMs;
  pendingEvent = eventName;
}

void iniciarCalibracao(unsigned long nowMs) {
  activeMean = 0.0f;
  restMean = 0.0f;
  activeCount = 0;
  restCount = 0;
  lowThreshold = NAN;
  highThreshold = NAN;

  cicloAtual = 1;
  calibrationStartMs = nowMs;
  stateStartMs = nowMs;
  lastLogMs = 0;

  mudarEstado(PREPARAR_CONTRAIR, nowMs, "START_PREPARAR_CONTRAIR");

  imprimirMensagem("Calibracao iniciada");
  imprimirMensagem("Vai incluir 1 s inicial e 1 s entre fases");
}

void finalizarCalibracao(unsigned long nowMs) {
  float delta = activeMean - restMean;

  lowThreshold  = restMean + 0.3f * delta;
  highThreshold = restMean + 0.7f * delta;

  mudarEstado(TERMINADO, nowMs, "CALIBRATION_DONE");

  imprimirMensagem("Calibracao terminada");
  imprimirResultadosFinais();

  int raw = analogRead(EMG_PIN);
  imprimirLinhaCSV(nowMs, raw, pendingEvent);
  pendingEvent = "";
}

// --------------------------------------------------
// Serial
// --------------------------------------------------
void processarSerial(unsigned long nowMs) {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n' || c == '\r' || c == ' ') {
      continue;
    }

    if (c == 'c' || c == 'C') {
      iniciarCalibracao(nowMs);
    }
  }
}

// --------------------------------------------------
// Setup
// --------------------------------------------------
void setup() {
  Serial.begin(115200);
  pinMode(EMG_PIN, INPUT);

  imprimirCabecalhoCSV();
  imprimirMensagem("Codigo simples de calibracao EMG para graficos");
  imprimirMensagem("Carrega em 'c' para comecar");
}

// --------------------------------------------------
// Loop
// --------------------------------------------------
void loop() {
  unsigned long nowMs = millis();
  processarSerial(nowMs);

  if (estado == ESPERA || estado == TERMINADO) {
    return;
  }

  int raw = analogRead(EMG_PIN);

  // atualizar médias apenas nas fases úteis
  if (estado == CONTRAIR) {
    atualizarMediaIncremental((float)raw, activeMean, activeCount);
  } else if (estado == DESCANSAR) {
    atualizarMediaIncremental((float)raw, restMean, restCount);
  }

  // logging contínuo para gráfico
  if ((nowMs - lastLogMs) >= LOG_INTERVAL_MS) {
    lastLogMs = nowMs;
    imprimirLinhaCSV(nowMs, raw, pendingEvent);
    pendingEvent = "";
  }

  // gestão de estados temporizados
  unsigned long dt = nowMs - stateStartMs;

  switch (estado) {
    case PREPARAR_CONTRAIR:
      if (dt >= PREPARE_TIME_MS) {
        imprimirMensagem("CONTRAIR");
        mudarEstado(CONTRAIR, nowMs, "START_CONTRAIR");
      }
      break;

    case CONTRAIR:
      if (dt >= ACTIVE_TIME_MS) {
        imprimirMensagem("DESCANSE EM 1 SEGUNDO");
        mudarEstado(PREPARAR_DESCANSAR, nowMs, "START_PREPARAR_DESCANSAR");
      }
      break;

    case PREPARAR_DESCANSAR:
      if (dt >= PREPARE_TIME_MS) {
        imprimirMensagem("DESCANSE");
        mudarEstado(DESCANSAR, nowMs, "START_DESCANSAR");
      }
      break;

    case DESCANSAR:
      if (dt >= REST_TIME_MS) {
        if (cicloAtual < NUM_CYCLES) {
          cicloAtual++;

          String msg1 = "PROXIMO CICLO: ";
          msg1 += String(cicloAtual);
          imprimirMensagem(msg1.c_str());

          imprimirMensagem("CONTRAIR EM 1 SEGUNDO");
          mudarEstado(PREPARAR_CONTRAIR, nowMs, "START_PREPARAR_CONTRAIR");
        } else {
          finalizarCalibracao(nowMs);
        }
      }
      break;

    default:
      break;
  }
}