#include "EmgSensor.h"
#include <string.h>

// ==================================================
// TESTE EMG - LOG CSV PARA GRAFICOS
//
// Objetivo:
// - registar o sinal EMG ao longo do tempo
// - marcar eventos verticais no grafico
// - mostrar classificacao das janelas
// - mostrar tipo final da sequencia (BAIXA / MEDIA / ALTA)
// - mostrar periodo de cooldown
// - incluir thresholds em todas as linhas CSV
//
// Comandos pela Serial:
//   s -> iniciar nova captura
//   r -> reiniciar captura
//   x -> parar captura
// ==================================================

const int EMG_PIN = A4;

const unsigned long WINDOW_MS = 300;
const uint8_t NUM_WINDOWS = 4;
const unsigned long LOG_INTERVAL_MS = 20;
const unsigned long START_HOLD_MS = 40;
const unsigned long COOLDOWN_MS = 1200;

// --------------------------------------------------
// AJUSTAR AQUI COM OS VALORES DA CALIBRACAO
// --------------------------------------------------
const float LOW_THRESHOLD = 242.0f;
const float HIGH_THRESHOLD = 514.0f;
const float START_THRESHOLD = 242.0f;   // pode ser igual ao lowThreshold

EmgSensor emg(EMG_PIN, WINDOW_MS, NUM_WINDOWS);

bool sessaoAtiva = false;
unsigned long sessionStartMs = 0;
unsigned long lastLogMs = 0;
uint8_t closedWindowsInCurrentSequence = 0;

// --------------------------------------------------
// Helpers
// --------------------------------------------------
unsigned long tempoRelativoMs(unsigned long nowMs) {
  return nowMs - sessionStartMs;
}

const char* nomeEstado(EmgState state) {
  switch (state) {
    case EmgState::WAITING_FOR_CONTRACTION_START: return "WAITING";
    case EmgState::COLLECTING_WINDOWS: return "COLLECTING";
    case EmgState::SEQUENCE_READY: return "SEQUENCE_READY";
    case EmgState::COOLDOWN: return "COOLDOWN";
    default: return "UNKNOWN";
  }
}

const char* nomeEventoJanela(uint8_t windowClass) {
  switch (windowClass) {
    case 1: return "JANELA_CLASSE_1";
    case 2: return "JANELA_CLASSE_2";
    case 3: return "JANELA_CLASSE_3";
    default: return "";
  }
}

uint8_t somarSequencia(const uint8_t* sequence, uint8_t length) {
  return EmgSensor::sumSequence(sequence, length);
}

const char* nomeAtivacaoFinal(const uint8_t* sequence, uint8_t length) {
  if (sequence == nullptr || length == 0) {
    return "";
  }

  float mediaClasse = (float)somarSequencia(sequence, length) / (float)length;

  if (mediaClasse <= 1.66f) {
    return "BAIXA";
  }
  if (mediaClasse <= 2.33f) {
    return "MEDIA";
  }
  return "ALTA";
}

const char* nomeEventoSequencia(const uint8_t* sequence, uint8_t length) {
  const char* ativacao = nomeAtivacaoFinal(sequence, length);

  if (strcmp(ativacao, "BAIXA") == 0) return "SEQUENCIA_BAIXA";
  if (strcmp(ativacao, "MEDIA") == 0) return "SEQUENCIA_MEDIA";
  if (strcmp(ativacao, "ALTA") == 0) return "SEQUENCIA_ALTA";
  return "SEQUENCIA";
}

void construirTextoSequencia(const uint8_t* sequence, uint8_t length, char* out, size_t outSize) {
  if (out == nullptr || outSize == 0) {
    return;
  }

  out[0] = '\0';

  if (sequence == nullptr || length == 0) {
    return;
  }

  size_t used = 0;
  for (uint8_t i = 0; i < length; ++i) {
    int written = 0;

    if (i == 0) {
      written = snprintf(out + used, outSize - used, "%u", sequence[i]);
    } else {
      written = snprintf(out + used, outSize - used, "-%u", sequence[i]);
    }

    if (written <= 0) {
      break;
    }

    if ((size_t)written >= (outSize - used)) {
      used = outSize - 1;
      break;
    }

    used += (size_t)written;
  }
}

void imprimirMensagem(const char* msg) {
  Serial.print("# ");
  Serial.println(msg);
}

void imprimirCabecalhoCSV() {
  Serial.println(
    "time_ms,raw,current_window_mean,last_closed_window_mean,last_closed_window_class,"
    "closed_windows,state,event,low_threshold,high_threshold,start_threshold,"
    "sequence_length,sequence_sum,activation_label,sequence"
  );
}

void imprimirFloatOuNaN(float value, bool valid) {
  if (!valid) {
    Serial.print("NaN");
    return;
  }
  Serial.print(value, 6);
}

void imprimirUIntOuVazio(unsigned int value, bool valid) {
  if (!valid) {
    return;
  }
  Serial.print(value);
}

void imprimirLinhaCSV(
  unsigned long nowMs,
  int raw,
  const char* eventName,
  const uint8_t* sequence,
  uint8_t sequenceLength,
  uint8_t sequenceSum,
  const char* activationLabel
) {
  char sequenceText[32];
  construirTextoSequencia(sequence, sequenceLength, sequenceText, sizeof(sequenceText));

  const bool hasCurrentWindow = (emg.getCurrentWindowSampleCount() > 0);
  const bool hasClosedWindow = (emg.getLastClosedWindowClass() != 0);
  const bool hasSequence = (sequence != nullptr && sequenceLength > 0);

  Serial.print(tempoRelativoMs(nowMs));
  Serial.print(',');
  Serial.print(raw);
  Serial.print(',');

  imprimirFloatOuNaN(emg.getCurrentWindowMean(), hasCurrentWindow);
  Serial.print(',');

  imprimirFloatOuNaN(emg.getLastClosedWindowMean(), hasClosedWindow);
  Serial.print(',');

  imprimirUIntOuVazio(emg.getLastClosedWindowClass(), hasClosedWindow);
  Serial.print(',');

  Serial.print(closedWindowsInCurrentSequence);
  Serial.print(',');

  Serial.print(nomeEstado(emg.getState()));
  Serial.print(',');

  if (eventName != nullptr) {
    Serial.print(eventName);
  }
  Serial.print(',');

  Serial.print(emg.getLowThreshold(), 6);
  Serial.print(',');
  Serial.print(emg.getHighThreshold(), 6);
  Serial.print(',');
  Serial.print(emg.getContractionStartThreshold(), 6);
  Serial.print(',');

  if (hasSequence) {
    Serial.print(sequenceLength);
  }
  Serial.print(',');

  if (hasSequence) {
    Serial.print(sequenceSum);
  }
  Serial.print(',');

  if (activationLabel != nullptr) {
    Serial.print(activationLabel);
  }
  Serial.print(',');

  if (hasSequence) {
    Serial.print(sequenceText);
  }

  Serial.println();
}

void iniciarSessao(unsigned long nowMs) {
  emg.resetRuntime();
  closedWindowsInCurrentSequence = 0;
  sessaoAtiva = true;
  sessionStartMs = nowMs;
  lastLogMs = 0;

  imprimirMensagem("Nova captura iniciada");
  imprimirLinhaCSV(nowMs, analogRead(EMG_PIN), "RUN_START", nullptr, 0, 0, "");
}

void pararSessao(unsigned long nowMs) {
  if (!sessaoAtiva) {
    return;
  }

  imprimirLinhaCSV(nowMs, analogRead(EMG_PIN), "RUN_STOP", nullptr, 0, 0, "");
  sessaoAtiva = false;
  emg.resetRuntime();
  closedWindowsInCurrentSequence = 0;
  imprimirMensagem("Captura parada");
}

void processarSerial(unsigned long nowMs) {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n' || c == '\r' || c == ' ') {
      continue;
    }

    if (c == 's' || c == 'S') {
      iniciarSessao(nowMs);
    } else if (c == 'r' || c == 'R') {
      iniciarSessao(nowMs);
    } else if (c == 'x' || c == 'X') {
      pararSessao(nowMs);
    }
  }
}

// --------------------------------------------------
// Setup
// --------------------------------------------------
void setup() {
  Serial.begin(115200);
  pinMode(EMG_PIN, INPUT);

  emg.begin();
  emg.setThresholds(LOW_THRESHOLD, HIGH_THRESHOLD);
  emg.setStartThreshold(START_THRESHOLD);
  emg.setContractionStartHoldMs(START_HOLD_MS);
  emg.setCooldownMs(COOLDOWN_MS);

  imprimirCabecalhoCSV();
  imprimirMensagem("Teste EMG para graficos");
  imprimirMensagem("Comandos: s=iniciar, r=reiniciar, x=parar");
  imprimirMensagem("O CSV inclui sinal, estados, eventos, classes de janela, sequencia final, cooldown e thresholds");
}

// --------------------------------------------------
// Loop
// --------------------------------------------------
void loop() {
  unsigned long nowMs = millis();
  processarSerial(nowMs);

  if (!sessaoAtiva) {
    return;
  }

  EmgState prevState = emg.getState();
  uint16_t prevWindowSampleCount = emg.getCurrentWindowSampleCount();

  int raw = analogRead(EMG_PIN);
  EmgUpdateResult result = emg.update((float)raw, nowMs);

  // ----------------------------------------------
  // Inicio da deteccao / fim do cooldown
  // ----------------------------------------------
  if (result.stateChanged && !result.hasNewSequence) {
    if (result.previousState == EmgState::WAITING_FOR_CONTRACTION_START &&
        result.state == EmgState::COLLECTING_WINDOWS) {
      closedWindowsInCurrentSequence = 0;
      imprimirLinhaCSV(nowMs, raw, "START_DETECAO", nullptr, 0, 0, "");
    }

    if (result.previousState == EmgState::COOLDOWN &&
        result.state == EmgState::WAITING_FOR_CONTRACTION_START) {
      imprimirLinhaCSV(nowMs, raw, "COOLDOWN_END", nullptr, 0, 0, "");
    }
  }

  // ----------------------------------------------
  // Fecho de janela intermedia
  // Detetado quando continuamos em COLLECTING e a
  // nova janela acabou de arrancar com 1 amostra.
  // ----------------------------------------------
  if (prevState == EmgState::COLLECTING_WINDOWS &&
      emg.getState() == EmgState::COLLECTING_WINDOWS &&
      prevWindowSampleCount > 0 &&
      emg.getCurrentWindowSampleCount() == 1) {

    closedWindowsInCurrentSequence++;
    imprimirLinhaCSV(
      nowMs,
      raw,
      nomeEventoJanela(emg.getLastClosedWindowClass()),
      nullptr,
      0,
      0,
      ""
    );
  }

  // ----------------------------------------------
  // Sequencia completa
  // ----------------------------------------------
  if (result.hasNewSequence) {
    const uint8_t* sequence = result.sequence;
    uint8_t sequenceLength = result.sequenceLength;
    uint8_t sequenceSum = somarSequencia(sequence, sequenceLength);
    const char* activationLabel = nomeAtivacaoFinal(sequence, sequenceLength);
    const char* sequenceEvent = nomeEventoSequencia(sequence, sequenceLength);

    // ultima janela da sequencia
    closedWindowsInCurrentSequence = sequenceLength;
    imprimirLinhaCSV(
      nowMs,
      raw,
      nomeEventoJanela(emg.getLastClosedWindowClass()),
      nullptr,
      0,
      0,
      ""
    );

    // tipo final de sequencia: BAIXA / MEDIA / ALTA
    imprimirLinhaCSV(
      nowMs,
      raw,
      sequenceEvent,
      sequence,
      sequenceLength,
      sequenceSum,
      activationLabel
    );

    // entrar explicitamente em cooldown para ficar marcado no CSV
    if (emg.acceptSequence(nowMs)) {
      imprimirLinhaCSV(nowMs, raw, "COOLDOWN_START", nullptr, 0, 0, "");
    }

    closedWindowsInCurrentSequence = 0;
  }

  // ----------------------------------------------
  // Logging continuo
  // ----------------------------------------------
  if ((lastLogMs == 0) || ((nowMs - lastLogMs) >= LOG_INTERVAL_MS)) {
    lastLogMs = nowMs;
    imprimirLinhaCSV(nowMs, raw, "", nullptr, 0, 0, "");
  }
}
