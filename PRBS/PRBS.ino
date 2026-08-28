#include <Arduino.h>

// =========================================================
// PINOS
// =========================================================
const int PIN_PWMA = 10;
const int PIN_AIN1 = 11;
const int PIN_AIN2 = 12;
const int PIN_POT  = A1;
const int PIN_STBY = 7;

// =========================================================
// CONFIGURAÇÃO TEMPORAL
// =========================================================
const int Ts_base = 20;                // ms
const unsigned long DURACAO_TESTE_MS = 300000;

// dwell time
const int HOLD_MIN = 15;
const int HOLD_MAX = 50;

// =========================================================
// NÍVEIS PWM
// =========================================================
int niveisPWM[] = {90, 110, 130, 150, 170, 190, 210};
const int N_NIVEIS = sizeof(niveisPWM) / sizeof(niveisPWM[0]);

// =========================================================
// POSIÇÃO INICIAL
// =========================================================
const int POS_INTERMEDIA = 12;
const int PWM_MOV = 100;

// limites operacionais
const int POS_MIN_LIM = 0;
const int POS_MAX_LIM = 23;

// =========================================================
// ESTADO GLOBAL
// =========================================================
unsigned long ultimoTempo = 0;
unsigned long tempoInicio = 0;

bool emPosicaoInicial = false;
bool testeAtivo = true;
bool testeIniciado = false;

int direcao = 1;
int pwm = 0;

// dwell
int hold_counter = 0;
int hold_target = 1;

// =========================================================
// VELOCIDADE
// =========================================================
int pos_anterior = 0;
float velocidade = 0.0;
float velocidade_filtrada = 0.0;

// filtro (0 → muito suave, 1 → sem filtro)
const float alpha = 0.7;

// =========================================================
// LFSR
// =========================================================
uint16_t lfsr_dir = 0xACE1;
uint16_t lfsr_amp = 0xBEEF;

uint16_t atualizarLFSR(uint16_t &reg) {
  bool fb = ((reg >> 0) ^
             (reg >> 2) ^
             (reg >> 3) ^
             (reg >> 5)) & 1;

  reg = (reg >> 1) | (fb << 15);
  return reg;
}

// =========================================================
// PRBS
// =========================================================
void atualizarPRBS(int &direcao, int &pwm) {

  atualizarLFSR(lfsr_dir);
  atualizarLFSR(lfsr_amp);

  int bit_dir = (lfsr_dir >> 0) & 1;
  direcao = bit_dir ? 1 : -1;

  int mix = ((lfsr_amp >> 0) ^
             (lfsr_amp >> 3) ^
             (lfsr_amp >> 6)) & 0x07;

  int idx = mix % N_NIVEIS;
  pwm = niveisPWM[idx];
}

// =========================================================
// DWELL TIME
// =========================================================
int gerarHoldPRBS() {

  atualizarLFSR(lfsr_amp);

  int val = (lfsr_amp >> 4) & 0x0F;
  float norm = val / 15.0f;

  int hold = HOLD_MIN + norm * (HOLD_MAX - HOLD_MIN);

  return hold;
}

// =========================================================
// MOTOR
// =========================================================
void setMotor(int dir, int pwmVal) {

  analogWrite(PIN_PWMA, pwmVal);

  if (dir == 1) {
    digitalWrite(PIN_AIN1, HIGH);
    digitalWrite(PIN_AIN2, LOW);
  }
  else if (dir == -1) {
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, HIGH);
  }
  else {
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, LOW);
  }
}

// =========================================================
// SENSOR
// =========================================================
int lerADC() {
  return analogRead(PIN_POT);
}

int adcToPos(int adc) {
  return map(adc, 0, 1023, 0, 50);
}

// =========================================================
// SETUP
// =========================================================
void setup() {

  Serial.begin(115200);

  pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_POT, INPUT);
  pinMode(PIN_STBY, OUTPUT);

  digitalWrite(PIN_STBY, HIGH);

  Serial.println("# PRBS com velocidade e velocidade filtrada");
  Serial.println("tempo_ms,u,pos,vel,vel_filt,adc_raw");
}

// =========================================================
// LOOP
// =========================================================
void loop() {

  if (!testeAtivo) return;

  int adc = lerADC();
  int pos = adcToPos(adc);
  unsigned long agora = millis();

  // =====================================================
  // VELOCIDADE
  // =====================================================
  float Ts = Ts_base / 1000.0;

  velocidade = (pos - pos_anterior) / Ts;

  // filtro exponencial
  velocidade_filtrada = alpha * velocidade_filtrada +
                        (1 - alpha) * velocidade;

  pos_anterior = pos;

  // =====================================================
  // POSIÇÃO INICIAL
  // =====================================================
  if (!emPosicaoInicial) {

    int erro = POS_INTERMEDIA - pos;

    if (abs(erro) > 1) {

      if (erro > 0) setMotor(1, PWM_MOV);
      else setMotor(-1, PWM_MOV);

    } else {

      setMotor(0, 0);
      delay(1000);

      emPosicaoInicial = true;

      if (!testeIniciado) {
        tempoInicio = millis();
        testeIniciado = true;
      }

      ultimoTempo = millis();
      hold_target = gerarHoldPRBS();

      Serial.println("# Inicio PRBS");
    }

    return;
  }

  // =====================================================
  // PRBS
  // =====================================================
  if (agora - ultimoTempo >= Ts_base) {

    ultimoTempo = agora;

    hold_counter++;

    if (hold_counter >= hold_target) {

      hold_counter = 0;

      atualizarPRBS(direcao, pwm);

      // correção suave (só quando necessário)
      if (pos <= POS_MIN_LIM && direcao < 0) {
        direcao = 1;
      }
      else if (pos >= POS_MAX_LIM && direcao > 0) {
        direcao = -1;
      }

      hold_target = gerarHoldPRBS();
    

    setMotor(direcao, pwm);
    }
  
    // =====================================================
    // LOG
    // =====================================================
    Serial.print(agora);
    Serial.print(",");
    Serial.print(direcao * pwm);
    Serial.print(",");
    Serial.print(pos);
    Serial.print(",");
    Serial.print(velocidade);
    Serial.print(",");
    Serial.print(velocidade_filtrada);
    Serial.print(",");
    Serial.println(adc);

  }   

  // =====================================================
  // FIM DO TESTE
  // =====================================================
  if (testeIniciado && (agora - tempoInicio >= DURACAO_TESTE_MS)) {

    setMotor(0, 0);

    Serial.println("# Fim do teste");

    testeAtivo = false;
  }
}