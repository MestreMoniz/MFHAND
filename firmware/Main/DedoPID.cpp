#include "DedoPID.h"

DedoPID::DedoPID(int pinPWMA, int pinAIN1, int pinAIN2, int pinPot, int pinSTBY,
                 int minPos, int maxPos, int numPassos)
  : _pinPWMA(pinPWMA), _pinAIN1(pinAIN1), _pinAIN2(pinAIN2),
    _pinPot(pinPot), _pinSTBY(pinSTBY),
    _minPos(minPos), _maxPos(maxPos), _numPassos(numPassos) {}

void DedoPID::begin() {
  pinMode(_pinPWMA, OUTPUT);
  pinMode(_pinAIN1, OUTPUT);
  pinMode(_pinAIN2, OUTPUT);
  pinMode(_pinPot, INPUT);

  digitalWrite(_pinAIN1, LOW);
  digitalWrite(_pinAIN2, LOW);
  analogWrite(_pinPWMA, 0);
  digitalWrite(_pinSTBY, HIGH);

  _ultimoTempo = micros();
}

// ─── Configuração ────────────────────────────────────────────────────────────

void DedoPID::setGanhos(float kp_ext, float ti_ext, float kp_vel, float ti_vel) {
  _kp_ext = kp_ext;
  _ti_ext = (ti_ext > 0.0f) ? ti_ext : 1.0f;
  _kp_vel = kp_vel;
  _ti_vel = (ti_vel > 0.0f) ? ti_vel : 1.0f;
}

void DedoPID::setVelRefMax(float velRefMax) {
  _velRefMax = velRefMax;
}

void DedoPID::setObserverParams(float a1, float a2, float b1, float b2Ts,
                                float L0, float L1, float L2) {
  _a1   = a1;
  _a2   = a2;
  _b1   = b1;
  _b2Ts = b2Ts;
  _L[0] = L0;
  _L[1] = L1;
  _L[2] = L2;
}

// ─── Controlo direto ─────────────────────────────────────────────────────────

void DedoPID::forceStop() {
  digitalWrite(_pinSTBY, LOW);
  analogWrite(_pinPWMA, 0);
  digitalWrite(_pinAIN1, LOW);
  digitalWrite(_pinAIN2, LOW);

  _ativo        = false;
  _I_vel        = 0.0f;
  _I_ext        = 0.0f;
  _u_prev       = 0.0f;
  _xhat[0]      = 0.0f;
  _xhat[1]      = 0.0f;
  _xhat[2]      = 0.0f;
  _posMeasOld   = 0.0f;
  _pwmAtual     = 0;
  _direcaoAtual = 0;
  _aMover       = false;
  _estavel      = true;
  _emZonaEstavel   = true;
  _velObservador   = 0.0f;
  _refVelocidade   = 0.0f;
  _velFiltrada     = 0.0f;
  _velObsAnterior  = 0.0f;
}

void DedoPID::resume() {
  digitalWrite(_pinSTBY, HIGH);
  _ativo       = true;
  _ultimoTempo = micros();
}

void DedoPID::desligarMotor() {
  _motorLigado = false;
  setMotor(0, 0);
  _pwmAtual    = 0;
  _aMover      = false;
  _estavel     = true;
  _emZonaEstavel = true;
}

void DedoPID::ligarMotor() {
  _motorLigado = true;
}

// ─── Supervisor ──────────────────────────────────────────────────────────────

void DedoPID::setPWMMax(int pwmMax) {
  _pwmMaxSupervisor = constrain(pwmMax, PWM_MIN, PWM_MAX);
}

void DedoPID::setPWMMin(int pwmMin) {
  _pwmMin = constrain(pwmMin, PWM_MIN, PWM_MAX);
}

void DedoPID::setGanhoSupervisor(float ganho) {
  if (ganho < 0.0f) ganho = 0.0f;
  _ganhoSupervisor = ganho;
}

void DedoPID::ativarPWMFixo(int pwmFixo) {
  _pwmFixo     = constrain(pwmFixo, 0, PWM_MAX);
  _usarPWMFixo = true;
}

void DedoPID::desativarPWMFixo() {
  _usarPWMFixo = false;
}

// ─── Helpers ─────────────────────────────────────────────────────────────────

int DedoPID::adcToPos(int adc) {
  return map(adc, _minPos, _maxPos, 0, _numPassos);
}

void DedoPID::setPosicao(int posicaoDesejada) {
  int nova = constrain(posicaoDesejada, 0, _numPassos);
  // Só sai da zona estável se a referência mudou — caso contrário, manter
  // o flag preserva a histerese entre iterações do loop().
  if (nova != _posicaoDesejada) {
    _emZonaEstavel = false;
  }
  _posicaoDesejada = nova;
}

void DedoPID::atualizar() {
  atualizarCascata();
}

bool DedoPID::houveNovoArranque() {
  bool valor    = _novoArranque;
  _novoArranque = false;
  return valor;
}

unsigned long DedoPID::getTempoMovimentoMs() const {
  if (!_aMover) return 0;
  return millis() - _tempoInicioMovimentoMs;
}

unsigned long DedoPID::getTempoDesdeArranqueMs() const {
  if (_tempoInicioMovimentoMs == 0) return 0;
  return millis() - _tempoInicioMovimentoMs;
}

int DedoPID::getPosicaoAtual() const {
  return _posAtual;
}

void DedoPID::setMotor(int dir, int pwmVal) {
  analogWrite(_pinPWMA, pwmVal);
  if (dir == 1) {
    digitalWrite(_pinAIN1, HIGH);
    digitalWrite(_pinAIN2, LOW);
  } else if (dir == -1) {
    digitalWrite(_pinAIN1, LOW);
    digitalWrite(_pinAIN2, HIGH);
  } else {
    // Short brake do TB6612 (IN1=H, IN2=H): curto-circuita o motor através
    // do driver, dando binário de retenção electromagnético. Elimina o
    // retrocesso por backlash da caixa redutora após terminarMovimento().
    // Para coast (alta impedância), usar forceStop() que põe STBY=LOW.
    digitalWrite(_pinAIN1, HIGH);
    digitalWrite(_pinAIN2, HIGH);
  }
  _direcaoAtual = dir;
}

void DedoPID::terminarMovimento() {
  setMotor(0, 0);
  _pwmAtual = 0;
  _I_vel    = 0.0f;
  _I_ext    = 0.0f;
  _u_prev   = 0.0f;
  // Dedo parado: posição = medição actual, velocidade = 0
  _xhat[0]      = (float)_posAtual;
  _xhat[1]      = 0.0f;
  _xhat[2]      = 0.0f;
  _velFiltrada    = 0.0f;
  _velObservador  = 0.0f;
  _velObsAnterior = 0.0f;
  _refVelocidade  = 0.0f;
  _estavel        = true;
  _aMover         = false;
  _emZonaEstavel  = true;
}

// ─── Núcleo do controlador em cascata ────────────────────────────────────────

void DedoPID::atualizarCascata() {
  if (!_ativo) return;

  unsigned long agora = micros();
  float dt = ((float)(agora - _ultimoTempo)) / 1.0e6f;
  if (dt < 0.018f) return;  // mínimo ~18 ms → ritmo de ~50 Hz (Ts = 0.02 s)
  _ultimoTempo = agora;

  // Oversampling: média de 4 leituras consecutivas reduz ruído ~2×
  long adcSum = 0;
  for (int i = 0; i < 4; i++) adcSum += analogRead(_pinPot);
  int adc   = (int)(adcSum / 4);
  _posAtual = adcToPos(adc);
  float pos_meas = (float)_posAtual;

  // Supervisor desligou o motor
  if (!_motorLigado) {
    setMotor(0, 0);
    _pwmAtual = 0;
    _aMover   = false;
    _estavel  = true;
    _emZonaEstavel = true;
    return;
  }

  float erro   = (float)_posicaoDesejada - pos_meas;
  int erroAbs  = (int)fabs(erro);

  // Histerese de estabilidade
  if (_emZonaEstavel) {
    if (erroAbs <= ERRO_SAI_ESTAVEL) {
      setMotor(0, 0);
      _pwmAtual      = 0;
      _I_vel         = 0.0f;
      _I_ext         = 0.0f;
      _refVelocidade = 0.0f;
      _velObservador = 0.0f;
      _estavel       = true;
      _aMover        = false;
      return;
    }
    _emZonaEstavel = false;
  }

  if (erroAbs <= ERRO_ENTRA_ESTAVEL) {
    terminarMovimento();
    return;
  }



  // ── Estimativa de velocidade ──────────────────────────────────────────────
  if (_b1 != 0.0f) {
    // Observador de Luenberger activo (parâmetros configurados)
    // xhat(k+1) = A*xhat(k) + B*u(k-1) + L*(y(k) - C*xhat(k))
    float innov = pos_meas - _xhat[0];
    float x0 = _xhat[0] + _b2Ts * _xhat[1]                       + _L[0] * innov;
    float x1 = -_a1 * _xhat[1] - _a2 * _xhat[2] + _b1 * _u_prev + _L[1] * innov;
    float x2 = _xhat[1]                                            + 0.2*_L[2] * innov;

    // xhat[1] é a velocidade que vai ao PI interno como feedback —
    // fisicamente não pode passar muito acima de velRefMax. Margem 2× para
    // acomodar transitórios de arranque do observador.
    // xhat[2] é estado interno; L[2] grande exige margem ampla, senão o
    // clamping distorce a dinâmica do observador.
    float velMax      =   1.0f   * _velRefMax;   // ±37   (feedback ao PI)
    float internalMax = 10.0f * _velRefMax;   // ±1850 (estado interno)
    _xhat[0] = constrain(x0, -1000.0f,    1000.0f);
    _xhat[1] = constrain(x1,   -velMax,    velMax);
    _xhat[2] = constrain(x2, -internalMax, internalMax);
  } else {
    // Fallback: derivada discreta (usar enquanto o observador não está configurado)
    _xhat[1] = (pos_meas - _posMeasOld) / dt;
    _xhat[0] = pos_meas;
    _xhat[2] = _xhat[1];
  }

  // Filtro passa-baixo de 1.ª ordem (≡ Butterworth 1.ª ordem) na velocidade
  // estimada antes de ir ao anel interno. Reduz ruído de medição amplificado
  // pelo observador. Ts=20ms, fc=2Hz, alpha≈0.201.
  _velFiltrada   = _alphaFiltroVel * _xhat[1]
                 + (1.0f - _alphaFiltroVel) * _velFiltrada;
  _velObservador = _velFiltrada;

  // Restrição física: o motor só se move numa direção de cada vez.
  // Se o sinal estimado contradiz o sentido do erro, clamp a zero.
  // Elimina picos do observador que invertem o sinal da velocidade.
  if (erro > 0.0f && _velObservador < 0.0f) _velObservador = 0.0f;
  if (erro < 0.0f && _velObservador > 0.0f) _velObservador = 0.0f;

  // Limitador de taxa: a velocidade estimada não pode mudar mais de
  // velRefMax por amostra (Ts=20ms). Suaviza transições bruscas do
  // observador sem introduzir mais atraso que o LPF.
  float deltaVel = _velObservador - _velObsAnterior;
  if (deltaVel >  _velRefMax) _velObservador = _velObsAnterior + _velRefMax;
  if (deltaVel < -_velRefMax) _velObservador = _velObsAnterior - _velRefMax;
  _velObsAnterior = _velObservador;

  _posMeasOld = pos_meas;

  // ── Anel externo: controlador PI (formulação Åström) ────────────────────
  // posição medida → referência de velocidade
  float v_ext   = _kp_ext * erro + _I_ext;
  float vel_ref = constrain(v_ext, -_velRefMax, _velRefMax);
  _refVelocidade = vel_ref;

  // Anti-windup do anel externo: I += bi*e + ao*(vel_ref_sat - v_ext)
  float bi_ext = _kp_ext * dt / _ti_ext;
  float ao_ext = dt / _ti_ext;
  _I_ext += bi_ext * erro + ao_ext * (vel_ref - v_ext);

  // ── Anel interno: controlador PI (formulação Åström) ─────────────────────
  // velocidade estimada → PWM
  float e_vel = vel_ref - _velObservador;
  float v     = _kp_vel * e_vel + _I_vel;

  // Saturação da saída do PI em ±255
  float u_pi = constrain(v, -255.0f, 255.0f);

  // Anti-windup: I += bi*e + ao*(u_sat - v)
  float bi = _kp_vel * dt / _ti_vel;
  float ao = dt / _ti_vel;
  _I_vel += bi * e_vel + ao * (u_pi - v);

  // Guardar para o observador no próximo ciclo
  _u_prev = u_pi;

  // ── Efeitos do supervisor ─────────────────────────────────────────────────
  float u_sup;
  if (_usarPWMFixo) {
    u_sup = (u_pi >= 0.0f) ? (float)_pwmFixo : -(float)_pwmFixo;
  } else {
    u_sup = _ganhoSupervisor * u_pi;
  }

  // Sentido decidido pelo erro de posição (anel externo) — impede inversões
  // espúrias causadas por transitórios do anel interno / observador.
  // O anel interno PI controla apenas a magnitude do PWM.
  int dir      = (erro > 0.0f) ? 1 : -1;
  int pwmFinal = (int)fabs(u_sup);
  pwmFinal     = constrain(pwmFinal, 0, _pwmMaxSupervisor);

  // Compensação de zona morta: o motor não responde a PWM abaixo de _pwmMin.
  // Comandos pequenos não-nulos são empurrados para esse mínimo para vencer
  // o atrito estático. Não se aplica em modo PWMFixo (escolha explícita do
  // supervisor). O min() salvaguarda pwmMaxSupervisor < _pwmMin.
  if (!_usarPWMFixo && pwmFinal > 0 && pwmFinal < _pwmMin) {
    pwmFinal = min(_pwmMin, _pwmMaxSupervisor);
  }

  if (pwmFinal <= 0) {
    setMotor(0, 0);
    _pwmAtual = 0;
    _aMover   = false;
    _estavel  = false;
    return;
  }

  bool estavaAMover = _aMover;
  _aMover  = true;
  _estavel = false;

  if (!estavaAMover) {
    _novoArranque            = true;
    _tempoInicioMovimentoMs  = millis();
  }

  _pwmAtual = pwmFinal;
  setMotor(dir, _pwmAtual);
}
