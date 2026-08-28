#include "DedoPID.h"

// Construtor
DedoPID::DedoPID(int pinPWMA, int pinAIN1, int pinAIN2, int pinPot, int pinSTBY,
                 int minPos, int maxPos, int numPassos)
  : _pinPWMA(pinPWMA), _pinAIN1(pinAIN1), _pinAIN2(pinAIN2),
    _pinPot(pinPot), _pinSTBY(pinSTBY),
    _minPos(minPos), _maxPos(maxPos), _numPassos(numPassos) {}

// Inicialização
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

void DedoPID::forceStop() {
  digitalWrite(_pinSTBY, LOW);
  analogWrite(_pinPWMA, 0);
  digitalWrite(_pinAIN1, LOW);
  digitalWrite(_pinAIN2, LOW);

  _ativo = false;
  _erroIntegral = 0;
  _pwmAtual = 0;
  _direcaoAtual = 0;
  _aMover = false;
  _estavel = true;
}

void DedoPID::resume() {
  digitalWrite(_pinSTBY, HIGH);
  _ativo = true;
  _ultimoTempo = micros();
}

void DedoPID::desligarMotor() {
  _motorLigado = false;
  setMotor(0, 0);
  _pwmAtual = 0;
  _aMover = false;
}

void DedoPID::ligarMotor() {
  _motorLigado = true;
}

void DedoPID::setPWMMax(int pwmMax) {
  _pwmMaxSupervisor = constrain(pwmMax, 0, PWM_MAX);
}

void DedoPID::ativarPWMFixo(int pwmFixo) {
  _pwmFixo = constrain(pwmFixo, 0, PWM_MAX);
  _usarPWMFixo = true;
}

void DedoPID::desativarPWMFixo() {
  _usarPWMFixo = false;
}

int DedoPID::adcToPos(int adc) {
  return map(adc, _minPos, _maxPos, 0, _numPassos);
}

void DedoPID::setPosicao(int posicaoDesejada) {
  _posicaoDesejada = constrain(posicaoDesejada, 0, _numPassos);
}

void DedoPID::atualizar() {
  atualizarPID();
}

bool DedoPID::houveNovoArranque() {
  bool valor = _novoArranque;
  _novoArranque = false;
  return valor;
}

unsigned long DedoPID::getTempoMovimentoMs() {
  if (!_aMover) return 0;
  return millis() - _tempoInicioMovimentoMs;
}

unsigned long DedoPID::getTempoDesdeArranqueMs() {
  if (_tempoInicioMovimentoMs == 0) return 0;
  return millis() - _tempoInicioMovimentoMs;
}

void DedoPID::setMotor(int dir, int pwmVal) {
  analogWrite(_pinPWMA, pwmVal);

  if (dir == 1) {
    digitalWrite(_pinAIN1, HIGH);
    digitalWrite(_pinAIN2, LOW);
  }
  else if (dir == -1) {
    digitalWrite(_pinAIN1, LOW);
    digitalWrite(_pinAIN2, HIGH);
  }
  else {
    digitalWrite(_pinAIN1, LOW);
    digitalWrite(_pinAIN2, LOW);
  }

  _direcaoAtual = dir;
}

void DedoPID::atualizarPID() {
  if (!_ativo) return;

  unsigned long agora = micros();
  float dt = ((float)(agora - _ultimoTempo)) / 1.0e6;
  if (dt < 0.01) return;

  _ultimoTempo = agora;

  int adc = analogRead(_pinPot);
  _posAtual = adcToPos(adc);

  float erro = _posicaoDesejada - _posAtual;

  // Se o supervisor desligou o motor
  if (!_motorLigado) {
    setMotor(0, 0);
    _pwmAtual = 0;
    _aMover = false;
    _estavel = (abs(erro) < 2);
    return;
  }

  // Se chegou ao alvo
  if (fabs(erro) < 1.0) {
    setMotor(0, 0);
    _pwmAtual = 0;
    _erroIntegral = 0;
    _estavel = true;
    _aMover = false;
    return;
  }

  _erroIntegral += erro * dt;
  _erroIntegral = constrain(_erroIntegral, -50, 50);

  float erroDerivativo = (erro - _ultimoErro) / dt;
  _ultimoErro = erro;

  float saidaPID = _kp * erro + _ki * _erroIntegral + _kd * erroDerivativo;

  int dir = 1;
  if (saidaPID < 0) dir = -1;

  int pwmCalculado = abs(saidaPID);
  pwmCalculado = constrain(pwmCalculado, PWM_MIN, PWM_MAX);

  // Se o supervisor pediu PWM fixo
  if (_usarPWMFixo) {
    pwmCalculado = _pwmFixo;
  }

  // Aplicar limite imposto pelo supervisor
  pwmCalculado = constrain(pwmCalculado, 0, _pwmMaxSupervisor);

  // Se o limite do supervisor for zero, motor desliga
  if (pwmCalculado <= 0) {
    setMotor(0, 0);
    _pwmAtual = 0;
    _aMover = false;
    _estavel = false;
    return;
  }

  bool estavaAMover = _aMover;
  _aMover = true;

  if (!estavaAMover) {
    _novoArranque = true;
    _tempoInicioMovimentoMs = millis();
  }

  _pwmAtual = pwmCalculado;
  setMotor(dir, _pwmAtual);

  _estavel = (abs(erro) < 2);
}

int DedoPID::getPosicaoAtual() {
  return _posAtual;
}

void DedoPID::setGanhos(float kp, float ki, float kd) {
  _kp = kp;
  _ki = ki;
  _kd = kd;
}