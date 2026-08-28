#ifndef DE_DO_PID_H
#define DE_DO_PID_H

#include <Arduino.h>

class DedoPID {
public:
  DedoPID(int pinPWMA, int pinAIN1, int pinAIN2, int pinPot, int pinSTBY,
          int minPos, int maxPos, int numPassos);

  void begin();

  // Define referência
  void setPosicao(int posicaoDesejada);

  // Atualiza o controlo (chamar no loop)
  void atualizar();

  // Estado
  int  getPosicaoAtual();
  int  getPosicaoDesejada() { return _posicaoDesejada; }
  int  getPWMAtual() { return _pwmAtual; }
  int  getDirecaoAtual() { return _direcaoAtual; }   // -1, 0, 1
  bool estaEstavel() { return _estavel; }
  bool estaAMover() { return _aMover; }
  bool isStopped() { return !_ativo; }

  // Evento de arranque de movimento
  bool houveNovoArranque();
  unsigned long getTempoMovimentoMs();
  unsigned long getTempoDesdeArranqueMs();

  // Ajuste de ganhos
  void setGanhos(float kp, float ki, float kd);

  // Controlo direto
  void forceStop();
  void resume();

  // Controlo do supervisor
  void setPWMMax(int pwmMax);
  int  getPWMMax() { return _pwmMaxSupervisor; }

  void ativarPWMFixo(int pwmFixo);
  void desativarPWMFixo();
  bool emPWMFixo() { return _usarPWMFixo; }

  void desligarMotor();
  void ligarMotor();

private:
  // Pinos
  int _pinPWMA, _pinAIN1, _pinAIN2, _pinPot, _pinSTBY;

  // Configuração
  int _minPos, _maxPos, _numPassos;
  int _posicaoDesejada;
  int _mapaCalibracao[51];

  // PID
  float _kp = 2.0, _ki = 0.1, _kd = 0;
  float _erroIntegral = 0;
  float _ultimoErro = 0;
  unsigned long _ultimoTempo = 0;

  // Estado
  int _pwmAtual = 0;
  int _posAtual = 0;
  int _direcaoAtual = 0;   // -1, 0, 1

  bool _estavel = false;
  bool _ativo = true;
  bool _aMover = false;
  bool _novoArranque = false;

  unsigned long _tempoInicioMovimentoMs = 0;

  const int PWM_MIN = 100;
  const int PWM_MAX = 255;

  // Ações do supervisor
  int  _pwmMaxSupervisor = 255;
  bool _usarPWMFixo = false;
  int  _pwmFixo = 0;
  bool _motorLigado = true;

  int adcToPos(int adc);
  void atualizarPID();
  void setMotor(int dir, int pwm);
};

#endif