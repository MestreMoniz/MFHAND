#ifndef SENSOR_CORRENTE_PLACA_H
#define SENSOR_CORRENTE_PLACA_H

#include <Arduino.h>

class SensorCorrentePlaca {
public:
  SensorCorrentePlaca(int pinAnalogico, int numMotores,
                      float correnteLivre, float correnteStall);

  void begin();
  void atualizar();

  void setAtiva(bool ativa);
  void setPWMReferencia(int pwm);

  void setFiltro(float alpha);
  void setRacios(float racioContacto, float racioCargaAlta, float racioSobrecorrente);
  void setTempos(unsigned long ignorarArranqueMs,
                 unsigned long tempoMinContactoMs,
                 unsigned long tempoMinCargaAltaMs,
                 unsigned long tempoMaxAtivaMs);
  void setHisterese(float racioHisterese);
  void usarDeteccaoSlope(bool usar);
  void setSlopeMinimo(float slopeMinimo);

  int   getADCAtual() { return _adcAtual; }
  float getCorrenteAtual() { return _correnteAtual; }
  float getCorrenteFiltrada() { return _correnteFiltrada; }
  float getSlopeCorrente() { return _slopeCorrente; }

  float getLimiarContacto();
  float getLimiarCargaAlta();
  float getLimiarSobrecorrente();

  bool estaAtiva() { return _ativa; }
  bool estaEmIgnorarArranque();
  bool contactoDetetado() { return _contactoDetetado; }
  bool cargaAltaDetetada() { return _cargaAltaDetetada; }
  bool sobrecorrenteDetetada() { return _sobrecorrenteDetetada; }
  bool timeoutDetetado() { return _timeoutDetetado; }

  bool houveNovoContacto();
  bool houveNovaCargaAlta();
  bool houveNovaSobrecorrente();
  bool houveNovoTimeout();

  unsigned long getTempoAtiva();
  unsigned long getTempoAcimaContacto();
  unsigned long getTempoAcimaCargaAlta();

private:
  int _pinAnalogico;
  int _numMotores;

  // calibração da placa
  float _correnteLivre;
  float _correnteStall;

  // conversão ADC -> corrente
  const float _voltsReferencia = 5.0;
  const int _resolucaoADC = 1023;
  const float _offsetSensor = 0.0;
  const float _ampsPorVolt = 0.2;   // Vout = I * 5  =>  I = V * 0.2

  // deteção
  float _alpha = 0.2;
  float _racioContacto = 0.20;
  float _racioCargaAlta = 0.55;
  float _racioSobrecorrente = 0.85;
  float _racioHisterese = 0.08;

  bool  _usarSlope = true;
  float _slopeMinimo = 1.5;

  // tempos
  unsigned long _ignorarArranqueMs = 200;
  unsigned long _tempoMinContactoMs = 25;
  unsigned long _tempoMinCargaAltaMs = 40;
  unsigned long _tempoMaxAtivaMs = 5000;

  // estado externo
  bool _ativa = false;
  int _pwmReferencia = 0;

  // estado interno
  int _adcAtual = 0;
  float _correnteAtual = 0;
  float _correnteFiltrada = 0;
  float _ultimaCorrenteFiltrada = 0;
  float _slopeCorrente = 0;

  unsigned long _tempoInicioAtiva = 0;
  unsigned long _ultimoTempo = 0;
  unsigned long _tempoAcimaContactoInicio = 0;
  unsigned long _tempoAcimaCargaAltaInicio = 0;

  bool _contactoDetetado = false;
  bool _cargaAltaDetetada = false;
  bool _sobrecorrenteDetetada = false;
  bool _timeoutDetetado = false;

  bool _novoContacto = false;
  bool _novaCargaAlta = false;
  bool _novaSobrecorrente = false;
  bool _novoTimeout = false;

  int lerADC();
  float adcParaVolts(int adc);
  float voltsParaCorrente(float volts);
  float calcularLimiar(float racio);
  void atualizarDeteccoes();
  void resetFlags();
};

#endif