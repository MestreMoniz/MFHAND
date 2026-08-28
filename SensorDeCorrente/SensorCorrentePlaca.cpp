#include "SensorCorrentePlaca.h"

SensorCorrentePlaca::SensorCorrentePlaca(int pinAnalogico, int numMotores,
                                         float correnteLivre, float correnteStall)
  : _pinAnalogico(pinAnalogico),
    _numMotores(numMotores),
    _correnteLivre(correnteLivre),
    _correnteStall(correnteStall) {
}

void SensorCorrentePlaca::begin() {
  pinMode(_pinAnalogico, INPUT);

  _adcAtual = lerADC();
  _correnteAtual = voltsParaCorrente(adcParaVolts(_adcAtual));
  _correnteFiltrada = _correnteAtual;
  _ultimaCorrenteFiltrada = _correnteFiltrada;
  _ultimoTempo = millis();
}

void SensorCorrentePlaca::atualizar() {
  unsigned long agora = millis();
  unsigned long dtMs = agora - _ultimoTempo;
  if (dtMs == 0) return;

  _adcAtual = lerADC();
  _correnteAtual = voltsParaCorrente(adcParaVolts(_adcAtual));

  _ultimaCorrenteFiltrada = _correnteFiltrada;
  _correnteFiltrada = (_alpha * _correnteAtual) + ((1.0 - _alpha) * _correnteFiltrada);

  float dt = dtMs / 1000.0;
  if (dt > 0) {
    _slopeCorrente = (_correnteFiltrada - _ultimaCorrenteFiltrada) / dt;
  } else {
    _slopeCorrente = 0;
  }

  atualizarDeteccoes();
  _ultimoTempo = agora;
}

void SensorCorrentePlaca::setAtiva(bool ativa) {
  if (ativa && !_ativa) {
    _ativa = true;
    _tempoInicioAtiva = millis();

    _tempoAcimaContactoInicio = 0;
    _tempoAcimaCargaAltaInicio = 0;

    _contactoDetetado = false;
    _cargaAltaDetetada = false;
    _sobrecorrenteDetetada = false;
    _timeoutDetetado = false;

    resetFlags();
  }
  else if (!ativa && _ativa) {
    _ativa = false;
    _pwmReferencia = 0;

    _tempoAcimaContactoInicio = 0;
    _tempoAcimaCargaAltaInicio = 0;

    _contactoDetetado = false;
    _cargaAltaDetetada = false;
    _sobrecorrenteDetetada = false;
    _timeoutDetetado = false;

    resetFlags();
  }
}

void SensorCorrentePlaca::setPWMReferencia(int pwm) {
  _pwmReferencia = constrain(pwm, 0, 255);
}

void SensorCorrentePlaca::setFiltro(float alpha) {
  if (alpha <= 0) alpha = 0.01;
  if (alpha > 1) alpha = 1.0;
  _alpha = alpha;
}

void SensorCorrentePlaca::setRacios(float racioContacto, float racioCargaAlta, float racioSobrecorrente) {
  _racioContacto = racioContacto;
  _racioCargaAlta = racioCargaAlta;
  _racioSobrecorrente = racioSobrecorrente;
}

void SensorCorrentePlaca::setTempos(unsigned long ignorarArranqueMs,
                                    unsigned long tempoMinContactoMs,
                                    unsigned long tempoMinCargaAltaMs,
                                    unsigned long tempoMaxAtivaMs) {
  _ignorarArranqueMs = ignorarArranqueMs;
  _tempoMinContactoMs = tempoMinContactoMs;
  _tempoMinCargaAltaMs = tempoMinCargaAltaMs;
  _tempoMaxAtivaMs = tempoMaxAtivaMs;
}

void SensorCorrentePlaca::setHisterese(float racioHisterese) {
  _racioHisterese = racioHisterese;
}

void SensorCorrentePlaca::usarDeteccaoSlope(bool usar) {
  _usarSlope = usar;
}

void SensorCorrentePlaca::setSlopeMinimo(float slopeMinimo) {
  _slopeMinimo = slopeMinimo;
}

float SensorCorrentePlaca::getLimiarContacto() {
  return calcularLimiar(_racioContacto);
}

float SensorCorrentePlaca::getLimiarCargaAlta() {
  return calcularLimiar(_racioCargaAlta);
}

float SensorCorrentePlaca::getLimiarSobrecorrente() {
  return calcularLimiar(_racioSobrecorrente);
}

bool SensorCorrentePlaca::estaEmIgnorarArranque() {
  if (!_ativa) return false;
  return (millis() - _tempoInicioAtiva) < _ignorarArranqueMs;
}

bool SensorCorrentePlaca::houveNovoContacto() {
  bool valor = _novoContacto;
  _novoContacto = false;
  return valor;
}

bool SensorCorrentePlaca::houveNovaCargaAlta() {
  bool valor = _novaCargaAlta;
  _novaCargaAlta = false;
  return valor;
}

bool SensorCorrentePlaca::houveNovaSobrecorrente() {
  bool valor = _novaSobrecorrente;
  _novaSobrecorrente = false;
  return valor;
}

bool SensorCorrentePlaca::houveNovoTimeout() {
  bool valor = _novoTimeout;
  _novoTimeout = false;
  return valor;
}

unsigned long SensorCorrentePlaca::getTempoAtiva() {
  if (!_ativa) return 0;
  return millis() - _tempoInicioAtiva;
}

unsigned long SensorCorrentePlaca::getTempoAcimaContacto() {
  if (_tempoAcimaContactoInicio == 0) return 0;
  return millis() - _tempoAcimaContactoInicio;
}

unsigned long SensorCorrentePlaca::getTempoAcimaCargaAlta() {
  if (_tempoAcimaCargaAltaInicio == 0) return 0;
  return millis() - _tempoAcimaCargaAltaInicio;
}

int SensorCorrentePlaca::lerADC() {
  return analogRead(_pinAnalogico);
}

float SensorCorrentePlaca::adcParaVolts(int adc) {
  return (adc * _voltsReferencia) / _resolucaoADC;
}

float SensorCorrentePlaca::voltsParaCorrente(float volts) {
  float corrente = (volts - _offsetSensor) * _ampsPorVolt;
  if (corrente < 0) corrente = 0;
  return corrente;
}

float SensorCorrentePlaca::calcularLimiar(float racio) {
  float span = _correnteStall - _correnteLivre;
  if (span < 0) span = 0;

  float limiar = _correnteLivre + (racio * span);

  // compensação simples pelo PWM
  float pwmNorm = _pwmReferencia / 255.0;
  limiar += 0.10 * span * pwmNorm;

  return limiar;
}

void SensorCorrentePlaca::atualizarDeteccoes() {
  if (!_ativa) return;

  unsigned long agora = millis();

  if ((agora - _tempoInicioAtiva) >= _tempoMaxAtivaMs) {
    if (!_timeoutDetetado) {
      _timeoutDetetado = true;
      _novoTimeout = true;
    }
  }

  if (estaEmIgnorarArranque()) return;

  float limiarContacto = getLimiarContacto();
  float limiarCargaAlta = getLimiarCargaAlta();
  float limiarSobrecorrente = getLimiarSobrecorrente();

  float histerese = (_correnteStall - _correnteLivre) * _racioHisterese;
  bool slopeValido = (!_usarSlope || _slopeCorrente >= _slopeMinimo);

  // contacto
  if (_correnteFiltrada >= limiarContacto) {
    if (_tempoAcimaContactoInicio == 0) {
      _tempoAcimaContactoInicio = agora;
    }
    else if (!_contactoDetetado && (agora - _tempoAcimaContactoInicio >= _tempoMinContactoMs)) {
      if (slopeValido || _correnteFiltrada >= (limiarContacto + histerese)) {
        _contactoDetetado = true;
        _novoContacto = true;
      }
    }
  }
  else if (_correnteFiltrada < (limiarContacto - histerese)) {
    _tempoAcimaContactoInicio = 0;
    _contactoDetetado = false;
  }

  // carga alta
  if (_correnteFiltrada >= limiarCargaAlta) {
    if (_tempoAcimaCargaAltaInicio == 0) {
      _tempoAcimaCargaAltaInicio = agora;
    }
    else if (!_cargaAltaDetetada && (agora - _tempoAcimaCargaAltaInicio >= _tempoMinCargaAltaMs)) {
      _cargaAltaDetetada = true;
      _novaCargaAlta = true;
    }
  }
  else if (_correnteFiltrada < (limiarCargaAlta - histerese)) {
    _tempoAcimaCargaAltaInicio = 0;
    _cargaAltaDetetada = false;
  }

  // sobrecorrente
  if (_correnteFiltrada >= limiarSobrecorrente) {
    if (!_sobrecorrenteDetetada) {
      _sobrecorrenteDetetada = true;
      _novaSobrecorrente = true;
    }
  }
  else if (_correnteFiltrada < (limiarSobrecorrente - histerese)) {
    _sobrecorrenteDetetada = false;
  }
}

void SensorCorrentePlaca::resetFlags() {
  _novoContacto = false;
  _novaCargaAlta = false;
  _novaSobrecorrente = false;
  _novoTimeout = false;
}