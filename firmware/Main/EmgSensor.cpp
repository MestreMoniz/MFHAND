#include "EmgSensor.h"
#include <string.h>
#include <math.h>

EmgSensor::EmgSensor(int pinEMG, unsigned long windowMs, uint8_t numWindows)
  : _pinEMG(pinEMG) {
  _windowMs = windowMs;
  _numWindows = (numWindows < 1) ? 1 :
                (numWindows > EMG_MAX_WINDOWS ? EMG_MAX_WINDOWS : numWindows);
  resetAll();
}

void EmgSensor::begin() {
  pinMode(_pinEMG, INPUT);
}

// ─── Acumulador de janela ──────────────────────────────────────────────────────

void EmgSensor::clearWindowAccumulator() {
  _windowActive = false;
  _windowStartMs = 0;
  _windowSum = 0.0f;
  _windowSampleCount = 0;
}

void EmgSensor::startWindow(unsigned long nowMs) {
  _windowActive = true;
  _windowStartMs = nowMs;
  _windowSum = 0.0f;
  _windowSampleCount = 0;
}

void EmgSensor::addSampleToWindow(float sample) {
  _windowSum += sample;
  _windowSampleCount++;
}

bool EmgSensor::tryCloseWindow(unsigned long nowMs, float& outWindowMean) {
  if (!_windowActive) {
    return false;
  }

  if ((nowMs - _windowStartMs) < _windowMs) {
    return false;
  }

  if (_windowSampleCount == 0) {
    clearWindowAccumulator();
    return false;
  }

  outWindowMean = _windowSum / (float)_windowSampleCount;
  clearWindowAccumulator();
  return true;
}

// ─── Sequências ────────────────────────────────────────────────────────────────

void EmgSensor::clearCurrentSequence() {
  memset(_currentSequence, 0, sizeof(_currentSequence));
  memset(_currentWindowMeans, 0, sizeof(_currentWindowMeans));
  _currentSequenceLength = 0;
}

void EmgSensor::clearPendingSequence() {
  _pendingSequenceAvailable = false;
  memset(_pendingSequence, 0, sizeof(_pendingSequence));
  memset(_pendingWindowMeans, 0, sizeof(_pendingWindowMeans));
  _pendingSequenceLength = 0;
}

void EmgSensor::resetTriggerDetection() {
  _triggerCandidateActive = false;
  _triggerStartMs = 0;
}

void EmgSensor::setState(EmgState newState, EmgUpdateResult& result) {
  if (_state != newState) {
    result.stateChanged = true;
    result.previousState = _state;
    _state = newState;
  }
  result.state = _state;
}

// ─── Reset / configuração ──────────────────────────────────────────────────────

void EmgSensor::resetAll() {
  clearWindowAccumulator();
  clearCurrentSequence();
  clearPendingSequence();
  resetTriggerDetection();

  _cooldownStartMs = 0;
  _lastClosedWindowMean = 0.0f;
  _lastClosedWindowClass = 0;

  _sensorFault = false;
  _invalidActive = false;
  _invalidStartMs = 0;
  _collectionStartMs = 0;

  _state = EmgState::WAITING_FOR_CONTRACTION_START;
}

void EmgSensor::resetRuntime() {
  resetAll();
}

void EmgSensor::setWindowMs(unsigned long windowMs) {
  if (windowMs < 1) {
    windowMs = 1;
  }
  _windowMs = windowMs;
}

void EmgSensor::setNumWindows(uint8_t numWindows) {
  if (numWindows < 1) {
    numWindows = 1;
  }
  if (numWindows > EMG_MAX_WINDOWS) {
    numWindows = EMG_MAX_WINDOWS;
  }
  _numWindows = numWindows;
}

void EmgSensor::setContractionStartHoldMs(unsigned long contractionStartHoldMs) {
  _contractionStartHoldMs = contractionStartHoldMs;
}

void EmgSensor::setCooldownMs(unsigned long cooldownMs) {
  _cooldownMs = cooldownMs;
}

void EmgSensor::setThresholds(float lowThreshold, float highThreshold) {
  if (lowThreshold > highThreshold) {
    float temp = lowThreshold;
    lowThreshold = highThreshold;
    highThreshold = temp;
  }

  _lowThreshold = lowThreshold;
  _highThreshold = highThreshold;
  _thresholdsConfigured = true;

  if (!_customStartThresholdConfigured) {
    _startThreshold = _lowThreshold;
  }
}

void EmgSensor::clearThresholds() {
  _thresholdsConfigured = false;
  _lowThreshold = 0.0f;
  _highThreshold = 0.0f;
  _customStartThresholdConfigured = false;
  _startThreshold = 0.0f;
}

bool EmgSensor::hasThresholds() const {
  return _thresholdsConfigured;
}

void EmgSensor::setStartThreshold(float startThreshold) {
  _startThreshold = startThreshold;
  _customStartThresholdConfigured = true;
}

void EmgSensor::useLowThresholdAsStartThreshold() {
  _customStartThresholdConfigured = false;
  _startThreshold = _lowThreshold;
}

void EmgSensor::setPlausibleRange(float minValid, float maxValid) {
  if (minValid > maxValid) {
    float temp = minValid;
    minValid = maxValid;
    maxValid = temp;
  }
  _minValid = minValid;
  _maxValid = maxValid;
  _plausibleRangeConfigured = true;
}

void EmgSensor::clearPlausibleRange() {
  _plausibleRangeConfigured = false;
  _minValid = 0.0f;
  _maxValid = 0.0f;
  _invalidActive = false;
  _sensorFault = false;
}

void EmgSensor::setSensorFaultMs(unsigned long faultMs) {
  _sensorFaultMs = faultMs;
}

void EmgSensor::setAcquisitionTimeoutMs(unsigned long timeoutMs) {
  _acquisitionTimeoutMs = timeoutMs;
}

float EmgSensor::resolveStartThreshold() const {
  if (_customStartThresholdConfigured) {
    return _startThreshold;
  }
  return _lowThreshold;
}

float EmgSensor::getContractionStartThreshold() const {
  return resolveStartThreshold();
}

uint8_t EmgSensor::classifyWindow(float windowMean) const {
  if (windowMean < _lowThreshold) {
    return (uint8_t)EmgWindowClass::CLASS_1;
  }

  if (windowMean <= _highThreshold) {
    return (uint8_t)EmgWindowClass::CLASS_2;
  }

  return (uint8_t)EmgWindowClass::CLASS_3;
}

// ─── Saúde do sinal ────────────────────────────────────────────────────────────

void EmgSensor::evaluateMeasurementHealth(float sample, unsigned long nowMs,
                                          bool& invalid, bool& fault) {
  invalid = isnan(sample);
  if (!invalid && _plausibleRangeConfigured) {
    invalid = (sample < _minValid) || (sample > _maxValid);
  }

  if (invalid) {
    if (!_invalidActive) {
      _invalidActive = true;
      _invalidStartMs = nowMs;
    }
    if (_sensorFaultMs > 0 && (nowMs - _invalidStartMs) >= _sensorFaultMs) {
      _sensorFault = true;
    }
  } else {
    _invalidActive = false;
    _sensorFault = false;
  }

  fault = _sensorFault;
}

// ─── Transições de aquisição ───────────────────────────────────────────────────

void EmgSensor::beginCollection(float sample, unsigned long nowMs,
                                EmgUpdateResult& result) {
  clearCurrentSequence();
  clearWindowAccumulator();
  resetTriggerDetection();

  _collectionStartMs = nowMs;
  setState(EmgState::COLLECTING_WINDOWS, result);

  startWindow(nowMs);
  addSampleToWindow(sample);
}

void EmgSensor::abortAcquisition(EmgUpdateResult& result) {
  clearCurrentSequence();
  clearPendingSequence();
  clearWindowAccumulator();
  resetTriggerDetection();
  setState(EmgState::WAITING_FOR_CONTRACTION_START, result);
}

// ─── Processadores por estado ──────────────────────────────────────────────────

EmgUpdateResult EmgSensor::processWaitingSample(float sample, unsigned long nowMs) {
  EmgUpdateResult result;
  result.previousState = _state;
  result.state = _state;

  if (!_thresholdsConfigured) {
    return result;
  }

  const float triggerThreshold = resolveStartThreshold();

  if (sample >= triggerThreshold) {
    if (!_triggerCandidateActive) {
      _triggerCandidateActive = true;
      _triggerStartMs = nowMs;

      if (_contractionStartHoldMs == 0) {
        beginCollection(sample, nowMs, result);
      }
    } else if ((nowMs - _triggerStartMs) >= _contractionStartHoldMs) {
      beginCollection(sample, nowMs, result);
    }
  } else {
    resetTriggerDetection();
  }

  result.state = _state;
  return result;
}

EmgUpdateResult EmgSensor::processCollectingSample(float sample, unsigned long nowMs) {
  EmgUpdateResult result;
  result.previousState = _state;
  result.state = _state;

  if (!_windowActive) {
    startWindow(nowMs);
  }

  float windowMean = 0.0f;
  if (tryCloseWindow(nowMs, windowMean)) {
    _lastClosedWindowMean = windowMean;

    if (_currentSequenceLength < _numWindows) {
      uint8_t windowClass = classifyWindow(windowMean);
      _lastClosedWindowClass = windowClass;

      _currentSequence[_currentSequenceLength] = windowClass;
      _currentWindowMeans[_currentSequenceLength] = windowMean;
      _currentSequenceLength++;
    }

    if (_currentSequenceLength >= _numWindows) {
      memcpy(_pendingSequence, _currentSequence, _numWindows * sizeof(uint8_t));
      memcpy(_pendingWindowMeans, _currentWindowMeans, _numWindows * sizeof(float));
      _pendingSequenceLength = _currentSequenceLength;
      _pendingSequenceAvailable = true;

      result.hasNewSequence = true;
      result.sequenceLength = _pendingSequenceLength;
      memcpy(result.sequence, _pendingSequence, _pendingSequenceLength * sizeof(uint8_t));
      memcpy(result.windowMeans, _pendingWindowMeans, _pendingSequenceLength * sizeof(float));

      clearCurrentSequence();
      clearWindowAccumulator();
      resetTriggerDetection();

      setState(EmgState::SEQUENCE_READY, result);
      result.state = _state;
      return result;
    }

    startWindow(nowMs);
  }

  addSampleToWindow(sample);

  result.state = _state;
  return result;
}

EmgUpdateResult EmgSensor::processCooldownSample(unsigned long nowMs) {
  EmgUpdateResult result;
  result.previousState = _state;
  result.state = _state;

  if ((nowMs - _cooldownStartMs) >= _cooldownMs) {
    clearWindowAccumulator();
    clearCurrentSequence();
    resetTriggerDetection();
    setState(EmgState::WAITING_FOR_CONTRACTION_START, result);
  }

  result.state = _state;
  return result;
}

// ─── update() ──────────────────────────────────────────────────────────────────

EmgUpdateResult EmgSensor::update(float sample, unsigned long nowMs) {
  // 1) Saúde da medição (independente do estado).
  bool invalid = false;
  bool fault = false;
  evaluateMeasurementHealth(sample, nowMs, invalid, fault);

  // 2) Falha de sensor: aborta qualquer recolha em curso e não classifica.
  if (fault) {
    EmgUpdateResult result;
    result.previousState = _state;
    result.state = _state;
    if (_state == EmgState::COLLECTING_WINDOWS ||
        _state == EmgState::SEQUENCE_READY) {
      abortAcquisition(result);
    }
    result.invalidMeasurement = invalid;
    result.sensorFault = true;
    result.acquisitionInProgress = false;
    return result;
  }

  // 3) Despacho normal por estado.
  EmgUpdateResult result;
  switch (_state) {
    case EmgState::WAITING_FOR_CONTRACTION_START:
      result = processWaitingSample(sample, nowMs);
      break;

    case EmgState::COLLECTING_WINDOWS:
      result = processCollectingSample(sample, nowMs);
      break;

    case EmgState::COOLDOWN:
      result = processCooldownSample(nowMs);
      break;

    case EmgState::SEQUENCE_READY:
    default:
      result.previousState = _state;
      result.state = _state;
      break;
  }

  // 4) Timeout de aquisição: recolha iniciada mas não concluída a tempo.
  if (_state == EmgState::COLLECTING_WINDOWS &&
      _acquisitionTimeoutMs > 0 &&
      (nowMs - _collectionStartMs) >= _acquisitionTimeoutMs) {
    abortAcquisition(result);
    result.acquisitionTimeout = true;
  }

  result.invalidMeasurement = invalid;
  result.sensorFault = false;
  result.acquisitionInProgress = (_state == EmgState::COLLECTING_WINDOWS);
  return result;
}

EmgUpdateResult EmgSensor::update(float sample) {
  return update(sample, millis());
}

EmgUpdateResult EmgSensor::update(unsigned long nowMs) {
  return update((float)lerAmostra(), nowMs);
}

EmgUpdateResult EmgSensor::update() {
  return update((float)lerAmostra(), millis());
}

// ─── Consumo de sequência ──────────────────────────────────────────────────────

bool EmgSensor::acceptSequence(unsigned long nowMs) {
  if (_state != EmgState::SEQUENCE_READY || !_pendingSequenceAvailable) {
    return false;
  }

  clearPendingSequence();
  clearWindowAccumulator();
  clearCurrentSequence();
  resetTriggerDetection();

  _cooldownStartMs = nowMs;
  _state = EmgState::COOLDOWN;
  return true;
}

bool EmgSensor::acceptSequence() {
  return acceptSequence(millis());
}

void EmgSensor::discardSequence() {
  if (_state != EmgState::SEQUENCE_READY) {
    return;
  }

  clearPendingSequence();
  clearWindowAccumulator();
  clearCurrentSequence();
  resetTriggerDetection();
  _state = EmgState::WAITING_FOR_CONTRACTION_START;
}

// ─── Auxiliares ────────────────────────────────────────────────────────────────

uint8_t EmgSensor::sumSequence(const uint8_t* sequence, uint8_t length) {
  if (sequence == nullptr) {
    return 0;
  }

  uint8_t sum = 0;
  for (uint8_t i = 0; i < length; ++i) {
    sum += sequence[i];
  }
  return sum;
}

float EmgSensor::getCurrentWindowMean() const {
  if (_windowSampleCount == 0) {
    return 0.0f;
  }

  return _windowSum / (float)_windowSampleCount;
}

int EmgSensor::lerAmostra() {
  return analogRead(_pinEMG);
}
