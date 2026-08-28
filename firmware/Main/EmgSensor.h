#ifndef EMG_SENSOR_H
#define EMG_SENSOR_H

#include <Arduino.h>

static const uint8_t EMG_MAX_WINDOWS = 8;

enum class EmgState : uint8_t {
  WAITING_FOR_CONTRACTION_START,
  COLLECTING_WINDOWS,
  SEQUENCE_READY,
  COOLDOWN
};

enum class EmgWindowClass : uint8_t {
  CLASS_1 = 1,
  CLASS_2 = 2,
  CLASS_3 = 3
};

// Resultado de cada update(). Reúne a transição de estado e todas as
// flags de diagnóstico que o supervisor precisa de monitorizar.
struct EmgUpdateResult {
  bool stateChanged = false;
  EmgState previousState = EmgState::WAITING_FOR_CONTRACTION_START;
  EmgState state = EmgState::WAITING_FOR_CONTRACTION_START;

  // Sequência válida disponível neste update.
  bool hasNewSequence = false;
  uint8_t sequence[EMG_MAX_WINDOWS] = {0};
  float windowMeans[EMG_MAX_WINDOWS] = {0.0f};
  uint8_t sequenceLength = 0;

  // Diagnóstico.
  bool acquisitionInProgress = false;  // a recolher janelas
  bool acquisitionTimeout = false;     // recolha abortada por exceder o tempo
  bool invalidMeasurement = false;     // amostra fora da faixa plausível / NaN
  bool sensorFault = false;            // medições inválidas persistentes
};

class EmgSensor {
public:
  EmgSensor(int pinEMG, unsigned long windowMs = 300, uint8_t numWindows = 4);

  void begin();

  // Reinicia apenas o runtime; mantém configuração e limiares.
  void resetAll();
  void resetRuntime();

  // Configuração principal.
  void setWindowMs(unsigned long windowMs);
  void setNumWindows(uint8_t numWindows);
  void setContractionStartHoldMs(unsigned long contractionStartHoldMs);
  void setCooldownMs(unsigned long cooldownMs);

  // Limiar de classificação.
  void setThresholds(float lowThreshold, float highThreshold);
  void clearThresholds();
  bool hasThresholds() const;

  // Opcional: limiar específico para trigger de início.
  void setStartThreshold(float startThreshold);
  void useLowThresholdAsStartThreshold();

  // Monitorização de saúde do sinal.
  // Faixa plausível: amostras fora de [minValid, maxValid] são inválidas.
  void setPlausibleRange(float minValid, float maxValid);
  void clearPlausibleRange();
  bool hasPlausibleRange() const { return _plausibleRangeConfigured; }
  // Tempo de medições inválidas contínuas até declarar falha (0 = desativado).
  void setSensorFaultMs(unsigned long faultMs);
  // Tempo máximo de uma recolha antes de a abortar (0 = desativado).
  void setAcquisitionTimeoutMs(unsigned long timeoutMs);

  EmgUpdateResult update(float sample, unsigned long nowMs);
  EmgUpdateResult update(float sample);
  EmgUpdateResult update(unsigned long nowMs);
  EmgUpdateResult update();

  bool acceptSequence(unsigned long nowMs);
  bool acceptSequence();
  void discardSequence();

  static uint8_t sumSequence(const uint8_t* sequence, uint8_t length);

  int getPinEMG() const { return _pinEMG; }
  unsigned long getWindowMs() const { return _windowMs; }
  uint8_t getNumWindows() const { return _numWindows; }
  unsigned long getContractionStartHoldMs() const { return _contractionStartHoldMs; }
  unsigned long getCooldownMs() const { return _cooldownMs; }
  unsigned long getSensorFaultMs() const { return _sensorFaultMs; }
  unsigned long getAcquisitionTimeoutMs() const { return _acquisitionTimeoutMs; }

  EmgState getState() const { return _state; }
  bool hasPendingSequence() const { return _pendingSequenceAvailable; }
  bool hasSensorFault() const { return _sensorFault; }
  bool isAcquiring() const { return _state == EmgState::COLLECTING_WINDOWS; }

  float getLowThreshold() const { return _lowThreshold; }
  float getHighThreshold() const { return _highThreshold; }
  float getContractionStartThreshold() const;

  const uint8_t* getPendingSequence() const { return _pendingSequence; }
  const float* getPendingWindowMeans() const { return _pendingWindowMeans; }
  uint8_t getPendingSequenceLength() const { return _pendingSequenceLength; }

  // Debug / monitorização.
  float getCurrentWindowMean() const;
  uint16_t getCurrentWindowSampleCount() const { return _windowSampleCount; }
  float getLastClosedWindowMean() const { return _lastClosedWindowMean; }
  uint8_t getLastClosedWindowClass() const { return _lastClosedWindowClass; }

private:
  void setState(EmgState newState, EmgUpdateResult& result);

  void clearWindowAccumulator();
  void startWindow(unsigned long nowMs);
  void addSampleToWindow(float sample);
  bool tryCloseWindow(unsigned long nowMs, float& outWindowMean);

  void clearCurrentSequence();
  void clearPendingSequence();
  void resetTriggerDetection();

  uint8_t classifyWindow(float windowMean) const;
  float resolveStartThreshold() const;

  void evaluateMeasurementHealth(float sample, unsigned long nowMs,
                                 bool& invalid, bool& fault);
  void beginCollection(float sample, unsigned long nowMs, EmgUpdateResult& result);
  void abortAcquisition(EmgUpdateResult& result);

  EmgUpdateResult processWaitingSample(float sample, unsigned long nowMs);
  EmgUpdateResult processCollectingSample(float sample, unsigned long nowMs);
  EmgUpdateResult processCooldownSample(unsigned long nowMs);

  int lerAmostra();

private:
  int _pinEMG;

  // Configuração principal.
  unsigned long _windowMs;
  uint8_t _numWindows;
  unsigned long _contractionStartHoldMs = 40;
  unsigned long _cooldownMs = 1000;

  // Limiar de classificação.
  bool _thresholdsConfigured = false;
  float _lowThreshold = 0.0f;
  float _highThreshold = 0.0f;

  // Opcional: limiar dedicado para o trigger de arranque.
  bool _customStartThresholdConfigured = false;
  float _startThreshold = 0.0f;

  // Monitorização de saúde do sinal.
  bool _plausibleRangeConfigured = false;
  float _minValid = 0.0f;
  float _maxValid = 0.0f;
  unsigned long _sensorFaultMs = 0;       // 0 = desativado
  bool _sensorFault = false;
  bool _invalidActive = false;
  unsigned long _invalidStartMs = 0;

  // Timeout de aquisição.
  unsigned long _acquisitionTimeoutMs = 0;  // 0 = desativado
  unsigned long _collectionStartMs = 0;

  // Estado global.
  EmgState _state = EmgState::WAITING_FOR_CONTRACTION_START;

  // Janela atual.
  bool _windowActive = false;
  unsigned long _windowStartMs = 0;
  float _windowSum = 0.0f;
  uint16_t _windowSampleCount = 0;

  // Debug da última janela fechada.
  float _lastClosedWindowMean = 0.0f;
  uint8_t _lastClosedWindowClass = 0;

  // Deteção do início da contração.
  bool _triggerCandidateActive = false;
  unsigned long _triggerStartMs = 0;

  // Sequência em construção.
  uint8_t _currentSequence[EMG_MAX_WINDOWS] = {0};
  float _currentWindowMeans[EMG_MAX_WINDOWS] = {0.0f};
  uint8_t _currentSequenceLength = 0;

  // Sequência pronta para o ficheiro principal.
  bool _pendingSequenceAvailable = false;
  uint8_t _pendingSequence[EMG_MAX_WINDOWS] = {0};
  float _pendingWindowMeans[EMG_MAX_WINDOWS] = {0.0f};
  uint8_t _pendingSequenceLength = 0;

  // Cooldown.
  unsigned long _cooldownStartMs = 0;
};

#endif  // EMG_SENSOR_H
