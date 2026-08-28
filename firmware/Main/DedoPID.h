#ifndef DE_DO_PID_H
#define DE_DO_PID_H

#include <Arduino.h>

// =============================================================================
// DedoPID — controlo em cascata de um dedo (1 motor DC + 1 potenciómetro).
//
//   anel externo PI (posição → ref. velocidade)
//        └── anel interno PI (velocidade → PWM)
//             └── observador de Luenberger para estimar a velocidade
//
// Ambos os anéis usam a formulação de Åström com anti-windup.
//
// INTERFACE DE SUPERVISÃO (para o ficheiro principal):
//   forceStop()            paragem imediata (STBY=LOW — ver aviso)
//   desligarMotor()        desativa a saída do motor mantendo o anel vivo
//   ligarMotor()           reativa a saída do motor
//   setGanhoSupervisor()   reduz/cancela o esforço de controlo (0..1)
//   ativarPWMFixo()        sobrepõe o controlo com um PWM fixo
//   resume()               retoma após forceStop()
//
// AVISO: forceStop()/resume() actuam no pino STBY. Se vários dedos
// partilharem a mesma linha STBY, estes métodos afetam TODOS esses motores.
// Para parar um único dedo use desligarMotor().
// =============================================================================
class DedoPID {
public:
  DedoPID(int pinPWMA, int pinAIN1, int pinAIN2, int pinPot, int pinSTBY,
          int minPos, int maxPos, int numPassos);

  void begin();

  // Define a referência de posição.
  void setPosicao(int posicaoDesejada);

  // Atualiza o controlo (chamar no loop).
  void atualizar();

  // ── Estado ─────────────────────────────────────────────────────────────────
  int  getPosicaoAtual()          const;
  int  getPosicaoDesejada()       const { return _posicaoDesejada; }
  int  getPWMAtual()              const { return _pwmAtual; }
  int  getDirecaoAtual()          const { return _direcaoAtual; }  // -1, 0, 1
  bool estaEstavel()              const { return _estavel; }
  bool estaAMover()               const { return _aMover; }
  bool isStopped()                const { return !_ativo; }

  // Saídas do controlador em cascata (monitorização / supervisão).
  float getVelocidadeObservador() const { return _velObservador; }
  float getRefVelocidade()        const { return _refVelocidade; }

  // Evento de arranque de movimento.
  bool houveNovoArranque();
  unsigned long getTempoMovimentoMs()     const;
  unsigned long getTempoDesdeArranqueMs() const;

  // ── Configuração ─────────────────────────────────────────────────────────────
  // Ganhos da cascata: PI externo (posição) + PI interno (velocidade).
  void setGanhos(float kp_ext, float ti_ext, float kp_vel, float ti_vel);

  // Saturação da referência de velocidade (saída do anel externo).
  void setVelRefMax(float velRefMax);

  // Parâmetros do observador de Luenberger.
  // a1, a2, b1, b2Ts: coeficientes do modelo estruturado.
  // L0..L2: ganho do observador (calculado com place() no MATLAB).
  void setObserverParams(float a1, float a2, float b1, float b2Ts,
                         float L0, float L1, float L2);

  // ── Controlo direto ──────────────────────────────────────────────────────────
  void forceStop();
  void resume();

  // ── Influência do supervisor ─────────────────────────────────────────────────
  void setPWMMax(int pwmMax);
  int  getPWMMax()                const { return _pwmMaxSupervisor; }

  // Compensação de zona morta: comandos não-nulos abaixo de pwmMin são
  // elevados a pwmMin para garantir que o motor sai do atrito estático.
  void setPWMMin(int pwmMin);
  int  getPWMMin()                const { return _pwmMin; }

  // Escala contínua do esforço de controlo (1.0 = normal, 0.0 = cancelado).
  void  setGanhoSupervisor(float ganho);
  float getGanhoSupervisor()      const { return _ganhoSupervisor; }

  void ativarPWMFixo(int pwmFixo);
  void desativarPWMFixo();
  bool emPWMFixo()                const { return _usarPWMFixo; }

  void desligarMotor();
  void ligarMotor();

private:
  // Pinos
  int _pinPWMA, _pinAIN1, _pinAIN2, _pinPot, _pinSTBY;

  // Configuração
  int _minPos, _maxPos, _numPassos;
  int _posicaoDesejada = 0;

  // Anel externo: controlador PI (posição → ref. velocidade), formulação Åström
  float _kp_ext    = 0.0f;
  float _ti_ext    = 1.0f;  // tempo integral do anel externo
  float _I_ext     = 0.0f;  // estado do integrador externo
  float _velRefMax = 18.5f;

  // Anel interno: controlador PI (velocidade → PWM), formulação Åström
  float _kp_vel = 0.0f;
  float _ti_vel = 1.0f;  // tempo integral
  float _I_vel  = 0.0f;  // estado do integrador

  // Observador de Luenberger
  // estado: [pos_hat, vel_hat, vel_hat_old]
  float _xhat[3]  = {0.0f, 0.0f, 0.0f};
  float _a1       = 0.0f;
  float _a2       = 0.0f;
  float _b1       = 0.0f;
  float _b2Ts     = 0.0f;  // b2 * Ts já multiplicado
  float _L[3]     = {0.0f, 0.0f, 0.0f};
  float _u_prev      = 0.0f;  // ação de controlo anterior (entrada do observador)
  float _posMeasOld  = 0.0f;  // posição anterior (fallback derivada discreta)

  // Filtro passa-baixo de 1.ª ordem na velocidade do observador
  // (equivalente a Butterworth de 1.ª ordem)
  //   fc = 2 Hz, Ts = 0.02 s  →  alpha = Ts / (1/(2*pi*fc) + Ts) ≈ 0.201
  //   (reduzido de 5 Hz para atenuar ruído de ADC amplificado por L[2])
  float _velFiltrada    = 0.0f;
  float _alphaFiltroVel = 0.201f;
  float _velObsAnterior = 0.0f;  // para o limitador de taxa da velocidade

  // Saídas para monitorização
  float _velObservador = 0.0f;  // velocidade filtrada + restringida (PI interno)
  float _refVelocidade = 0.0f;

  // Estado
  int  _pwmAtual     = 0;
  int  _posAtual     = 0;
  int  _direcaoAtual = 0;

  bool _estavel     = false;
  bool _ativo       = true;
  bool _aMover      = false;
  bool _novoArranque = false;

  unsigned long _ultimoTempo            = 0;
  unsigned long _tempoInicioMovimentoMs = 0;

  static const int PWM_MIN = 150;
  static const int PWM_MAX = 255;

  // Influência do supervisor
  int   _pwmMaxSupervisor = 255;
  int   _pwmMin           = 150;   // compensação de zona morta
  float _ganhoSupervisor  = 1.0f;
  bool  _usarPWMFixo      = false;
  int   _pwmFixo          = 0;
  bool  _motorLigado      = true;

  // Histerese de estabilidade
  bool _emZonaEstavel        = false;
  const int ERRO_ENTRA_ESTAVEL = 0;
  const int ERRO_SAI_ESTAVEL   = 2;

  int  adcToPos(int adc);
  void atualizarCascata();
  void setMotor(int dir, int pwm);
  void terminarMovimento();
};

#endif
