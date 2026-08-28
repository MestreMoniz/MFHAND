#include "DedoPID.h"
#include "SensorCorrentePlaca.h"

// =====================================================
// CONFIGURACAO
// =====================================================
DedoPID dedo(5, 7, 6, A0, 8, 0, 1000, 50);
SensorCorrentePlaca correntePlaca(A2, 2, 0.20, 0.90);

// =====================================================
// ESCOLHER TESTE
// 1 -> [0,22,0,22] com PWM fixo 100
// 2 -> [0,22,0,22] com PWM fixo diferente
// 3 -> abrir, esperar 5s, fechar sobre objeto mole
// 4 -> abrir, esperar 5s, fechar sobre objeto rigido
// =====================================================
int TESTE = 1;

// =====================================================
// PARAMETROS DOS TESTES
// =====================================================
const int posAberta = 0;
const int posFechada = 22;

const int pwmTeste1 = 100;
const int pwmTeste2 = 140;

const unsigned long tempoEsperaObjetoMs = 5000;
const unsigned long intervaloCSVms = 50;

// Testes 1 e 2
int referenciasSequencia[] = {0, 22, 0, 22};
const int numReferenciasSequencia = sizeof(referenciasSequencia) / sizeof(referenciasSequencia[0]);
int idxReferencia = 0;
int refAtual = 0;
unsigned long tempoUltimaReferencia = 0;
const unsigned long intervaloEntreReferenciasMs = 5000;

// Testes 3 e 4
enum EstadoTesteObjeto {
  ESTADO_ABRIR = 0,
  ESTADO_ESPERAR,
  ESTADO_FECHAR
};

EstadoTesteObjeto estadoObjeto = ESTADO_ABRIR;
unsigned long tempoEstadoObjeto = 0;

// CSV
unsigned long ultimoCSV = 0;

// Estado da placa
bool ultimoEstadoAtiva = false;

// Flags locais
bool flagNovoArranque = false;
bool flagNovoContacto = false;
bool flagNovaCargaAlta = false;
bool flagNovaSobrecorrente = false;
bool flagNovoTimeout = false;

// =====================================================
// SETUP
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  dedo.begin();
  dedo.ligarMotor();
  dedo.setPWMMax(255);
  dedo.desativarPWMFixo();

  correntePlaca.begin();
  correntePlaca.setFiltro(0.2);
  correntePlaca.setRacios(0.20, 0.55, 0.85);
  correntePlaca.setTempos(200, 25, 40, 5000);
  correntePlaca.setHisterese(0.08);
  correntePlaca.usarDeteccaoSlope(true);
  correntePlaca.setSlopeMinimo(1.5);



  if (TESTE == 1) {
    Serial.println("# TESTE 1: referencias [0,22,0,22] com PWM fixo = 100");
    dedo.ativarPWMFixo(pwmTeste1);
    dedo.setPWMMax(255);
    refAtual = referenciasSequencia[0];
    imprimirCabecalhoTeste12();
  }
  else if (TESTE == 2) {
    Serial.println("# TESTE 2: referencias [0,22,0,22] com PWM fixo diferente");
    dedo.ativarPWMFixo(pwmTeste2);
    dedo.setPWMMax(255);
    refAtual = referenciasSequencia[0];
    imprimirCabecalhoTeste12();
  }
  else if (TESTE == 3) {
    Serial.println("# TESTE 3: abrir, esperar 5s, fechar sobre objeto mole");
    dedo.desativarPWMFixo();
    dedo.setPWMMax(255);
    estadoObjeto = ESTADO_ABRIR;
    refAtual = posAberta;
    tempoEstadoObjeto = millis();
    imprimirCabecalhoTeste34();
  }
  else if (TESTE == 4) {
    Serial.println("# TESTE 4: abrir, esperar 5s, fechar sobre objeto rigido");
    dedo.desativarPWMFixo();
    dedo.setPWMMax(255);
    estadoObjeto = ESTADO_ABRIR;
    refAtual = posAberta;
    tempoEstadoObjeto = millis();
    imprimirCabecalhoTeste34();
  }

   Serial.println("# ==================================================");
  Serial.println("# TESTE INTEGRADO DedoPID + SensorCorrentePlaca");
  Serial.println("# ==================================================");
}


// =====================================================
// LOOP
// =====================================================
void loop() {
  limparFlagsLocais();

  if (TESTE == 1 || TESTE == 2) {
    executarTesteSequencia();
  }
  else if (TESTE == 3 || TESTE == 4) {
    executarTesteObjeto();
  }

  dedo.setPosicao(refAtual);
  dedo.atualizar();

  flagNovoArranque = dedo.houveNovoArranque();

  bool placaAtiva = dedo.estaAMover();
  int pwmReferencia = dedo.getPWMAtual();

  if (placaAtiva != ultimoEstadoAtiva) {
    correntePlaca.setAtiva(placaAtiva);
    ultimoEstadoAtiva = placaAtiva;
  }

  correntePlaca.setPWMReferencia(pwmReferencia);
  correntePlaca.atualizar();

  recolherEventos();

  if (millis() - ultimoCSV >= intervaloCSVms) {
    ultimoCSV = millis();

    if (TESTE == 1 || TESTE == 2) {
      imprimirLinhaTeste12();
    } else {
      imprimirLinhaTeste34();
    }
  }
}

// =====================================================
// TESTES 1 E 2
// =====================================================
void executarTesteSequencia() {
  unsigned long agora = millis();

  if (agora - tempoUltimaReferencia >= intervaloEntreReferenciasMs) {
    refAtual = referenciasSequencia[idxReferencia];

    Serial.print("# REFERENCIA=");
    Serial.println(refAtual);

    idxReferencia++;
    if (idxReferencia >= numReferenciasSequencia) {
      idxReferencia = 0;
    }

    tempoUltimaReferencia = agora;
  }
}

// =====================================================
// TESTES 3 E 4
// =====================================================
void executarTesteObjeto() {
  unsigned long agora = millis();

  if (estadoObjeto == ESTADO_ABRIR) {
    refAtual = posAberta;

    if (dedo.estaEstavel()) {
      estadoObjeto = ESTADO_ESPERAR;
      tempoEstadoObjeto = agora;
      Serial.println("# ESTADO=ESPERAR_5S");
    }
  }
  else if (estadoObjeto == ESTADO_ESPERAR) {
    refAtual = posAberta;

    if (agora - tempoEstadoObjeto >= tempoEsperaObjetoMs) {
      estadoObjeto = ESTADO_FECHAR;
      refAtual = posFechada;

      if (TESTE == 3) {
        Serial.println("# ESTADO=FECHAR_OBJETO_MOLE");
      } else {
        Serial.println("# ESTADO=FECHAR_OBJETO_RIGIDO");
      }
    }
  }
  else if (estadoObjeto == ESTADO_FECHAR) {
    refAtual = posFechada;
  }
}

// =====================================================
// EVENTOS
// =====================================================
void recolherEventos() {
  if (flagNovoArranque) {
    Serial.println("# EVENTO: NOVO_ARRANQUE_DEDO");
  }

  if (correntePlaca.houveNovoContacto()) {
    flagNovoContacto = true;
    Serial.println("# EVENTO: NOVO_CONTACTO");
  }

  if (correntePlaca.houveNovaCargaAlta()) {
    flagNovaCargaAlta = true;
    Serial.println("# EVENTO: NOVA_CARGA_ALTA");
  }

  if (correntePlaca.houveNovaSobrecorrente()) {
    flagNovaSobrecorrente = true;
    Serial.println("# EVENTO: NOVA_SOBRECORRENTE");
  }

  if (correntePlaca.houveNovoTimeout()) {
    flagNovoTimeout = true;
    Serial.println("# EVENTO: NOVO_TIMEOUT");
  }
}

// =====================================================
// CABECALHOS CSV
// =====================================================
void imprimirCabecalhoTeste12() {
  Serial.println("tempo_ms,ref_pos,pos_meas,pwm,direcao,adc_raw,i_filtrada");
}

void imprimirCabecalhoTeste34() {
  Serial.println("tempo_ms,ref_pos,pos_meas,pwm,direcao,adc_raw,i_corrente,i_filtrada,slope_corrente,contacto,carga_alta,sobrecorrente,timeout,novo_contacto,nova_carga_alta,nova_sobrecorrente,novo_timeout,novo_arranque");
}

// =====================================================
// LINHAS CSV
// =====================================================
void imprimirLinhaTeste12() {
  String linha = "";

  linha += String(millis());
  linha += ",";
  linha += String(refAtual);
  linha += ",";
  linha += String(dedo.getPosicaoAtual());
  linha += ",";
  linha += String(dedo.getPWMAtual());
  linha += ",";
  linha += String(dedo.getDirecaoAtual());
  linha += ",";
  linha += String(correntePlaca.getADCAtual());
  linha += ",";
  linha += String(correntePlaca.getCorrenteFiltrada(), 4);

  Serial.println(linha);
}

void imprimirLinhaTeste34() {
  String linha = "";

  linha += String(millis());
  linha += ",";
  linha += String(refAtual);
  linha += ",";
  linha += String(dedo.getPosicaoAtual());
  linha += ",";
  linha += String(dedo.getPWMAtual());
  linha += ",";
  linha += String(dedo.getDirecaoAtual());
  linha += ",";
  linha += String(correntePlaca.getADCAtual());
  linha += ",";
  linha += String(correntePlaca.getCorrenteAtual(), 4);
  linha += ",";
  linha += String(correntePlaca.getCorrenteFiltrada(), 4);
  linha += ",";
  linha += String(correntePlaca.getSlopeCorrente(), 4);
  linha += ",";
  linha += String(correntePlaca.contactoDetetado() ? 1 : 0);
  linha += ",";
  linha += String(correntePlaca.cargaAltaDetetada() ? 1 : 0);
  linha += ",";
  linha += String(correntePlaca.sobrecorrenteDetetada() ? 1 : 0);
  linha += ",";
  linha += String(correntePlaca.timeoutDetetado() ? 1 : 0);
  linha += ",";
  linha += String(flagNovoContacto ? 1 : 0);
  linha += ",";
  linha += String(flagNovaCargaAlta ? 1 : 0);
  linha += ",";
  linha += String(flagNovaSobrecorrente ? 1 : 0);
  linha += ",";
  linha += String(flagNovoTimeout ? 1 : 0);
  linha += ",";
  linha += String(flagNovoArranque ? 1 : 0);

  Serial.println(linha);
}

// =====================================================
// AUXILIARES
// =====================================================
void limparFlagsLocais() {
  flagNovoArranque = false;
  flagNovoContacto = false;
  flagNovaCargaAlta = false;
  flagNovaSobrecorrente = false;
  flagNovoTimeout = false;
}