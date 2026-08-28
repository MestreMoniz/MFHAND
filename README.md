# MFHAND

Repositório do projeto de mestrado **MFHAND** — mão robótica mioelétrica, incluindo desenho mecânico, eletrónica, firmware e análise de dados/controlo.

## Estrutura do repositório

```
MFHAND/
├── 3D FILES/                 # Peças 3D da mão (formato .3mf) — dedos, palma, elos, base do polegar, etc.
├── PCB/                      # Design de PCB (KiCad) e componentes 3D associados
│   ├── JLCPCB_1-2Layer/
│   └── Tese/
├── Main/                     # Firmware principal (Arduino/.ino + classes de suporte)
├── ControladorCascata/       # Controlador em cascata — firmware, dados e notebook de análise
├── CalibracaoSensorEmg/      # Calibração do sensor EMG — firmware, dados e notebook
├── SensorEmgOperation/       # Operação do sensor EMG — firmware, dados e notebook
├── SensorDeCorrente/         # Sensor de corrente — firmware, dados e notebook
├── PRBS/                     # Sinais PRBS para identificação de sistemas
├── Matlab/                   # Scripts e datasets MATLAB (modelo ARX, figuras)
├── MFHAND.pdf                # Dissertação de mestrado
├── MFHand_Artigo.pdf         # Artigo científico
├── MFHand_Defesa.pdf         # Apresentação de defesa
└── SystemArchiqueture.drawio.png  # Diagrama de arquitetura do sistema
```

## Conteúdo

- **Mecânica**: peças imprimíveis em 3D da estrutura da mão (dedos, palma, polegar, elos de transmissão).
- **Eletrónica**: designs de PCB em KiCad para controlo e aquisição de sinais.
- **Firmware**: código Arduino para leitura de sensores (EMG, corrente), controlo em cascata e operação geral da mão.
- **Análise/Controlo**: notebooks Jupyter e scripts MATLAB para calibração, identificação de sistemas (ARX/PRBS) e desenho do controlador.
- **Documentação**: dissertação, artigo e apresentação de defesa.

## Requisitos

- [KiCad](https://www.kicad.org/) para abrir os ficheiros de PCB
- Software de fatiamento compatível com `.3mf` (ex. PrusaSlicer, Bambu Studio) para as peças 3D
- [Arduino IDE](https://www.arduino.cc/en/software) para o firmware
- Python (Jupyter) e/ou MATLAB para os notebooks e scripts de análise
