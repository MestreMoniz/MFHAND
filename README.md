# MFHAND

Repositório do projeto de mestrado **MFHAND** — mão robótica mioelétrica, incluindo desenho mecânico, eletrónica, firmware e análise de dados/controlo.

## Estrutura do repositório

```
MFHAND/
├── docs/                       # Dissertação, artigo, defesa, diagrama de arquitetura
├── hardware/
│   ├── mechanical/              # Peças 3D da mão (.3mf) — dedos, palma, elos, base do polegar, etc.
│   └── pcb/                     # Design de PCB (KiCad) e componentes 3D associados
└── firmware/
    ├── Main/                    # Firmware principal (Arduino/.ino + classes de suporte)
    ├── ControladorCascata/      # Controlador em cascata — firmware, dados e notebook de análise
    ├── CalibracaoSensorEmg/     # Calibração do sensor EMG — firmware, dados e notebook
    ├── SensorEmgOperation/      # Operação do sensor EMG — firmware, dados e notebook
    ├── SensorDeCorrente/        # Sensor de corrente — firmware, dados e notebook
    ├── PRBS/                    # Sinais PRBS para identificação de sistemas
    └── Matlab/                  # Scripts e datasets MATLAB (modelo ARX, figuras)
```

## Conteúdo

- **Mecânica** (`hardware/mechanical/`): peças imprimíveis em 3D da estrutura da mão (dedos, palma, polegar, elos de transmissão).
- **Eletrónica** (`hardware/pcb/`): designs de PCB em KiCad para controlo e aquisição de sinais.
- **Firmware** (`firmware/`): código Arduino para leitura de sensores (EMG, corrente), controlo em cascata e operação geral da mão.
- **Análise/Controlo**: notebooks Jupyter e scripts MATLAB para calibração, identificação de sistemas (ARX/PRBS) e desenho do controlador.
- **Documentação** (`docs/`): dissertação, artigo e apresentação de defesa.

## Requisitos

- [KiCad](https://www.kicad.org/) para abrir os ficheiros de PCB
- Software de fatiamento compatível com `.3mf` (ex. PrusaSlicer, Bambu Studio) para as peças 3D
- [Arduino IDE](https://www.arduino.cc/en/software) para o firmware
- Python (Jupyter) e/ou MATLAB para os notebooks e scripts de análise

## Demonstração

![Mão fechada](docs/media/hand_closed.png)
*Mão MFHand montada, em posição fechada.*

![Integração eletrónica](docs/media/electronics_integration.png)
*PCB de controlo integrada com o sensor EMG e restante eletrónica.*

📹 [Vídeo — MF Hand a abrir e a fechar](https://youtube.com/shorts/KwUKseReKhc)

## Agradecimentos

Projeto desenvolvido no âmbito da dissertação de mestrado *"MF Hand - Desenvolvimento de uma Mão Protésica Mioelétrica Modular e de Baixo Custo"*, na **Faculdade de Ciências e Tecnologia da Universidade NOVA de Lisboa**, sob orientação dos respetivos orientadores. Agradecimento aos orientadores pelo acompanhamento e sugestões ao longo do trabalho.

## Licença

O código, os designs de hardware (PCB, peças 3D) e os dados/notebooks deste repositório estão licenciados sob **Creative Commons Attribution-NonCommercial 4.0 International (CC BY-NC 4.0)**.
Podes usar, adaptar e partilhar este trabalho para fins **não comerciais**, desde que me identifiques como autor. Uso comercial requer autorização prévia — contacta-me. Ver [LICENSE](LICENSE) para o texto completo.

O documento da dissertação (`docs/MFHAND.pdf`) segue adicionalmente os termos próprios estabelecidos pela Faculdade de Ciências e Tecnologia da Universidade NOVA de Lisboa, impressos no próprio documento — arquivo e divulgação institucional permitidos para fins educacionais e de investigação não-comerciais, com crédito ao autor e à instituição.
