Automotive ADAS Pipeline Simulator
Visão Geral do Projeto
Este projeto é uma simulação da arquitetura de um sistema avançado de assistência ao motorista (ADAS) para veículos. Ele demonstra a complexa interação entre um sensor LIDAR, uma Unidade de Controle Eletrônico (ECU), um microcontrolador (MCU) e atuadores (freio/acelerador) em um pipeline em tempo real. O objetivo é espelhar conceitos de engenharia de software automotiva, utilizando padrões de design GoF (Gang of Four) para criar um código Python testável e orientado a objetos.

Padrões de Design Utilizados
O projeto emprega diversos padrões de design para estruturar a simulação de forma robusta e modular:

Factory Method: A SensorFactory cria instâncias de sensores concretos.
Observer: O CANBus publica mensagens para ECUs/registradores inscritos.
Strategy: A família ControlStrategy encapsula lógicas de controle (por exemplo, ACC vs. Frenagem de Emergência).
State: A família ECUState gerencia os estados operacionais da ECU (INIT, IDLE, ACTIVE, SAFE, FAULT).
Singleton: O Microcontroller garante uma única instância de runtime por nó da ECU.
Command: A família ActuatorCommand desacopla as decisões da ECU das chamadas de hardware dos atuadores.
Mediator (leve): O CANBus também atua como mediador para a comunicação entre componentes, semelhante a como as ECUs reais se comunicam.
Conceitos Automotivos Modelados
Barramento CAN: Simula o meio de comunicação entre ECUs (quadros CAN com ID, DLC, payload, timestamp).
Escalonador de Tarefas: Um escalonador de taxa fixa no microcontrolador, como um sistema operacional em tempo real (RTOS) executando tarefas periódicas (ex: tarefa de sensor a 100 Hz, tarefa de controle a 50 Hz).
Watchdog de Software: Aciona um estado de FALHA se uma tarefa exceder seu tempo limite.
Códigos de Problemas de Diagnóstico (DTC): Registrados por um DiagnosticManager, simulando o registro de DTCs em uma ECU real que pode entrar em um estado de 'limp home' ou seguro.
Como Funciona
Leitura do Sensor: O LidarSensor simula a detecção de distância de um obstáculo, publicando leituras brutas no CANBus.
Processamento de Dados: Um MovingAverageFilter suaviza as leituras do LIDAR para remover ruídos e fornecer dados estáveis para a ECU.
Tomada de Decisão da ECU: A ECU consome os dados filtrados, gerencia seu estado operacional (via máquina de estados) e aplica uma ControlStrategy (ACC ou Frenagem de Emergência) para determinar as ações necessárias (acelerador/freio).
Comunicação: As decisões da ECU são publicadas de volta no CANBus como comandos para os atuadores.
Execução do Atuador: O Microcontroller orquestra a execução das tarefas, garantindo que os comandos dos atuadores sejam aplicados, e gerencia um watchdog para detectar falhas.
Atuadores: Os BrakeActuator e ThrottleActuator executam os comandos recebidos, ajustando suas posições.
Saída da Simulação
O gráfico abaixo visualiza os resultados da simulação:

Superior (Distância): Mostra a distância simulada do obstáculo ao longo do tempo. A linha tracejada vermelha representa a distância crítica de frenagem de emergência (AEB).
Meio (Atuadores): Exibe as posições do acelerador (verde) e do freio (vermelho), variando de 0 (inativo) a 1 (totalmente ativo). No cenário atual, o veículo está se aproximando do obstáculo, mantendo o acelerador ativo e o freio inativo, já que não atingiu a distância crítica para frear.
Inferior (Estado da ECU): Mostra a transição de estados da ECU (InitState -> IdleState -> ActiveState -> SafeState -> FaultState). O gráfico indica que a ECU passa pelos estados de inicialização e ocioso antes de entrar no ActiveState para controle, onde permanece durante a maior parte da simulação.
ADAS Pipeline Simulation Plot

Dados de Diagnóstico
A simulação registrou as seguintes informações de diagnóstico:

CAN bus traffic captured: 995 frames
DTCs logged: 0
Isto indica que 995 mensagens foram trocadas no barramento CAN e nenhum Código de Problema de Diagnóstico (DTC) foi registrado durante a execução, o que sugere uma operação normal e sem falhas neste cenário específico.

Como Executar
Ambiente: Este código é otimizado para ser executado no Google Colab. A única dependência é matplotlib, que geralmente já vem pré-instalada.
Execução: Execute as células do notebook em ordem, de cima para baixo. A última célula irá rodar a simulação e exibir o gráfico.
Download da Imagem: Após a execução, você pode baixar a imagem gerada (o gráfico) e adicioná-la ao seu repositório GitHub, atualizando o link simulation_plot.png no README para o caminho correto.

<img width="1089" height="889" alt="image" src="https://github.com/user-attachments/assets/e87587db-80b9-4041-8038-deb23339ceae" />
