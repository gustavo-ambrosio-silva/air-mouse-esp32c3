# Air Mouse ESP32-C3

Mouse Bluetooth aéreo baseado em ESP32-C3 (placa SuperMini). O movimento do cursor é obtido pelo giroscópio MPU6050 e os cliques esquerdo e direito, por dois sensores infravermelhos.

Estado: concluído e testado pelo autor. Montagem em protoboard.

## Funcionalidades

- Movimento do cursor pelo giroscópio, com filtro de suavização, zona morta, curva de resposta e compensação contínua de deriva.
- Calibração na inicialização, com verificação de estabilidade e até três repetições.
- Cliques esquerdo e direito por sensores infravermelhos, com debounce de 50 ms.
- Filtro de piscada: quando os dois sensores são acionados em até 100 ms um do outro, ambos os acionamentos são ignorados.
- Conexão como mouse Bluetooth Low Energy, com o nome "Air Mouse ESP32".
- Indicação de estado por LED RGB com PWM e piscadas curtas, para reduzir o consumo.

## Indicação por LED

| Estado | Padrão |
| --- | --- |
| Calibrando | Azul, piscada simples |
| Instabilidade na calibração | Vermelho, piscadas rápidas |
| MPU6050 não encontrada | Vermelho, piscada dupla |
| Calibrado, aguardando conexão | Verde, piscada simples a cada 1 s |
| Bluetooth conectado | Verde, piscada simples a cada 3 s |

## Hardware

- ESP32-C3 SuperMini
- Módulo giroscópio/acelerômetro MPU6050 (I2C)
- Dois sensores infravermelhos (cliques)
- LED RGB
- Alimentação por USB ou por bateria Li-Po 3,7 V com módulo de carga TP4056 e interruptor

| Função | GPIO |
| --- | --- |
| MPU6050 SDA | 8 |
| MPU6050 SCL | 7 |
| Sensor infravermelho esquerdo (clique esquerdo) | 5 |
| Sensor infravermelho direito (clique direito) | 10 |
| LED verde | 1 |
| LED vermelho | 0 |
| LED azul | 3 |

Os sensores infravermelhos são lidos com `INPUT_PULLUP`; o acionamento corresponde ao nível baixo.

## Software

- Arduino IDE com o pacote de placas ESP32 na versão 2.0.14.
- Biblioteca [MPU6050_light](https://github.com/rfetick/MPU6050_light).
- Biblioteca [ESP32-BLE-Mouse](https://github.com/T-vK/ESP32-BLE-Mouse).

O sketch foi testado com o core ESP32 2.0.14. Versões 3.x do core apresentaram incompatibilidade com a biblioteca ESP32-BLE-Mouse (reinicialização em loop por watchdog).

## Como usar

1. Instalar as duas bibliotecas e o pacote de placas ESP32 2.0.14 na Arduino IDE.
2. Abrir `air_mouse/air_mouse.ino`, selecionar a placa ESP32-C3 e gravar.
3. Manter o dispositivo parado durante a calibração (LED azul piscando).
4. Parear o dispositivo "Air Mouse ESP32" nas configurações de Bluetooth do computador.

## Parâmetros ajustáveis

Definidos no início de `air_mouse/air_mouse.ino`:

| Parâmetro | Valor | Função |
| --- | --- | --- |
| `speedSensitivity` | 0,06 | Ganho da velocidade do cursor |
| `maxSpeedPx` | 25 | Deslocamento máximo por ciclo, em pixels |
| `deadZoneDeg` | 1,5 | Zona morta do giroscópio |
| `curveExponent` | 1,2 | Expoente da curva de resposta |
| `BLINK_WINDOW_MS` | 100 | Janela do filtro de piscada, em ms |
| `LED_BRIGHTNESS` | 20 | Brilho do LED (PWM, 0 a 255) |
| `DEBUG_SERIAL` | 0 | Ativa mensagens de depuração na porta serial |
