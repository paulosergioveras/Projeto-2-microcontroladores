// =====================================================================
//  PROJETO 2 - ESTEIRA SEPARADORA DE BLOCOS POR COR
//  Microcontroladores e Aplicacoes - IC/UFAL - Prof. Erick de A. Barboza
//  Grupo: Gustavo Alexandre dos Santos Silva, Matheus Henrique Gomes de
//         Oliveira, Paulo Sergio Veras Carvalho
//  Placa: Arduino Uno (ATmega328P)
// =====================================================================
//
// COMO FUNCIONA (um ciclo por bloco)
//  1. A esteira (motor de passo 28BYJ-48) anda em velocidade fixa.
//  2. O sensor de deteccao (A1) percebe a chegada de um bloco.
//  3. A esteira anda os "passos apos deteccao" e para com o bloco embaixo
//     do sensor de cor.
//  4. O LED RGB acende vermelho, verde e azul, um de cada vez, e o LDR (A0)
//     mede a luz refletida (media de 5 leituras). A cor e aquela cujas
//     margens de erro contem os 3 valores; fora de todas = NAO IDENTIFICADO.
//     O registro das cores (menu c) usa exatamente a mesma medida.
//  5. O LCD mostra a cor e atualiza a contagem; a esteira volta a andar.
//  6. Quando a esteira anda os passos configurados para o servo daquela
//     cor, ela para e o servo empurra o bloco para o recipiente.
//     Bloco nao identificado nao aciona servo: cai no rejeito, no fim.
//
// MAPA DO CODIGO (secoes na ordem do arquivo)
//    1 Pinos                 8 Sensor de deteccao (menu k)
//    2 Configuracao          9 Sensor de cor (menu c)
//    3 Estados da esteira   10 LCD
//    4 Cores                11 Servos: acionamento (menu e)
//    5 Calibracoes EEPROM   12 Acoes da esteira e menu principal
//    6 Servos: dados        13 Programa principal: setup() e loop()
//    7 Motor de passo
//
// LIGACOES
//   Motor (driver ULN2003) ... IN1 -> 8, IN2 -> 9, IN3 -> 10, IN4 -> 11
//   Sensor de deteccao ....... A1
//   Sensor de cor ............ LDR -> A0 (10k ate o GND);
//                              LED RGB: R -> 3, G -> 5, B -> 6 (220 ohm cada)
//   Servos SG90 .............. servo 1 -> 4, servo 2 -> 7, servo 3 -> 12
//   LCD 16x2 I2C ............. SDA -> A4, SCL -> A5 (endereco 0x3F)
//   Alimentacao .............. motor e servos nas trilhas de 5 V; GND comum
//
// CONTEUDOS DA DISCIPLINA
//   PWM .......... servos: pulso de 1 a 2 ms a cada 20 ms ........ secao 11
//   Display ...... LCD 16x2 com modulo I2C ....................... secao 10
//   ADC .......... LDR (A0) e sensor de deteccao (A1) ............ secoes 8 e 9
//   Tempo ........ passos por micros(); filtros por millis() ..... secoes 7 e 8
//   EEPROM ....... calibracoes que nao se perdem ao desligar ..... secao 5
//
// COMANDOS: abra o Monitor Serial (9600 baud) e digite ? para ver o menu.

#include <EEPROM.h>
#include <Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>   // biblioteca "LiquidCrystal I2C" de Frank de Brabander

// Display LCD 16x2 com modulo I2C: SDA -> A4, SCL -> A5, VCC -> 5V, GND -> GND
// O modulo I2C (PCF8574) colado atras do LCD transforma os 16 pinos do display
// em so 2 fios de dados: SDA (dados) e SCL (relogio). Cada aparelho no
// barramento I2C tem um endereco; o nosso responde no 0x3F.
const byte LCD_ENDERECO = 0x3F;  // endereco encontrado no teste (outros modulos: 0x27)
LiquidCrystal_I2C lcd(LCD_ENDERECO, 16, 2);   // objeto do LCD: endereco, 16 colunas, 2 linhas
const unsigned long LCD_MSG_MS = 1500;   // quanto tempo a cor lida fica na tela
unsigned long tMsgLcd = 0;               // fim da mensagem temporaria (0 = nenhuma)

// =====================================================================
// 1. PINOS
// Onde cada componente esta ligado no Arduino.
// =====================================================================

// Motor de passo: as 4 entradas do driver ULN2003. Cada pino liga uma
// bobina do motor (o driver da a corrente que o Arduino sozinho nao daria).
const int IN1 = 8;
const int IN2 = 9;
const int IN3 = 10;
const int IN4 = 11;
// Entradas analogicas (ADC de 10 bits: 0 V -> 0, 5 V -> 1023)
const int PINO_DETECCAO = A1;   // sensor que percebe a chegada do bloco
const int PINO_LDR = A0;        // LDR do sensor de cor (divisor com 10k)
// LED RGB do sensor de cor: uma saida digital para cada cor
const int LED_R = 3;
const int LED_G = 5;
const int LED_B = 6;

// LED RGB de catodo comum (perna longa no GND) ou 3 LEDs separados -> false
// LED RGB de anodo comum (perna longa no 5V) -> true
// Teste: no autoteste ao ligar, o LED deve acender UMA cor por vez e depois
// ficar APAGADO. Se ficar aceso e apagar uma cor por vez, troque este valor.
const bool ANODO_COMUM = false;

// =====================================================================
// 2. CONFIGURACAO
// Constantes que ajustam o comportamento: velocidade, tempos, filtros.
// =====================================================================

// O 28BYJ-48 tem uma caixa de reducao: o eixo de saida precisa de 2038
// passos (sequencia de 4 fases, ver SEQ abaixo) para dar uma volta.
const long PASSOS_POR_VOLTA = 2038;   // reducao real do 28BYJ-48
const int RPM = 5;                    // velocidade da esteira (rotacoes por minuto)
// true: depois de ler a cor a esteira volta a andar sozinha
// false: espera o comando p depois de cada leitura
const bool RETOMAR_AUTO = true;
// Depois de ler um bloco, a esteira volta a andar com o MESMO bloco ainda na
// frente do sensor de deteccao. Os primeiros 150 passos sao ignorados para
// ele nao ser contado de novo.
const long PASSOS_REARME = 150;       // passos minimos antes de aceitar novo bloco
// Filtro contra ruido: a leitura precisa ficar do outro lado do limite por
// 20 ms seguidos para a mudanca (bloco chegou / bloco saiu) valer.
const unsigned long FILTRO_MS = 20;   // deteccao estavel por 20 ms para valer

// Sensor de cor: o LDR e lento (sua resistencia muda aos poucos quando a luz
// muda), por isso cada cor do LED fica acesa 60 ms antes de medir.
const int TEMPO_ESTAB = 60;           // ms para o LDR estabilizar a cada cor
const int N_AMOSTRAS = 16;            // leituras do ADC por medida
const bool CONFIRMAR_LEITURA = false; // true = le duas vezes e exige concordancia
                                      // (a 2a leitura sai diferente: o LDR "aquece")
const int N_MEDIDAS_COR = 5;          // leituras RGB por medida (a media e o resultado);
                                      // igual no registro e na verificacao
const int AQUECIMENTO_MS = 0;         // LEDs acesos antes da medida (0 = desligado);
                                      // vale igual para registro e verificacao
const int ESCURO_APOS_AQUECIMENTO = 200; // ms de espera no escuro depois da
                                      // pre-iluminacao (o LDR demora a escurecer)

// Sequencia do motor de passo em "passo completo com 2 bobinas":
// cada linha e uma fase e diz quais bobinas (IN1..IN4) ficam ligadas.
// Andar para a proxima linha = 1 passo. Andar de tras para frente = sentido
// contrario. Com 2 bobinas sempre ligadas o motor tem mais forca.
const byte SEQ[4][4] = {
  //IN1 IN2 IN3 IN4
  {1, 1, 0, 0},   // fase 0
  {0, 1, 1, 0},   // fase 1
  {0, 0, 1, 1},   // fase 2
  {1, 0, 0, 1}    // fase 3
};

// =====================================================================
// 3. ESTADOS DA ESTEIRA
// Maquina de estados: o que a esteira esta fazendo agora.
// =====================================================================

// Cada numero e um "estado". O loop() olha a variavel estado e executa so a
// parte daquele estado (ver o switch no fim do arquivo). Ciclo normal:
//   PARADO --2--> RODANDO --bloco detectado--> AVANCANDO --passos completos-->
//   LENDO_COR --cor lida--> RODANDO (de novo)
#define PARADO       0   // esteira desligada, esperando o comando 2
#define RODANDO      1   // andando e vigiando o sensor de deteccao
#define AVANCANDO    2   // andando ate o bloco ficar sob o sensor de cor
#define LENDO_COR    3   // parada, medindo a cor do bloco
#define PAUSA_SENSOR 4   // parada apos a leitura (so se RETOMAR_AUTO = false)
#define PAUSA_MANUAL 5   // pausada pelo comando p

const char* NOMES_ESTADO[] = {"PARADO", "RODANDO", "POSICIONANDO BLOCO", "LENDO COR",
                              "PARADO APOS LEITURA", "PAUSA MANUAL"};

int estado = PARADO;            // estado atual da maquina de estados
int estadoAntesPausa = PARADO;  // para onde voltar quando sair da pausa
int sentido = 1;                // +1 ou -1: sentido de giro do motor

int fase = 0;                   // linha atual da tabela SEQ (0 a 3)
unsigned long tUltimoPasso = 0; // instante (micros) do ultimo passo dado
long passosAvanco = 0;          // passos andados desde a deteccao (estado AVANCANDO)
long bloqueioPassos = 0;        // passos que ainda faltam para aceitar outro bloco
long blocos = 0;                // total de blocos detectados

// =====================================================================
// 4. CORES
// Nomes das cores e contadores de blocos.
// =====================================================================

#define N_CORES 4
#define COR_PRETO   0
#define COR_BRANCO  1
#define COR_AMARELO 2
#define COR_FUNDO   3
#define INDEFINIDA     -1
#define SEM_CALIBRACAO -2

// Os numeros das cores sao tambem o indice dos vetores: contagem[COR_PRETO],
// calCor.ref[COR_BRANCO], NOMES_COR[COR_AMARELO]...
// O FUNDO e a esteira vazia: e registrado so para conferencia, nao e contado.
const char* NOMES_COR[N_CORES] = {"PRETO", "BRANCO", "AMARELO", "FUNDO"};
long contagem[3] = {0, 0, 0};   // blocos de cada cor ja separados
long naoIdentificados = 0;      // blocos que nao bateram com nenhuma cor

// =====================================================================
// 5. CALIBRACOES (EEPROM)
// Valores calibrados guardados na EEPROM: nao se perdem ao desligar.
// =====================================================================

// Deteccao: ha bloco quando a leitura sai da faixa [limInf, limSup].
// limInf = 0 desativa o limite inferior; limSup = 1023 desativa o superior.
// Todas as calibracoes comecam com uma "marca" (numero fixo). Ao ligar, o
// programa le a EEPROM: se a marca bate, os dados sao validos; se nao bate
// (EEPROM nova ou formato antigo), usa valores padrao.
struct CalDeteccao {
  int marca;
  int base;                  // leitura sem bloco
  int limInf;                // abaixo disto = bloco (0 = desativado)
  int limSup;                // acima disto = bloco (1023 = desativado)
  long passosAposDeteccao;   // do sensor de deteccao ate o sensor de cor
  int ruido;                 // variacao da leitura sem bloco (max - min)
  bool acompanharLuz;        // limites acompanham a base com a luz do ambiente
  int histerese;             // folga para liberar: volta histerese unidades para dentro
};
struct CalCor {
  int marca;
  bool ok[N_CORES];
  int ref[N_CORES][3];       // referencia {R, G, B} de cada cor
  int margem[N_CORES][3];    // margem de erro de cada canal de cada cor
};
const int MARCA_DET = 0x5E56;
const int MARCA_COR = 0x2A2D;
// A EEPROM do ATmega328P tem 1024 bytes. Cada calibracao fica num endereco
// fixo, com espaco suficiente para nao encostar na seguinte:
const int END_DET = 0;       // deteccao: bytes 0 a 31
const int END_COR = 32;      // cores: bytes 32 a 99
const int END_SERVO = 100;   // servos: a partir do byte 100

// =====================================================================
// 6. SERVOS: DADOS
// Configuracao dos 3 servos e a fila de blocos a caminho deles.
// =====================================================================
// Pinos reservados: servo 1 -> 4, servo 2 -> 7, servo 3 -> 12
#define N_SERVOS 3
const int PINOS_SERVO[N_SERVOS] = {4, 7, 12};

#define TIPO_POSICIONAL 0   // servo comum (0 a 180 graus): vai ao angulo e volta
#define TIPO_CONTINUO   1   // servo 360 graus: gira por um tempo e para
#define COR_TODAS       3   // o servo atende qualquer cor identificada

struct CfgServo {
  bool ativo;
  byte cor;            // COR_PRETO, COR_BRANCO, COR_AMARELO ou COR_TODAS
  long passos;         // passos da esteira entre a leitura da cor e o servo
  byte tipo;           // TIPO_POSICIONAL ou TIPO_CONTINUO
  int repouso;         // posicional: angulo de repouso | continuo: valor de "parado" (~90)
  int acao;            // posicional: angulo acionado | continuo: velocidade/sentido (0 ou 180)
  int tempoMs;         // posicional: tempo no angulo acionado | continuo: tempo girando
};
struct CalServos {
  int marca;
  CfgServo s[N_SERVOS];
};
const int MARCA_SERVO = 0x5E02;
// Desliga as bobinas do motor enquanto um servo se mexe (a esteira esta
// parada nessa hora). Diminui o pico de corrente: ajuda quando tudo e
// alimentado pela USB do Arduino, sem o MB102.
const bool SOLTAR_MOTOR_NO_SERVO = true;
// Desliga o sinal do servo posicional depois que ele volta ao repouso:
// ele para de tremer/zumbir e nao puxa corrente parado (a engrenagem segura o braco)
const bool SOLTAR_SERVO_EM_REPOUSO = true;
CalServos calServo;
Servo servos[N_SERVOS];

// Fila de blocos a caminho dos servos (contagem regressiva de passos).
// Quando uma cor e lida, o bloco entra na fila com os passos que faltam ate
// o servo da cor dele. Cada passo do motor desconta 1 de todos da fila
// (em passoNaHora). Quando chega a zero, o servo e acionado (conferirFila).
// Assim varios blocos podem estar na esteira ao mesmo tempo.
#define MAX_FILA 6
struct Pendente {
  byte servo;      // qual servo vai empurrar este bloco
  long restante;   // passos que faltam ate ele chegar no servo
};
Pendente fila[MAX_FILA];
int nFila = 0;      // quantos blocos estao na fila agora
CalDeteccao calDet; // calibracao da deteccao em uso (copia da EEPROM)
CalCor calCor;      // calibracao das cores em uso (copia da EEPROM)

// Monitor de cor (comando m)
bool monitorCor = false;
// Margens de erro: padrao para um canal novo e minimo aceito
const int MARGEM_PADRAO = 40;
const int MARGEM_MINIMA = 5;

// Base adaptativa (opcional): se acompanharLuz estiver ligado, a leitura
// "sem bloco" segue devagar a luz do ambiente e os limites andam junto.
long baseAtual16 = 0;   // base atual x16 (conta inteira, sem float)
unsigned long tBase = 0;

// Estado do sensor de deteccao
bool sensorAtivo = false;     // true = tem bloco na frente do sensor agora
unsigned long tCondicao = 0;  // desde quando a leitura pede mudanca (filtro)
bool monitorValor = false;    // comando v: mostra a leitura a cada 200 ms
unsigned long tMonitor = 0;   // ultima vez que o monitor v imprimiu

// =====================================================================
// 7. MOTOR DE PASSO
// Sequencia de bobinas do 28BYJ-48; a velocidade vem do intervalo entre passos.
// =====================================================================

// Liga as bobinas da fase atual (motor travado nessa posicao)
void aplicarFase() {
  digitalWrite(IN1, SEQ[fase][0]);
  digitalWrite(IN2, SEQ[fase][1]);
  digitalWrite(IN3, SEQ[fase][2]);
  digitalWrite(IN4, SEQ[fase][3]);
}

// Desliga todas as bobinas (motor solto, sem consumir corrente)
void soltarBobinas() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// Tempo entre dois passos, em microssegundos, para girar a RPM rotacoes/min.
// 1 minuto = 60 000 000 us. A 5 rpm sao 5 x 2038 = 10 190 passos por minuto,
// entao cada passo leva 60 000 000 / 10 190 = ~5 888 us (~5,9 ms).
unsigned long intervaloUs() {
  return 60000000UL / ((unsigned long)RPM * PASSOS_POR_VOLTA);
}

// Da UM passo no sentido dir (+1 ou -1) se ja passou o intervalo da
// velocidade atual. Nao usa delay(): o loop continua livre para o resto.
// Retorna true quando deu o passo.
bool passoNaHora(int dir) {
  unsigned long agora = micros();
  // Ainda nao deu o tempo de um passo? Sai sem fazer nada (o loop segue).
  if (agora - tUltimoPasso >= intervaloUs()) {
    tUltimoPasso = agora;
    // Proxima fase: dir = +1 avanca na tabela, -1 volta. O "+ 4" e o "% 4"
    // fazem a fase dar a volta: 3 + 1 -> 0 e 0 - 1 -> 3.
    fase = (fase + dir + 4) % 4;
    aplicarFase();                               // liga as bobinas da nova fase
    if (bloqueioPassos > 0) bloqueioPassos--;    // conta o rearme da deteccao
    for (int i = 0; i < nFila; i++) fila[i].restante--;  // blocos andam 1 passo
    return true;
  }
  return false;
}

// =====================================================================
// 8. SENSOR DE DETECCAO (menu k)
// Le o sensor de chegada do bloco (A1): faixa livre, histerese e filtro.
// =====================================================================

// Leitura do sensor de deteccao (media de 8 conversoes do ADC)
// (a media de 8 leituras diminui o ruido; cada analogRead leva ~0,1 ms)
int lerDeteccao() {
  long soma = 0;
  for (int i = 0; i < 8; i++) soma += analogRead(PINO_DETECCAO);
  return soma / 8;
}

// Deslocamento dos limites quando eles acompanham a luz do ambiente
int deslocamento() {
  return calDet.acompanharLuz ? (int)(baseAtual16 / 16) - calDet.base : 0;
}

bool limInfAtivo() { return calDet.limInf > 0; }
bool limSupAtivo() { return calDet.limSup < 1023; }

// Fora da faixa = bloco na frente.
// Exemplo com base 311, limite inferior 50 e superior 400:
//   leitura 30  -> abaixo de 50   -> bloco (ex.: bloco preto)
//   leitura 311 -> dentro da faixa -> livre
//   leitura 520 -> acima de 400   -> bloco (ex.: bloco branco)
// d = quanto a luz do ambiente mudou desde a calibracao (0 se desligado).
bool passouDetecta(int v) {
  int d = deslocamento();
  bool baixo = limInfAtivo() && v < calDet.limInf + d;
  bool alto  = limSupAtivo() && v > calDet.limSup + d;
  return baixo || alto;
}

// Histerese: so libera (fica pronto para o proximo bloco) quando a leitura
// volta HISTERESE unidades para dentro da faixa. Nao depende da base, entao
// uma base desatualizada nao trava mais o sensor em "BLOCO NA FRENTE".
bool passouLibera(int v) {
  int d = deslocamento();
  bool okBaixo = !limInfAtivo() || v >= calDet.limInf + d + calDet.histerese;
  bool okAlto  = !limSupAtivo() || v <= calDet.limSup + d - calDet.histerese;
  return okBaixo && okAlto;
}

// Aviso: sensor em "BLOCO NA FRENTE" por muito tempo com a esteira andando
const unsigned long TEMPO_TRAVADO_MS = 10000;
unsigned long tInicioAtivo = 0;
bool avisouTravado = false;
int ultimaLeituraDet = 0;

// Retorna true so no instante em que um bloco CHEGA na frente do sensor
// (uma vez por bloco), e nao durante todo o tempo em que ele esta la.
bool chegouObjeto() {
  int v = lerDeteccao();
  ultimaLeituraDet = v;
  // Comando v: mostra a leitura no Monitor Serial a cada 200 ms
  if (monitorValor && millis() - tMonitor >= 200) {
    tMonitor = millis();
    Serial.print(F("Valor do sensor de deteccao: "));
    Serial.print(v);
    Serial.println(sensorAtivo ? F("  (BLOCO NA FRENTE)") : F("  (livre)"));
  }
  // Acompanhar a luz (opcional): sem bloco, a base anda devagar em direcao a
  // leitura atual (5% da diferenca a cada 100 ms). Se a sala escurece aos
  // poucos, a base e os limites acompanham. A conta e feita x16 para nao
  // perder as casas decimais sem usar float.
  if (calDet.acompanharLuz && !sensorAtivo && passouLibera(v) && millis() - tBase >= 100) {
    tBase = millis();
    baseAtual16 += ((long)v * 16 - baseAtual16) / 20;   // segue 5% da diferenca
  }

  // Sem bloco: a leitura pede mudanca se SAIU da faixa (passouDetecta).
  // Com bloco: pede mudanca se VOLTOU para dentro com folga (passouLibera).
  bool querTrocar = sensorAtivo ? passouLibera(v) : passouDetecta(v);
  if (!querTrocar) {
    tCondicao = millis();   // nada mudou: reinicia o cronometro do filtro
    return false;
  }
  // Pede mudanca, mas ainda nao por 20 ms seguidos? Pode ser ruido: espera.
  if (millis() - tCondicao < FILTRO_MS) return false;
  sensorAtivo = !sensorAtivo;    // confirma a mudanca: livre <-> bloco
  tCondicao = millis();
  if (sensorAtivo) { tInicioAtivo = millis(); avisouTravado = false; }
  // true so quando passou de livre para bloco (a chegada).
  return sensorAtivo;
}

// Chamada no loop com a esteira andando: avisa se o sensor nao libera
void conferirTravado() {
  if (sensorAtivo && !avisouTravado && millis() - tInicioAtivo > TEMPO_TRAVADO_MS) {
    avisouTravado = true;
    Serial.print(F("AVISO: o sensor de deteccao esta em BLOCO NA FRENTE ha mais de 10 s (leitura "));
    Serial.print(ultimaLeituraDet);
    Serial.println(F(")."));
    Serial.println(F("   Nenhum bloco novo sera detectado. Confira a base e os limites no menu k."));
  }
}

int ruidoMedido = 0;   // max - min da ultima media

// Media de 20 leituras em 200 ms (usada nas calibracoes); guarda o ruido
int mediaDeteccao() {
  long soma = 0;
  int mn = 1023, mx = 0;
  for (int i = 0; i < 20; i++) {
    int v = lerDeteccao();
    soma += v;
    if (v < mn) mn = v;
    if (v > mx) mx = v;
    delay(10);
  }
  ruidoMedido = mx - mn;
  return soma / 20;
}

// Distancia minima recomendada entre a base e um limite: 5x o ruido (min. 15)
int desvioMinimo() {
  int m = 5 * calDet.ruido;
  return (m < 15) ? 15 : m;
}

// Grava a calibracao da deteccao na EEPROM
void salvarDeteccao() {
  calDet.marca = MARCA_DET;
  EEPROM.put(END_DET, calDet);
}

// Mostra a faixa livre, os limites e a histerese no Monitor Serial
void mostrarDeteccao() {
  int d = deslocamento();
  Serial.print(F("   Deteccao: BLOCO < "));
  if (limInfAtivo()) Serial.print((int)(calDet.limInf + d));
  else Serial.print(F("(desativado)"));
  Serial.print(F(" | livre (base "));
  Serial.print((int)(calDet.base + d));
  Serial.print(F(") | "));
  if (limSupAtivo()) Serial.print((int)(calDet.limSup + d));
  else Serial.print(F("(desativado)"));
  Serial.println(F(" < BLOCO"));
  Serial.print(F("   Libera para o proximo bloco quando voltar "));
  Serial.print(calDet.histerese);
  Serial.print(F(" para dentro: entre "));
  if (limInfAtivo()) Serial.print((int)(calDet.limInf + d + calDet.histerese));
  else Serial.print(F("0"));
  Serial.print(F(" e "));
  if (limSupAtivo()) Serial.println((int)(calDet.limSup + d - calDet.histerese));
  else Serial.println(F("1023"));
  Serial.print(F("   Acompanhar a luz: "));
  Serial.print(calDet.acompanharLuz ? F("SIM") : F("NAO"));
  Serial.print(F(" | ruido "));
  Serial.print(calDet.ruido);
  Serial.print(F(" | passos apos deteccao = "));
  Serial.println(calDet.passosAposDeteccao);
}

// Confere se os limites fazem sentido em relacao a base
void conferirLimites() {
  if (limInfAtivo() && calDet.limInf >= calDet.base) {
    Serial.println(F("   AVISO: o limite inferior esta ACIMA da base: tudo vira bloco!"));
  }
  if (limSupAtivo() && calDet.limSup <= calDet.base) {
    Serial.println(F("   AVISO: o limite superior esta ABAIXO da base: tudo vira bloco!"));
  }
  if (limInfAtivo() && calDet.base - calDet.limInf < desvioMinimo()) {
    Serial.println(F("   AVISO: limite inferior muito perto da base (risco de deteccao falsa)"));
  }
  if (limSupAtivo() && calDet.limSup - calDet.base < desvioMinimo()) {
    Serial.println(F("   AVISO: limite superior muito perto da base (risco de deteccao falsa)"));
  }
  if (!limInfAtivo() && !limSupAtivo()) {
    Serial.println(F("   AVISO: os dois limites estao desativados: nenhum bloco sera detectado"));
  }
  if (!passouLibera(calDet.base)) {
    Serial.println(F("   AVISO: a base esta fora da faixa de liberacao: o sensor vai travar em BLOCO."));
    Serial.println(F("   Afaste o limite da base ou diminua a histerese."));
  }
}

// ---------- Calibracao rapida (L e O) ----------

// Calibracao rapida L: mede a leitura sem bloco (base)
void calibrarLivre() {
  calDet.base = mediaDeteccao();
  calDet.ruido = ruidoMedido;
  calDet.limInf = 0;
  calDet.limSup = 1023;
  baseAtual16 = 16L * calDet.base;
  salvarDeteccao();
  Serial.print(F("Deteccao calibrada SEM bloco: "));
  Serial.print(calDet.base);
  Serial.print(F(" (ruido "));
  Serial.print(calDet.ruido);
  Serial.println(F(")"));
  Serial.println(F("   Agora calibre cada cor de bloco com O (ou ajuste no menu k)"));
}

// Calibracao rapida O: mede um bloco e ajusta o limite daquele lado
void calibrarObjeto() {
  int v = mediaDeteccao();
  int d = v - calDet.base;
  Serial.print(F("Bloco na deteccao: leitura "));
  Serial.print(v);
  Serial.print(F(" (desvio "));
  Serial.print(d);
  Serial.println(F(")"));
  if (abs(d) < desvioMinimo()) {
    Serial.print(F("   AVISO: desvio menor que o minimo ("));
    Serial.print(desvioMinimo());
    Serial.println(F("). Este bloco NAO sera detectado."));
    return;
  }
  // Limite a 2/3 do caminho entre a base e o bloco; fica o mais perto da base
  int lim = calDet.base + (d * 2) / 3;
  if (d < 0) {
    if (!limInfAtivo() || lim > calDet.limInf) calDet.limInf = lim;
  } else {
    if (!limSupAtivo() || lim < calDet.limSup) calDet.limSup = lim;
  }
  salvarDeteccao();
  mostrarDeteccao();
}

// Comandos < e >: ajustam os passos entre a deteccao e o sensor de cor
void ajustarPassos(long delta) {
  calDet.passosAposDeteccao += delta;
  if (calDet.passosAposDeteccao < 0) calDet.passosAposDeteccao = 0;
  salvarDeteccao();
  Serial.print(F("Passos apos deteccao = "));
  Serial.println(calDet.passosAposDeteccao);
}

// ---------- Menu interativo de calibracao da deteccao (comando k) ----------

// Descarta o que sobrou na entrada serial (ex.: o Enter)
void limparEntrada() {
  delay(20);
  while (Serial.available()) Serial.read();
}

// Espera uma tecla (ignora Enter e espacos)
char esperarTecla() {
  while (true) {
    if (Serial.available()) {
      char c = Serial.read();
      if (c != '\n' && c != '\r' && c != ' ') return c;
    }
  }
}

// Le um numero digitado. Termina no Enter ou 1,5 s apos o ultimo digito.
// Enter vazio ou uma letra cancela (retorna -1).
// O Monitor Serial manda um caractere por vez: "1", "2", "0" viram o numero
// 120 assim: 0*10+1 = 1 -> 1*10+2 = 12 -> 12*10+0 = 120.
long lerNumero() {
  limparEntrada();
  long valor = 0;
  bool temDigito = false;
  unsigned long tUltimo = millis();
  while (true) {
    if (Serial.available()) {
      char c = Serial.read();
      if (c >= '0' && c <= '9') {
        valor = valor * 10 + (c - '0');   // c - '0' converte o caractere no digito
        temDigito = true;
        tUltimo = millis();
      } else if (c == '\n' || c == '\r') {
        if (temDigito) break;
        limparEntrada();
        return -1;               // Enter sem numero = cancelar
      } else if (c != ' ') {
        limparEntrada();
        return -1;               // letra = cancelar
      }
    }
    if (temDigito && millis() - tUltimo > 1500) break;
  }
  limparEntrada();
  return valor;
}

// Pergunta um valor de 0 a 1023; retorna -1 se cancelado
int perguntarValor(const __FlashStringHelper* pergunta) {
  Serial.print(pergunta);
  long v = lerNumero();
  if (v < 0) {
    Serial.println(F("(cancelado)"));
    return -1;
  }
  if (v > 1023) v = 1023;
  Serial.println(v);
  return (int)v;
}

// Mostra a leitura ao vivo ate qualquer tecla ser digitada
void medicaoAoVivo() {
  Serial.println(F("--- Medicao ao vivo (digite qualquer tecla + Enter para parar) ---"));
  limparEntrada();
  int hist[10];
  int n = 0;
  while (!Serial.available()) {
    int v = lerDeteccao();
    hist[n % 10] = v;
    n++;
    int mn = 1023, mx = 0;
    int qtd = (n < 10) ? n : 10;
    for (int i = 0; i < qtd; i++) {
      if (hist[i] < mn) mn = hist[i];
      if (hist[i] > mx) mx = hist[i];
    }
    Serial.print(F("Leitura "));
    Serial.print(v);
    Serial.print(F("  (min "));
    Serial.print(mn);
    Serial.print(F(" / max "));
    Serial.print(mx);
    Serial.print(F(" nas ultimas 10)  -> "));
    Serial.println(passouDetecta(v) ? F("BLOCO") : F("livre"));
    delay(200);
  }
  limparEntrada();
}

// Texto do menu k
void mostrarMenuDeteccao() {
  Serial.println();
  Serial.println(F("===== CALIBRACAO DA DETECCAO ====="));
  mostrarDeteccao();
  Serial.println(F(" 1 - Ver a medicao atual (ao vivo)"));
  Serial.println(F(" 2 - Digitar a base (leitura sem bloco)"));
  Serial.println(F(" 3 - Usar a medicao atual como base"));
  Serial.println(F(" 4 - Digitar o limite INFERIOR (abaixo dele = bloco; 0 desativa)"));
  Serial.println(F(" 5 - Digitar o limite SUPERIOR (acima dele = bloco; 1023 desativa)"));
  Serial.println(F(" 6 - Acompanhar a luz do ambiente: liga/desliga"));
  Serial.println(F(" 7 - Digitar os passos apos deteccao"));
  Serial.println(F(" 8 - Digitar a histerese (folga para liberar o proximo bloco)"));
  Serial.println(F(" 0 - Salvar e sair"));
  Serial.print(F("Escolha: "));
}

// Menu k: calibracao interativa da deteccao (a esteira fica parada)
// Funciona como um "programa dentro do programa": fica num while(true)
// mostrando o menu e executando a opcao digitada, ate o usuario digitar 0.
// Enquanto isso o loop() principal fica parado (por isso a esteira para antes).
void menuDeteccao() {
  // Para a esteira durante a calibracao (motor travado)
  aplicarFase();
  if (estado != PARADO) mudarEstado(PARADO);
  tMsgLcd = 0;
  lcdStatus(F("MENU DETEC."));
  monitorValor = false;
  monitorCor = false;

  while (true) {
    mostrarMenuDeteccao();
    char op = esperarTecla();
    Serial.println(op);
    limparEntrada();

    if (op == '0') break;
    else if (op == '1') medicaoAoVivo();
    else if (op == '2') {
      int v = perguntarValor(F("Base (0 a 1023): "));
      if (v >= 0) { calDet.base = v; baseAtual16 = 16L * v; conferirLimites(); }
    }
    else if (op == '3') {
      calDet.base = mediaDeteccao();
      calDet.ruido = ruidoMedido;
      baseAtual16 = 16L * calDet.base;
      Serial.print(F("Base = "));
      Serial.print(calDet.base);
      Serial.print(F(" (ruido "));
      Serial.print(calDet.ruido);
      Serial.println(F(")"));
      conferirLimites();
    }
    else if (op == '4') {
      int v = perguntarValor(F("Limite inferior (0 desativa): "));
      if (v >= 0) { calDet.limInf = v; conferirLimites(); }
    }
    else if (op == '5') {
      int v = perguntarValor(F("Limite superior (1023 desativa): "));
      if (v >= 0) { calDet.limSup = v; conferirLimites(); }
    }
    else if (op == '6') {
      calDet.acompanharLuz = !calDet.acompanharLuz;
      baseAtual16 = 16L * calDet.base;
      Serial.print(F("Acompanhar a luz: "));
      Serial.println(calDet.acompanharLuz ? F("SIM") : F("NAO"));
    }
    else if (op == '8') {
      int v = perguntarValor(F("Histerese (ex.: 20): "));
      if (v >= 0) { calDet.histerese = v; conferirLimites(); }
    }
    else if (op == '7') {
      Serial.print(F("Passos apos deteccao: "));
      long v = lerNumero();
      if (v >= 0) { calDet.passosAposDeteccao = v; Serial.println(v); }
      else Serial.println(F("(cancelado)"));
    }
    else Serial.println(F("Opcao invalida"));
  }

  salvarDeteccao();
  // Atualiza o estado do sensor com os limites novos (tem bloco agora ou nao?)
  sensorAtivo = passouDetecta(lerDeteccao());
  tCondicao = millis();
  Serial.println(F("Calibracao da deteccao salva. Saindo do menu."));
  lcdEstado();
  mostrarDeteccao();
}

// =====================================================================
// 9. SENSOR DE COR (menu c)
// LED RGB + LDR: mede R, G e B do bloco e classifica pela margem de erro.
// =====================================================================

// Liga / desliga uma cor do LED. No catodo comum (o nosso) o LED acende com
// HIGH; no anodo comum e ao contrario (acende com LOW).
void ledLigar(int pino)    { digitalWrite(pino, ANODO_COMUM ? LOW : HIGH); }
void ledDesligar(int pino) { digitalWrite(pino, ANODO_COMUM ? HIGH : LOW); }

// Leitura do LDR do sensor de cor (media de N_AMOSTRAS conversoes)
// Divisor de tensao: 5V -> LDR -> A0 -> 10k -> GND. Mais luz no LDR = menos
// resistencia = mais tensao no A0 = numero maior. Bloco claro reflete mais
// luz do LED, entao da leitura maior que bloco escuro.
int lerLDR() {
  long soma = 0;
  for (int i = 0; i < N_AMOSTRAS; i++) soma += analogRead(PINO_LDR);
  return soma / N_AMOSTRAS;
}

// Luz refletida com uma cor do LED, descontando a luz ambiente
// 1) mede com o LED apagado (so a luz da sala)
// 2) acende a cor e mede de novo (luz da sala + luz refletida pelo bloco)
// 3) a diferenca e so o que o bloco refletiu daquela cor. Assim a luz da
//    sala atrapalha menos.
int lerComLuz(int pinoLed) {
  int ambiente = lerLDR();       // 1) LED apagado
  ledLigar(pinoLed);
  delay(TEMPO_ESTAB);            // espera o LDR (lento) estabilizar
  int v = lerLDR();              // 2) LED aceso
  ledDesligar(pinoLed);
  delay(TEMPO_ESTAB);            // espera o LDR voltar ao escuro
  int d = v - ambiente;          // 3) so a luz refletida
  return (d < 0) ? 0 : d;        // nunca negativo
}

// Uma leitura R, G e B: uma cor do LED de cada vez.
// O LDR nao enxerga cor, so quantidade de luz. A "cor" aparece porque cada
// bloco reflete diferente cada cor de luz: o amarelo reflete muito vermelho e
// verde e pouco azul; o branco reflete as tres; o preto quase nada.
void lerRGB(int rgb[3]) {
  rgb[0] = lerComLuz(LED_R);
  rgb[1] = lerComLuz(LED_G);
  rgb[2] = lerComLuz(LED_B);
}

// MEDIDA PADRAO do bloco parado. E a mesma no registro e na verificacao,
// para os valores registrados baterem com os valores lidos na operacao:
// media de N_MEDIDAS_COR leituras RGB seguidas.
int variacao[3] = {0, 0, 0};   // max - min de cada canal na ultima medida

// MEDIDA PADRAO (registro e verificacao usam esta mesma funcao)
// Faz N_MEDIDAS_COR (5) leituras RGB e devolve a media de cada canal.
// Tambem guarda a variacao (maior - menor) para mostrar se a leitura esta
// estavel. 5 leituras x 3 cores x 2 esperas de 60 ms = ~1,8 s por bloco.
void medirCor(int rgb[3]) {
  if (AQUECIMENTO_MS > 0) {
    ledLigar(LED_R);
    ledLigar(LED_G);
    ledLigar(LED_B);
    delay(AQUECIMENTO_MS);
    ledDesligar(LED_R);
    ledDesligar(LED_G);
    ledDesligar(LED_B);
    delay(ESCURO_APOS_AQUECIMENTO);   // sem isso o "ambiente" do R sai alto e o R zera
  }
  long soma[3] = {0, 0, 0};          // soma de cada canal (R, G, B)
  int mn[3] = {1023, 1023, 1023};    // menor valor visto de cada canal
  int mx[3] = {0, 0, 0};             // maior valor visto de cada canal
  int uma[3];                        // uma leitura RGB
  for (int n = 0; n < N_MEDIDAS_COR; n++) {
    lerRGB(uma);
    for (int k = 0; k < 3; k++) {
      soma[k] += uma[k];
      if (uma[k] < mn[k]) mn[k] = uma[k];
      if (uma[k] > mx[k]) mx[k] = uma[k];
    }
  }
  for (int k = 0; k < 3; k++) {
    rgb[k] = soma[k] / N_MEDIDAS_COR;   // media = resultado da medida
    variacao[k] = mx[k] - mn[k];
  }
}

// Mostra quanto cada canal variou entre as leituras da ultima medida
void imprimirVariacao() {
  Serial.print(F("  [variacao R"));
  Serial.print(variacao[0]);
  Serial.print(F(" G"));
  Serial.print(variacao[1]);
  Serial.print(F(" B"));
  Serial.print(variacao[2]);
  Serial.print(F("]"));
}

// Escreve "R=.. G=.. B=.." no Monitor Serial
void imprimirRGB(const int rgb[3]) {
  Serial.print(F("R="));   Serial.print(rgb[0]);
  Serial.print(F("  G=")); Serial.print(rgb[1]);
  Serial.print(F("  B=")); Serial.print(rgb[2]);
}

// ---------- Classificacao por MARGEM DE ERRO em cada canal ----------
// A leitura pertence a uma cor se |R - R_ref| <= margem R, |G - G_ref| <= margem G
// e |B - B_ref| <= margem B (uma "caixa" em volta da referencia).
// Se cair em mais de uma caixa, vence a cor mais proxima em relacao as margens.
// Se nao cair em nenhuma: NAO IDENTIFICADO.

const char NOMES_CANAL[3] = {'R', 'G', 'B'};
int ultimaMaisProxima = -1;     // para o monitor

// As 3 cores dos blocos ja foram registradas?
bool coresCalibradas() {
  return calCor.ok[COR_PRETO] && calCor.ok[COR_BRANCO] && calCor.ok[COR_AMARELO];
}

// Maior fracao |diferenca| / margem entre os 3 canais, x1000
// (<= 1000 = dentro da caixa). Conta inteira: float ocupa muita Flash.
// Exemplo: referencia do PRETO R=240 com margem 40 e leitura R=260:
//   |260 - 240| = 20 -> 20 x 1000 / 40 = 500 (usou metade da margem).
// Vale o PIOR dos 3 canais: se um canal passar de 1000, ja esta fora.
long fracaoMargem(const int rgb[3], int i) {
  long maior = 0;
  for (int k = 0; k < 3; k++) {
    int m = calCor.margem[i][k];
    if (m < 1) m = 1;              // evita divisao por zero
    long f = abs(rgb[k] - calCor.ref[i][k]) * 1000L / m;
    if (f > maior) maior = f;
  }
  return maior;
}

// Decide a cor: aquela cujas margens contem R, G e B; senao INDEFINIDA
// Compara a leitura com cada cor registrada (preto, branco, amarelo, fundo).
int classificar(const int rgb[3]) {
  if (!coresCalibradas()) return SEM_CALIBRACAO;
  int melhorDentro = -1;     // melhor cor que contem a leitura (-1 = nenhuma)
  long fDentro = 0;
  ultimaMaisProxima = -1;    // cor mais proxima, mesmo fora (para o monitor m)
  long fProx = 0;
  for (int i = 0; i < N_CORES; i++) {
    if (!calCor.ok[i]) continue;          // cor nao registrada: pula
    long f = fracaoMargem(rgb, i);        // quao longe da cor i (1000 = no limite)
    if (ultimaMaisProxima < 0 || f < fProx) { ultimaMaisProxima = i; fProx = f; }
    // Dentro da caixa da cor i? Se mais de uma cor servir, fica a mais perto.
    if (f <= 1000 && (melhorDentro < 0 || f < fDentro)) { melhorDentro = i; fDentro = f; }
  }
  return (melhorDentro < 0) ? INDEFINIDA : melhorDentro;
}

// Grava as referencias e margens de cor na EEPROM
void salvarCores() {
  calCor.marca = MARCA_COR;
  EEPROM.put(END_COR, calCor);
}

// Avisa quando duas cores tem as caixas sobrepostas nos 3 canais
// Duas caixas se encostam num canal quando a distancia entre as referencias
// e menor que a soma das duas margens. Se isso acontece nos 3 canais, uma
// mesma leitura poderia ser das duas cores.
void conferirSobreposicao() {
  for (int i = 0; i < N_CORES; i++) {
    for (int j = i + 1; j < N_CORES; j++) {
      if (!calCor.ok[i] || !calCor.ok[j]) continue;
      bool sobrepoe = true;
      for (int k = 0; k < 3; k++) {
        int dist = abs(calCor.ref[i][k] - calCor.ref[j][k]);
        if (dist > calCor.margem[i][k] + calCor.margem[j][k]) sobrepoe = false;
      }
      if (sobrepoe) {
        Serial.print(F("   AVISO: as margens de "));
        Serial.print(NOMES_COR[i]);
        Serial.print(F(" e "));
        Serial.print(NOMES_COR[j]);
        Serial.println(F(" se sobrepoem nos 3 canais. Diminua a margem do canal"));
        Serial.println(F("   em que as duas cores mais diferem (ou use a opcao 6)."));
      }
    }
  }
}

// Sugestao de margens: para cada par de cores, o canal em que elas MAIS
// diferem e o que separa as duas; nesse canal a margem fica em 45% da
// diferenca (as duas caixas nao se encostam). Nos outros canais: MARGEM_PADRAO.
void margensAutomaticas() {
  for (int i = 0; i < N_CORES; i++)
    for (int k = 0; k < 3; k++) calCor.margem[i][k] = MARGEM_PADRAO;

  for (int i = 0; i < N_CORES; i++) {
    for (int j = i + 1; j < N_CORES; j++) {
      if (!calCor.ok[i] || !calCor.ok[j]) continue;
      // Acha o canal que mais separa as cores i e j
      int kSep = 0;
      int maiorDif = -1;
      for (int k = 0; k < 3; k++) {
        int d = abs(calCor.ref[i][k] - calCor.ref[j][k]);
        if (d > maiorDif) { maiorDif = d; kSep = k; }
      }
      // Ex.: branco R=416 e amarelo R=365 -> diferenca 51 -> margem 22 em
      // cada um. 22 + 22 = 44 < 51: sobra uma folga entre as duas caixas.
      int lim = (maiorDif * 45) / 100;
      if (lim < MARGEM_MINIMA) lim = MARGEM_MINIMA;
      if (calCor.margem[i][kSep] > lim) calCor.margem[i][kSep] = lim;
      if (calCor.margem[j][kSep] > lim) calCor.margem[j][kSep] = lim;
    }
  }
}

// Mostra as referencias e margens de cada cor
void listarCores() {
  Serial.println(F("   --- Referencias de cor (valor +/- margem) ---"));
  for (int i = 0; i < N_CORES; i++) {
    Serial.print(F("   "));
    Serial.print(NOMES_COR[i]);
    Serial.print(F(": "));
    if (!calCor.ok[i]) {
      Serial.println(F("(nao registrado)"));
      continue;
    }
    for (int k = 0; k < 3; k++) {
      Serial.print(NOMES_CANAL[k]);
      Serial.print(F("="));
      Serial.print(calCor.ref[i][k]);
      Serial.print(F("+/-"));
      Serial.print(calCor.margem[i][k]);
      Serial.print(F("  "));
    }
    Serial.println();
  }
  conferirSobreposicao();
}

// Monitor de cor: uma leitura (sem confirmacao) com a diferenca de cada canal
// para a cor mais proxima, comparada com a margem
void lerCorMonitor() {
  int rgb[3];
  lerRGB(rgb);
  int cor = classificar(rgb);

  Serial.print(F("[medicao] "));
  imprimirRGB(rgb);
  if (cor == SEM_CALIBRACAO && ultimaMaisProxima < 0) {
    Serial.println(F("  -> registre PRETO, BRANCO e AMARELO"));
    return;
  }
  Serial.print(F("  -> "));
  if (cor == SEM_CALIBRACAO) Serial.print(F("(faltam cores)"));
  else if (cor == INDEFINIDA) Serial.print(F("NAO IDENTIFICADO"));
  else Serial.print(NOMES_COR[cor]);

  int i = ultimaMaisProxima;
  if (i >= 0) {
    Serial.print(F("  | dif. para "));
    Serial.print(NOMES_COR[i]);
    Serial.print(F(":"));
    for (int k = 0; k < 3; k++) {
      int d = rgb[k] - calCor.ref[i][k];
      Serial.print(F(" "));
      Serial.print(NOMES_CANAL[k]);
      if (d >= 0) Serial.print(F("+"));
      Serial.print(d);
      Serial.print(F("/"));
      Serial.print(calCor.margem[i][k]);
    }
  }
  Serial.println();
}

// Grava a leitura rgb (feita com medirCor) como referencia da cor i
void salvarReferencia(int i, const int rgb[3]) {
  // Protecao: algum canal zerado = medida errada (LED que nao acendeu ou
  // leitura do ambiente maior que a do LED). Nao registra.
  if (i != COR_FUNDO && (rgb[0] == 0 || rgb[1] == 0 || rgb[2] == 0)) {
    Serial.print(F("   ERRO: canal zerado na leitura ("));
    imprimirRGB(rgb);
    Serial.println(F("). NAO registrado."));
    Serial.println(F("   Confira o LED daquele canal, ANODO_COMUM, os pinos 3, 5 e 6 e o LDR no A0."));
    return;
  }
  bool primeiraVez = !calCor.ok[i];
  bool tinhaAs3 = coresCalibradas();
  for (int k = 0; k < 3; k++) {
    calCor.ref[i][k] = rgb[k];   // a leitura vira a referencia da cor
    // Cor nova comeca com a margem padrao; se ja existia, mantem a margem
    if (primeiraVez || calCor.margem[i][k] < MARGEM_MINIMA) calCor.margem[i][k] = MARGEM_PADRAO;
  }
  calCor.ok[i] = true;
  salvarCores();                 // grava na EEPROM na hora
  Serial.print(F("   "));
  Serial.print(NOMES_COR[i]);
  Serial.print(F(" registrado: "));
  imprimirRGB(calCor.ref[i]);
  Serial.println();

  if (coresCalibradas() && !tinhaAs3) {
    Serial.println(F("   As 3 cores estao registradas! Ajuste as margens de erro (opcao 5)"));
    Serial.println(F("   ou use a sugestao automatica (opcao 6)."));
  } else if (!coresCalibradas()) {
    Serial.print(F("   Faltam:"));
    for (int c = COR_PRETO; c <= COR_AMARELO; c++) {
      if (!calCor.ok[c]) { Serial.print(F(" ")); Serial.print(NOMES_COR[c]); }
    }
    Serial.println();
  }
}

// Mede agora (medida padrao) e grava como referencia da cor i
void calibrarCor(int i) {
  int rgb[3];
  medirCor(rgb);
  salvarReferencia(i, rgb);
}

// ---------- Menu interativo de calibracao de cor (comando c) ----------

// Espera uma resposta: devolve a tecla, ou '\n' se for so Enter
char esperarResposta() {
  while (true) {
    if (Serial.available()) {
      char c = Serial.read();
      if (c == '\r') c = '\n';
      if (c != ' ') {
        limparEntrada();
        return c;
      }
    }
  }
}

// Pergunta a cor: 1 preto, 2 branco, 3 amarelo, 4 fundo. -1 = cancelado
int perguntarCor(bool incluirFundo) {
  Serial.print(F("Qual cor? 1 = PRETO, 2 = BRANCO, 3 = AMARELO"));
  if (incluirFundo) Serial.print(F(", 4 = FUNDO"));
  Serial.println(F(", 0 = cancelar"));
  char c = esperarTecla();
  limparEntrada();
  int ultima = incluirFundo ? '4' : '3';
  if (c >= '1' && c <= ultima) return c - '1';
  Serial.println(F("(cancelado)"));
  return -1;
}

// Mede ao vivo ate qualquer tecla ser digitada
void medicaoCorAoVivo() {
  Serial.println(F("--- Medicao de cor ao vivo (digite qualquer tecla + Enter para parar) ---"));
  Serial.println(F("    Atencao: medindo sem parar, o LDR 'aquece' e os valores sobem um pouco."));
  Serial.println(F("    Para conferir como a esteira le, use o registro (opcao 2) ou o comando r."));
  limparEntrada();
  while (!Serial.available()) lerCorMonitor();
  limparEntrada();
}

// Registra blocos usando a esteira no sentido 2: espera o sensor de deteccao,
// anda os passos ate o sensor de cor, para e pergunta qual cor registrar
void registrarComEsteira() {
  if (!limInfAtivo() && !limSupAtivo()) {
    Serial.println(F("A deteccao nao esta calibrada: use o menu k antes"));
    return;
  }
  // Faz o mesmo caminho que o bloco faz na operacao (detecta -> anda os
  // passos -> para -> mede). Assim a referencia e medida na mesma posicao em
  // que o bloco vai estar quando a esteira estiver separando.
  while (true) {
    Serial.println(F("Coloque um bloco na esteira. Esteira andando no sentido 2..."));
    Serial.println(F("(digite qualquer tecla + Enter para cancelar)"));
    limparEntrada();
    sensorAtivo = passouDetecta(lerDeteccao());   // bloco que ja estiver na frente nao conta
    tCondicao = millis();
    tUltimoPasso = micros();
    aplicarFase();

    // Anda (sentido -1 = o comando 2) ate o sensor ver um bloco ou o
    // usuario digitar algo para cancelar
    bool detectou = false;
    while (!Serial.available()) {
      passoNaHora(-1);
      if (chegouObjeto()) { detectou = true; break; }
    }
    if (!detectou) {
      limparEntrada();
      aplicarFase();
      Serial.println(F("Registro cancelado"));
      return;
    }

    Serial.println(F("Bloco detectado! Levando ate o sensor de cor..."));
    // Anda os "passos apos deteccao": a distancia entre os dois sensores
    long n = 0;
    while (n < calDet.passosAposDeteccao) {
      if (passoNaHora(-1)) n++;
    }
    aplicarFase();   // esteira parada e travada

    // Mede JA, do mesmo jeito que na verificacao, e so depois pergunta a cor
    int rgb[3];
    medirCor(rgb);
    Serial.print(F("Leitura do bloco (media de "));
    Serial.print(N_MEDIDAS_COR);
    Serial.print(F("): "));
    imprimirRGB(rgb);
    imprimirVariacao();
    int atual = classificar(rgb);
    Serial.print(F("  (hoje seria: "));
    if (atual == SEM_CALIBRACAO) Serial.print(F("sem calibracao"));
    else if (atual == INDEFINIDA) Serial.print(F("NAO IDENTIFICADO"));
    else Serial.print(NOMES_COR[atual]);
    Serial.println(F(")"));

    int cor = perguntarCor(false);
    if (cor >= 0) salvarReferencia(cor, rgb);
    else Serial.println(F("Bloco descartado (nada registrado)"));

    Serial.println(F("Enter = proximo bloco | 0 = voltar ao menu"));
    if (esperarResposta() == '0') return;
  }
}

// Menu c, opcao 5: digitar a margem de R, G e B de uma cor
void ajustarMargens() {
  if (!coresCalibradas()) {
    Serial.println(F("Registre PRETO, BRANCO e AMARELO antes de ajustar as margens"));
    return;
  }
  int i = perguntarCor(true);
  if (i < 0) return;
  if (!calCor.ok[i]) {
    Serial.println(F("Esta cor ainda nao foi registrada"));
    return;
  }
  Serial.print(F("Margens de "));
  Serial.print(NOMES_COR[i]);
  Serial.println(F(" (Enter vazio mantem o valor atual):"));
  for (int k = 0; k < 3; k++) {
    Serial.print(F("   Margem "));
    Serial.print(NOMES_CANAL[k]);
    Serial.print(F(" (referencia "));
    Serial.print(calCor.ref[i][k]);
    Serial.print(F(", margem atual "));
    Serial.print(calCor.margem[i][k]);
    Serial.print(F("): "));
    long v = lerNumero();
    if (v < 0) {
      Serial.println(F("(mantida)"));
    } else {
      if (v < MARGEM_MINIMA) v = MARGEM_MINIMA;
      if (v > 1023) v = 1023;
      calCor.margem[i][k] = v;
      Serial.println(v);
    }
  }
  salvarCores();
  listarCores();
}

// Texto do menu c
void mostrarMenuCor() {
  Serial.println();
  Serial.println(F("===== CALIBRACAO DE COR ====="));
  listarCores();
  Serial.println(F(" 1 - Ver a medicao atual (ao vivo)"));
  Serial.println(F(" 2 - Registrar cores com a esteira (sentido 2, para no sensor de cor)"));
  Serial.println(F(" 3 - Registrar uma cor no lugar (esteira parada)"));
  Serial.println(F(" 4 - Registrar o FUNDO (esteira vazia sob o sensor de cor)"));
  Serial.println(F(" 5 - Ajustar a margem de erro de R, G e B de uma cor"));
  Serial.println(F(" 6 - Sugerir margens automaticamente"));
  Serial.println(F(" 7 - Apagar todas as cores"));
  Serial.println(F(" 0 - Salvar e sair"));
  Serial.print(F("Escolha: "));
}

// Menu c: calibracao interativa das cores (a esteira fica parada)
// Mesmo formato do menu k: while(true) mostra o menu e executa a opcao
// digitada ate o usuario digitar 0.
void menuCor() {
  aplicarFase();
  if (estado != PARADO) mudarEstado(PARADO);
  tMsgLcd = 0;
  lcdStatus(F("MENU COR"));
  monitorValor = false;
  monitorCor = false;

  while (true) {
    mostrarMenuCor();
    char op = esperarTecla();
    Serial.println(op);
    limparEntrada();

    if (op == '0') break;
    else if (op == '1') medicaoCorAoVivo();
    else if (op == '2') registrarComEsteira();
    else if (op == '3') {
      int rgb[3];
      medirCor(rgb);
      Serial.print(F("Leitura do bloco: "));
      imprimirRGB(rgb);
      imprimirVariacao();
      Serial.println();
      int i = perguntarCor(false);
      if (i >= 0) salvarReferencia(i, rgb);
    }
    else if (op == '4') calibrarCor(COR_FUNDO);
    else if (op == '5') ajustarMargens();
    else if (op == '6') {
      margensAutomaticas();
      salvarCores();
      Serial.println(F("Margens sugeridas:"));
      listarCores();
    }
    else if (op == '7') {
      Serial.println(F("Apagar TODAS as cores? Digite 9 para confirmar"));
      if (esperarTecla() == '9') {
        for (int i = 0; i < N_CORES; i++) calCor.ok[i] = false;
        salvarCores();
        Serial.println(F("Cores apagadas"));
      } else {
        Serial.println(F("(cancelado)"));
      }
      limparEntrada();
    }
    else Serial.println(F("Opcao invalida"));
  }
  salvarCores();
  Serial.println(F("Calibracao de cor salva. Saindo do menu."));
  lcdEstado();
}

// =====================================================================
// 10. LCD
// Display 16x2 I2C: contagem por cor (linha 1) e estado (linha 2).
// =====================================================================

// O LCD tem 16 colunas (0 a 15) e 2 linhas (0 e 1). setCursor(coluna, linha)
// escolhe onde escrever. Como escrever no LCD pelo I2C e lento, o programa so
// escreve quando algo muda (nova contagem, novo estado), nunca a cada loop.

// Limita a 99 para caber em 2 digitos no LCD
int ate99(long v) { return (v > 99) ? 99 : (int)v; }

// Escreve um numero com 2 digitos (7 -> "07"). Substitui o snprintf,
// que ocupa muita memoria de programa.
void lcdDoisDigitos(long v) {
  int n = ate99(v);
  if (n < 10) lcd.print('0');
  lcd.print(n);
}

// Linha 1: contagem de cada cor -> "P:00 B:00 A:00  "
void lcdContagem() {
  lcd.setCursor(0, 0);
  lcd.print(F("P:"));
  lcdDoisDigitos(contagem[COR_PRETO]);
  lcd.print(F(" B:"));
  lcdDoisDigitos(contagem[COR_BRANCO]);
  lcd.print(F(" A:"));
  lcdDoisDigitos(contagem[COR_AMARELO]);
  lcd.print(F("  "));
}

// Completa a linha 2 com espacos ate a coluna 12 e escreve "N:xx" no fim
// (os espacos apagam o que sobrou de um texto anterior mais comprido).
// Linha 2:  colunas 0-11 = estado ou cor lida | colunas 12-15 = "N:xx"
void lcdFimLinha2(int usados) {
  for (int i = usados; i < 12; i++) lcd.print(' ');
  lcd.print(F("N:"));
  lcdDoisDigitos(naoIdentificados);
}

// Linha 2 do LCD com um texto fixo (guardado na Flash)
void lcdStatus(const __FlashStringHelper* txt) {
  lcd.setCursor(0, 1);
  lcdFimLinha2(lcd.print(txt));   // print devolve quantas letras escreveu
}

// Linha 2 com o estado atual da esteira
void lcdEstado() {
  switch (estado) {
    case PARADO:       lcdStatus(F("PARADO")); break;
    case RODANDO:      lcdStatus(F("RODANDO")); break;
    case AVANCANDO:    lcdStatus(F("POSICIONA")); break;
    case LENDO_COR:    lcdStatus(F("LENDO COR")); break;
    case PAUSA_SENSOR: lcdStatus(F("AGUARDA p")); break;
    case PAUSA_MANUAL: lcdStatus(F("PAUSADO")); break;
  }
}

// Mostra a cor lida por LCD_MSG_MS (depois volta ao estado)
void lcdMostrarCor(int cor) {
  lcd.setCursor(0, 1);
  int usados;
  if (cor >= COR_PRETO && cor <= COR_AMARELO) {
    usados = lcd.print(F("> "));
    usados += lcd.print(NOMES_COR[cor]);
  }
  else if (cor == SEM_CALIBRACAO) usados = lcd.print(F("SEM CALIB."));
  else usados = lcd.print(F("> NAO IDENT"));
  lcdFimLinha2(usados);
  tMsgLcd = millis() + LCD_MSG_MS;   // quando apagar a mensagem (ver abaixo)
}

// Depois de LCD_MSG_MS, tira a cor lida da tela e volta ao estado
void conferirMsgLcd() {
  if (tMsgLcd != 0 && (long)(millis() - tMsgLcd) >= 0) {
    tMsgLcd = 0;
    lcdEstado();
  }
}

// Mostra a contagem no Monitor Serial e no LCD
void imprimirContagem() {
  Serial.print(F("   Contagem: PRETO "));
  Serial.print(contagem[COR_PRETO]);
  Serial.print(F(" | BRANCO "));
  Serial.print(contagem[COR_BRANCO]);
  Serial.print(F(" | AMARELO "));
  Serial.print(contagem[COR_AMARELO]);
  Serial.print(F(" | NAO IDENTIFICADO "));
  Serial.println(naoIdentificados);
  lcdContagem();
}

// Le a cor do bloco parado sob o sensor e atualiza a contagem
// contar = true na operacao (conta e mostra no LCD); false no comando r (so mostra).
// Devolve a cor lida, para o loop() agendar o servo dela.
int lerCorDoBloco(bool contar) {
  unsigned long t0 = millis();
  int rgb[3];
  medirCor(rgb);                  // media de 5 leituras R, G, B
  int cor = classificar(rgb);     // compara com as cores registradas

  // (desligado) le de novo e so aceita se as duas leituras concordarem
  if (CONFIRMAR_LEITURA && cor >= 0) {
    int rgb2[3];
    medirCor(rgb2);
    if (classificar(rgb2) != cor) cor = INDEFINIDA;
  }
  unsigned long dt = millis() - t0;

  imprimirRGB(rgb);
  imprimirVariacao();
  Serial.print(F("  -> "));
  if (cor == SEM_CALIBRACAO) Serial.print(F("SEM CALIBRACAO DE COR (use o menu c)"));
  else if (cor == INDEFINIDA) Serial.print(F("NAO IDENTIFICADO"));
  else Serial.print(NOMES_COR[cor]);
  Serial.print(F("  ("));
  Serial.print(dt);
  Serial.println(F(" ms)"));

  if (cor == COR_FUNDO) {
    Serial.println(F("   O sensor de cor viu a esteira vazia: ajuste os passos apos deteccao (< >)"));
  }
  if (!contar) return cor;
  // A cor e o indice do vetor: contagem[0] = preto, [1] = branco, [2] = amarelo
  if (cor >= COR_PRETO && cor <= COR_AMARELO) contagem[cor]++;
  else naoIdentificados++;
  imprimirContagem();
  lcdMostrarCor(cor);
  return cor;
}

// =====================================================================
// 11. SERVOS: ACIONAMENTO (menu e)
// Aciona cada servo quando o bloco da cor dele chega; sinal PWM de 50 Hz.
// =====================================================================
// COMO O PWM CONTROLA O SERVO: a biblioteca Servo manda um pulso a cada
// 20 ms (50 Hz). A LARGURA do pulso diz o angulo:
//   ~1,0 ms -> 0 graus | ~1,5 ms -> 90 graus | ~2,0 ms -> 180 graus
// write(angulo) muda a largura do pulso; attach(pino) liga o sinal no pino;
// detach() desliga o sinal (o servo fica solto). O pulso e gerado pelo
// Timer1 do ATmega328P, por interrupcao, entao o servo funciona em qualquer
// pino digital (aqui 4, 7 e 12), nao so nos pinos marcados com ~.

// Nome da cor que o servo atende (ou TODAS)
const char* nomeCorServo(byte c) {
  return (c == COR_TODAS) ? "TODAS" : NOMES_COR[c];
}

// Grava a configuracao dos servos na EEPROM
void salvarServos() {
  calServo.marca = MARCA_SERVO;
  EEPROM.put(END_SERVO, calServo);
}

// Valores iniciais: so o servo 1 ativo, posicional, 10 -> 100 graus
void servosPadrao() {
  for (int i = 0; i < N_SERVOS; i++) {
    calServo.s[i].ativo = false;
    calServo.s[i].cor = COR_TODAS;
    calServo.s[i].passos = 500;
    calServo.s[i].tipo = TIPO_POSICIONAL;   // SG90 comum: 0 a 180 graus
    calServo.s[i].repouso = 10;    // longe do batente do 0 grau
    calServo.s[i].acao = 100;
    calServo.s[i].tempoMs = 500;
  }
  calServo.s[0].ativo = true;   // servo 1 ligado para os testes
}

// Coloca o servo na posicao de repouso (posicional) ou parado (continuo)
void servoRepouso(int i) {
  CfgServo &c = calServo.s[i];
  if (!c.ativo) {
    if (servos[i].attached()) servos[i].detach();
    return;
  }
  if (c.tipo == TIPO_POSICIONAL) {
    servos[i].write(c.repouso);     // posicao definida ANTES de ligar: sem o pulo para 90 graus
    if (!servos[i].attached()) servos[i].attach(PINOS_SERVO[i]);
    if (SOLTAR_SERVO_EM_REPOUSO) {
      delay(400);                   // tempo para chegar ao repouso
      servos[i].detach();
    }
  } else {
    // continuo: solta o sinal para garantir que fique parado
    if (servos[i].attached()) servos[i].detach();
  }
}

// Aciona o servo i (a esteira fica parada e travada durante o movimento)
// Sequencia: para o motor -> servo vai ao angulo de acao (empurra o bloco)
// -> espera -> volta ao repouso -> desliga o sinal -> esteira continua.
void acionarServo(int i) {
  CfgServo &c = calServo.s[i];   // & = apelido: c e o proprio calServo.s[i]
  // Desliga as bobinas do motor enquanto o servo se mexe: os dois juntos
  // puxariam muita corrente e poderiam reiniciar o Arduino.
  if (SOLTAR_MOTOR_NO_SERVO) soltarBobinas();
  else aplicarFase();
  Serial.print(F(">> Servo "));
  Serial.print(i + 1);
  Serial.println(F(" acionado"));
  lcd.setCursor(0, 1);
  lcd.print(F("SERVO "));
  lcd.print(i + 1);
  lcdFimLinha2(7);
  servos[i].write(c.acao);          // posicao definida ANTES de ligar
  if (!servos[i].attached()) servos[i].attach(PINOS_SERVO[i]);
  delay(c.tempoMs);                 // tempo com o braco empurrando
  if (c.tipo == TIPO_POSICIONAL) {
    servos[i].write(c.repouso);
    delay(400);                     // tempo para voltar ao repouso
    if (SOLTAR_SERVO_EM_REPOUSO) servos[i].detach();
  } else {
    servos[i].write(c.repouso);     // ~90 = parado
    delay(50);
    servos[i].detach();             // sem sinal: garante que pare
  }
  aplicarFase();                    // religa as bobinas do motor
  tUltimoPasso = micros();          // a esteira continua do ponto em que parou
  tMsgLcd = 0;
  lcdEstado();
}

// Depois da leitura de cor: agenda os servos que atendem essa cor
// O bloco ainda esta embaixo do sensor de cor; o servo esta mais a frente.
// Entao o bloco entra na fila com os passos que faltam ate o servo.
void agendarServos(int cor) {
  if (cor < COR_PRETO || cor > COR_AMARELO) return;   // nao identificado: rejeito
  for (int i = 0; i < N_SERVOS; i++) {
    CfgServo &c = calServo.s[i];
    if (!c.ativo) continue;                              // servo desligado
    if (c.cor != COR_TODAS && c.cor != cor) continue;    // servo de outra cor
    if (c.passos <= 0) {                                 // servo no proprio sensor
      acionarServo(i);
      continue;
    }
    if (nFila >= MAX_FILA) {
      Serial.println(F("AVISO: fila de blocos cheia, servo nao agendado"));
      continue;
    }
    // Entra no fim da fila: servo i, faltando c.passos passos
    fila[nFila].servo = i;
    fila[nFila].restante = c.passos;
    nFila++;
    Serial.print(F("   Servo "));
    Serial.print(i + 1);
    Serial.print(F(" sera acionado daqui a "));
    Serial.print(c.passos);
    Serial.println(F(" passos"));
  }
}

// Aciona os servos cujo bloco ja chegou (chamada no loop)
// O passoNaHora() desconta 1 de cada bloco da fila a cada passo; aqui o
// programa ve quem chegou a zero.
void conferirFila() {
  for (int i = 0; i < nFila; ) {
    if (fila[i].restante <= 0) {
      int sv = fila[i].servo;
      // Tira o bloco da fila: puxa os seguintes uma posicao para frente
      for (int j = i; j < nFila - 1; j++) fila[j] = fila[j + 1];
      nFila--;
      acionarServo(sv);
      // (nao faz i++: o proximo bloco agora esta na posicao i)
    } else {
      i++;
    }
  }
}

// Mostra a configuracao de um servo
void mostrarServo(int i) {
  CfgServo &c = calServo.s[i];
  Serial.print(F("   Servo "));
  Serial.print(i + 1);
  Serial.print(F(" (pino "));
  Serial.print(PINOS_SERVO[i]);
  Serial.print(F("): "));
  if (!c.ativo) {
    Serial.println(F("DESATIVADO"));
    return;
  }
  Serial.print(F("cor "));
  Serial.print(nomeCorServo(c.cor));
  Serial.print(F(" | "));
  Serial.print(c.passos);
  Serial.print(F(" passos apos a leitura | "));
  if (c.tipo == TIPO_POSICIONAL) {
    Serial.print(F("posicional: repouso "));
    Serial.print(c.repouso);
    Serial.print(F(" graus, acionado "));
    Serial.print(c.acao);
    Serial.print(F(" graus por "));
  } else {
    Serial.print(F("360 graus: parado em "));
    Serial.print(c.repouso);
    Serial.print(F(", gira em "));
    Serial.print(c.acao);
    Serial.print(F(" por "));
  }
  Serial.print(c.tempoMs);
  Serial.println(F(" ms"));
}

// Texto do menu e
void mostrarMenuServos(int sel) {
  Serial.println();
  Serial.println(F("===== SERVOS ====="));
  for (int i = 0; i < N_SERVOS; i++) mostrarServo(i);
  Serial.print(F("Editando o SERVO "));
  Serial.println(sel + 1);
  Serial.println(F(" 1 - Escolher outro servo (1, 2 ou 3)"));
  Serial.println(F(" 2 - Ativar / desativar"));
  Serial.println(F(" 3 - Cor que aciona (preto, branco, amarelo ou todas)"));
  Serial.println(F(" 4 - Passos da esteira apos a leitura da cor"));
  Serial.println(F(" 5 - Tipo: posicional (0 a 180 graus) / 360 graus (rotacao continua)"));
  Serial.println(F(" 6 - Repouso: angulo (posicional) ou valor de parado, ~90 (360 graus)"));
  Serial.println(F(" 7 - Acionado: angulo (posicional) ou velocidade 0 a 180 (360 graus)"));
  Serial.println(F(" 8 - Tempo acionado em ms (360 graus: ajuste ate dar 1 volta)"));
  Serial.println(F(" 9 - Testar o servo agora"));
  Serial.println(F(" 0 - Salvar e sair"));
  Serial.print(F("Escolha: "));
}

// Menu e: configuracao e teste dos servos (a esteira fica parada)
void menuServos() {
  aplicarFase();
  if (estado != PARADO) mudarEstado(PARADO);
  tMsgLcd = 0;
  lcdStatus(F("MENU SERVOS"));
  monitorValor = false;
  monitorCor = false;
  int sel = 0;

  while (true) {
    mostrarMenuServos(sel);
    char op = esperarTecla();
    Serial.println(op);
    limparEntrada();
    CfgServo &c = calServo.s[sel];

    if (op == '0') break;
    else if (op == '1') {
      Serial.println(F("Qual servo? 1, 2 ou 3"));
      char t = esperarTecla();
      limparEntrada();
      if (t >= '1' && t <= '3') sel = t - '1';
    }
    else if (op == '2') {
      c.ativo = !c.ativo;
      servoRepouso(sel);
      Serial.println(c.ativo ? F("Servo ATIVADO") : F("Servo DESATIVADO"));
    }
    else if (op == '3') {
      Serial.println(F("Cor: 1 = PRETO, 2 = BRANCO, 3 = AMARELO, 4 = TODAS"));
      char t = esperarTecla();
      limparEntrada();
      if (t >= '1' && t <= '4') c.cor = t - '1';
    }
    else if (op == '4') {
      Serial.print(F("Passos apos a leitura (atual "));
      Serial.print(c.passos);
      Serial.print(F("): "));
      long v = lerNumero();
      if (v >= 0) { c.passos = v; Serial.println(v); }
      else Serial.println(F("(mantido)"));
    }
    else if (op == '5') {
      c.tipo = (c.tipo == TIPO_POSICIONAL) ? TIPO_CONTINUO : TIPO_POSICIONAL;
      if (c.tipo == TIPO_CONTINUO) { c.repouso = 90; c.acao = 180; c.tempoMs = 700; }
      else { c.repouso = 10; c.acao = 100; c.tempoMs = 500; }
      servoRepouso(sel);
      Serial.println(c.tipo == TIPO_POSICIONAL ? F("Tipo: POSICIONAL (valores padrao: 10 -> 100 graus)")
                                               : F("Tipo: 360 GRAUS (valores padrao: parado 90, gira 180)"));
    }
    else if (op == '6') {
      int v = perguntarValor(F("Repouso (0 a 180): "));
      if (v >= 0) { c.repouso = (v > 180) ? 180 : v; servoRepouso(sel); }
    }
    else if (op == '7') {
      int v = perguntarValor(F("Acionado (0 a 180): "));
      if (v >= 0) c.acao = (v > 180) ? 180 : v;
    }
    else if (op == '8') {
      Serial.print(F("Tempo em ms (atual "));
      Serial.print(c.tempoMs);
      Serial.print(F("): "));
      long v = lerNumero();
      if (v >= 0) { c.tempoMs = (v > 10000) ? 10000 : v; Serial.println(c.tempoMs); }
      else Serial.println(F("(mantido)"));
    }
    else if (op == '9') {
      if (!c.ativo) Serial.println(F("Ative o servo antes de testar (opcao 2)"));
      else acionarServo(sel);
    }
    else Serial.println(F("Opcao invalida"));
  }
  salvarServos();
  Serial.println(F("Servos salvos. Saindo do menu."));
  lcdEstado();
}

// =====================================================================
// 12. ACOES DA ESTEIRA E MENU PRINCIPAL
// Ligar, pausar, retomar e os comandos do Monitor Serial.
// =====================================================================

// Troca o estado da esteira e mostra no Monitor Serial e no LCD
void mudarEstado(int novo) {
  estado = novo;
  Serial.print(F(">> "));
  Serial.println(NOMES_ESTADO[estado]);
  if (tMsgLcd == 0) lcdEstado();   // se a cor lida estiver na tela, espera ela sair
}

// Liga a esteira no sentido dir (o comando 2 usa dir = -1, o sentido
// em que os blocos vao do sensor para os servos)
void ligar(int dir) {
  if (monitorCor) {
    monitorCor = false;
    Serial.println(F("Monitor de cor: DESLIGADO (esteira ligada)"));
  }
  sentido = dir;
  tUltimoPasso = micros();   // comeca a contar o tempo do proximo passo agora
  bloqueioPassos = 0;        // aceita um bloco logo de cara
  aplicarFase();             // energiza as bobinas
  mudarEstado(RODANDO);
}

// Volta a andar depois de uma parada (com rearme da deteccao)
void retomar() {
  tUltimoPasso = micros();
  // O bloco que acabou de ser lido ainda esta perto do sensor de deteccao:
  // ignora novos blocos nos proximos PASSOS_REARME passos.
  bloqueioPassos = PASSOS_REARME;
  mudarEstado(RODANDO);
}

// A esteira esta em movimento agora?
bool esteiraAndando() {
  return estado == RODANDO || estado == AVANCANDO;
}

// Menu principal (comando ?): um comando por linha, no mesmo formato
// dos menus de cor (c), deteccao (k) e servos (e)
void menu() {
  Serial.println();
  Serial.println(F("===== ESTEIRA SEPARADORA DE CORES ====="));
  Serial.print(F("   Estado: "));
  Serial.print(NOMES_ESTADO[estado]);
  Serial.print(F(" | "));
  Serial.print(RPM);
  Serial.println(F(" rpm"));
  imprimirContagem();
  Serial.println(F("--- OPERACAO ---"));
  Serial.println(F(" 2 - Ligar a esteira"));
  Serial.println(F(" p - Pausar / continuar"));
  Serial.println(F(" z - Zerar a contagem"));
  Serial.println(F("--- CALIBRACAO ---"));
  Serial.println(F(" k - Menu do sensor de deteccao"));
  Serial.println(F(" c - Menu das cores"));
  Serial.println(F(" e - Menu dos servos"));
  Serial.println(F("--- TESTES ---"));
  Serial.println(F(" r - Ler a cor agora (esteira parada)"));
  Serial.println(F(" m - Monitor de cor ao vivo: liga/desliga"));
  Serial.println(F(" v - Monitor da deteccao: liga/desliga"));
  Serial.println(F(" < - Passos apos deteccao -20"));
  Serial.println(F(" > - Passos apos deteccao +20"));
  Serial.println(F(" L - Calibracao rapida: leitura SEM bloco"));
  Serial.println(F(" O - Calibracao rapida: leitura COM bloco"));
  Serial.println(F("--- INFORMACOES ---"));
  Serial.println(F(" i - Mostrar todas as calibracoes"));
  Serial.println(F(" ? - Mostrar este menu"));
  Serial.println(F("Digite o comando:"));
}

// Comando i: todas as calibracoes (deteccao, cores e servos)
void mostrarCalibracoes() {
  Serial.println();
  Serial.println(F("=========================== CALIBRACOES ==========================="));
  Serial.println(F(" DETECCAO"));
  mostrarDeteccao();
  Serial.println(F(" CORES"));
  listarCores();
  Serial.println(F(" SERVOS"));
  for (int i = 0; i < N_SERVOS; i++) mostrarServo(i);
  Serial.println(F("==================================================================="));
}

// Executa o comando digitado no Monitor Serial
// (cada tecla e uma letra; o loop() chama esta funcao para cada uma)
void tratarComando(char c) {
  if (c == '2') ligar(-1);
  else if (c == 'p') {
    // O mesmo p pausa ou continua, dependendo do estado atual
    if (esteiraAndando()) {
      estadoAntesPausa = estado;   // lembra se estava RODANDO ou AVANCANDO
      aplicarFase();               // motor travado no lugar
      mudarEstado(PAUSA_MANUAL);
    } else if (estado == PAUSA_MANUAL) {
      tUltimoPasso = micros();
      mudarEstado(estadoAntesPausa);   // continua exatamente de onde parou
    } else if (estado == PAUSA_SENSOR) {
      retomar();
    } else {
      Serial.println(F(">> Esteira desligada: use 2 para ligar"));
    }
  }
  else if (c == 'r') {
    if (esteiraAndando()) Serial.println(F("Pare a esteira antes de ler (p)"));
    else lerCorDoBloco(false);
  }
  else if (c == 'm') {
    if (esteiraAndando()) {
      Serial.println(F("Pare a esteira antes de ligar o monitor de cor (p)"));
    } else {
      monitorCor = !monitorCor;
      Serial.println(monitorCor ? F("Monitor de cor: LIGADO (m para desligar)") : F("Monitor de cor: DESLIGADO"));
    }
  }
  else if (c == 'z') {
    for (int k = 0; k < 3; k++) contagem[k] = 0;
    naoIdentificados = 0;
    blocos = 0;
    Serial.println(F("Contagem zerada"));
    lcdContagem();
    if (tMsgLcd == 0) lcdEstado();
  }
  else if (c == 'v') {
    monitorValor = !monitorValor;
    Serial.println(monitorValor ? F("Monitor da deteccao: LIGADO") : F("Monitor da deteccao: DESLIGADO"));
  }
  else if (c == 'k') menuDeteccao();
  else if (c == 'L') calibrarLivre();
  else if (c == 'O') calibrarObjeto();
  else if (c == '<') ajustarPassos(-20);
  else if (c == '>') ajustarPassos(20);
  else if (c == 'c') menuCor();
  else if (c == 'e') menuServos();
  else if (c == 'i') mostrarCalibracoes();
  else if (c == '?') menu();
}

// =====================================================================
// 13. PROGRAMA PRINCIPAL
// setup(): prepara tudo uma vez | loop(): repete o ciclo da esteira.
// =====================================================================

// Ao ligar: acende vermelho, verde e azul para conferir o LED RGB
void autotesteLed() {
  const int leds[3] = {LED_R, LED_G, LED_B};
  const char* nomes[3] = {"vermelho", "verde", "azul"};
  for (int k = 0; k < 3; k++) {
    Serial.print(F("Autoteste do LED: "));
    Serial.println(nomes[k]);
    ledLigar(leds[k]);
    delay(400);
    ledDesligar(leds[k]);
  }
}

// setup(): roda UMA vez ao ligar. Configura pinos e LCD,
// carrega as calibracoes da EEPROM e faz o autoteste.
void setup() {
  // --- Pinos ---
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(LED_R, OUTPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_B, OUTPUT);
  // Pull-up interno no A1: se o fio do sensor soltar, a leitura vai para
  // 1023 em vez de ficar "flutuando" com valores aleatorios.
  pinMode(PINO_DETECCAO, INPUT_PULLUP);
  soltarBobinas();
  ledDesligar(LED_R);
  ledDesligar(LED_G);
  ledDesligar(LED_B);
  Serial.begin(9600);   // Monitor Serial a 9600 baud

  // --- LCD ---
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print(F("Esteira de cores"));
  lcd.setCursor(0, 1);
  lcd.print(F("Iniciando...    "));

  // --- Calibracoes salvas na EEPROM ---
  // EEPROM.get copia os bytes da EEPROM para a variavel. Se a marca nao
  // bater, a EEPROM esta vazia (placa nova): usa valores padrao e avisa
  // qual menu calibrar.
  EEPROM.get(END_DET, calDet);
  if (calDet.marca != MARCA_DET) {
    calDet.base = 900;
    calDet.limInf = 600;
    calDet.limSup = 1023;
    calDet.passosAposDeteccao = 0;
    calDet.ruido = 3;
    calDet.acompanharLuz = false;
    calDet.histerese = 20;
    salvarDeteccao();
    Serial.println(F("Deteccao sem calibracao: use o menu k (ou L e O)"));
  }
  baseAtual16 = 16L * calDet.base;

  EEPROM.get(END_COR, calCor);
  if (calCor.marca != MARCA_COR) {
    for (int i = 0; i < N_CORES; i++) calCor.ok[i] = false;   // nenhuma cor registrada
    salvarCores();
    Serial.println(F("Cor sem calibracao: use o menu c"));
  }

  EEPROM.get(END_SERVO, calServo);
  if (calServo.marca != MARCA_SERVO) {
    servosPadrao();
    salvarServos();
    Serial.println(F("Servos com valores padrao (menu e)"));
  }
  for (int i = 0; i < N_SERVOS; i++) servoRepouso(i);   // bracos no repouso

  // --- Pronto para comecar ---
  autotesteLed();
  sensorAtivo = passouDetecta(lerDeteccao());
  tCondicao = millis();
  menu();
  lcdContagem();
  lcdEstado();
}

// loop(): roda sem parar. Le os comandos, le o sensor de deteccao e
// executa a maquina de estados da esteira.
// Nada aqui usa delay() longo: cada volta do loop leva menos de 1 ms (fora a
// leitura de cor), entao o motor, o sensor e os comandos andam "juntos".
void loop() {
  // 1) Comandos digitados no Monitor Serial (ignora Enter e espacos)
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r' && c != ' ') tratarComando(c);
  }

  // 2) Tarefas que rodam em toda volta, em qualquer estado
  bool chegou = chegouObjeto();            // um bloco acabou de chegar?
  if (esteiraAndando()) conferirTravado(); // sensor preso em BLOCO?
  if (nFila > 0) conferirFila();           // algum bloco chegou no servo?
  conferirMsgLcd();                        // hora de tirar a cor da tela?

  if (monitorCor && !esteiraAndando() && estado != LENDO_COR) {
    lerCorMonitor();                       // comando m ligado
  }

  // 3) Maquina de estados: executa so a parte do estado atual.
  //    PARADO, PAUSA_SENSOR e PAUSA_MANUAL nao tem case: neles o motor
  //    simplesmente nao anda.
  switch (estado) {
    // Andando e esperando um bloco
    case RODANDO:
      passoNaHora(sentido);
      // So aceita o bloco se o rearme ja terminou (ver retomar)
      if (chegou && bloqueioPassos == 0) {
        blocos++;
        Serial.print(F(">> Bloco "));
        Serial.print(blocos);
        Serial.println(F(" detectado"));
        passosAvanco = 0;
        if (calDet.passosAposDeteccao > 0) mudarEstado(AVANCANDO);
        else mudarEstado(LENDO_COR);
      }
      break;

    // Bloco detectado: anda ate ele ficar embaixo do sensor de cor
    case AVANCANDO:
      if (passoNaHora(sentido)) {          // conta so quando o passo acontece
        passosAvanco++;
        if (passosAvanco >= calDet.passosAposDeteccao) mudarEstado(LENDO_COR);
      }
      break;

    // Bloco embaixo do sensor de cor: mede, conta, agenda o servo e segue
    case LENDO_COR: {
      aplicarFase();         // esteira travada durante a leitura
      int cor = lerCorDoBloco(true);   // ~1,8 s: media de 5 leituras RGB
      agendarServos(cor);              // bloco entra na fila do servo da cor
      if (RETOMAR_AUTO) retomar();
      else {
        mudarEstado(PAUSA_SENSOR);
        Serial.println(F("   Digite p para continuar"));
      }
      break;
    }
  }
}