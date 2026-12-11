#include <Arduino.h>

// LEDs de estágios
#define LED_G 21    // Estágio Seguro
#define LED_Y 22    // Estágio Armado
#define LED_R 23    // Estágio de Ignição

// LED RGB para verificação da comunicação
#define LED_RGB_R 25
#define LED_RGB_G 26
#define LED_RGB_B 27

////////////////////////////////////////////////////////////
//  Piscando, verde    = Sem conexão com o acionador      //
//  Aceso, verde       = Com conexão, acionador em espera //
//  Piscando, amarleo  = Falta de continuidade no skib    //
//  Aceso, amarelo     = Com conexão, pronto pra ignição  //
//  Piscando, vermelho = Ignição em andamento             //
////////////////////////////////////////////////////////////

// Chaves de Estágio
#define KEY_A 32    // Chave de armação (chave seletora)
#define KEY_I 33    // Chave de ignição (botão)

// Configuração de comunicação
#define RX_2 16
#define TX_2 17
#define BD 9600    // Baudrate

#define PK_SIZE 11     // Tamanho do pacote em bytes
#define COD 0xCD26     // Código de reconhecimento

#define INTERVALO 200   // Intervalo mínimo entre envios de pacote, em ms
#define TIMEOUT 1500    // Após o timeout ativa o estágio remoto de sem conexão

uint16_t current_seq;            // Valor atual da sequência de pacotes
char msg[4];
char msg_ar[4];
unsigned long ultimo_envio;     // Último envio de pacote, em ms
unsigned long ultimo_contato;   // Último contato com o AR

// Formato do pacote
typedef struct __attribute__((packed)){
  uint16_t cod;
  uint16_t seq; // Valor incremental de pacotes em sequência
  uint8_t stg;  // ID do estágio
  char msg[4];  // Mensagem 
  uint16_t crc; // Bytes de verificação CRC-16
}Pacote;

static_assert(sizeof(Pacote) == PK_SIZE, "Pacote deve ter 11 bytes");

Pacote enviado;
Pacote recebido;

// Máquina de estados interna
enum Estagio{
  SEGURO = 1,
  ARMADO = 2,
  IGNICAO = 3
};

Estagio estagio;

// Máquina de estados do Acionador Remoto
enum EstagioAR{
  SEM_CONEXAO = 0,
  ESPERA = 1,
  PRONTO = 2,
  ACIONADO = 3
};

EstagioAR estagio_ar;

// Parser
uint8_t rx_buffer[PK_SIZE];
uint8_t rx_idx;
unsigned long rx_ultimo_byte;

// Declaração de funções
uint16_t crc16(const uint8_t*, uint8_t);
void setupLora();
void montar_pacote(char*);
void enviar_pacote();
bool ler_pacote(Pacote*);
void atualizar_estagio();
void atualizar_led_rgb();
void set_rgb(bool, bool, bool);

// ============================================================================================================================================ //
// ============================================================================================================================================ //

void setup(){
  current_seq = 0;
  ultimo_envio = 0;
  ultimo_contato = 0;
  rx_idx = 0;
  rx_ultimo_byte = 0;

  estagio = SEGURO;
  estagio_ar = SEM_CONEXAO;
  memcpy(msg, "WAIT", 4);
  memcpy(msg_ar, "WAIT", 4);

  pinMode(LED_G, OUTPUT);
  pinMode(LED_Y, OUTPUT);
  pinMode(LED_R, OUTPUT);

  pinMode(LED_RGB_R, OUTPUT);
  pinMode(LED_RGB_G, OUTPUT);
  pinMode(LED_RGB_B, OUTPUT);

  pinMode(KEY_A, INPUT_PULLDOWN);
  pinMode(KEY_I, INPUT_PULLUP);

  setupLora();

}

void loop(){
  atualizar_estagio();

  if (ler_pacote(&recebido)){
    ultimo_contato = millis();
    if (recebido.stg >= ESPERA && recebido.stg <= ACIONADO){
      estagio_ar = (EstagioAR)recebido.stg;
      memcpy(msg_ar, recebido.msg, 4);
    }
  }
 
  // Envio periódico (a Base é quem "puxa" a conversa)
  if (millis() - ultimo_envio >= INTERVALO){
    ultimo_envio = millis();
    enviar_pacote();
  }
 
  if (millis() - ultimo_contato > TIMEOUT)
    estagio_ar = SEM_CONEXAO;
 
  atualizar_led_rgb();
}

// ============================================================================================================================================ //
// ============================================================================================================================================ //

void setupLora(){
  Serial2.begin(BD, SERIAL_8N1, RX_2, TX_2);
}


// CRC-16/CCITT-FALSE 
uint16_t crc16(const uint8_t *pData, uint8_t size){
    uint8_t i;
    uint16_t wCrc = 0xffff;
    while (size--) {
        wCrc ^= (uint16_t)*pData++ << 8;
        for (i=0; i < 8; i++)
            wCrc = wCrc & 0x8000 ? (wCrc << 1) ^ 0x1021 : wCrc << 1;
    }
    return wCrc & 0xffff;
}


// Função de montar o pacote a ser enviado
void montar_pacote (char* msg){
  enviado.cod = COD;
  enviado.seq = current_seq++;
  enviado.stg = (uint8_t)estagio;
  memcpy(enviado.msg, msg, 4);
  enviado.crc = crc16((uint8_t *)&enviado, PK_SIZE - 2);
}


void enviar_pacote(){
  montar_pacote(msg);
  Serial2.write((uint8_t *)&enviado, PK_SIZE);
}


// Lê bytes da UART e monta um pacote, sincronizando pelo código COD.
// Retorna true quando um pacote COMPLETO e com CRC válido foi recebido.
bool ler_pacote(Pacote *out){
  while (Serial2.available()){
    uint8_t b = Serial2.read();
    rx_ultimo_byte = millis();
 
    if (rx_idx == 0){
      if (b != (COD & 0xFF)) continue;           // espera 1º byte do COD
    }
    else if (rx_idx == 1 && b != (COD >> 8)){    // 2º byte não bate: ressincroniza
      rx_idx = 0;
      if (b == (COD & 0xFF)) rx_buffer[rx_idx++] = b;
      continue;
    }
 
    rx_buffer[rx_idx++] = b;
 
    if (rx_idx == PK_SIZE){
      rx_idx = 0;
      memcpy(out, rx_buffer, PK_SIZE);
      if (crc16(rx_buffer, PK_SIZE - 2) == out->crc)
        return true;
    }
  }
 
  // Pacote parcial abandonado
  if (rx_idx > 0 && millis() - rx_ultimo_byte > 100)
    rx_idx = 0;
 
  return false;
}


// Função de atualizar o estado interno da Estação Base
void atualizar_estagio(){
  if(digitalRead(KEY_A) == HIGH){
    if(digitalRead(KEY_I) == LOW)
      estagio = ARMADO;
    else
      estagio = IGNICAO;
  }
  else
    estagio = SEGURO;

  switch(estagio){

    case SEGURO:
      digitalWrite(LED_G, HIGH);
      digitalWrite(LED_Y, LOW);
      digitalWrite(LED_R, LOW);
      memcpy(msg, "WAIT", 4);
      break;

    case ARMADO:
      digitalWrite(LED_G, HIGH);
      digitalWrite(LED_Y, HIGH);
      digitalWrite(LED_R, LOW);
      memcpy(msg, "RDY ", 4);
      break;

    case IGNICAO:
      digitalWrite(LED_G, HIGH);
      digitalWrite(LED_Y, HIGH);
      digitalWrite(LED_R, HIGH);
      memcpy(msg, "FIRE", 4);
  }
}


void set_rgb(bool r, bool g, bool b){
  digitalWrite(LED_RGB_R, r);
  digitalWrite(LED_RGB_G, g);
  digitalWrite(LED_RGB_B, b);
}


// Função de receber o pacote do Acionador Remoto e atualizar o LED RGB
void atualizar_led_rgb(){
  bool pisca_lento  = (millis() / 500) % 2;
  bool pisca_rapido = (millis() / 100) % 2;
 
  switch (estagio_ar){
    case SEM_CONEXAO:
      set_rgb(LOW, pisca_lento, LOW);          // verde piscando
      break;
 
    case ESPERA:
      set_rgb(LOW, HIGH, LOW);                 // verde aceso
      break;
 
    case PRONTO:
      if (memcmp(msg_ar, "NSKB", 4) == 0)
        set_rgb(pisca_lento, pisca_lento, LOW); // amarelo piscando (sem continuidade)
      else
        set_rgb(HIGH, HIGH, LOW);               // amarelo aceso (pronto)
      break;
 
    case ACIONADO:
      set_rgb(pisca_rapido, LOW, LOW);          // vermelho piscando
      break;
  }
}
