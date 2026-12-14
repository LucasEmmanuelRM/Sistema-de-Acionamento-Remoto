#include <Arduino.h>

// Buzzer
#define BUZZER 14
#define BUZZER_DELAY 1000        // Tempo de alternância no estado armado para
unsigned long buzzer_timer;   

// Acionador
#define IGNITE_PIN      21    // Emite o sinal lógico para o MOSFET, acionando o skib
#define CURRENT_PIN     22    // Emite uma pequena corrente no skib, sem acioná-lo
#define CONTINUITY_PIN  23    // Verifica a continuidade no skib
#define CONT_TEST_INTERVAL 200  // Intervalo entre testes de continuidade (ms)
bool continuity_test;
unsigned long continuity_timer;

// Configuração de comunicação
#define RX_2 16
#define TX_2 17
#define BD 9600    // Baudrate

#define PK_SIZE 11     // Tamanho do pacote em bytes
#define COD 0xCD26     // Código de reconhecimento

#define TIMEOUT 200    // Intervalo mínimo entre envios de pacote, em ms

uint16_t current_seq;  // Valor atual da sequência de pacotes
char msg[4];
unsigned long ultimo_contato;     // Último envio de pacote, em ms
bool link_ok;

#define CONT_ESTAGIO 5      // No 5º pacote com o mesmo estágio de seguro ou armado, o estágio do AR muda
#define CONT_IGNICAO 10     // No 10º pacote recebido com o estágio de ignição, AR também entra em ignição
#define SEQ_ALLOW 5         // Valor de tolerância para verificação de pacotes sequênciais (ex.: pkt 121 ao 123 são aceitos se vierem após o 120)
uint8_t cont_pkt;           // Conta quantos pacotes de um mesmo estágio chegaram consecutivamente
uint8_t stg_temp;           // Verificador de estágio para o contador acima

// Formato do pacote
typedef struct __attribute__((packed)){
  uint16_t cod;
  uint16_t seq; // Valor incremental de pacotes em sequência
  uint8_t stg;  // ID do estágio
  char msg[4];  // Mensagem opcional
  uint16_t crc; // Bytes de verificação CRC-16
}Pacote;

Pacote enviado;
Pacote recebido;

static_assert(sizeof(Pacote) == PK_SIZE, "Pacote deve ter 11 bytes");

// Máquina de estados interna
enum Estagio{
  SEGURO = 1,
  ARMADO = 2,
  IGNICAO = 3
};

Estagio estagio;

// Parser de recepção
uint8_t rx_buffer[PK_SIZE];
uint8_t rx_idx;
unsigned long rx_ultimo_byte;
 
// Declaração de funções
uint16_t crc16(const uint8_t*, uint8_t);
void setupLora();
void montar_pacote(char*);
void responder();
bool ler_pacote(Pacote*);
void processar_pacote();
void atualizar_estagio();
void testar_continuidade();
void voltar_seguro();

// ============================================================================================================================================ //
// ============================================================================================================================================ //

void setup(){
  current_seq = 0;
  cont_pkt = 0;
  buzzer_timer = 0;
  continuity_timer = 0;
  continuity_test = false;
  ultimo_contato = 0;
  link_ok = false;
  rx_idx = 0;
  rx_ultimo_byte = 0;

  estagio = SEGURO;
  stg_temp = SEGURO;
  memcpy(msg, "WAIT", 4);
  
  pinMode(BUZZER, OUTPUT);
  digitalWrite(BUZZER, LOW);

  pinMode(IGNITE_PIN, OUTPUT);
  digitalWrite(IGNITE_PIN, LOW);

  pinMode(CONTINUITY_PIN, INPUT);

  setupLora();

}

void loop(){
  if (ler_pacote(&recebido)){
    processar_pacote();
    atualizar_estagio();   // atualiza msg/estágio antes de responder
    responder();           // só transmite quando a base manda mensagem
  }
 
  // Perdeu o link => volta a SEGURO e desliga tudo
  if (link_ok && millis() - ultimo_contato > TIMEOUT){
    link_ok = false;
    voltar_seguro();
  }
 
  atualizar_estagio();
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
  enviado.seq = current_seq;
  enviado.stg = (uint8_t)estagio;
  memcpy(enviado.msg, msg, 4);
  enviado.crc = crc16((uint8_t *)&enviado, PK_SIZE - 2);
}


void responder(){
  montar_pacote(msg);
  Serial2.write((uint8_t *)&enviado, PK_SIZE - 2);
}


// Lê bytes da UART e monta um pacote, sincronizando pelo código COD.
// Retorna true quando um pacote completo e com CRC válido foi recebido.
bool ler_pacote(Pacote *out){
  while (Serial2.available()){
    uint8_t b = Serial2.read();
    rx_ultimo_byte = millis();
 
    if (rx_idx == 0){
      if (b != (COD & 0xFF)) continue;
    }
    else if (rx_idx == 1 && b != (COD >> 8)){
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

  if (rx_idx > 0 && millis() - rx_ultimo_byte > 100)
    rx_idx = 0;
 
  return false;
}


// Valida sequência e aplica a regra de confirmação por contagem de pacotes
void processar_pacote(){
  // Aceita só pacotes novos com tolerância a perdas.
  // Se a conexão estava caída, aceita qualquer um e ressincroniza.
  int16_t diff = (int16_t)(recebido.seq - current_seq);
  if (link_ok && (diff <= 0 || diff > SEQ_ALLOW))
    return;
 
  current_seq = recebido.seq;
  ultimo_contato = millis();
  link_ok = true;
 
  if (recebido.stg < SEGURO || recebido.stg > IGNICAO)
    return;
 
  if (recebido.stg != stg_temp){
    stg_temp = recebido.stg;
    cont_pkt = 0;
  }
 
  if (cont_pkt < 255) cont_pkt++;
 
  if (recebido.stg != IGNICAO){
    if (cont_pkt >= CONT_ESTAGIO)
      estagio = (Estagio)recebido.stg;
  }
  else if (cont_pkt >= CONT_IGNICAO && estagio == ARMADO)
    estagio = IGNICAO;
}


void voltar_seguro(){
  estagio = SEGURO;
  stg_temp = SEGURO;
  cont_pkt = 0;
  continuity_test = false;
  digitalWrite(IGNITE_PIN, LOW);
  digitalWrite(CURRENT_PIN, LOW);
  digitalWrite(BUZZER, LOW);
  memcpy(msg, "WAIT", 4);
}

// Função de atualizar o estado interno do Acionador Remoto
void atualizar_estagio(){
  switch (estagio){
 
    case SEGURO:
      digitalWrite(IGNITE_PIN, LOW);
      digitalWrite(CURRENT_PIN, LOW);
      digitalWrite(BUZZER, LOW);
      continuity_test = false;
      memcpy(msg, "WAIT", 4);
      break;
 
    case ARMADO:
      digitalWrite(IGNITE_PIN, LOW);
      testar_continuidade();
 
      if (!continuity_test){
        digitalWrite(BUZZER, LOW);
        memcpy(msg, "NSKB", 4);
        break;
      }
 
      if (millis() - buzzer_timer >= BUZZER_DELAY){
        buzzer_timer = millis();
        digitalWrite(BUZZER, !digitalRead(BUZZER));
      }
      memcpy(msg, "RDY ", 4);
      break;
 
    case IGNICAO:
      digitalWrite(CURRENT_PIN, LOW);
      digitalWrite(BUZZER, HIGH);
      memcpy(msg, "FIRE", 4);
      digitalWrite(IGNITE_PIN, HIGH);
      break;
  }
}


void testar_continuidade(){
  if (millis() - continuity_timer < CONT_TEST_INTERVAL)
    return;
  continuity_timer = millis();
 
  digitalWrite(CURRENT_PIN, HIGH);
  delayMicroseconds(200);   // estabiliza antes de ler
  continuity_test = !digitalRead(CONTINUITY_PIN);   // mesma polaridade do código original
  digitalWrite(CURRENT_PIN, LOW);
}
