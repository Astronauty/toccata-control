#define ARDUINO_B_G431B_ESC1
#include <Arduino.h>
#include "SimpleCAN.h"   
#define CAN_SHDN PC11    
#define CAN_TERM PC14    

static const uint32_t CAN_TX_PIN = PB9; 
static const uint32_t CAN_RX_PIN = PA11;

SimpleCan* CANbus = CreateCanLib(CAN_TX_PIN, CAN_RX_PIN);

#ifndef LED_PIN
#define LED_PIN PC6  
#endif

static void onCanRx(const SimpleCanRxHeader rxh, const uint8_t* data, void* /*user*/) {
  Serial.print("RX id=0x"); Serial.print(rxh.Identifier, HEX);
  Serial.print(" dlc=");     Serial.print(rxh.DataLength);
  Serial.print(" data:");
  for (int i = 0; i < rxh.DataLength; ++i) {
    Serial.print(' ');
    if (data[i] < 16) Serial.print('0');
    Serial.print(data[i], HEX);
  }
  Serial.println();

  digitalWrite(LED_PIN, LOW); delay(40); digitalWrite(LED_PIN, HIGH);

  if (rxh.DataLength >= 4 && data[0]=='P' && data[1]=='I' && data[2]=='N' && data[3]=='G') {
    uint8_t pong[4] = {'P','O','N','G'};
    CANbus->SendMessage(pong, 4, 0x101);  
  }
}
void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);
  pinMode(CAN_SHDN, OUTPUT);
  digitalWrite(CAN_SHDN, LOW);  

  pinMode(CAN_TERM, OUTPUT);
  digitalWrite(CAN_TERM, HIGH);  


  Serial.begin(115200);
  while (!Serial) {}

  auto rc = CANbus->Init(SCCanSpeed::Kbit500);
  Serial.println(rc == CAN_OK ? "CAN up @1Mbps (Classic)" : "CAN init FAILED");

  CANbus->AcceptAllMessages();
  CANbus->ConfigGlobalFilter();    
  CANbus->Start();  
  Serial.println(rc == CAN_OK ? "CAN up @1Mbps (Classic)" : "CAN init FAILED");

  CANbus->AcceptAllMessages();

  CANbus->ActivateNotification(/*dataLength*/8, onCanRx, nullptr);

}
void loop() {
 
  static uint32_t t0 = 0;
  if (millis() - t0 >= 1000) {
    uint8_t ping[4] = {'P','I','N','G'};
    CANbus->SendMessage(ping, 4, 0x100);
    Serial.println("TX 0x100 'PING'");
    t0 = millis();
  }

  CANbus->Loop();
}