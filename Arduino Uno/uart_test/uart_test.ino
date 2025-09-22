#define BAUD_UART 9600

struct __attribute__((packed)) Packet {
  uint8_t start;
  char name;
  int16_t err_x;
  int16_t err_y;
  int16_t dist;
};

Packet pkt;

void setup(){
  Serial1.begin(BAUD_UART);
  Serial.begin(115200);
  //Serial1.begin(BAUD_UART);
}

void loop() {
  if (Serial1.available() >= sizeof(Packet)) {
    Serial1.readBytes((char*)&pkt, sizeof(Packet));
    // Serial.print(pkt.start);

    if (pkt.start == '$') {
      // Now you have the fields directly (ligma)
      Serial.println(String("Name: ") + pkt.name);
      Serial.println(String("ErrX: ") + pkt.err_x);
      Serial.println(String("ErrY: ") + pkt.err_y);
      Serial.println(String("Distance: ") + pkt.dist);
    }
    else{
      Serial.print("fel");
    }
  }
}