#include <SPI.h>
#include "nRF24L01.h"
#include "RF24.h"

#define PLD_STAY_2       2
#define PLD_WALK_3       3
#define PLD_DISPLACE_4   4
#define PLD_ADD_ORTHO_5  5

RF24 radio(7, 8);  // Set up nRF24L01 radio on SPI bus plus pins 7 & 8
// Radio pipe addresses for the 2 nodes to communicate.
const uint64_t addresses[2] = { 0xF0F0F0F0E1LL, 0xF0F0F0F0D2LL };
const int max_payload_size = 32;
char payload[max_payload_size + 1];  // +1 to allow room for a terminating NULL char
typedef enum { role_ping_out = 1,
               role_pong_back } role_e;      // The various roles supported by this sketch
role_e role = role_ping_out;                 // The role of the current running sketch
uint8_t len;


void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(9600);

  pinMode(5, INPUT);
  digitalWrite(5, HIGH);

  pinMode(4, INPUT);
  digitalWrite(4, HIGH);


  // Setup and configure rf radio
  radio.begin();
  radio.enableDynamicPayloads();  // Enable dynamic payloads
  radio.setRetries(5, 15);        // delay between retries = 5 * 250 + 250 = 1500 microseconds, number of retries = 15

  // Open a writing and reading pipe on each radio, with opposite addresses
  if (role == role_ping_out) {
    radio.openWritingPipe(addresses[0]);
    radio.openReadingPipe(1, addresses[1]);
  } else {
    radio.openWritingPipe(addresses[1]);
    radio.openReadingPipe(1, addresses[0]);
  }

  radio.startListening();  // Start listening
  //radio.printDetails();    // Dump the configuration of the rf unit for debugging
}


void add_stay(unsigned short ticks) {
      radio.stopListening();  // First, stop listening so we can talk
      memset(payload, 0, sizeof(payload));
      payload[0] = PLD_STAY_2;
      *(unsigned short*)&payload[1] = ticks;
      len = 3;
      radio.write(payload, len);
      radio.startListening();  // Now, resume listening so we catch the next packets.
}

void add_walk(short x, short y, unsigned short caret_speed) {
      radio.stopListening();  // First, stop listening so we can talk
      memset(payload, 0, sizeof(payload));
      payload[0] = PLD_WALK_3;
      *(short*)&payload[1] = x;
      *(short*)&payload[3] = y;
      *(unsigned short*)&payload[5] = caret_speed;
      len = 7;
      radio.write(payload, len);
      radio.startListening();  // Now, resume listening so we catch the next packets.  
}

void displace(short x, short y, unsigned short caret_speed) {
      radio.stopListening();  // First, stop listening so we can talk
      memset(payload, 0, sizeof(payload));
      payload[0] = PLD_DISPLACE_4;
      *(short*)&payload[1] = x;
      *(short*)&payload[3] = y;
      *(unsigned short*)&payload[5] = caret_speed;
      len = 7;
      radio.write(payload, len);
      radio.startListening();  // Now, resume listening so we catch the next packets.  
}

void add_ortho(short num_lines, 
               short line_len, 
               unsigned short caret_speed,
               unsigned short stay,
               unsigned short vh_bitmap)
{
      radio.stopListening();  // First, stop listening so we can talk
      memset(payload, 0, sizeof(payload));
      payload[0] = PLD_ADD_ORTHO_5;
      *(short*)&payload[1] = num_lines;
      *(short*)&payload[3] = line_len;
      *(unsigned short*)&payload[5] = caret_speed;
      *(unsigned short*)&payload[7] = stay;
      *(unsigned short*)&payload[9] = vh_bitmap;   // vh_bitmap 0-V, 1-H
      len = 11;
      radio.write(payload, len);
      radio.startListening();  // Now, resume listening so we catch the next packets.
}

unsigned long diff(unsigned long a, unsigned long b) {
	if(a > b)
		return a - b;
	else
		return b - a;
}

unsigned long new_x, new_y, last_x, last_y;
void loop() {
    
    if(digitalRead(4) == 0) {
		for(int ii=0; ii < 3; ii++) {
			do { 
				new_x = random(65536);
				new_y = random(65536);
			} while (diff(new_x, last_x) < 20000 && diff(new_y, last_y) < 20000);
			last_x = new_x;
			last_y = new_y;
			//add_ortho(13, 10000, 50, 5, 0x0F0F);
			add_walk(new_x, new_y, 10);
			add_stay(100);
		}
		while(digitalRead(4) == 0) {}
    }

    if(digitalRead(5) == 0) {
      displace(random(65536), random(65536), 100);
      while(digitalRead(5) == 0) {}
    }
}
