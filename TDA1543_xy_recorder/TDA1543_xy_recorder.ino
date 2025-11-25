#include <TDA1543.h>
#include <XYWaltz.h>

#include <SPI.h>
#include "nRF24L01.h"
#include "RF24.h"


TDA1543 dac;
XYWaltz xyw;

RF24 radio(7, 8);  // Set up nRF24L01 radio on SPI bus plus pins 7 & 8
// Radio pipe addresses for the 2 nodes to communicate.
const uint64_t addresses[2] = { 0xF0F0F0F0E1LL, 0xF0F0F0F0D2LL };
const int max_payload_size = 32;
char receive_payload[max_payload_size + 1];  // +1 to allow room for a terminating NULL char
const short role_pin = 5;  // use pin 5
typedef enum { role_ping_out = 1,
               role_pong_back } role_e;                                     // The various roles supported by this sketch
role_e role;                                                                // The role of the current running sketch

int add_beats(unsigned char byte_count, unsigned short bit_count, unsigned char bitmap[]);
int add_beat_event(unsigned char payload_byte_count, unsigned short bit_count, unsigned char bitmap[]);

void tick_radio() {
  if (role == role_pong_back) {
    while (radio.available())  // if there is data ready
    {
      uint8_t len = radio.getDynamicPayloadSize();  // Fetch the payload size

      // If an illegal payload size was detected, all RX payloads will be flushed
      if (!len)
        continue;

      radio.read(receive_payload, len);

      // Use payload as a C-string (for easy printing)
      receive_payload[len] = 0;  // put a NULL terminating zero at the end

      if(receive_payload[0] == 1 && len == 19)
        add_beats(len-3,                                     // byte count
                  &receive_payload[2],                       // ushort bit_count
                  &receive_payload[4]);                      // len-3 bytes payload
      else
      if(receive_payload[0] == 3 && len == 7)
        xyw.add_walk(*(short*)&receive_payload[1],           // x
                     *(short*)&receive_payload[3],           // y
                     *(unsigned short*)&receive_payload[5]); // speed
      else
      if(receive_payload[0] == 2 && len == 3)
        xyw.add_stay(*(unsigned short*)&receive_payload[1]); // ticks
      else
      if(receive_payload[0] == 4 && len == 7)
        xyw.displace(*(short*)&receive_payload[1],           // x
                     *(short*)&receive_payload[3],           // y
                     *(unsigned short*)&receive_payload[5]); // speed
      else
      if(receive_payload[0] == 5 && len == 11)
           add_ortho(*(unsigned short*)&receive_payload[1],  // num lines
                     *(unsigned short*)&receive_payload[3],  // line length
                     *(unsigned short*)&receive_payload[5],  // speed
                     *(unsigned short*)&receive_payload[7],  // stay
                     *(unsigned short*)&receive_payload[9]); // bitmap


      // Spew it
      //Serial.print(F("Got response size="));
      //Serial.print(len);
      //Serial.print(F(" value="));
      //Serial.println(receive_payload);

      //radio.stopListening();  // First, stop listening so we can talk

      // Send a reply that the packet was received
      //
      // You will have better luck delivering your message if
      // you wait for the other node to start listening first
      //delay(20);
      //radio.write(receive_payload, len);
      //Serial.println(F("Sent response."));

      radio.startListening();  // Now, resume listening so we catch the next packets.
    }
  }
}




void print_events() {
  for(int ff=0; ff<30; ff++) {
    Serial.print(xyw.events[ff]);
    Serial.print(" ");
  }
  Serial.println();
}

char last_h = 0;
char last_v = 0;
int add_horiz(unsigned short len, unsigned short s) {
  if(xyw.finx < -32768 + len && last_h < 1)
    last_h = 1;
  else
  if(xyw.finx > 32767 - len && last_h > -1)
    last_h = -1;
  else
    last_h = 1 - 2*random(2);
  xyw.add_walk(xyw.finx + len * last_h, xyw.finy, s);
  last_v = 0;
  return last_h;
}
int add_vert(unsigned short len, unsigned short s) {
  if(xyw.finy < -32768 + len && last_v < 1)
    last_v = 1;
    //xyw.add_walk(xyw.finx, xyw.finy + len, s);
  else
  if(xyw.finy > 32767 - len && last_v > -1)
    last_v = -1;
    //xyw.add_walk(xyw.finx, xyw.finy - len, s);
  else
    last_v = 1 - 2*random(2);
  xyw.add_walk(xyw.finx, xyw.finy + len * last_v, s);
  last_h = 0;
  return last_v;
}

int add_ortho(unsigned short n, unsigned short len, unsigned short s, unsigned short stay, unsigned short bitmap) {
    for(int ff=0; ff < n; ff++) {
      if(bitmap & (1 << ff))
        add_horiz(len, s);   // V
      else
        add_vert(len, s);    // H
      xyw.add_stay(stay);
    }
}


#define BEAT_EVENT_ARRAY_SIZE  163
#define MAX_BEATMAP_SIZE  16
#define BEAT_PIN           5
#define BEAT_MULT          0
unsigned short num_bits_in_beat = 0;
unsigned short beat_mult_ticks = 0;
unsigned char beatmap[MAX_BEATMAP_SIZE];
unsigned char  events[BEAT_EVENT_ARRAY_SIZE];
unsigned short e_begin = 0, 
               e_end = 0;

unsigned short beat_length    = 45;  // in ticks
unsigned short beat_duty      = 45;  // in ticks <= beat_length
unsigned short beat_bit_ticks =  0;  //
short beat_bit_num   =  -1;
char beat_state = 0;


void get_next_beat_event() {
    unsigned char payload_byte_count;
    unsigned short bit_count;
    unsigned char etyp;
        etyp = *(unsigned char*)&events[e_begin];
        unsigned int e_len = 0;
    
        switch (etyp) {     
            case EVENT_ID_WALK:
                payload_byte_count = *(unsigned char*)&events[e_begin+1];
                bit_count = *(unsigned short*)&events[e_begin+2];
                memcpy(&beatmap[0], &events[e_begin+4], payload_byte_count);
                e_len = payload_byte_count;
            break;
        
          //  case INTERRUPT:
            default:
            break;      
        }
    if(e_len > 0) {
      memmove(&events[0], &events[e_begin + e_len], BEAT_EVENT_ARRAY_SIZE - e_len);
      memset(&events[BEAT_EVENT_ARRAY_SIZE - e_len], 0, e_len);
      e_end -= e_len;
    }
}



int add_beat_event(unsigned char payload_byte_count, unsigned short bit_count, unsigned char bitmap[]) {
  if(3 >= BEAT_EVENT_ARRAY_SIZE - e_end)
      return false;
  *(unsigned char*)&events[e_end] = 1;   // some beat event type
  e_end++;
  *(unsigned char*)&events[e_end] = payload_byte_count;
  e_end += sizeof(payload_byte_count);
  *(unsigned short*)&events[e_end] = bit_count;
  memcpy(&events[0], &bitmap[0], payload_byte_count);
  return true;
}

int add_beats(unsigned char payload_byte_count, unsigned short bit_count, unsigned char bitmap[]) {
  if(payload_byte_count < sizeof(beatmap)) {
    memcpy(&beatmap[0], &bitmap[0], payload_byte_count);
	beat_bit_num = 0; // start beating
	num_bits_in_beat = bit_count;
  }
  return true;
}


void tick_beats() {
  unsigned char beat_byte;
  unsigned char beat_bit;
  static unsigned long startMillis = millis();
  static unsigned long beatPeriod = 100;
  unsigned long currMillis = millis();
  

  //if(beat_bit_ticks == 0) {
  if(currMillis - startMillis > beatPeriod) {
	startMillis = currMillis;
	
    if(beat_bit_num >= 0 && beat_bit_num < num_bits_in_beat) {
      beat_bit_num++;
      beat_byte = (beat_bit_num / 8);
      beat_bit = (beat_bit_num % 8);
      beat_state = (beatmap[beat_byte] & (1 << beat_bit)) > 0;
	}
    else {
      beat_bit_num = -1;  // stop beating
	}
  }
  
//  if(beat_bit_ticks < beat_length) {
//    if(beat_mult_ticks < BEAT_MULT)
//      beat_mult_ticks++;
//    else {
//      beat_mult_ticks = 0;
//      beat_bit_ticks++;
//    }
//  }
//  else {
//    beat_bit_ticks = 0;
//    if(beat_bit_num < MAX_BEATMAP_SIZE * 8)
//      beat_bit_num++;
//    else
//      beat_bit_num = 0;
//  }
}


void setup() {
  pinMode(BEAT_PIN, OUTPUT);
  digitalWrite(BEAT_PIN, LOW);
  delay(500);
  digitalWrite(BEAT_PIN, HIGH);
  delay(500);
  digitalWrite(BEAT_PIN, LOW);
  
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(9600);

  // Setup and configure rf radio
  radio.begin();
  radio.enableDynamicPayloads();  // Enable dynamic payloads
  radio.setRetries(5, 15);        // delay between retries = 5 * 250 + 250 = 1500 microseconds, number of retries = 15

  role = role_pong_back;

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


//dac.init(2, 3, 4);   // IC pins: WS (2) word select, BCK (1) bit clock, DATA (3)
  dac.init(6, 10, 9);   // IC pins: WS (2) word select, BCK (1) bit clock, DATA (3)

  xyw.init();
  xyw.set_target(-32767, -32767, 10);
  // Initial test sequence (two squares)
//  xyw.add_walk(-32767, -32767, 10);
//  xyw.add_walk(32767, -32767, 10);
//  xyw.add_walk(32767, 32767, 10);
//  xyw.add_walk(-32767, 32767, 10);
//  xyw.add_walk(-32767, -32767, 10);
//  xyw.add_walk(32767, -32767, 10);
//  xyw.add_walk(32767, 32767, 10);
//  xyw.add_walk(-32767, 32767, 10);
  xyw.add_walk(-32767, -32767, 10);
  xyw.add_walk(0, 0, 200);
  xyw.add_stay(2000);

  *(unsigned int*)&receive_payload[0] = 0x2490;
  *(unsigned int*)&receive_payload[2] = 0x0001;
  *(unsigned int*)&receive_payload[4] = 0x0100;
  *(unsigned int*)&receive_payload[6] = 0xF000;
  add_beats(8, 64, receive_payload);
  //memset(beatmap, 0xFF, 2);
  //*(unsigned short*)&beatmap[0] = 0xCD;
  //*(unsigned short*)&beatmap[2] = 0xF1;
  
  print_events();
}

void klik() {
  *(unsigned int*)&receive_payload[0] = 0x0808;
  add_beats(2, 16, receive_payload);
}

int state;
int last_state;
void loop() {
  state = xyw.tick();
  dac.send_data(xyw.val1, xyw.val2);
  if(last_state && state == 0)
	  klik();
  last_state = state;

  tick_beats();
  digitalWrite(BEAT_PIN, beat_state);

  tick_radio();
  
}
