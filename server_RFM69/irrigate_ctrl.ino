
#include <SPI.h>
#include <RH_RF69.h>
#include <TimeLib.h>
// DIGITAL
#define PIN_12VSW 6 // Hi turns on DC Upconvertor
#define PIN_SolSW 7 // Hi turns on SOlar current to charge batt.
#define PIN_RFM69_RESET 9 // Note this changed from Schematic.

#define PIN_VALVE1 8 // TO FETs for solenoids.. Active High.
#define PIN_VALVE2 3
#define PIN_VALVE3 4
#define PIN_VALVE4 5

#define PIN_BUT0 A6 // BUttons on ADC Chans.
#define PIN_BUT1 A7 // 
#define PIN_SPKR A5


// Singleton instance of the radio driver
//RH_RF69 rf69;
//RH_RF69 rf69(15, 16); // For RF69 on PJRC breakout board with Teensy 3.1
//RH_RF69 rf69(4, 2); // For MoteinoMEGA https://lowpowerlab.com/shop/moteinomega
//RH_RF69 rf69(8, 7); // Adafruit Feather 32u4
RH_RF69 rf69;//(2,15); // Dave's map from some website..

#define T211112_1841 1636704748
#define RH_RF69_MAX_MESSAGE_LEN 60
#define STD_PKT_LEN 50

// Structures
// If this even needed??
struct StateStatus {
  int battmV;
  int solmV;
  int battmA;
  byte st;
};

byte goodcomms;
uint8_t node_comm(byte node, uint8_t* mybuf,uint8_t* len);
void setup() 
{
  pinMode(PIN_BUT0,INPUT_PULLUP);
  pinMode(PIN_BUT1,INPUT_PULLUP);
  pinMode(PIN_RFM69_RESET, OUTPUT);
  //time_t *tmp_t;
  setTime(T211112_1841);
  Serial.begin(115200);
  while (!Serial); // wait til serial ready.
  Serial.println("Try init..");
  digitalWrite(PIN_RFM69_RESET, HIGH);
  delay(100);
  digitalWrite(PIN_RFM69_RESET, LOW);
  delay(100);
  if (!rf69.init())
    Serial.println("init failed");
  // Defaults after init are 915.0MHz, modulation GFSK_Rb250Fd250, +13dbM (for low power module)
  // No encryption
  if (!rf69.setFrequency(915.0))
    Serial.println("setFrequency failed");

  // If you are using a high power RF69 eg RFM69HW, you *must* set a Tx power with the
  // ishighpowermodule flag set like this:
  //rf69.setTxPower(14, false);
  rf69.setTxPower(10, true);
 // rf69.setModeTx();

  rf69.setModemConfig(RH_RF69::FSK_Rb2_4Fd4_8);
  // For compat with RFM69 Struct_send
  // TODO CHECK If SYNC and Preamble is needed..
  rf69.setPreambleLength(3);
  uint8_t syncwords[] = { 0x2d, 0x0B };
  rf69.setSyncWords(syncwords, sizeof(syncwords));
  //rf69.setEncryptionKey((uint8_t*)"thisIsEncryptKey");
  rf69.setModeRx();
  Serial.println("Commence Loop");
}


void loop()
{
  uint8_t tmpc,tmpd;
  static char mybuf[64];
  delay(10);
  if (Serial.available())
  {
    tmpc = Serial.read();
    switch (tmpc)
    {
      case 'b': // binary data. Needs a length.
        tmpc = Serial.read(); // Length
        tmpd=Serial.readBytes(mybuf, tmpc);
        Serial.print("BOK");
        tmpc=node_comm(1, mybuf,&tmpd);
        if (tmpd>0) 
        {
          if (tmpc<16) Serial.print("0"); // Add leading zero.
          Serial.print(tmpd,HEX);
          Serial.print(":");
          Serial.write(mybuf,tmpd);
          Serial.println("E");
        }
        else Serial.println("!");
        break;
      case 't': // TEXT data. Read line.
        //mybuf = Serial.readString(); 
        tmpd = Serial.readBytesUntil(0x0d, mybuf, RH_RF69_MAX_MESSAGE_LEN);
        Serial.println("TOK");
        tmpc=node_comm(1, mybuf,&tmpd);
        if (tmpc)
        {
          Serial.print(tmpc,HEX);
          Serial.print(":");
          Serial.print(tmpd,HEX);
          Serial.print(":");
          Serial.println(mybuf);
        }
        else Serial.println("!");
        break;
      case 'R': // READ any data. Read line.
        //mybuf = Serial.readString(); 
        tmpc=node_comm(0, mybuf,&tmpd);
        if (tmpc)
        {
          Serial.print(tmpc,HEX);
          Serial.print(":");
          Serial.print(tmpd,HEX);
          Serial.print(":");
          Serial.println(mybuf);
        }
        else Serial.println("!");
        break;
    }
  }
  tmpc=node_comm(0, mybuf,&tmpd);
  if (tmpc)
  {
    if (tmpc<16) Serial.print("0"); // Add leading zero.
    Serial.print(tmpc,HEX);
    Serial.print(":");
    Serial.write(mybuf,tmpc);
    Serial.println("E");
  }

}

// Send and rexceive from a node..
// Currently just single node. no addressing yet..
// TODO ADD Address function to specific Nodes.
// 
uint8_t node_comm(byte node, uint8_t* mybuf,uint8_t* len)
{
  
  //Serial.println("Sending to rf69_server");
  // Send a message to rf69_server
  //uint8_t data[] = "Hello World!";
  if (node) // call with Node = 0 to bypass tx
  {
    rf69.send(mybuf, *len); // Should we make all pkts a STD_PKT_LEN ?
    rf69.waitPacketSent();
  }
  // Now wait for a reply
  //uint8_t buf[RH_RF69_MAX_MESSAGE_LEN];
  //uint8_t len = RH_RF69_MAX_MESSAGE_LEN;

  if (rf69.waitAvailableTimeout(1500))
  { 
    // Should be a reply message for us now   
    *len=RH_RF69_MAX_MESSAGE_LEN; // in recv(), Set len = maximum avail size of mybuf ., 
    if (rf69.recv(mybuf, len))
    {
     //Serial.print("got reply: ");
     //Serial.println((char*)mybuf);
     return *len;
    }
    else return 0;
  }
  else  return 0;
}



void settime(char* timebuf)
{
  
  if (timebuf[0]=='T')
  {
      time_t *tmp_t;
      tmp_t=(long unsigned int*)&timebuf[1];
      if (goodcomms && (abs(tmp_t-now())<86400)) // 1 day error since last set?
        setTime(*tmp_t);
      else 
      {
        uint8_t data[] = "And hello back to you";
        rf69.send(data, 21);
        rf69.waitPacketSent();
        goodcomms=1;
      }
  }
  else 
  {
    //goodcomms=0;
    Serial.println("Shit!");
  }
}
