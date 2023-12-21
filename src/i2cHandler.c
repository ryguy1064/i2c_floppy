/*
  twi.c - TWI/I2C library for Wiring & Arduino
  Copyright (c) 2006 Nicholas Zambetti.  All right reserved.

  This library is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.

  This library is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
  Lesser General Public License for more details.

  You should have received a copy of the GNU Lesser General Public
  License along with this library; if not, write to the Free Software
  Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA

  Modified 2012 by Todd Krein (todd@krein.org) to implement repeated starts
  Modified 2020 by Greyson Christoforo (grey@christoforo.net) to implement timeouts
*/

#include <math.h>
#include <stdlib.h>
#include <inttypes.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <compat/twi.h>
#include "Arduino.h" // for digitalWrite and micros

#ifndef cbi
#define cbi(sfr, bit) (_SFR_BYTE(sfr) &= ~_BV(bit))
#endif

#ifndef sbi
#define sbi(sfr, bit) (_SFR_BYTE(sfr) |= _BV(bit))
#endif

#include "pins_arduino.h"
#include "i2cHandler.h"

static volatile uint8_t I2CH_state;
static volatile uint8_t I2CH_slarw;
static volatile uint8_t I2CH_sendStop;			// should the transaction end with a stop
static volatile uint8_t I2CH_inRepStart;			// in the middle of a repeated start

// I2CH_timeout_us > 0 prevents the code from getting stuck in various while loops here
// if I2CH_timeout_us == 0 then timeout checking is disabled (the previous Wire lib behavior)
// at some point in the future, the default I2CH_timeout_us value could become 25000
// and I2CH_do_reset_on_timeout could become true
// to conform to the SMBus standard
// http://smbus.org/specs/SMBus_3_1_20180319.pdf
static volatile uint32_t I2CH_timeout_us = 0ul;
static volatile bool I2CH_timed_out_flag = false;  // a timeout has been seen
static volatile bool I2CH_do_reset_on_timeout = false;  // reset the TWI registers on timeout


static I2CH_slaveRxCallback_t I2CH_onSlaveReceive;
static I2CH_slaveRxCompleteCallback_t I2CH_onSlaveReceiveComplete;
static I2CH_slaveTxCallback_t I2CH_onSlaveTransmit;

// static uint8_t I2CH_masterBuffer[TWI_BUFFER_LENGTH];
// static volatile uint8_t I2CH_masterBufferIndex;
// static volatile uint8_t I2CH_masterBufferLength;

// static uint8_t I2CH_txBuffer[TWI_BUFFER_LENGTH];
// static volatile uint8_t I2CH_txBufferIndex;
// static volatile uint8_t I2CH_txBufferLength;

// static uint8_t I2CH_rxBuffer[TWI_BUFFER_LENGTH];
// static volatile uint8_t I2CH_rxBufferIndex;

static volatile uint8_t I2CH_error;

/* 
 * Function I2CH_init
 * Desc     readys twi pins and sets twi bitrate
 * Input    none
 * Output   none
 */
void I2CH_init(void)
{
  // initialize state
  I2CH_state = TWI_READY;
  I2CH_sendStop = true;		// default value
  I2CH_inRepStart = false;
  
  // activate internal pullups for twi.
  digitalWrite(SDA, 1);
  digitalWrite(SCL, 1);

  // initialize twi prescaler and bit rate
  cbi(TWSR, TWPS0);
  cbi(TWSR, TWPS1);
  TWBR = ((F_CPU / TWI_FREQ) - 16) / 2;

  /* twi bit rate formula from atmega128 manual pg 204
  SCL Frequency = CPU Clock Frequency / (16 + (2 * TWBR))
  note: TWBR should be 10 or higher for master mode
  It is 72 for a 16mhz Wiring board with 100kHz TWI */

  // enable twi module, acks, and twi interrupt
  TWCR = _BV(TWEN) | _BV(TWIE) | _BV(TWEA);
}

/* 
 * Function I2CH_disable
 * Desc     disables twi pins
 * Input    none
 * Output   none
 */
void I2CH_disable(void)
{
  // disable twi module, acks, and twi interrupt
  TWCR &= ~(_BV(TWEN) | _BV(TWIE) | _BV(TWEA));

  // deactivate internal pullups for twi.
  digitalWrite(SDA, 0);
  digitalWrite(SCL, 0);
}

/* 
 * Function I2CH_slaveInit
 * Desc     sets slave address and enables interrupt
 * Input    none
 * Output   none
 */
void I2CH_setAddress(uint8_t slaveAddress)
{
  // set twi slave address (skip over TWGCE bit)
  TWAR = slaveAddress << 1;
}

/* 
 * Function I2CH_setClock
 * Desc     sets twi bit rate
 * Input    Clock Frequency
 * Output   none
 */
void I2CH_setFrequency(uint32_t frequency)
{
  TWBR = ((F_CPU / frequency) - 16) / 2;
  
  /* twi bit rate formula from atmega128 manual pg 204
  SCL Frequency = CPU Clock Frequency / (16 + (2 * TWBR))
  note: TWBR should be 10 or higher for master mode
  It is 72 for a 16mhz Wiring board with 100kHz TWI */
}

// /* 
//  * Function I2CH_readFrom
//  * Desc     attempts to become twi bus master and read a
//  *          series of bytes from a device on the bus
//  * Input    address: 7bit i2c device address
//  *          data: pointer to byte array
//  *          length: number of bytes to read into array
//  *          sendStop: Boolean indicating whether to send a stop at the end
//  * Output   number of bytes read
//  */
// uint8_t I2CH_readFrom(uint8_t address, uint8_t* data, uint8_t length, uint8_t sendStop)
// {
//   uint8_t i;

//   // ensure data will fit into buffer
//   if(TWI_BUFFER_LENGTH < length){
//     return 0;
//   }

//   // wait until twi is ready, become master receiver
//   uint32_t startMicros = micros();
//   while(TWI_READY != I2CH_state){
//     if((I2CH_timeout_us > 0ul) && ((micros() - startMicros) > I2CH_timeout_us)) {
//       I2CH_handleTimeout(I2CH_do_reset_on_timeout);
//       return 0;
//     }
//   }
//   I2CH_state = TWI_MRX;
//   I2CH_sendStop = sendStop;
//   // reset error state (0xFF.. no error occured)
//   I2CH_error = 0xFF;

//   // initialize buffer iteration vars
//   I2CH_masterBufferIndex = 0;
//   I2CH_masterBufferLength = length-1;  // This is not intuitive, read on...
//   // On receive, the previously configured ACK/NACK setting is transmitted in
//   // response to the received byte before the interrupt is signalled. 
//   // Therefor we must actually set NACK when the _next_ to last byte is
//   // received, causing that NACK to be sent in response to receiving the last
//   // expected byte of data.

//   // build sla+w, slave device address + w bit
//   I2CH_slarw = TW_READ;
//   I2CH_slarw |= address << 1;

//   if (true == I2CH_inRepStart) {
//     // if we're in the repeated start state, then we've already sent the start,
//     // (@@@ we hope), and the TWI statemachine is just waiting for the address byte.
//     // We need to remove ourselves from the repeated start state before we enable interrupts,
//     // since the ISR is ASYNC, and we could get confused if we hit the ISR before cleaning
//     // up. Also, don't enable the START interrupt. There may be one pending from the 
//     // repeated start that we sent ourselves, and that would really confuse things.
//     I2CH_inRepStart = false;			// remember, we're dealing with an ASYNC ISR
//     startMicros = micros();
//     do {
//       TWDR = I2CH_slarw;
//       if((I2CH_timeout_us > 0ul) && ((micros() - startMicros) > I2CH_timeout_us)) {
//         I2CH_handleTimeout(I2CH_do_reset_on_timeout);
//         return 0;
//       }
//     } while(TWCR & _BV(TWWC));
//     TWCR = _BV(TWINT) | _BV(TWEA) | _BV(TWEN) | _BV(TWIE);	// enable INTs, but not START
//   } else {
//     // send start condition
//     TWCR = _BV(TWEN) | _BV(TWIE) | _BV(TWEA) | _BV(TWINT) | _BV(TWSTA);
//   }

//   // wait for read operation to complete
//   startMicros = micros();
//   while(TWI_MRX == I2CH_state){
//     if((I2CH_timeout_us > 0ul) && ((micros() - startMicros) > I2CH_timeout_us)) {
//       I2CH_handleTimeout(I2CH_do_reset_on_timeout);
//       return 0;
//     }
//   }

//   if (I2CH_masterBufferIndex < length) {
//     length = I2CH_masterBufferIndex;
//   }

//   // copy twi buffer to data
//   for(i = 0; i < length; ++i){
//     data[i] = I2CH_masterBuffer[i];
//   }

//   return length;
// }

// /* 
//  * Function I2CH_writeTo
//  * Desc     attempts to become twi bus master and write a
//  *          series of bytes to a device on the bus
//  * Input    address: 7bit i2c device address
//  *          data: pointer to byte array
//  *          length: number of bytes in array
//  *          wait: boolean indicating to wait for write or not
//  *          sendStop: boolean indicating whether or not to send a stop at the end
//  * Output   0 .. success
//  *          1 .. length to long for buffer
//  *          2 .. address send, NACK received
//  *          3 .. data send, NACK received
//  *          4 .. other twi error (lost bus arbitration, bus error, ..)
//  *          5 .. timeout
//  */
// uint8_t I2CH_writeTo(uint8_t address, uint8_t* data, uint8_t length, uint8_t wait, uint8_t sendStop)
// {
//   uint8_t i;

//   // ensure data will fit into buffer
//   if(TWI_BUFFER_LENGTH < length){
//     return 1;
//   }

//   // wait until twi is ready, become master transmitter
//   uint32_t startMicros = micros();
//   while(TWI_READY != I2CH_state){
//     if((I2CH_timeout_us > 0ul) && ((micros() - startMicros) > I2CH_timeout_us)) {
//       I2CH_handleTimeout(I2CH_do_reset_on_timeout);
//       return (5);
//     }
//   }
//   I2CH_state = TWI_MTX;
//   I2CH_sendStop = sendStop;
//   // reset error state (0xFF.. no error occured)
//   I2CH_error = 0xFF;

//   // initialize buffer iteration vars
//   I2CH_masterBufferIndex = 0;
//   I2CH_masterBufferLength = length;
  
//   // copy data to twi buffer
//   for(i = 0; i < length; ++i){
//     I2CH_masterBuffer[i] = data[i];
//   }
  
//   // build sla+w, slave device address + w bit
//   I2CH_slarw = TW_WRITE;
//   I2CH_slarw |= address << 1;
  
//   // if we're in a repeated start, then we've already sent the START
//   // in the ISR. Don't do it again.
//   //
//   if (true == I2CH_inRepStart) {
//     // if we're in the repeated start state, then we've already sent the start,
//     // (@@@ we hope), and the TWI statemachine is just waiting for the address byte.
//     // We need to remove ourselves from the repeated start state before we enable interrupts,
//     // since the ISR is ASYNC, and we could get confused if we hit the ISR before cleaning
//     // up. Also, don't enable the START interrupt. There may be one pending from the 
//     // repeated start that we sent outselves, and that would really confuse things.
//     I2CH_inRepStart = false;			// remember, we're dealing with an ASYNC ISR
//     startMicros = micros();
//     do {
//       TWDR = I2CH_slarw;
//       if((I2CH_timeout_us > 0ul) && ((micros() - startMicros) > I2CH_timeout_us)) {
//         I2CH_handleTimeout(I2CH_do_reset_on_timeout);
//         return (5);
//       }
//     } while(TWCR & _BV(TWWC));
//     TWCR = _BV(TWINT) | _BV(TWEA) | _BV(TWEN) | _BV(TWIE);	// enable INTs, but not START
//   } else {
//     // send start condition
//     TWCR = _BV(TWINT) | _BV(TWEA) | _BV(TWEN) | _BV(TWIE) | _BV(TWSTA);	// enable INTs
//   }

//   // wait for write operation to complete
//   startMicros = micros();
//   while(wait && (TWI_MTX == I2CH_state)){
//     if((I2CH_timeout_us > 0ul) && ((micros() - startMicros) > I2CH_timeout_us)) {
//       I2CH_handleTimeout(I2CH_do_reset_on_timeout);
//       return (5);
//     }
//   }
  
//   if (I2CH_error == 0xFF)
//     return 0;	// success
//   else if (I2CH_error == TW_MT_SLA_NACK)
//     return 2;	// error: address send, nack received
//   else if (I2CH_error == TW_MT_DATA_NACK)
//     return 3;	// error: data send, nack received
//   else
//     return 4;	// other twi error
// }

// /* 
//  * Function I2CH_transmit
//  * Desc     fills slave tx buffer with data
//  *          must be called in slave tx event callback
//  * Input    data: pointer to byte array
//  *          length: number of bytes in array
//  * Output   1 length too long for buffer
//  *          2 not slave transmitter
//  *          0 ok
//  */
// uint8_t I2CH_transmit(const uint8_t* data, uint8_t length)
// {
//   uint8_t i;

//   // ensure data will fit into buffer
//   if(TWI_BUFFER_LENGTH < (I2CH_txBufferLength+length)){
//     return 1;
//   }
  
//   // ensure we are currently a slave transmitter
//   if(TWI_STX != I2CH_state){
//     return 2;
//   }
  
//   // set length and copy data into tx buffer
//   for(i = 0; i < length; ++i){
//     I2CH_txBuffer[I2CH_txBufferLength+i] = data[i];
//   }
//   I2CH_txBufferLength += length;
  
//   return 0;
// }

/* 
 * Function I2CH_attachSlaveRxEvent
 * Desc     sets function called before a slave read operation
 * Input    function: callback function to use
 * Output   none
 */
void I2CH_attachSlaveRxEvent(I2CH_slaveRxCallback_t function)
{
  I2CH_onSlaveReceive = function;
}

/* 
 * Function I2CH_attachSlaveRxComplete
 * Desc     sets function that gets called when slave read operation is complete (Master sends STOP)
 * Input    function: callback function to use
 * Output   none
 */
void I2CH_attachSlaveRxComplete(I2CH_slaveRxCompleteCallback_t function)
{
  I2CH_onSlaveReceiveComplete = function;
}

/* 
 * Function I2CH_attachSlaveTxEvent
 * Desc     sets function called before a slave write operation
 * Input    function: callback function to use
 * Output   none
 */
void I2CH_attachSlaveTxEvent(I2CH_slaveTxCallback_t function)
{
  I2CH_onSlaveTransmit = function;
}

/* 
 * Function I2CH_reply
 * Desc     sends byte or readys receive line
 * Input    ack: byte indicating to ack or to nack
 * Output   none
 */
void I2CH_reply(uint8_t ack)
{
  // transmit master read ready signal, with or without ack
  if(ack){
    TWCR = _BV(TWEN) | _BV(TWIE) | _BV(TWINT) | _BV(TWEA);
  }else{
    TWCR = _BV(TWEN) | _BV(TWIE) | _BV(TWINT);
  }
}

/* 
 * Function I2CH_stop
 * Desc     relinquishes bus master status
 * Input    none
 * Output   none
 */
void I2CH_stop(void)
{
  // send stop condition
  TWCR = _BV(TWEN) | _BV(TWIE) | _BV(TWEA) | _BV(TWINT) | _BV(TWSTO);

  // wait for stop condition to be exectued on bus
  // TWINT is not set after a stop condition!
  // We cannot use micros() from an ISR, so approximate the timeout with cycle-counted delays
  const uint8_t us_per_loop = 8;
  uint32_t counter = (I2CH_timeout_us + us_per_loop - 1)/us_per_loop; // Round up
  while(TWCR & _BV(TWSTO)){
    if(I2CH_timeout_us > 0ul){
      if (counter > 0ul){
        _delay_us(10);
        counter--;
      } else {
        I2CH_handleTimeout(I2CH_do_reset_on_timeout);
        return;
      }
    }
  }

  // update twi state
  I2CH_state = TWI_READY;
}

/* 
 * Function I2CH_releaseBus
 * Desc     releases bus control
 * Input    none
 * Output   none
 */
void I2CH_releaseBus(void)
{
  // release bus
  TWCR = _BV(TWEN) | _BV(TWIE) | _BV(TWEA) | _BV(TWINT);

  // update twi state
  I2CH_state = TWI_READY;
}

/* 
 * Function I2CH_setTimeoutInMicros
 * Desc     set a timeout for while loops that twi might get stuck in
 * Input    timeout value in microseconds (0 means never time out)
 * Input    reset_with_timeout: true causes timeout events to reset twi
 * Output   none
 */
void I2CH_setTimeoutInMicros(uint32_t timeout, bool reset_with_timeout){
  I2CH_timed_out_flag = false;
  I2CH_timeout_us = timeout;
  I2CH_do_reset_on_timeout = reset_with_timeout;
}

/* 
 * Function I2CH_handleTimeout
 * Desc     this gets called whenever a while loop here has lasted longer than
 *          I2CH_timeout_us microseconds. always sets I2CH_timed_out_flag
 * Input    reset: true causes this function to reset the twi hardware interface
 * Output   none
 */
void I2CH_handleTimeout(bool reset){
  I2CH_timed_out_flag = true;

  if (reset) {
    // remember bitrate and address settings
    uint8_t previous_TWBR = TWBR;
    uint8_t previous_TWAR = TWAR;

    // reset the interface
    I2CH_disable();
    I2CH_init();

    // reapply the previous register values
    TWAR = previous_TWAR;
    TWBR = previous_TWBR;
  }
}

/*
 * Function I2CH_manageTimeoutFlag
 * Desc     returns true if twi has seen a timeout
 *          optionally clears the timeout flag
 * Input    clear_flag: true if we should reset the hardware
 * Output   none
 */
bool I2CH_manageTimeoutFlag(bool clear_flag){
  bool flag = I2CH_timed_out_flag;
  if (clear_flag){
    I2CH_timed_out_flag = false;
  }
  return(flag);
}

ISR(TWI_vect)
{
  switch(TW_STATUS){
    // All Master
    case TW_START:     // sent start condition
    case TW_REP_START: // sent repeated start condition
      // copy device address and r/w bit to output register and ack
      TWDR = I2CH_slarw;
      I2CH_reply(1);
      break;

#if 0
    // Master Transmitter
    case TW_MT_SLA_ACK:  // slave receiver acked address
    case TW_MT_DATA_ACK: // slave receiver acked data
      // if there is data to send, send it, otherwise stop 
      if(I2CH_masterBufferIndex < I2CH_masterBufferLength){
        // copy data to output register and ack
        TWDR = I2CH_masterBuffer[I2CH_masterBufferIndex++];
        I2CH_reply(1);
      }else{
        if (I2CH_sendStop){
          I2CH_stop();
       } else {
         I2CH_inRepStart = true;	// we're gonna send the START
         // don't enable the interrupt. We'll generate the start, but we
         // avoid handling the interrupt until we're in the next transaction,
         // at the point where we would normally issue the start.
         TWCR = _BV(TWINT) | _BV(TWSTA)| _BV(TWEN) ;
         I2CH_state = TWI_READY;
        }
      }
      break;
    case TW_MT_SLA_NACK:  // address sent, nack received
      I2CH_error = TW_MT_SLA_NACK;
      I2CH_stop();
      break;
    case TW_MT_DATA_NACK: // data sent, nack received
      I2CH_error = TW_MT_DATA_NACK;
      I2CH_stop();
      break;
    case TW_MT_ARB_LOST: // lost bus arbitration
      I2CH_error = TW_MT_ARB_LOST;
      I2CH_releaseBus();
      break;

    // Master Receiver
    case TW_MR_DATA_ACK: // data received, ack sent
      // put byte into buffer
      I2CH_masterBuffer[I2CH_masterBufferIndex++] = TWDR;
      __attribute__ ((fallthrough));
    case TW_MR_SLA_ACK:  // address sent, ack received
      // ack if more bytes are expected, otherwise nack
      if(I2CH_masterBufferIndex < I2CH_masterBufferLength){
        I2CH_reply(1);
      }else{
        I2CH_reply(0);
      }
      break;
    case TW_MR_DATA_NACK: // data received, nack sent
      // put final byte into buffer
      I2CH_masterBuffer[I2CH_masterBufferIndex++] = TWDR;
      if (I2CH_sendStop){
        I2CH_stop();
      } else {
        I2CH_inRepStart = true;	// we're gonna send the START
        // don't enable the interrupt. We'll generate the start, but we
        // avoid handling the interrupt until we're in the next transaction,
        // at the point where we would normally issue the start.
        TWCR = _BV(TWINT) | _BV(TWSTA)| _BV(TWEN) ;
        I2CH_state = TWI_READY;
      }
      break;
    case TW_MR_SLA_NACK: // address sent, nack received
      I2CH_stop();
      break;
    // TW_MR_ARB_LOST handled by TW_MT_ARB_LOST case
#endif

    // Slave Receiver
    case TW_SR_SLA_ACK:   // addressed, returned ack
    case TW_SR_GCALL_ACK: // addressed generally, returned ack
    case TW_SR_ARB_LOST_SLA_ACK:   // lost arbitration, returned ack
    case TW_SR_ARB_LOST_GCALL_ACK: // lost arbitration, returned ack
      // enter slave receiver mode
      I2CH_state = TWI_SRX;

      // ACK
      I2CH_reply(1);
      break;
    case TW_SR_DATA_ACK:       // data received, returned ack
    case TW_SR_GCALL_DATA_ACK: // data received generally, returned ack
      // Send received to user-specified receive callback function (send ACK if indicated)
      I2CH_reply(I2CH_onSlaveReceive(TWDR) ? 1 : 0);
      break;
    case TW_SR_STOP: // stop or repeated start condition received
      // ack future responses and leave slave receiver state
      I2CH_releaseBus();

      // Call user-specified data receive complete callback function
      I2CH_onSlaveReceiveComplete();
      break;
    case TW_SR_DATA_NACK:       // data received, returned nack
    case TW_SR_GCALL_DATA_NACK: // data received generally, returned nack
      // nack back at master
      I2CH_reply(0);
      break;
    
    // Slave Transmitter
    case TW_ST_SLA_ACK:          // addressed, returned ack
    case TW_ST_ARB_LOST_SLA_ACK: // arbitration lost, returned ack
      // enter slave transmitter mode
      I2CH_state = TWI_STX;
      __attribute__ ((fallthrough));		  
      // transmit first byte from buffer, fall
    case TW_ST_DATA_ACK: // byte sent, ack returned
      // Call user-specified data transmit callback function to get data to send,
      // and copy that data to the output register
      TWDR = I2CH_onSlaveTransmit();

      // Always send ACK
      I2CH_reply(1);
      break;
    case TW_ST_DATA_NACK: // received nack, we are done 
    case TW_ST_LAST_DATA: // received ack, but we are done already!
      // ack future responses
      I2CH_reply(1);
      // leave slave receiver state
      I2CH_state = TWI_READY;
      break;

    // All
    case TW_NO_INFO:   // no state information
      break;
    case TW_BUS_ERROR: // bus error, illegal stop/start
      I2CH_error = TW_BUS_ERROR;
      I2CH_stop();
      break;
  }
}
