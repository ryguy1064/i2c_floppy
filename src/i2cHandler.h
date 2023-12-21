/*
  twi.h - TWI/I2C library for Wiring & Arduino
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

  Modified 2020 by Greyson Christoforo (grey@christoforo.net) to implement timeouts
*/

#ifndef I2C_HANDLER_H
#define I2C_HANDLER_H

  #include <inttypes.h>

  //#define ATMEGA8

  #ifndef TWI_FREQ
  #define TWI_FREQ 100000L
  #endif

//   #ifndef TWI_BUFFER_LENGTH
//   #define TWI_BUFFER_LENGTH 32
//   #endif

  #define TWI_READY 0
  #define TWI_MRX   1
  #define TWI_MTX   2
  #define TWI_SRX   3
  #define TWI_STX   4
  
#ifdef __cplusplus
extern "C"{
#endif
  
  void I2CH_setFrequency(uint32_t);
  // uint8_t I2CH_readFrom(uint8_t, uint8_t*, uint8_t, uint8_t);
  // uint8_t I2CH_writeTo(uint8_t, uint8_t*, uint8_t, uint8_t, uint8_t);
  // uint8_t I2CH_transmit(const uint8_t*, uint8_t);
  void I2CH_reply(uint8_t);
  void I2CH_stop(void);
  void I2CH_releaseBus(void);
  void I2CH_setTimeoutInMicros(uint32_t, bool);
  void I2CH_handleTimeout(bool);
  bool I2CH_manageTimeoutFlag(bool);

  // KEEP
  void I2CH_init(void);
  void I2CH_disable(void);
  void I2CH_setAddress(uint8_t slaveAddress);

  // Attach callback function to event that fires whenever a byte is received from the Master
  typedef bool (*I2CH_slaveRxCallback_t)(uint8_t dataReceived);
  void I2CH_attachSlaveRxEvent(I2CH_slaveRxCallback_t function);

  // Attach callback function to event that fires whenever the Master sends a STOP after sending data
  typedef void (*I2CH_slaveRxCompleteCallback_t)(void);
  void I2CH_attachSlaveRxComplete(I2CH_slaveRxCompleteCallback_t function);

  // Attach callback function to event that fires whenever a byte is requested from the Master
  typedef uint8_t (*I2CH_slaveTxCallback_t)(void);
  void I2CH_attachSlaveTxEvent(I2CH_slaveTxCallback_t function);

#ifdef __cplusplus
}
#endif

#endif // #ifndef I2C_HANDLER_H
