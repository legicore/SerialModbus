////////////////////////////////////////////////////////////////////////////////
/*
 * FILE:        Advanced_Serial_Server.ino
 *
 * COPYRIGHT:   (C) 2026 Martin Legleiter
 *
 * LICENCE:     Use of this source code is governed by an MIT-style
 *              license that can be found in the LICENSE file or at
 *              @see https://opensource.org/licenses/MIT.
 */
////////////////////////////////////////////////////////////////////////////////

#include <SerialModbusServer.h>

/*----------------------------------------------------------------------------*/

SerialModbusServer ModbusServer;
uint16_t data = 0;

/*----------------------------------------------------------------------------*/

void callback( void );

/*----------------------------------------------------------------------------*/

/* INFO:    The names for address data types in Modbus can be a bit confusing
 *          when it comes to the associated access rights. To make the
  *         definition more simple, the following macros can be used:
  *
  *         #define ADDR_BIT_READ_WRITE         ADDR_COIL
  *         #define ADDR_BIT_READ_ONLY          ADDR_DISCRETE_INPUT
  *         #define ADDE_REGISTER_READ_WRITE    ADDR_HOLDING_REGISTER
  *         #define ADDR_REGISTER_READ_ONLY     ADDR_INPUT_REGISTER
  */
MB_Address_t addressMap[] = {
    { ADDR_HOLDING_REGISTER, 1000, &data, 1, NULL },
    { ADDR_INPUT_REGISTER,   2000, &data, 1, callback },
    MB_ADDRESS_MAP_END
};
/*----------------------------------------------------------------------------*/

void setup( void )
{
    pinMode( LED_BUILTIN, OUTPUT );
    digitalWrite( LED_BUILTIN, LOW );

    /* INFO:    The begin() method has two more parameters with default values.
     *          The following line shows the optional parameters to set the 
     *          serial interface we want to use and its configuration.
     *          e.g.: ModbusServer.begin( 1, 9600, &Serial, SERIAL_8N1 );
     */
    ModbusServer.begin( 1, 9600 );

    ModbusServer.setAddressMap( addressMap );
    if( ModbusServer.checkAddressMap() != MB_OK )
    {
        /* React to an error in the address map. */
    }

    /* The following functions can be used to get and set timings.
     *
     * INFO:    By defaulty the Inter Character Timeout and the
     *          Inter Frame Delay are calculated automatically, based on the
     *          baud rate and the serial bit configuration.
     */
    // uint32_t interCharacterTimeout = ModbusServer.getInterCharacterTimeout();
    // ModbusServer.setInterFrameDelay( interCharacterTimeout );

    // uint32_t interFrameDelay = ModbusServer.getInterFrameDelay();
    // ModbusServer.setInterCharacterTimeout( interFrameDelay );
}
/*----------------------------------------------------------------------------*/

void loop( void )
{
    MB_Status_t result = MB_OK;

    result = ModbusServer.process();
    if( result != MB_OK )
    {
        /* React to a possible processing error - e.g. in conjunction with one
         * of the following methods:
         *      - ModbusServer.getExceptionString( result );
         *      - ModbusServer.getLastExceptionString();
         */
    }
}
/*----------------------------------------------------------------------------*/

void callback( void )
{
    if( data == 1 )
    {
        digitalWrite( LED_BUILTIN, HIGH );
    }
    else
    {
        digitalWrite( LED_BUILTIN, LOW );
    }
}
