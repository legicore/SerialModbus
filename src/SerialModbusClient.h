////////////////////////////////////////////////////////////////////////////////
/*
 * FILE:        SerialModbusClient.h
 * 
 * AUTHOR:      Martin Legleiter
 * 
 * BRIEF:       TODO
 * 
 * COPYRIGHT:   (C) 2025 Martin Legleiter
 * 
 * LICENCE:     Use of this source code is governed by an MIT-style
 *              license that can be found in the LICENSE file or at
 *              @see https://opensource.org/licenses/MIT.
 */
////////////////////////////////////////////////////////////////////////////////

#ifndef __SERIAL_MODBUS_CLIENT_H__
#define __SERIAL_MODBUS_CLIENT_H__

/*----------------------------------------------------------------------------*/

#include <stdint.h>
#include <string.h>
#include <stdbool.h>

#include "SerialModbusBase.h"

#include <Arduino.h>

/*----------------------------------------------------------------------------*/

enum MB_ClientState_e
{
    CLIENT_IDLE,
    WAITING_TURNAROUND_DELAY,
    WAITING_FOR_REPLY,
    PROCESSING_REPLY,
    PROCESSING_ERROR
};

typedef enum MB_ClientState_e MB_ClientState_t;

/*----------------------------------------------------------------------------*/

struct MB_Request_s
{
    uint8_t id;
    MB_FunctionCode_t functionCode;
    uint16_t address;
    void * data;
    size_t quantity;
    MB_Callback_f callback;
};

typedef struct MB_Request_s MB_Request_t;

#define REQ_MAP_END_ID              0xFF
#define REQ_MAP_END_FUNCTION_CODE   ( ( MB_FunctionCode_t ) 0x00 )
#define REQ_MAP_END_ADDRESS         0xFFFF
#define REQ_MAP_END_DATA            NULL
#define REQ_MAP_END_QUANTITY        0
#define REQ_MAP_END_CALLBACK        NULL

#define MB_REQUEST_MAP_END  { REQ_MAP_END_ID,            \
                              REQ_MAP_END_FUNCTION_CODE, \
                              REQ_MAP_END_ADDRESS,       \
                              REQ_MAP_END_DATA,          \
                              REQ_MAP_END_QUANTITY,      \
                              REQ_MAP_END_CALLBACK }

#define IS_REQUEST_MAP_END( ENTRY ) ( ( ( ENTRY ).id           == REQ_MAP_END_ID            ) && \
                                      ( ( ENTRY ).functionCode == REQ_MAP_END_FUNCTION_CODE ) && \
                                      ( ( ENTRY ).address      == REQ_MAP_END_ADDRESS       ) && \
                                      ( ( ENTRY ).data         == REQ_MAP_END_DATA          ) && \
                                      ( ( ENTRY ).quantity     == REQ_MAP_END_QUANTITY      ) && \
                                      ( ( ENTRY ).callback     == REQ_MAP_END_CALLBACK      ) )

/*----------------------------------------------------------------------------*/

class SerialModbusClient : public SerialModbusBase
{
public:

    SerialModbusClient();
    MB_Status_t setRequest( const MB_Request_t * request );
    MB_Status_t process( void );
    uint32_t getResponseTimeout( void );
    uint32_t getTurnaroundDelay( void );
    bool setResponseTimeout( uint32_t milliseconds );
    bool setTurnaroundDelay( uint32_t milliseconds );

    /* Simplified API functions. */

    MB_Status_t sendRequest( uint8_t id, MB_FunctionCode_t functionCode, uint16_t address, void * data, size_t size, MB_Callback_f callback = NULL );
    MB_Status_t writeSingleCoil( uint8_t id, uint16_t address, uint16_t value, MB_Callback_f callback = NULL );
    MB_Status_t readHoldingRegisters( uint8_t id, uint16_t address, uint16_t * data, size_t quantity, MB_Callback_f callback = NULL );
    MB_Status_t readInputRegisters( uint8_t id, uint16_t address, uint16_t * data, size_t quantity, MB_Callback_f callback = NULL );
    MB_Status_t writeSingleRegister( uint8_t id, uint16_t address, uint16_t value, MB_Callback_f callback = NULL );
    MB_Status_t writeMultipleRegisters( uint8_t id, uint16_t address, uint16_t * data, size_t quantity, MB_Callback_f callback = NULL );
    MB_Status_t readExceptionStaus( uint8_t id, uint8_t * data, MB_Callback_f callback = NULL );

private:

    MB_ClientState_t xState;
    void vSetState( MB_ClientState_t xStatePar );
    const MB_Request_t * pxRequest;
    uint32_t ulTimerTurnaroundDelayMs;
    uint32_t ulTimerResponseTimeoutMs;
    uint32_t ulTurnaroundDelayMs;
    uint32_t ulResponseTimeoutMs;
    char cAsciiInputDelimiter_tmp;
    bool bTimeoutTurnaroundDelay( void );
    bool bTimeoutResponseTimeout( void );
    void vStartTurnaroundDelay( void );
    void vStartResponseTimeout( void );
    void vHandlerFC03_04( void );
    void vHandlerFC05( void );
    void vHandlerFC06( void );
    void vHandlerFC07( void );
    void vHandlerFC08( void );
    void vHandlerFC16( void );
};
/*----------------------------------------------------------------------------*/

#endif /* __SERIAL_MODBUS_CLIENT_H__ */
