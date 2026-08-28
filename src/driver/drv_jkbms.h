#pragma once
#include "../httpserver/new_http.h"

// JK BMS Modbus-RTU reader (wired GPS/TTL port, BK_UART_2 = GPIO0/1).
// startDriver JKBMS
void JK_UART_Init(void);
void JK_UART_RunEverySecond(void);
void JK_AppendInformationToHTTPIndexPage(http_request_t* request, int bPreState);
