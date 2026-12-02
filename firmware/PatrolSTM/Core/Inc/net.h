#ifndef NET_H
#define NET_H

#include "main.h"
#include "protocol.h"

/* W5500 lewat SPI1: PB3 = SCK, PB4 = MISO, PB5 = MOSI, PA15 = CS, PB7 = RST */
bool Net_Init(void);                              /* init sinkron saat boot (false jika W5500 absen) */
bool Net_StepInit(uint32_t now);                  /* retry init non-blocking di app_loop */
bool Net_InitBusy(void);                          /* true jika reset W5500 non-blocking sedang berjalan */
bool Net_IsHealthy(void);                         /* W5500 merespons & UDP socket terbuka */
bool Net_LinkUp(void);                            /* W5500 sehat & kabel Ethernet tersambung */
bool Net_PollCommand(CmdPacket *out);             /* true jika ada paket perintah valid (terbaru) */
void Net_SendTelemetry(const TelemPacket *pkt);   /* kirim non-blocking ke PC_IP:TELEM_PORT */

#endif
