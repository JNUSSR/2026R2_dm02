#ifndef SSR_XCP_RTIOSTREAM_H
#define SSR_XCP_RTIOSTREAM_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RTIOSTREAM_ERROR (-1)
#define RTIOSTREAM_NO_ERROR (0)

int rtIOStreamOpen(int argc, void *argv[]);
int rtIOStreamSend(int streamID, const void *src, size_t size, size_t *sizeSent);
int rtIOStreamRecv(int streamID, void *dst, size_t size, size_t *sizeRecvd);
int rtIOStreamClose(int streamID);
void XcpUart10_GetAndResetTxStats(uint32_t *sendCalls, uint32_t *sentBytes,
                                  uint32_t *blockedCycles);
void XcpUart10_GetAndResetRxStats(uint32_t *incompletePolls);

#ifdef __cplusplus
}
#endif

#endif
