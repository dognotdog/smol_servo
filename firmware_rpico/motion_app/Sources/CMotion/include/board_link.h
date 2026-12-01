#pragma once

/**
 * Board link of SmolMotion (board_link.c): the USB CDC console of a board, text mode and binary mode (firmware_rpico/src/smol_bin.h),
 * and the USB frame number of the host (IOKit) for the bus time sync. One link per board. Not thread safe: one thread per link.
 */

#include <stdbool.h>
#include <stdint.h>

#define BL_MSG_IDENTIFY (0x01u)
#define BL_MSG_LOG_ENABLE (0x02u)
#define BL_MSG_USB_SYNC (0x03u)
#define BL_MSG_GET_TIME (0x04u)
#define BL_MSG_TEXT_MODE (0x07u)
#define BL_MSG_MOT_ENABLE (0x0bu)
#define BL_MSG_MOT_PUSH (0x0cu)
#define BL_MSG_MOT_STATUS (0x0du)
#define BL_MSG_MOT_ABORT (0x0eu)
#define BL_MSG_MOT_LOG_GET (0x0fu)
#define BL_MSG_MOT_SET (0x10u)

typedef struct bl bl_t;

// the serial ports of USB devices: one line per port, "path<TAB>USB serial number<TAB>product name". Returns the length, or -1.
int bl_list_ports(char* out, int size);
// open the port (text mode). err: the reason on failure.
bl_t* bl_open(const char* path, char* err, int err_len);
// the USB serial number of the port ("" if not known)
const char* bl_serial(const bl_t* b);
// text mode: send one line, then collect the text for wait_s seconds (out, may be NULL). Returns the number of bytes in out.
int bl_text(bl_t* b, const char* line, double wait_s, char* out, int out_len);
// start binary mode: hello, identify. Returns the protocol version, or -1 (err).
int bl_binary(bl_t* b, char* err, int err_len);
// binary request: returns the number of reply arguments (in reply), -1 on timeout, -2 on a device error (reply[0] code, reply[1] message id).
int bl_req(bl_t* b, uint32_t id, int argc, const int64_t* args, int64_t* reply, int max_reply, double timeout_s);
// batch of MOT_PUSH requests: n blocks in one write (one message each), then the n replies.
// segs: n x 6 values (start, duration, p, v, a, j as for MOT_PUSH), results: n x 3 values (result, queued, free).
// Send a batch only if the queue has room for all n (free of the last reply), else a FULL result in the batch breaks the sequence of the segments.
// Returns n, -1 on timeout or a write error, -2 on a device error message.
#define BL_PUSH_BATCH_MAX (16)
int bl_push_batch(bl_t* b, int n, const int64_t* segs, int64_t* results, double timeout_s);
// bus time sync: the USB frame number of the host (GetBusFrameNumber of the device with the serial number of the port), then USB_SYNC. Returns 0, or -1 (err).
int bl_usb_sync(bl_t* b, char* err, int err_len);
// text mode (if binary), close the port, free
void bl_close(bl_t* b);
