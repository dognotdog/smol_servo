// Board link: serial port, binary mode of the console (firmware_rpico/src/smol_bin.h), USB frame number. The framing is the same as tools/usb_time_host.c.
#include "board_link.h"

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOCFPlugIn.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/serial/IOSerialKeys.h>
#include <IOKit/usb/IOUSBLib.h>
#include <errno.h>
#include <fcntl.h>
#include <mach/mach_time.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

#define BLK_MIN (5u)
#define BLK_MAX (64u)
#define SYNC (0x7eu)
#define SEQ_DEST (0x10u)
#define SEQ_MASK (0x0fu)
#define MSG_REPLY (0x80u)
#define MSG_HELLO (0xc0u)
#define MSG_LOG (0xc1u)
#define MSG_ERROR (0xc2u)
#define ARGS_MAX (24)

struct bl {
	int fd;
	bool binary;
	uint8_t seq;
	uint8_t buf[8192];
	size_t len;
	char serial[128];
};

static double _now_s(void) {
	static mach_timebase_info_data_t tb;
	if (tb.denom == 0)
		mach_timebase_info(&tb);
	return (double)mach_absolute_time() * (double)tb.numer / (double)tb.denom * 1e-9;
}

static void _err(char* err, int len, const char* msg) {
	if (err && (len > 0))
		snprintf(err, (size_t)len, "%s", msg);
}

// ---- IOKit

static bool _cf_str(CFTypeRef v, char* buf, size_t len) {
	return v && (CFGetTypeID(v) == CFStringGetTypeID()) && CFStringGetCString((CFStringRef)v, buf, (CFIndex)len, kCFStringEncodingUTF8);
}

// a property of the entry or of a parent (the USB device of a serial port)
static bool _parent_str(io_registry_entry_t e, CFStringRef key, char* buf, size_t len) {
	CFTypeRef v = IORegistryEntrySearchCFProperty(e, kIOServicePlane, key, kCFAllocatorDefault, kIORegistryIterateRecursively | kIORegistryIterateParents);
	bool ok = _cf_str(v, buf, len);
	if (v)
		CFRelease(v);
	return ok;
}

int bl_list_ports(char* out, int size) {
	if (size <= 0)
		return -1;
	out[0] = 0;
	io_iterator_t it = 0;
	CFMutableDictionaryRef m = IOServiceMatching(kIOSerialBSDServiceValue);
	if (IOServiceGetMatchingServices(kIOMainPortDefault, m, &it) != KERN_SUCCESS)
		return -1;
	int n = 0;
	io_service_t s;
	while ((s = IOIteratorNext(it)) != 0) {
		char path[256] = "", sn[128] = "", name[128] = "";
		CFTypeRef v = IORegistryEntryCreateCFProperty(s, CFSTR(kIOCalloutDeviceKey), kCFAllocatorDefault, 0);
		_cf_str(v, path, sizeof(path));
		if (v)
			CFRelease(v);
		_parent_str(s, CFSTR("USB Serial Number"), sn, sizeof(sn));
		_parent_str(s, CFSTR("USB Product Name"), name, sizeof(name));
		if (path[0] && sn[0]) {
			int k = snprintf(out + n, (size_t)(size - n), "%s\t%s\t%s\n", path, sn, name);
			if ((k > 0) && (n + k < size))
				n += k;
		}
		IOObjectRelease(s);
	}
	IOObjectRelease(it);
	return n;
}

static bool _port_serial(const char* path, char* sn, size_t len) {
	sn[0] = 0;
	io_iterator_t it = 0;
	if (IOServiceGetMatchingServices(kIOMainPortDefault, IOServiceMatching(kIOSerialBSDServiceValue), &it) != KERN_SUCCESS)
		return false;
	io_service_t s;
	bool found = false;
	while ((s = IOIteratorNext(it)) != 0) {
		char p[256] = "";
		CFTypeRef v = IORegistryEntryCreateCFProperty(s, CFSTR(kIOCalloutDeviceKey), kCFAllocatorDefault, 0);
		_cf_str(v, p, sizeof(p));
		if (v)
			CFRelease(v);
		if (!found && (strcmp(p, path) == 0))
			found = _parent_str(s, CFSTR("USB Serial Number"), sn, len);
		IOObjectRelease(s);
	}
	IOObjectRelease(it);
	return found;
}

typedef IOUSBDeviceInterface300** dev_t300;

static dev_t300 _open_dev(const char* serial) {
	io_iterator_t it = 0;
	if (IOServiceGetMatchingServices(kIOMainPortDefault, IOServiceMatching("IOUSBHostDevice"), &it) != KERN_SUCCESS)
		return NULL;
	io_service_t s, found = 0;
	while ((s = IOIteratorNext(it)) != 0) {
		char sn[128] = "";
		CFTypeRef v = IORegistryEntryCreateCFProperty(s, CFSTR("USB Serial Number"), kCFAllocatorDefault, 0);
		_cf_str(v, sn, sizeof(sn));
		if (v)
			CFRelease(v);
		if ((found == 0) && (strcmp(sn, serial) == 0))
			found = s;
		else
			IOObjectRelease(s);
	}
	IOObjectRelease(it);
	if (found == 0)
		return NULL;
	IOCFPlugInInterface** plug = NULL;
	SInt32 score = 0;
	kern_return_t kr = IOCreatePlugInInterfaceForService(found, kIOUSBDeviceUserClientTypeID, kIOCFPlugInInterfaceID, &plug, &score);
	IOObjectRelease(found);
	if ((kr != KERN_SUCCESS) || (plug == NULL))
		return NULL;
	dev_t300 dev = NULL;
	HRESULT hr = (*plug)->QueryInterface(plug, CFUUIDGetUUIDBytes(kIOUSBDeviceInterfaceID300), (LPVOID*)&dev);
	IODestroyPlugInInterface(plug);
	return (hr == 0) ? dev : NULL;
}

// ---- port

bl_t* bl_open(const char* path, char* err, int err_len) {
	int fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);
	if (fd < 0) {
		char m[300];
		snprintf(m, sizeof(m), "%s: %s", path, strerror(errno));
		_err(err, err_len, m);
		return NULL;
	}
	struct termios t;
	if (tcgetattr(fd, &t) == 0) {
		cfmakeraw(&t);
		cfsetspeed(&t, B115200);
		t.c_cflag |= CLOCAL | CREAD;
		tcsetattr(fd, TCSANOW, &t);
	}
	bl_t* b = calloc(1, sizeof(bl_t));
	b->fd = fd;
	_port_serial(path, b->serial, sizeof(b->serial));
	return b;
}

const char* bl_serial(const bl_t* b) {
	return b->serial;
}

static void _read_some(bl_t* b) {
	if (b->len == sizeof(b->buf))
		b->len = 0;
	ssize_t n = read(b->fd, b->buf + b->len, sizeof(b->buf) - b->len);
	if (n > 0)
		b->len += (size_t)n;
	else
		usleep(50);
}

int bl_text(bl_t* b, const char* line, double wait_s, char* out, int out_len) {
	char l[512];
	int n = snprintf(l, sizeof(l), "%s\r", line);
	if (write(b->fd, l, (size_t)n) != n)
		return -1;
	int k = 0;
	const double end = _now_s() + wait_s;
	while (_now_s() < end) {
		b->len = 0;
		_read_some(b);
		for (size_t i = 0; i < b->len; ++i)
			if (out && (k + 1 < out_len))
				out[k++] = (char)b->buf[i];
	}
	b->len = 0;
	if (out && (out_len > 0))
		out[k] = 0;
	return k;
}

// ---- binary

static uint16_t _crc16(const uint8_t* p, size_t len) {
	uint16_t crc = 0xffffu;
	while (len--) {
		uint8_t d = *p++;
		d ^= (uint8_t)(crc & 0xffu);
		d ^= (uint8_t)(d << 4);
		crc = (uint16_t)((((uint16_t)d << 8) | (crc >> 8)) ^ (uint8_t)(d >> 4) ^ ((uint16_t)d << 3));
	}
	return crc;
}

static size_t _put_u(uint8_t* p, uint64_t v) {
	size_t n = 0;
	do {
		uint8_t c = (uint8_t)(v & 0x7fu);
		v >>= 7;
		if (v)
			c |= 0x80u;
		p[n++] = c;
	} while (v);
	return n;
}

static bool _get_u(const uint8_t** p, const uint8_t* end, uint64_t* v) {
	uint64_t r = 0;
	for (unsigned shift = 0; (*p < end) && (shift < 64u); shift += 7u) {
		uint8_t c = *(*p)++;
		r |= (uint64_t)(c & 0x7fu) << shift;
		if (!(c & 0x80u)) {
			*v = r;
			return true;
		}
	}
	return false;
}

static bool _get_s(const uint8_t** p, const uint8_t* end, int64_t* v) {
	uint64_t u;
	if (!_get_u(p, end, &u))
		return false;
	*v = (int64_t)(u >> 1) ^ -(int64_t)(u & 1u);
	return true;
}

// number of arguments of each device message (-1: unknown)
static int _argc(uint32_t id) {
	switch (id) {
	case BL_MSG_IDENTIFY | MSG_REPLY: return 3;
	case BL_MSG_LOG_ENABLE | MSG_REPLY: return 2;
	case BL_MSG_USB_SYNC | MSG_REPLY: return 2;
	case BL_MSG_GET_TIME | MSG_REPLY: return 5;
	case BL_MSG_TEXT_MODE | MSG_REPLY: return 0;
	case BL_MSG_MOT_ENABLE | MSG_REPLY: return 2;
	case BL_MSG_MOT_PUSH | MSG_REPLY: return 3;
	case BL_MSG_MOT_STATUS | MSG_REPLY: return 10;
	case BL_MSG_MOT_ABORT | MSG_REPLY: return 1;
	case BL_MSG_MOT_LOG_GET | MSG_REPLY: return 10;
	case BL_MSG_MOT_SET | MSG_REPLY: return 2;
	case MSG_HELLO: return 1;
	case MSG_ERROR: return 2;
	default: return -1;
	}
}

// one block with one message into blk (BLK_MAX bytes), the next sequence number. Returns the block length, 0 if the message does not fit.
static size_t _block(bl_t* b, uint8_t* blk, uint32_t id, int argc, const int64_t* args) {
	size_t n = 2;
	n += _put_u(&blk[n], id);
	for (int i = 0; i < argc; ++i) {
		if (n + 10u + 3u > BLK_MAX)
			return 0;
		n += _put_u(&blk[n], ((uint64_t)args[i] << 1) ^ (uint64_t)(args[i] >> 63));
	}
	blk[0] = (uint8_t)(n + 3u);
	blk[1] = (uint8_t)(SEQ_DEST | (b->seq & SEQ_MASK));
	uint16_t crc = _crc16(blk, n);
	blk[n] = (uint8_t)(crc >> 8);
	blk[n + 1] = (uint8_t)crc;
	blk[n + 2] = SYNC;
	b->seq = (uint8_t)((b->seq + 1u) & SEQ_MASK);
	return n + 3u;
}

static bool _send(bl_t* b, uint32_t id, int argc, const int64_t* args) {
	uint8_t blk[BLK_MAX];
	const size_t n = _block(b, blk, id, argc, args);
	return (n > 0) && (write(b->fd, blk, n) == (ssize_t)n);
}

static bool _valid(const uint8_t* p, size_t l) {
	uint16_t crc = _crc16(p, l - 3u);
	return (p[l - 1] == SYNC) && ((p[1] & ~SEQ_MASK) == SEQ_DEST) && (p[l - 3] == (uint8_t)(crc >> 8)) && (p[l - 2] == (uint8_t)crc);
}

// the first complete valid block: its length (moved to the buffer start), 0 if more bytes are necessary
static size_t _scan(bl_t* b) {
	for (size_t i = 0; i + BLK_MIN <= b->len; ++i) {
		size_t l = b->buf[i];
		if ((l < BLK_MIN) || (l > BLK_MAX) || (i + l > b->len) || !_valid(&b->buf[i], l))
			continue;
		if (i > 0) {
			memmove(b->buf, b->buf + i, b->len - i);
			b->len -= i;
		}
		return l;
	}
	return 0;
}

// wait for a message with this id. Returns its argc, -1 on timeout, -2 for an error message (args: code, id).
static int _wait(bl_t* b, uint32_t want, double timeout_s, int64_t* args, int max_args) {
	const double end = _now_s() + timeout_s;
	for (;;) {
		size_t l;
		while ((l = _scan(b)) > 0) {
			const uint8_t* p = &b->buf[2];
			const uint8_t* e = &b->buf[l - 3];
			int result = -3;
			while (p < e) {
				uint64_t id;
				if (!_get_u(&p, e, &id))
					break;
				if (id == MSG_LOG) {
					uint64_t n;
					if (!_get_u(&p, e, &n) || (n > (uint64_t)(e - p)))
						break;
					p += n;
					continue;
				}
				int argc = _argc((uint32_t)id);
				if (argc < 0)
					break;
				int64_t a[ARGS_MAX] = {0};
				for (int i = 0; i < argc; ++i)
					_get_s(&p, e, &a[i]);
				if ((result == -3) && ((id == want) || (id == MSG_ERROR))) {
					for (int i = 0; (i < argc) && (i < max_args); ++i)
						args[i] = a[i];
					result = (id == MSG_ERROR) ? -2 : argc;
				}
			}
			memmove(b->buf, b->buf + l, b->len - l);
			b->len -= l;
			if (result != -3)
				return result;
		}
		if (_now_s() > end)
			return -1;
		_read_some(b);
	}
}

int bl_req(bl_t* b, uint32_t id, int argc, const int64_t* args, int64_t* reply, int max_reply, double timeout_s) {
	if (!b->binary || !_send(b, id, argc, args))
		return -1;
	return _wait(b, id | MSG_REPLY, timeout_s, reply, max_reply);
}

int bl_push_batch(bl_t* b, int n, const int64_t* segs, int64_t* results, double timeout_s) {
	if (!b->binary || (n < 1) || (n > BL_PUSH_BATCH_MAX))
		return -1;
	// all blocks in one write: the device processes them in sequence order and replies to each
	uint8_t out[BL_PUSH_BATCH_MAX * BLK_MAX];
	size_t len = 0;
	for (int i = 0; i < n; ++i) {
		const size_t l = _block(b, &out[len], BL_MSG_MOT_PUSH, 6, &segs[6 * i]);
		if (l == 0)
			return -1;
		len += l;
	}
	if (write(b->fd, out, len) != (ssize_t)len)
		return -1;
	for (int i = 0; i < n; ++i) {
		int64_t r[3] = {0};
		const int k = _wait(b, BL_MSG_MOT_PUSH | MSG_REPLY, timeout_s, r, 3);
		if (k < 0)
			return (k == -2) ? -2 : -1;
		for (int j = 0; j < 3; ++j)
			results[3 * i + j] = r[j];
	}
	return n;
}

int bl_binary(bl_t* b, char* err, int err_len) {
	if (b->binary)
		return 2;
	// the first command after the port opens can be lost: an empty line first
	bl_text(b, "", 0.3, NULL, 0);
	b->len = 0;
	if (write(b->fd, "binary\r", 7) != 7) {
		_err(err, err_len, "write failed");
		return -1;
	}
	int64_t a[4];
	if (_wait(b, MSG_HELLO, 3.0, a, 4) < 0) {
		_err(err, err_len, "no binary mode (no hello block)");
		return -1;
	}
	b->binary = true;
	b->seq = 0;
	if (bl_req(b, BL_MSG_IDENTIFY, 0, NULL, a, 4, 1.0) != 3) {
		_err(err, err_len, "no reply to identify");
		b->binary = false;
		return -1;
	}
	return (int)a[0];
}

int bl_usb_sync(bl_t* b, char* err, int err_len) {
	if (!b->serial[0]) {
		_err(err, err_len, "the USB serial number of the port is not known");
		return -1;
	}
	dev_t300 dev = _open_dev(b->serial);
	if (dev == NULL) {
		_err(err, err_len, "no USB device interface for the serial number");
		return -1;
	}
	UInt64 n = 0;
	AbsoluteTime at = {0, 0};
	IOReturn r = (*dev)->GetBusFrameNumber(dev, &n, &at);
	(*dev)->Release(dev);
	if (r != kIOReturnSuccess) {
		_err(err, err_len, "GetBusFrameNumber failed");
		return -1;
	}
	int64_t a = (int64_t)n, rep[2];
	if ((bl_req(b, BL_MSG_USB_SYNC, 1, &a, rep, 2, 1.0) != 2) || !rep[0]) {
		_err(err, err_len, "USB_SYNC failed (no SOF on the device?)");
		return -1;
	}
	return 0;
}

void bl_close(bl_t* b) {
	if (b == NULL)
		return;
	if (b->binary) {
		int64_t a[1];
		bl_req(b, BL_MSG_TEXT_MODE, 0, NULL, a, 1, 0.5);
	}
	close(b->fd);
	free(b);
}
