// usb_time_host: host side of the USB SOF time base (firmware_rpico/src/smol_usb_time.c), macOS only.
//
// Build:
//   clang -O2 -Wall -o usb_time_host usb_time_host.c -framework IOKit -framework CoreFoundation
//
// Commands:
//   usb_time_host list
//       list the USB devices with a serial number
//   usb_time_host sample <usb serial> [seconds] [rate Hz] [csv file]
//       sample the three IOUSBDeviceInterface300 frame time functions, then print a linear fit for each:
//       GetBusFrameNumber (time of the register read), GetBusMicroFrameNumber (the same, 125 us units),
//       GetBusFrameNumberWithTime (the header: time near the start of the frame, jitter up to 200 us).
//       On the bench Mac (2026-11-29), all three give the time of the call, and the microframe value is frame x 8.
//       The tool then finds the start of each frame from the lower edge of the samples (random sample phase).
//   usb_time_host sync <usb serial> <console port> [rounds] [map: withtime|frame|micro]
//       make a host map (host time to bus time) from 10 s of samples, send "usb_sync <frame>" to the device,
//       then do round trips with "usb_rx": the device bus time of the OUT packet arrival (USB IRQ stamp) must be after the map value at the send,
//       and the device bus time at process_line must be before the map value at the reply.
//   usb_time_host at <lead ms> <go file or -> <usb serial>:<console port> ...
//       make the map, send usb_sync to each board, wait for the go file (for example: a scope capture runs),
//       then send "usb_pulse_at <bus time>" to each board for one pulse at the host time go + lead, and print the state of each board after it.
//   bsync, bat: the same as sync and at, in the binary mode of the console (firmware_rpico/src/smol_bin.h). blog: print the log of the binary mode.
//   bsof: the raw SOF times of several boards for the same frames (SOF log), written to a CSV file, for the SOF jitter test.
//
// Host time: mach_absolute_time() in ns. Bus time: frame number * 1e6 ns + fraction, the same as the device.

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOCFPlugIn.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/usb/IOUSBLib.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <mach/mach_time.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

#define FRAME_NS (1000000.0)
#define MICROFRAME_NS (125000.0)

typedef IOUSBDeviceInterface300** dev_t300;

static mach_timebase_info_data_t _tb;

static uint64_t _ticks_to_ns(uint64_t t) {
	return (uint64_t)((__uint128_t)t * _tb.numer / _tb.denom);
}

static uint64_t _now_ns(void) {
	return _ticks_to_ns(mach_absolute_time());
}

static uint64_t _abs_to_ns(AbsoluteTime a) {
	uint64_t t = ((uint64_t)a.hi << 32) | (uint64_t)a.lo;
	return _ticks_to_ns(t);
}

// ---- device lookup

static bool _cf_string(io_service_t s, CFStringRef key, char* buf, size_t len) {
	CFTypeRef v = IORegistryEntryCreateCFProperty(s, key, kCFAllocatorDefault, 0);
	if (v == NULL)
		return false;
	bool ok = (CFGetTypeID(v) == CFStringGetTypeID()) && CFStringGetCString((CFStringRef)v, buf, (CFIndex)len, kCFStringEncodingUTF8);
	CFRelease(v);
	return ok;
}

static int64_t _cf_int(io_service_t s, CFStringRef key) {
	CFTypeRef v = IORegistryEntryCreateCFProperty(s, key, kCFAllocatorDefault, 0);
	int64_t r = -1;
	if (v != NULL) {
		if (CFGetTypeID(v) == CFNumberGetTypeID())
			CFNumberGetValue((CFNumberRef)v, kCFNumberSInt64Type, &r);
		CFRelease(v);
	}
	return r;
}

// returns the first IOUSBHostDevice with this serial number (released by the caller), or 0 with list = true
static io_service_t _find(const char* serial, bool list) {
	io_iterator_t it = 0;
	if (IOServiceGetMatchingServices(kIOMainPortDefault, IOServiceMatching("IOUSBHostDevice"), &it) != KERN_SUCCESS)
		return 0;
	io_service_t s, found = 0;
	while ((s = IOIteratorNext(it)) != 0) {
		char sn[128] = "", name[128] = "";
		_cf_string(s, CFSTR("USB Serial Number"), sn, sizeof(sn));
		_cf_string(s, CFSTR("USB Product Name"), name, sizeof(name));
		if (list && sn[0])
			printf("%-28s location 0x%08" PRIx64 "  speed %" PRId64 "  %s\n", sn, _cf_int(s, CFSTR("locationID")), _cf_int(s, CFSTR("Device Speed")), name);
		if (!list && (found == 0) && (strcmp(sn, serial) == 0)) {
			found = s;
			continue;
		}
		IOObjectRelease(s);
	}
	IOObjectRelease(it);
	return found;
}

static dev_t300 _open_dev(const char* serial) {
	io_service_t s = _find(serial, false);
	if (s == 0) {
		fprintf(stderr, "error: no USB device with serial %s\n", serial);
		return NULL;
	}
	IOCFPlugInInterface** plug = NULL;
	SInt32 score = 0;
	kern_return_t kr = IOCreatePlugInInterfaceForService(s, kIOUSBDeviceUserClientTypeID, kIOCFPlugInInterfaceID, &plug, &score);
	IOObjectRelease(s);
	if ((kr != KERN_SUCCESS) || (plug == NULL)) {
		fprintf(stderr, "error: IOCreatePlugInInterfaceForService: 0x%08x\n", kr);
		return NULL;
	}
	dev_t300 dev = NULL;
	HRESULT hr = (*plug)->QueryInterface(plug, CFUUIDGetUUIDBytes(kIOUSBDeviceInterfaceID300), (LPVOID*)&dev);
	IODestroyPlugInInterface(plug);
	if ((hr != 0) || (dev == NULL)) {
		fprintf(stderr, "error: QueryInterface(IOUSBDeviceInterface300): 0x%08x\n", (unsigned)hr);
		return NULL;
	}
	return dev;
}

// ---- samples and fit

enum { API_FRAME, API_MICRO, API_WITHTIME, API_N };
static const char* const _api_name[API_N] = {"GetBusFrameNumber", "GetBusMicroFrameNumber", "GetBusFrameNumberWithTime"};
static const char* const _api_key[API_N] = {"frame", "micro", "withtime"};
static const double _api_unit[API_N] = {FRAME_NS, MICROFRAME_NS, FRAME_NS};

typedef struct {
	uint64_t n;   // frame or microframe number
	uint64_t at;  // ns, the time that the function returns
	uint64_t ta;  // ns, before the call
	uint64_t tb;  // ns, after the call
} sample_t;

typedef struct {
	sample_t* s;
	size_t len, cap;
	uint32_t errors;
} series_t;

static void _push(series_t* r, sample_t v) {
	if (r->len == r->cap) {
		r->cap = r->cap ? 2 * r->cap : 4096;
		r->s = realloc(r->s, r->cap * sizeof(sample_t));
		if (r->s == NULL) {
			perror("realloc");
			exit(1);
		}
	}
	r->s[r->len++] = v;
}

static bool _read_api(dev_t300 dev, int api, sample_t* out) {
	UInt64 n = 0;
	AbsoluteTime at = {0, 0};
	uint64_t ta = _now_ns();
	IOReturn r;
	if (api == API_FRAME)
		r = (*dev)->GetBusFrameNumber(dev, &n, &at);
	else if (api == API_MICRO)
		r = (*dev)->GetBusMicroFrameNumber(dev, &n, &at);
	else
		r = (*dev)->GetBusFrameNumberWithTime(dev, &n, &at);
	uint64_t tb = _now_ns();
	if (r != kIOReturnSuccess)
		return false;
	*out = (sample_t){.n = n, .at = _abs_to_ns(at), .ta = ta, .tb = tb};
	return true;
}

// line: host time t = t0 + slope * (n - n0), in ns
typedef struct {
	bool valid;
	uint64_t n0;
	uint64_t t0;
	double c;      // ns at n0, relative to t0
	double slope;  // ns per unit
	double unit;   // nominal ns per unit
	double res_p[7];  // residual percentiles _pct[] (ns)
	double res_rms;
	// edge line: the start of each unit, from the minimum residual in each bin of EDGE_BIN samples (read-time functions)
	double step;     // ns, the step of the value (a microframe value can have a 1 ms step)
	double ec;       // ns at n0, relative to t0
	double eslope;   // ns per unit
	double eres_p[7];  // residuals vs the edge line, percentiles _pct[] (ns)
} fit_t;

#define EDGE_BIN (100u)

static const double _pct[7] = {0.0, 0.1, 1.0, 50.0, 99.0, 99.9, 100.0};

static int _cmp_d(const void* a, const void* b) {
	double x = *(const double*)a, y = *(const double*)b;
	return (x < y) ? -1 : (x > y);
}

static double _percentile(const double* sorted, size_t n, double p) {
	size_t i = (size_t)llround(p / 100.0 * (double)(n - 1));
	return sorted[i];
}

static fit_t _fit(const series_t* r, double unit) {
	fit_t f = {.unit = unit};
	if (r->len < 3)
		return f;
	f.n0 = r->s[0].n;
	f.t0 = r->s[0].at;
	double sx = 0, sy = 0, sxx = 0, sxy = 0, n = (double)r->len;
	for (size_t i = 0; i < r->len; ++i) {
		double x = (double)(int64_t)(r->s[i].n - f.n0);
		double y = (double)(int64_t)(r->s[i].at - f.t0);
		sx += x;
		sy += y;
		sxx += x * x;
		sxy += x * y;
	}
	double d = n * sxx - sx * sx;
	if (d == 0.0)
		return f;
	f.slope = (n * sxy - sx * sy) / d;
	f.c = (sy - f.slope * sx) / n;
	double* res = malloc(r->len * sizeof(double));
	double s2 = 0;
	for (size_t i = 0; i < r->len; ++i) {
		double x = (double)(int64_t)(r->s[i].n - f.n0);
		double y = (double)(int64_t)(r->s[i].at - f.t0);
		res[i] = y - (f.c + f.slope * x);
		s2 += res[i] * res[i];
	}
	qsort(res, r->len, sizeof(double), _cmp_d);
	for (int k = 0; k < 7; ++k)
		f.res_p[k] = _percentile(res, r->len, _pct[k]);
	f.res_rms = sqrt(s2 / n);
	// the step of the value
	f.step = unit;
	bool all8 = true;
	for (size_t i = 0; i < r->len; ++i)
		all8 = all8 && ((r->s[i].n % 8u) == 0u);
	if (all8 && (unit < FRAME_NS))
		f.step = FRAME_NS;
	// edge line: the residual is uniform over one step, above the start of the unit. Fit a line to the bin minima,
	// then remove the mean of a bin minimum (step / (EDGE_BIN + 1)). Late times (preemption) only raise a residual.
	{
		double ex = 0, ey = 0, exx = 0, exy = 0, m = 0;
		for (size_t b0 = 0; b0 + EDGE_BIN <= r->len; b0 += EDGE_BIN) {
			size_t k = b0;
			double rk = INFINITY;
			for (size_t i = b0; i < b0 + EDGE_BIN; ++i) {
				double x = (double)(int64_t)(r->s[i].n - f.n0);
				double y = (double)(int64_t)(r->s[i].at - f.t0);
				double v = y - (f.c + f.slope * x);
				if (v < rk) {
					rk = v;
					k = i;
				}
			}
			double x = (double)(int64_t)(r->s[k].n - f.n0);
			double y = (double)(int64_t)(r->s[k].at - f.t0);
			ex += x;
			ey += y;
			exx += x * x;
			exy += x * y;
			m += 1;
		}
		double ed = m * exx - ex * ex;
		if ((m >= 3) && (ed != 0.0)) {
			f.eslope = (m * exy - ex * ey) / ed;
			f.ec = (ey - f.eslope * ex) / m - f.step / (double)(EDGE_BIN + 1u);
		}
		else {
			f.eslope = f.slope;
			f.ec = f.c + f.res_p[0];
		}
		for (size_t i = 0; i < r->len; ++i) {
			double x = (double)(int64_t)(r->s[i].n - f.n0);
			double y = (double)(int64_t)(r->s[i].at - f.t0);
			res[i] = y - (f.ec + f.eslope * x);
		}
		qsort(res, r->len, sizeof(double), _cmp_d);
		for (int k = 0; k < 7; ++k)
			f.eres_p[k] = _percentile(res, r->len, _pct[k]);
	}
	free(res);
	f.valid = true;
	return f;
}

// host time (ns, absolute) of the start of unit n, from the edge line
static double _fit_time(const fit_t* f, double n) {
	return (double)f->t0 + f->ec + f->eslope * (n - (double)f->n0);
}

// stats of (a - b) over the series
static void _print_diff(const char* label, const series_t* r, int which) {
	double* v = malloc(r->len * sizeof(double));
	for (size_t i = 0; i < r->len; ++i) {
		const sample_t* s = &r->s[i];
		if (which == 0)
			v[i] = (double)(int64_t)(s->tb - s->ta);
		else if (which == 1)
			v[i] = (double)(int64_t)(s->at - s->ta);
		else
			v[i] = (double)(int64_t)(s->tb - s->at);
	}
	qsort(v, r->len, sizeof(double), _cmp_d);
	printf("  %-22s", label);
	for (int k = 0; k < 7; ++k)
		printf(" %10.0f", _percentile(v, r->len, _pct[k]));
	printf("\n");
	free(v);
}

static void _print_series(int api, const series_t* r, const fit_t* f) {
	printf("%s: %zu samples, %u errors\n", _api_name[api], r->len, r->errors);
	if (!f->valid) {
		printf("  no fit\n");
		return;
	}
	uint64_t span = r->s[r->len - 1].n - r->s[0].n;
	printf("  units %" PRIu64 "..%" PRIu64 " (%" PRIu64 "), slope %.3f ns/unit (%+.3f ppm vs %.0f ns)\n", r->s[0].n, r->s[r->len - 1].n, span, f->slope,
	       (f->slope / f->unit - 1.0) * 1e6, f->unit);
	printf("  %-22s %10s %10s %10s %10s %10s %10s %10s   (ns)\n", "percentile", "0", "0.1", "1", "50", "99", "99.9", "100");
	printf("  %-22s", "fit residual");
	for (int k = 0; k < 7; ++k)
		printf(" %10.0f", f->res_p[k]);
	printf("   rms %.0f\n", f->res_rms);
	_print_diff("call duration", r, 0);
	_print_diff("time - before call", r, 1);
	_print_diff("after call - time", r, 2);
	// a read-time function: the unit started before the time, the next unit after the time.
	// The start of the unit (relative to the line) is then at most p0, and at least p100 - unit. p99.9 ignores late times (preemption).
	printf("  edge line (start of unit): slope %.3f ns/unit (%+.3f ppm), step %.0f ns, %u-sample bins\n", f->eslope, (f->eslope / f->unit - 1.0) * 1e6, f->step, EDGE_BIN);
	printf("  %-22s", "residual vs edge");
	for (int k = 0; k < 7; ++k)
		printf(" %10.0f", f->eres_p[k]);
	printf("\n");
	// a read-time function: the unit starts before the time and the next step after the time: 0 <= residual < step
	printf("  edge check: p0 %.0f ns (expected >= 0), step - p99.9 %.0f ns (expected >= 0)\n", f->eres_p[0], f->step - f->eres_p[5]);
}

// sample all APIs (in turn) for the given time; returns the series in out[API_N]
static void _sample(dev_t300 dev, double seconds, double rate, series_t out[API_N]) {
	// random interval 0.5..1.5 periods: a fixed rate near 1 kHz locks the read phase to the frames
	uint64_t period = (uint64_t)(1e9 / rate);
	uint64_t t = _now_ns(), end = t + (uint64_t)(seconds * 1e9);
	while (t < end) {
		for (int api = 0; api < API_N; ++api) {
			sample_t v;
			if (_read_api(dev, api, &v))
				_push(&out[api], v);
			else
				out[api].errors++;
		}
		t += period / 2 + arc4random_uniform((uint32_t)period);
		uint64_t now = _now_ns();
		if (t > now)
			mach_wait_until(mach_absolute_time() + (uint64_t)((__uint128_t)(t - now) * _tb.denom / _tb.numer));
	}
}

static int _cmd_sample(int argc, char** argv) {
	if (argc < 1)
		return 2;
	double seconds = (argc > 1) ? atof(argv[1]) : 10.0;
	double rate = (argc > 2) ? atof(argv[2]) : 1000.0;
	const char* csv = (argc > 3) ? argv[3] : NULL;
	dev_t300 dev = _open_dev(argv[0]);
	if (dev == NULL)
		return 1;
	series_t r[API_N] = {0};
	printf("sampling %s for %.1f s at %.0f Hz (each period: the three functions in turn)\n", argv[0], seconds, rate);
	_sample(dev, seconds, rate, r);
	fit_t f[API_N];
	for (int api = 0; api < API_N; ++api) {
		f[api] = _fit(&r[api], _api_unit[api]);
		_print_series(api, &r[api], &f[api]);
	}
	// the edge lines at one frame
	if (f[API_FRAME].valid && f[API_MICRO].valid && f[API_WITHTIME].valid) {
		double n = (double)r[API_FRAME].s[r[API_FRAME].len / 2].n;
		double t_frame = _fit_time(&f[API_FRAME], n);
		double t_micro = _fit_time(&f[API_MICRO], n * 8.0);
		double t_with = _fit_time(&f[API_WITHTIME], n);
		printf("frame %.0f start from the edge lines: GetBusFrameNumber = ref, GetBusMicroFrameNumber (x8) = ref %+.0f ns, GetBusFrameNumberWithTime = ref %+.0f ns\n", n,
		       t_micro - t_frame, t_with - t_frame);
	}
	if (csv != NULL) {
		FILE* fp = fopen(csv, "w");
		if (fp == NULL) {
			perror(csv);
			return 1;
		}
		fprintf(fp, "api,n,at_ns,ta_ns,tb_ns\n");
		for (int api = 0; api < API_N; ++api)
			for (size_t i = 0; i < r[api].len; ++i)
				fprintf(fp, "%s,%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 "\n", _api_key[api], r[api].s[i].n, r[api].s[i].at, r[api].s[i].ta, r[api].s[i].tb);
		fclose(fp);
		printf("wrote %s\n", csv);
	}
	(*dev)->Release(dev);
	return 0;
}

// ---- console

static int _open_port(const char* path) {
	int fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);
	if (fd < 0) {
		perror(path);
		return -1;
	}
	struct termios t;
	if (tcgetattr(fd, &t) == 0) {
		cfmakeraw(&t);
		cfsetspeed(&t, B115200);
		t.c_cflag |= CLOCAL | CREAD;
		tcsetattr(fd, TCSANOW, &t);
	}
	return fd;
}

// read lines until a line contains key or the timeout; returns the time (ns) that the key line was read, 0 on timeout.
// line_out gets the key line. With echo, prints all lines.
static uint64_t _read_until(int fd, const char* key, double timeout_s, char* line_out, size_t out_len, bool echo) {
	static char buf[4096];
	static size_t len = 0;
	uint64_t end = _now_ns() + (uint64_t)(timeout_s * 1e9);
	for (;;) {
		// process the complete lines in the buffer
		char* nl;
		while ((nl = memchr(buf, '\n', len)) != NULL) {
			*nl = 0;
			uint64_t t = _now_ns();
			if (echo)
				printf("  < %s\n", buf);
			bool hit = (key != NULL) && (strstr(buf, key) != NULL);
			if (hit && line_out != NULL)
				snprintf(line_out, out_len, "%s", buf);
			size_t used = (size_t)(nl - buf) + 1;
			memmove(buf, nl + 1, len - used);
			len -= used;
			if (hit)
				return t;
		}
		uint64_t now = _now_ns();
		if (now >= end)
			return 0;
		if (len == sizeof(buf))
			len = 0;
		ssize_t n = read(fd, buf + len, sizeof(buf) - len);
		if (n > 0)
			len += (size_t)n;
		else if ((n < 0) && (errno != EAGAIN)) {
			perror("read");
			return 0;
		}
		else
			usleep(50);
	}
}

static bool _send(int fd, const char* cmd) {
	char line[128];
	int n = snprintf(line, sizeof(line), "%s\r", cmd);
	return write(fd, line, (size_t)n) == n;
}

// "DBG 1206.601582 ..." -> device log time in us
static bool _parse_logt(const char* line, int64_t* us) {
	char lvl[4];
	long long sec = 0, frac = 0;
	if (sscanf(line, "%3s %lld.%lld ", lvl, &sec, &frac) != 3)
		return false;
	*us = (int64_t)sec * 1000000 + (int64_t)frac;
	return true;
}

static int _cmd_sync(int argc, char** argv) {
	if (argc < 2)
		return 2;
	int rounds = (argc > 2) ? atoi(argv[2]) : 50;
	int map_api = API_WITHTIME;
	if (argc > 3) {
		for (map_api = 0; map_api < API_N; ++map_api)
			if (strcmp(argv[3], _api_key[map_api]) == 0)
				break;
		if (map_api == API_N)
			return 2;
	}
	dev_t300 dev = _open_dev(argv[0]);
	if (dev == NULL)
		return 1;
	int fd = _open_port(argv[1]);
	if (fd < 0)
		return 1;
	// the first command after the port opens is lost: send an empty line, then drop the output
	_send(fd, "");
	_read_until(fd, NULL, 0.5, NULL, 0, false);

	// host map from 10 s of samples
	series_t r[API_N] = {0};
	_sample(dev, 10.0, 1000.0, r);
	fit_t f = _fit(&r[map_api], _api_unit[map_api]);
	if (!f.valid) {
		fprintf(stderr, "error: no fit\n");
		return 1;
	}
	double per_frame = (map_api == API_MICRO) ? 8.0 : 1.0;
	printf("map: %s edge line, %zu samples, rate %+.3f ppm, edge check p0 %.0f ns, step - p99.9 %.0f ns (expected >= 0)\n", _api_name[map_api], r[map_api].len,
	       (f.eslope / f.unit - 1.0) * 1e6, f.eres_p[0], f.step - f.eres_p[5]);

	// bus time (ns) of a host time (ns), from the map
	double t_ref = _fit_time(&f, (double)f.n0);
	double frame_ns_host = f.eslope * per_frame;
	double bus_ref = (double)f.n0 / per_frame * FRAME_NS;
#define BUS_OF(t) (bus_ref + ((double)(t) - t_ref) / frame_ns_host * FRAME_NS)

	// set the frame epoch
	sample_t v;
	if (!_read_api(dev, API_FRAME, &v)) {
		fprintf(stderr, "error: GetBusFrameNumber\n");
		return 1;
	}
	char cmd[64], line[512];
	snprintf(cmd, sizeof(cmd), "usb_sync %" PRIu64, v.n);
	printf("> %s\n", cmd);
	_send(fd, cmd);
	if (_read_until(fd, "bus time now", 2.0, line, sizeof(line), true) == 0) {
		fprintf(stderr, "error: no reply to usb_sync\n");
		return 1;
	}

	// round trips with "usb_rx". Two bounds, both >= 0 if the map and the frame epoch are correct:
	//   send: lo = device bus time of the OUT packet arrival (USB IRQ stamp) - map(send)
	//   reply: hi = map(time that the process_line log line arrives) - device bus time at process_line
	//   (the bus time "now" of the usb_rx line, minus the log time difference. It can be early by a few us.)
	// Frame check without the filter: SOF frame number at the arrival - map frame at the send (mod 2048).
	double* lo = malloc((size_t)rounds * sizeof(double));
	double* hi = malloc((size_t)rounds * sizeof(double));
	int dframe_hist[8] = {0}; // -2..+5
	int dframe_out = 0;
	int ok = 0;
	for (int i = 0; i < rounds; ++i) {
		usleep(20000);
		_read_until(fd, NULL, 0.0, NULL, 0, false);
		uint64_t t0 = _now_ns();
		_send(fd, "usb_rx");
		int64_t us_line = 0, us_rx = 0;
		uint64_t t1 = _read_until(fd, "process_line: usb_rx", 2.0, line, sizeof(line), false);
		bool good = (t1 != 0) && _parse_logt(line, &us_line);
		good = good && (_read_until(fd, "usb rx: packets", 2.0, line, sizeof(line), false) != 0) && _parse_logt(line, &us_rx);
		long long frame = 0, ms = 0, frac = 0, now_ms = 0, now_frac = 0;
		const char* p = good ? strstr(line, "SOF frame ") : NULL;
		const char* q = good ? strstr(line, "bus time ") : NULL;
		good = good && (p != NULL) && (q != NULL) && (sscanf(p, "SOF frame %lld", &frame) == 1) &&
		       (sscanf(q, "bus time %lld.%lld ms, now %lld.%lld ms", &ms, &frac, &now_ms, &now_frac) == 4);
		if (!good) {
			fprintf(stderr, "round %d: no reply\n", i);
			continue;
		}
		if (i == 0)
			printf("  < %s\n", line);
		double rx_ns = (double)ms * FRAME_NS + (double)frac;
		double line_ns = (double)now_ms * FRAME_NS + (double)now_frac - (double)(us_rx - us_line) * 1000.0;
		lo[ok] = rx_ns - BUS_OF(t0);
		hi[ok] = BUS_OF(t1) - line_ns;
		int64_t f0 = (int64_t)floor(BUS_OF(t0) / FRAME_NS);
		int d = (int)((frame - f0) & 2047);
		if (d >= 1024)
			d -= 2048;
		if ((d >= -2) && (d <= 5))
			dframe_hist[d + 2]++;
		else
			dframe_out++;
		++ok;
	}
	if (ok == 0)
		return 1;
	printf("%d round trips (ns)          p0         p10         p50         p90        p100\n", ok);
	double* both[2] = {lo, hi};
	const char* name[2] = {"rx stamp - map(send)", "map(reply) - device"};
	for (int k = 0; k < 2; ++k) {
		qsort(both[k], (size_t)ok, sizeof(double), _cmp_d);
		printf("  %-22s %11.0f %11.0f %11.0f %11.0f %11.0f\n", name[k], _percentile(both[k], (size_t)ok, 0), _percentile(both[k], (size_t)ok, 10), _percentile(both[k], (size_t)ok, 50),
		       _percentile(both[k], (size_t)ok, 90), _percentile(both[k], (size_t)ok, 100));
	}
	printf("  a negative p0 means: the map, or the frame epoch, is wrong by at least that amount\n");
	printf("  the frame epoch error (host frame - device bus frame) is in [%.3f, %+.3f] ms\n", -lo[0] / 1e6, hi[0] / 1e6);
	printf("  SOF frame at arrival - map frame at send (mod 2048):");
	for (int k = 0; k < 8; ++k)
		if (dframe_hist[k])
			printf(" %+d: %d", k - 2, dframe_hist[k]);
	if (dframe_out)
		printf(", other: %d", dframe_out);
	printf("\n");
	close(fd);
	(*dev)->Release(dev);
	return 0;
}

// ---- scheduled pulse on several boards

typedef struct {
	double t_ref;          // host ns of the start of frame n0 (edge line)
	double frame_ns_host;  // host ns per frame
	double bus_ref;        // bus ns of frame n0
} map_t;

static double _map_bus(const map_t* m, double t_host) {
	return m->bus_ref + (t_host - m->t_ref) / m->frame_ns_host * FRAME_NS;
}

// map from 10 s of GetBusFrameNumber samples (edge line)
static bool _make_map(dev_t300 dev, map_t* m) {
	series_t r[API_N] = {0};
	_sample(dev, 10.0, 1000.0, r);
	fit_t f = _fit(&r[API_FRAME], _api_unit[API_FRAME]);
	for (int api = 0; api < API_N; ++api)
		free(r[api].s);
	if (!f.valid)
		return false;
	printf("map: GetBusFrameNumber edge line, rate %+.3f ppm, edge check p0 %.0f ns, step - p99.9 %.0f ns (expected >= 0)\n", (f.eslope / f.unit - 1.0) * 1e6, f.eres_p[0],
	       f.step - f.eres_p[5]);
	m->t_ref = _fit_time(&f, (double)f.n0);
	m->frame_ns_host = f.eslope;
	m->bus_ref = (double)f.n0 * FRAME_NS;
	return true;
}

#define AT_MAX_BOARDS (8)

static int _cmd_at(int argc, char** argv) {
	if (argc < 3)
		return 2;
	double lead_ms = atof(argv[0]);
	const char* go = argv[1];
	int nb = argc - 2;
	if ((nb > AT_MAX_BOARDS) || (lead_ms < 2.0) || (lead_ms > 1900.0))
		return 2;
	char serial[AT_MAX_BOARDS][64];
	const char* port[AT_MAX_BOARDS];
	int fd[AT_MAX_BOARDS];
	for (int b = 0; b < nb; ++b) {
		const char* c = strchr(argv[2 + b], ':');
		if ((c == NULL) || ((size_t)(c - argv[2 + b]) >= sizeof(serial[b])))
			return 2;
		snprintf(serial[b], sizeof(serial[b]), "%.*s", (int)(c - argv[2 + b]), argv[2 + b]);
		port[b] = c + 1;
		fd[b] = _open_port(port[b]);
		if (fd[b] < 0)
			return 1;
		_send(fd[b], "");
	}
	for (int b = 0; b < nb; ++b)
		_read_until(fd[b], NULL, 0.3, NULL, 0, false);
	// all boards are on one bus: the map of the first board is the map of all
	dev_t300 dev = _open_dev(serial[0]);
	if (dev == NULL)
		return 1;
	map_t m;
	if (!_make_map(dev, &m))
		return 1;
	char cmd[96], line[512];
	for (int b = 0; b < nb; ++b) {
		sample_t v;
		if (!_read_api(dev, API_FRAME, &v))
			return 1;
		snprintf(cmd, sizeof(cmd), "usb_sync %" PRIu64, v.n);
		_send(fd[b], cmd);
		if (_read_until(fd[b], "bus time now", 2.0, line, sizeof(line), false) == 0) {
			fprintf(stderr, "error: %s: no reply to usb_sync\n", serial[b]);
			return 1;
		}
		printf("%s: %s, %s\n", serial[b], cmd, strstr(line, "usb sync:"));
	}
	// wait for the go file (the scope capture runs)
	if (strcmp(go, "-") != 0) {
		printf("waiting for %s\n", go);
		fflush(stdout);
		uint64_t end = _now_ns() + 120000000000ull;
		while (access(go, F_OK) != 0) {
			if (_now_ns() > end) {
				fprintf(stderr, "error: no go file\n");
				return 1;
			}
			usleep(1000);
		}
	}
	for (int b = 0; b < nb; ++b)
		_read_until(fd[b], NULL, 0.0, NULL, 0, false);
	// the host time of the pulse: now + lead. Bus time: from the map, rounded to 1 us.
	double t_go = (double)_now_ns();
	double t_pulse = t_go + lead_ms * 1e6;
	int64_t bus = (int64_t)llround(_map_bus(&m, t_pulse) / 1000.0) * 1000;
	snprintf(cmd, sizeof(cmd), "usb_pulse_at %" PRId64, bus);
	printf("pulse: host time %.0f ns (go + %.1f ms), bus time %" PRId64 " ns\n", t_pulse, lead_ms, bus);
	// send to all boards first: the console takes approx. 2 ms per character (echo with a line redraw)
	double ts[AT_MAX_BOARDS];
	for (int b = 0; b < nb; ++b) {
		ts[b] = (double)_now_ns();
		_send(fd[b], cmd);
	}
	for (int b = 0; b < nb; ++b) {
		uint64_t tr = _read_until(fd[b], "usb pulse at:", 1.0, line, sizeof(line), false);
		if (tr == 0) {
			// a warning instead of the armed line
			printf("%s: no armed reply\n", serial[b]);
			continue;
		}
		printf("%s: sent at pulse - %.1f ms, reply at pulse - %.1f ms: %s\n", serial[b], (t_pulse - ts[b]) / 1e6, (t_pulse - (double)tr) / 1e6, strstr(line, "usb pulse at:"));
	}
	// after the pulse: the state on each board
	while ((double)_now_ns() < t_pulse + 50e6)
		usleep(1000);
	for (int b = 0; b < nb; ++b) {
		_read_until(fd[b], NULL, 0.0, NULL, 0, false);
		_send(fd[b], "usb_pulse_at");
		if (_read_until(fd[b], "usb pulse at:", 1.0, line, sizeof(line), false) == 0)
			printf("%s: no state reply\n", serial[b]);
		else
			printf("%s: %s\n", serial[b], strstr(line, "usb pulse at:"));
		close(fd[b]);
	}
	(*dev)->Release(dev);
	return 0;
}

// ---- binary mode client (firmware_rpico/src/smol_bin.h)

#define BIN_BLOCK_MIN (5u)
#define BIN_BLOCK_MAX (64u)
#define BIN_SYNC (0x7eu)
#define BIN_SEQ_DEST (0x10u)
#define BIN_SEQ_MASK (0x0fu)
#define BIN_MSG_IDENTIFY (0x01u)
#define BIN_MSG_LOG_ENABLE (0x02u)
#define BIN_MSG_USB_SYNC (0x03u)
#define BIN_MSG_GET_TIME (0x04u)
#define BIN_MSG_PULSE_AT (0x05u)
#define BIN_MSG_PULSE_AT_STATUS (0x06u)
#define BIN_MSG_TEXT_MODE (0x07u)
#define BIN_MSG_SOF_LOG_START (0x08u)
#define BIN_MSG_SOF_LOG_INFO (0x09u)
#define BIN_MSG_SOF_LOG_GET (0x0au)
#define BIN_MSG_REPLY (0x80u)
#define BIN_MSG_HELLO (0xc0u)
#define BIN_MSG_LOG (0xc1u)
#define BIN_MSG_ERROR (0xc2u)
#define BIN_ARGS_MAX (24)

typedef struct {
	const char* name;
	int fd;
	uint8_t seq;         // sequence number of the next host block
	uint8_t buf[4096];
	size_t len;
	uint32_t bad_bytes;  // bytes dropped by the block scan (text before the first block, errors)
	uint32_t log_bytes;
	char log_line[512];  // the log until the next line end
	size_t log_len;
} bin_t;

typedef struct {
	uint32_t id;
	int argc;
	int64_t arg[BIN_ARGS_MAX];
	const uint8_t* str;  // BIN_MSG_LOG: the bytes
	size_t str_len;
} bin_msg_t;

// Klipper crc16_ccitt
static uint16_t _crc16(const uint8_t* b, size_t len) {
	uint16_t crc = 0xffffu;
	while (len--) {
		uint8_t d = *b++;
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

static size_t _put_s(uint8_t* p, int64_t v) {
	return _put_u(p, ((uint64_t)v << 1) ^ (uint64_t)(v >> 63));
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

// number of signed arguments of each device message
static int _bin_argc(uint32_t id) {
	switch (id) {
	case BIN_MSG_IDENTIFY | BIN_MSG_REPLY: return 3;
	case BIN_MSG_LOG_ENABLE | BIN_MSG_REPLY: return 2;
	case BIN_MSG_USB_SYNC | BIN_MSG_REPLY: return 2;
	case BIN_MSG_GET_TIME | BIN_MSG_REPLY: return 5;
	case BIN_MSG_PULSE_AT | BIN_MSG_REPLY: return 2;
	case BIN_MSG_PULSE_AT_STATUS | BIN_MSG_REPLY: return 6;
	case BIN_MSG_TEXT_MODE | BIN_MSG_REPLY: return 0;
	case BIN_MSG_SOF_LOG_START | BIN_MSG_REPLY: return 2;
	case BIN_MSG_SOF_LOG_INFO | BIN_MSG_REPLY: return 5;
	case BIN_MSG_SOF_LOG_GET | BIN_MSG_REPLY: return 18;
	case BIN_MSG_HELLO: return 1;
	case BIN_MSG_ERROR: return 2;
	default: return -1;
	}
}

static bool _bin_send(bin_t* b, uint32_t id, int argc, const int64_t* args) {
	uint8_t blk[BIN_BLOCK_MAX];
	size_t n = 2;
	n += _put_u(&blk[n], id);
	for (int i = 0; i < argc; ++i)
		n += _put_s(&blk[n], args[i]);
	blk[0] = (uint8_t)(n + 3u);
	blk[1] = (uint8_t)(BIN_SEQ_DEST | (b->seq & BIN_SEQ_MASK));
	uint16_t crc = _crc16(blk, n);
	blk[n] = (uint8_t)(crc >> 8);
	blk[n + 1] = (uint8_t)crc;
	blk[n + 2] = BIN_SYNC;
	b->seq = (uint8_t)((b->seq + 1u) & BIN_SEQ_MASK);
	return write(b->fd, blk, n + 3u) == (ssize_t)(n + 3u);
}

static bool _bin_valid(const uint8_t* p, size_t l) {
	uint16_t crc = _crc16(p, l - 3u);
	return (p[l - 1] == BIN_SYNC) && ((p[1] & ~BIN_SEQ_MASK) == BIN_SEQ_DEST) && (p[l - 3] == (uint8_t)(crc >> 8)) && (p[l - 2] == (uint8_t)crc);
}

// the next valid block from the buffer: returns its length (the block is then at the buffer start), 0 if more bytes are necessary.
// The first complete valid block at any offset: a text byte can look like a length that is longer than the rest of the stream.
// The bytes before that block are dropped (text before the first block, errors). The CRC makes a false block improbable.
static size_t _bin_scan(bin_t* b) {
	for (size_t i = 0; i + BIN_BLOCK_MIN <= b->len; ++i) {
		size_t l = b->buf[i];
		if ((l < BIN_BLOCK_MIN) || (l > BIN_BLOCK_MAX) || (i + l > b->len) || !_bin_valid(&b->buf[i], l))
			continue;
		if (i > 0) {
			memmove(b->buf, b->buf + i, b->len - i);
			b->len -= i;
			b->bad_bytes += (uint32_t)i;
		}
		return l;
	}
	return 0;
}

// print the log by lines (a line can come in more blocks)
static void _bin_print_log(bin_t* b, const uint8_t* s, size_t n) {
	b->log_bytes += (uint32_t)n;
	for (size_t i = 0; i < n; ++i) {
		char c = (char)s[i];
		if (c == '\r')
			continue;
		if ((c == '\n') || (b->log_len == sizeof(b->log_line) - 1u)) {
			printf("%s log: %.*s\n", b->name, (int)b->log_len, b->log_line);
			b->log_len = 0;
			if (c == '\n')
				continue;
		}
		b->log_line[b->log_len++] = c;
	}
}

// wait for a message with this id (0: any non-log message). The log messages are printed. *t_rx: the host time that the block arrived.
static bool _bin_wait(bin_t* b, uint32_t want, double timeout_s, bin_msg_t* out, uint64_t* t_rx) {
	uint64_t end = _now_ns() + (uint64_t)(timeout_s * 1e9);
	for (;;) {
		size_t l;
		while ((l = _bin_scan(b)) > 0) {
			uint64_t t = _now_ns();
			const uint8_t* p = &b->buf[2];
			const uint8_t* e = &b->buf[l - 3];
			bool found = false;
			while (p < e) {
				uint64_t id;
				if (!_get_u(&p, e, &id))
					break;
				bin_msg_t m = {.id = (uint32_t)id};
				if (id == BIN_MSG_LOG) {
					uint64_t n;
					if (!_get_u(&p, e, &n) || (n > (uint64_t)(e - p)))
						break;
					_bin_print_log(b, p, (size_t)n);
					p += n;
					continue;
				}
				int argc = _bin_argc((uint32_t)id);
				if (argc < 0) {
					fprintf(stderr, "%s: unknown device message 0x%02x\n", b->name, (unsigned)id);
					break;
				}
				m.argc = argc;
				for (int i = 0; i < argc; ++i)
					if (!_get_s(&p, e, &m.arg[i]))
						break;
				if (id == BIN_MSG_ERROR)
					fprintf(stderr, "%s: device error %" PRId64 " for message 0x%02" PRIx64 "\n", b->name, m.arg[0], m.arg[1]);
				if (!found && ((want == 0) || (id == want))) {
					*out = m;
					found = true;
				}
			}
			memmove(b->buf, b->buf + l, b->len - l);
			b->len -= l;
			if (found) {
				if (t_rx)
					*t_rx = t;
				return true;
			}
		}
		if (_now_ns() > end)
			return false;
		if (b->len == sizeof(b->buf))
			b->len = 0;
		ssize_t n = read(b->fd, b->buf + b->len, sizeof(b->buf) - b->len);
		if (n > 0)
			b->len += (size_t)n;
		else
			usleep(50);
	}
}

// request and reply
static bool _bin_req(bin_t* b, uint32_t id, int argc, const int64_t* args, bin_msg_t* reply, uint64_t* t_send, uint64_t* t_rx) {
	uint64_t t0 = _now_ns();
	if (!_bin_send(b, id, argc, args))
		return false;
	if (t_send)
		*t_send = t0;
	if (!_bin_wait(b, id | BIN_MSG_REPLY, 1.0, reply, t_rx)) {
		fprintf(stderr, "%s: no reply to message 0x%02x\n", b->name, (unsigned)id);
		return false;
	}
	return true;
}

// open the console port, switch to binary mode, and set the log state
static bool _bin_open(bin_t* b, const char* name, const char* port, bool log) {
	memset(b, 0, sizeof(*b));
	b->name = name;
	b->fd = _open_port(port);
	if (b->fd < 0)
		return false;
	// the first command after the port opens is lost: an empty line first
	_send(b->fd, "");
	_read_until(b->fd, NULL, 0.3, NULL, 0, false);
	_send(b->fd, "binary");
	bin_msg_t m;
	if (!_bin_wait(b, BIN_MSG_HELLO, 3.0, &m, NULL)) {
		fprintf(stderr, "%s: no binary mode (no hello block), %u bytes dropped, %zu bytes left:", name, b->bad_bytes, b->len);
		for (size_t i = 0; (i < b->len) && (i < 32); ++i)
			fprintf(stderr, " %02x", b->buf[i]);
		fprintf(stderr, "\n");
		return false;
	}
	if (!_bin_req(b, BIN_MSG_IDENTIFY, 0, NULL, &m, NULL, NULL))
		return false;
	printf("%s: binary mode, version %" PRId64 ", pulse %s (%u text bytes before the first block)\n", name, m.arg[0], m.arg[1] ? "yes" : "no", b->bad_bytes);
	b->bad_bytes = 0;
	int64_t on = log;
	if (!_bin_req(b, BIN_MSG_LOG_ENABLE, 1, &on, &m, NULL, NULL))
		return false;
	return true;
}

static void _bin_close(bin_t* b) {
	bin_msg_t m;
	_bin_req(b, BIN_MSG_TEXT_MODE, 0, NULL, &m, NULL, NULL);
	if (b->bad_bytes)
		printf("%s: %u bytes dropped by the block scan\n", b->name, b->bad_bytes);
	close(b->fd);
}

static bool _bin_usb_sync(bin_t* b, dev_t300 dev) {
	sample_t v;
	if (!_read_api(dev, API_FRAME, &v))
		return false;
	int64_t a = (int64_t)v.n;
	bin_msg_t m;
	if (!_bin_req(b, BIN_MSG_USB_SYNC, 1, &a, &m, NULL, NULL) || !m.arg[0]) {
		fprintf(stderr, "%s: usb_sync failed\n", b->name);
		return false;
	}
	printf("%s: usb_sync %" PRId64 ", bus time now %.6f ms\n", b->name, a, (double)m.arg[1] / 1e6);
	return true;
}

// round trips with GET_TIME: send side from the arrival stamp, reply side from the bus time "now" of the reply
static int _cmd_bsync(int argc, char** argv) {
	if (argc < 2)
		return 2;
	int rounds = (argc > 2) ? atoi(argv[2]) : 200;
	bool log = (argc > 3) && (atoi(argv[3]) != 0);
	if (rounds < 1)
		return 2;
	dev_t300 dev = _open_dev(argv[0]);
	if (dev == NULL)
		return 1;
	bin_t b;
	if (!_bin_open(&b, argv[0], argv[1], log))
		return 1;
	map_t m;
	if (!_make_map(dev, &m) || !_bin_usb_sync(&b, dev))
		return 1;
	double* lo = malloc((size_t)rounds * sizeof(double));
	double* hi = malloc((size_t)rounds * sizeof(double));
	double* rtt = malloc((size_t)rounds * sizeof(double));
	int dframe[8] = {0}, dframe_out = 0, ok = 0;
	for (int i = 0; i < rounds; ++i) {
		usleep(5000);
		bin_msg_t r;
		uint64_t t0, t1;
		if (!_bin_req(&b, BIN_MSG_GET_TIME, 0, NULL, &r, &t0, &t1))
			continue;
		lo[ok] = (double)r.arg[2] - _map_bus(&m, (double)t0);
		hi[ok] = _map_bus(&m, (double)t1) - (double)r.arg[3];
		rtt[ok] = (double)(t1 - t0);
		int64_t f0 = (int64_t)floor(_map_bus(&m, (double)t0) / FRAME_NS);
		int d = (int)((r.arg[1] - f0) & 2047);
		if (d >= 1024)
			d -= 2048;
		if ((d >= -2) && (d <= 5))
			dframe[d + 2]++;
		else
			dframe_out++;
		++ok;
	}
	if (ok == 0)
		return 1;
	printf("%d round trips (us)          p0         p10         p50         p90        p100\n", ok);
	double* all[3] = {lo, hi, rtt};
	const char* name[3] = {"rx stamp - map(send)", "map(reply) - now", "round trip"};
	for (int k = 0; k < 3; ++k) {
		qsort(all[k], (size_t)ok, sizeof(double), _cmp_d);
		printf("  %-22s %11.1f %11.1f %11.1f %11.1f %11.1f\n", name[k], _percentile(all[k], (size_t)ok, 0) / 1e3, _percentile(all[k], (size_t)ok, 10) / 1e3, _percentile(all[k], (size_t)ok, 50) / 1e3,
		       _percentile(all[k], (size_t)ok, 90) / 1e3, _percentile(all[k], (size_t)ok, 100) / 1e3);
	}
	printf("  the frame epoch error (host frame - device bus frame) is in [%.3f, %+.3f] ms\n", -lo[0] / 1e6, hi[0] / 1e6);
	printf("  SOF frame at arrival - map frame at send (mod 2048):");
	for (int k = 0; k < 8; ++k)
		if (dframe[k])
			printf(" %+d: %d", k - 2, dframe[k]);
	if (dframe_out)
		printf(", other: %d", dframe_out);
	printf("\n");
	_bin_close(&b);
	(*dev)->Release(dev);
	return 0;
}

// binary version of "at"
static int _cmd_bat(int argc, char** argv) {
	if (argc < 3)
		return 2;
	double lead_ms = atof(argv[0]);
	const char* go = argv[1];
	int nb = argc - 2;
	if ((nb > AT_MAX_BOARDS) || (lead_ms < 2.0) || (lead_ms > 1900.0))
		return 2;
	static char serial[AT_MAX_BOARDS][64];
	static bin_t b[AT_MAX_BOARDS];
	for (int i = 0; i < nb; ++i) {
		const char* c = strchr(argv[2 + i], ':');
		if ((c == NULL) || ((size_t)(c - argv[2 + i]) >= sizeof(serial[i])))
			return 2;
		snprintf(serial[i], sizeof(serial[i]), "%.*s", (int)(c - argv[2 + i]), argv[2 + i]);
		if (!_bin_open(&b[i], serial[i], c + 1, false))
			return 1;
	}
	dev_t300 dev = _open_dev(serial[0]);
	if (dev == NULL)
		return 1;
	map_t m;
	if (!_make_map(dev, &m))
		return 1;
	for (int i = 0; i < nb; ++i)
		if (!_bin_usb_sync(&b[i], dev))
			return 1;
	if (strcmp(go, "-") != 0) {
		printf("waiting for %s\n", go);
		fflush(stdout);
		uint64_t end = _now_ns() + 120000000000ull;
		while (access(go, F_OK) != 0) {
			if (_now_ns() > end)
				return 1;
			usleep(1000);
		}
	}
	double t_pulse = (double)_now_ns() + lead_ms * 1e6;
	int64_t bus = (int64_t)llround(_map_bus(&m, t_pulse) / 1000.0) * 1000;
	printf("pulse: host time %.0f ns (go + %.1f ms), bus time %" PRId64 " ns\n", t_pulse, lead_ms, bus);
	uint64_t ts[AT_MAX_BOARDS];
	for (int i = 0; i < nb; ++i) {
		ts[i] = _now_ns();
		_bin_send(&b[i], BIN_MSG_PULSE_AT, 1, &bus);
	}
	for (int i = 0; i < nb; ++i) {
		bin_msg_t r;
		uint64_t tr;
		if (!_bin_wait(&b[i], BIN_MSG_PULSE_AT | BIN_MSG_REPLY, 1.0, &r, &tr)) {
			printf("%s: no reply\n", serial[i]);
			continue;
		}
		printf("%s: sent at pulse - %.3f ms, reply at pulse - %.3f ms: %s, device bus time now = pulse - %.3f ms\n", serial[i], (t_pulse - (double)ts[i]) / 1e6, (t_pulse - (double)tr) / 1e6,
		       r.arg[0] ? "armed" : "NOT armed", (double)(bus - r.arg[1]) / 1e6);
	}
	while ((double)_now_ns() < t_pulse + 50e6)
		usleep(1000);
	static const char* const st[] = {"idle", "armed", "done", "late", "no good pair"};
	for (int i = 0; i < nb; ++i) {
		bin_msg_t r;
		if (_bin_req(&b[i], BIN_MSG_PULSE_AT_STATUS, 0, NULL, &r, NULL, NULL))
			printf("%s: pulse %s, bus time %" PRId64 " ns, ISR start to edge %" PRId64 " ns, edge latency %" PRId64 " cycles, pair %" PRId64 " cycles, %" PRId64 " pulses since boot\n", serial[i],
			       ((r.arg[0] >= 0) && (r.arg[0] <= 4)) ? st[r.arg[0]] : "?", r.arg[1], r.arg[2], r.arg[3], r.arg[4], r.arg[5]);
		_bin_close(&b[i]);
	}
	(*dev)->Release(dev);
	return 0;
}

// binary mode with the log on: print the log for some seconds
static int _cmd_blog(int argc, char** argv) {
	if (argc < 1)
		return 2;
	double seconds = (argc > 1) ? atof(argv[1]) : 5.0;
	bin_t b;
	if (!_bin_open(&b, "board", argv[0], true))
		return 1;
	bin_msg_t m;
	uint64_t end = _now_ns() + (uint64_t)(seconds * 1e9);
	while (_now_ns() < end)
		_bin_wait(&b, 0xffffu, 0.1, &m, NULL);
	printf("%u log bytes\n", b.log_bytes);
	_bin_close(&b);
	return 0;
}

// SOF log of several boards for the same frames: runs of count SOFs, written to a CSV file (run, board, frame, t8 since entry 0)
#define SOF_FRAME_T8 (1200000)

static int _cmd_bsof(int argc, char** argv) {
	if (argc < 4)
		return 2;
	int runs = atoi(argv[0]);
	int count = atoi(argv[1]);
	const char* csv = argv[2];
	int nb = argc - 3;
	if ((runs < 1) || (count < 2) || (nb > AT_MAX_BOARDS))
		return 2;
	static char serial[AT_MAX_BOARDS][64];
	static bin_t b[AT_MAX_BOARDS];
	for (int i = 0; i < nb; ++i) {
		const char* c = strchr(argv[3 + i], ':');
		if ((c == NULL) || ((size_t)(c - argv[3 + i]) >= sizeof(serial[i])))
			return 2;
		snprintf(serial[i], sizeof(serial[i]), "%.*s", (int)(c - argv[3 + i]), argv[3 + i]);
		if (!_bin_open(&b[i], serial[i], c + 1, false))
			return 1;
	}
	dev_t300 dev = _open_dev(serial[0]);
	if (dev == NULL)
		return 1;
	for (int i = 0; i < nb; ++i)
		if (!_bin_usb_sync(&b[i], dev))
			return 1;
	FILE* fp = fopen(csv, "w");
	if (fp == NULL) {
		perror(csv);
		return 1;
	}
	fprintf(fp, "run,board,frame,t8\n");
	for (int run = 0; run < runs; ++run) {
		bin_msg_t r;
		if (!_bin_req(&b[0], BIN_MSG_GET_TIME, 0, NULL, &r, NULL, NULL))
			return 1;
		int64_t a[2] = {r.arg[3] / 1000000 + 100, count};
		for (int i = 0; i < nb; ++i) {
			if (!_bin_req(&b[i], BIN_MSG_SOF_LOG_START, 2, a, &r, NULL, NULL) || !r.arg[0]) {
				fprintf(stderr, "%s: SOF log start failed (capacity %" PRId64 ")\n", serial[i], r.arg[1]);
				return 1;
			}
		}
		usleep((useconds_t)(count + 200) * 1000u);
		for (int i = 0; i < nb; ++i) {
			bin_msg_t info;
			uint64_t end = _now_ns() + 5000000000ull;
			do {
				if (!_bin_req(&b[i], BIN_MSG_SOF_LOG_INFO, 0, NULL, &info, NULL, NULL))
					return 1;
				if (info.arg[0] == 3)
					break;
				usleep(20000);
			} while (_now_ns() < end);
			if (info.arg[0] != 3) {
				fprintf(stderr, "%s: SOF log not done (state %" PRId64 ", %" PRId64 " entries)\n", serial[i], info.arg[0], info.arg[1]);
				return 1;
			}
			int64_t n = info.arg[1], frame = info.arg[2], t8 = 0;
			for (int64_t idx = 0; idx < n; idx += 8) {
				if (!_bin_req(&b[i], BIN_MSG_SOF_LOG_GET, 1, &idx, &r, NULL, NULL))
					return 1;
				for (int64_t j = 0; j < r.arg[1]; ++j) {
					int64_t dn = r.arg[2 + 2 * j], dv = r.arg[3 + 2 * j];
					frame += dn;
					t8 += dn * SOF_FRAME_T8 + dv;
					fprintf(fp, "%d,%d,%" PRId64 ",%" PRId64 "\n", run, i, frame, t8);
				}
			}
			printf("run %d %s: %" PRId64 " SOFs from frame %" PRId64 ", %" PRId64 " saturated\n", run, serial[i], n, info.arg[2], info.arg[4]);
		}
	}
	fclose(fp);
	for (int i = 0; i < nb; ++i)
		_bin_close(&b[i]);
	(*dev)->Release(dev);
	return 0;
}

static void _usage(void) {
	fprintf(stderr,
	        "usage:\n"
	        "  usb_time_host list\n"
	        "  usb_time_host sample <usb serial> [seconds 10] [rate Hz 1000] [csv file]\n"
	        "  usb_time_host sync <usb serial> <console port> [rounds 50] [map: withtime|frame|micro]\n"
	        "  usb_time_host at <lead ms 2..1900> <go file or -> <usb serial>:<console port> ...\n"
	        "  binary mode (console command binary):\n"
	        "  usb_time_host bsync <usb serial> <console port> [rounds 200] [log 0|1]\n"
	        "  usb_time_host bat <lead ms 2..1900> <go file or -> <usb serial>:<console port> ...\n"
	        "  usb_time_host blog <console port> [seconds 5]\n"
	        "  usb_time_host bsof <runs> <SOFs per run, max 2048> <csv file> <usb serial>:<console port> ...\n");
}

int main(int argc, char** argv) {
	mach_timebase_info(&_tb);
	if (argc < 2) {
		_usage();
		return 2;
	}
	int r = 2;
	if (strcmp(argv[1], "list") == 0) {
		_find("", true);
		r = 0;
	}
	else if (strcmp(argv[1], "sample") == 0)
		r = _cmd_sample(argc - 2, argv + 2);
	else if (strcmp(argv[1], "sync") == 0)
		r = _cmd_sync(argc - 2, argv + 2);
	else if (strcmp(argv[1], "at") == 0)
		r = _cmd_at(argc - 2, argv + 2);
	else if (strcmp(argv[1], "bsync") == 0)
		r = _cmd_bsync(argc - 2, argv + 2);
	else if (strcmp(argv[1], "bat") == 0)
		r = _cmd_bat(argc - 2, argv + 2);
	else if (strcmp(argv[1], "blog") == 0)
		r = _cmd_blog(argc - 2, argv + 2);
	else if (strcmp(argv[1], "bsof") == 0)
		r = _cmd_bsof(argc - 2, argv + 2);
	if (r == 2)
		_usage();
	return r;
}
